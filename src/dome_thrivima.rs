//! The Thrivima dome cap lane (the `dome_face` OcctRust arm).
//!
//! The mirror of the kernel [`crate::dome_occt`] lane: one planar face
//! with a single star-shaped line/circular outline is raised along its
//! outward normal into a rational tensor-product cap whose cross-sections
//! are the outline scaled about the face centroid and shifted along the
//! normal. The outline is read through the neutral occurrence doors, the
//! cap faces are built from `occt-geom` rational BSplines with `occt-topo`
//! builders, sewn onto the body's remaining faces with `occt-sewing`, and
//! wrapped as a solid.

use std::sync::Arc;

use crate::direct_edit::DomeShape;
use crate::geom_value::CurveValue;
use crate::{Body, GeometryError};
use glam::{DVec2, DVec3};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, HCurve, HSurface, Surface};
use occt_gp::{Dir2d, Pnt, Pnt2d};
use occt_sewing::Sewing;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, Vertex};

const CONFUSION: f64 = 1.0e-7;
const PI: f64 = std::f64::consts::PI;

struct RawSeg {
    curve: CurveValue,
    t0: f64,
    t1: f64,
}

impl RawSeg {
    fn point_at(&self, t: f64) -> Result<DVec3, GeometryError> {
        self.curve.point_at(t).ok_or_else(|| {
            GeometryError::Invalid("dome: an outline edge has no 3D curve".into())
        })
    }
    fn start(&self) -> Result<DVec3, GeometryError> {
        self.point_at(self.t0)
    }
    fn end(&self) -> Result<DVec3, GeometryError> {
        self.point_at(self.t1)
    }
}

struct OrientedSeg {
    curve: CurveValue,
    start: f64,
    end: f64,
}

impl OrientedSeg {
    fn point_at(&self, t: f64) -> Result<DVec3, GeometryError> {
        self.curve.point_at(t).ok_or_else(|| {
            GeometryError::Invalid("dome: an outline edge has no 3D curve".into())
        })
    }
    fn start_point(&self) -> Result<DVec3, GeometryError> {
        self.point_at(self.start)
    }
    fn end_point(&self) -> Result<DVec3, GeometryError> {
        self.point_at(self.end)
    }
    fn reversed(self) -> Self {
        OrientedSeg {
            curve: self.curve,
            start: self.end,
            end: self.start,
        }
    }
}

struct Piece {
    degree: i32,
    poles: Vec<DVec3>,
    weights: Vec<f64>,
    flat_knots: Vec<f64>,
    p0: DVec3,
    p1: DVec3,
}

fn pnt(p: DVec3) -> Pnt {
    Pnt::new(p.x, p.y, p.z)
}

/// Raise the planar face `face_index` of a Thrivima body into a dome cap.
pub(crate) fn dome_face_thrivima(
    body: &Body,
    face_index: usize,
    height: f64,
    shape: DomeShape,
) -> Result<Body, GeometryError> {
    let faces = body.face_bodies();
    let face = faces.get(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "dome: no face #{face_index} (the body has {})",
            faces.len()
        ))
    })?;
    let (normal, _origin) = crate::direct_edit::face_outward_plane(face).ok_or_else(|| {
        GeometryError::Invalid("dome: the face must be planar".into())
    })?;
    let normal = normal.normalize();
    if !normal.is_finite() {
        return Err(GeometryError::Invalid(
            "dome: the face has no valid plane normal".into(),
        ));
    }
    let centre = face.area_centroid().map_err(|e| {
        GeometryError::Failed(format!("dome: face centroid: {e}"))
    })?;
    if !centre.is_finite() {
        return Err(GeometryError::Invalid(
            "dome: the face has no finite centroid".into(),
        ));
    }

    // The single outer wire of the face (holes refused).
    let roots = face.thrivima_roots();
    let root = roots.first().ok_or_else(|| {
        GeometryError::Internal("dome: the face body is empty".into())
    })?;
    let wires: Vec<Shape> = crate::thrivima_bridge::shape_children(root)
        .into_iter()
        .filter(|s| s.shape_type() == ShapeEnum::Wire)
        .collect();
    if wires.is_empty() {
        return Err(GeometryError::Invalid(
            "dome: the face has no outer outline".into(),
        ));
    }
    if wires.len() > 1 {
        return Err(GeometryError::Invalid(
            "dome: faces with holes are not supported".into(),
        ));
    }
    let edge_count = crate::thrivima_bridge::shape_children(&wires[0])
        .into_iter()
        .filter(|s| s.shape_type() == ShapeEnum::Edge)
        .count();
    if edge_count == 0 {
        return Err(GeometryError::Invalid(
            "dome: the face outline has no edges".into(),
        ));
    }
    let occ = face.occurrences().map_err(|e| {
        GeometryError::Failed(format!("dome: face outline: {e}"))
    })?;
    let mut raw: Vec<RawSeg> = Vec::with_capacity(occ.edges.len());
    for eo in &occ.edges {
        let Some((curve, range)) = face.occurrence_edge_curve(*eo).map_err(|e| {
            GeometryError::Failed(format!("dome: face outline: {e}"))
        })? else {
            return Err(GeometryError::Invalid(
                "dome: an outline edge has no 3D curve".into(),
            ));
        };
        let curve = curve.placed(eo.world);
        match &curve {
            CurveValue::Line { .. } | CurveValue::Circle { .. } => {}
            _ => {
                return Err(GeometryError::Invalid(
                    "dome: the OCCT dome supports line and circular outlines (curved spline/ellipse outlines are not yet)"
                        .into(),
                ))
            }
        }
        raw.push(RawSeg {
            curve,
            t0: range[0],
            t1: range[1],
        });
    }
    if raw.len() != edge_count {
        return Err(GeometryError::Failed(format!(
            "dome: the face outline answered {} edges for {edge_count} wire edges",
            raw.len()
        )));
    }

    let (ordered, scale) = order_outline(raw, centre)?;
    let circle_radius = detect_circle_radius(&ordered, centre, scale);

    // Resolve the meridian control data: normalized radial x and height y.
    let (mx, my, mw) = match shape {
        DomeShape::Elliptical => (
            [1.0, 1.0, 0.0],
            [0.0, height, height],
            [1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
        ),
        DomeShape::Spherical => {
            let radius = circle_radius.ok_or_else(|| {
                GeometryError::Invalid(
                    "dome: a spherical dome requires a circular face outline".into(),
                )
            })?;
            spherical_meridian(radius, height)?
        }
    };

    let pieces = build_pieces(&ordered, centre, normal, scale)?;
    if pieces.is_empty() {
        return Err(GeometryError::Invalid(
            "dome: the face outline has no geometry".into(),
        ));
    }

    let n = pieces.len();
    let mut junction_pts: Vec<DVec3> = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = pieces[i].p0;
        let p1 = pieces[i].p1;
        let next = pieces[(i + 1) % n].p0;
        if p0.distance(p1) <= 1e-12 * scale {
            return Err(GeometryError::Invalid(
                "dome: the face outline has a zero-length piece".into(),
            ));
        }
        if p1.distance(next) > 1e-5 * scale.max(1.0) {
            return Err(GeometryError::Invalid(
                "dome: the face outline is not a closed chain".into(),
            ));
        }
        junction_pts.push(p0);
    }
    let apex = centre + normal * height;

    let builder = Builder;
    let rim_vertices: Vec<Vertex> = junction_pts
        .iter()
        .map(|&p| builder.make_vertex(&pnt(p), CONFUSION))
        .collect();
    let apex_vertex = builder.make_vertex(&pnt(apex), CONFUSION);

    let mut rim_edges: Vec<Edge> = Vec::with_capacity(n);
    for (i, piece) in pieces.iter().enumerate() {
        let (knots, mults) = compact_knots(&piece.flat_knots);
        let curve = BSplineCurve::new_rational(
            piece.poles.iter().map(|&p| pnt(p)).collect(),
            piece.weights.clone(),
            knots,
            mults,
            piece.degree,
            false,
            true,
        )
        .map_err(|e| GeometryError::Failed(format!("dome: rim curve: {e}")))?;
        let hc: HCurve = Arc::new(Curve::BSpline(curve));
        let edge = builder.make_edge(Some(hc), CONFUSION);
        add_edge_vertices(
            &builder,
            &edge,
            &rim_vertices[i],
            &rim_vertices[(i + 1) % n],
        )?;
        rim_edges.push(edge);
    }

    let mut meridian_edges: Vec<Edge> = Vec::with_capacity(n);
    for i in 0..n {
        let p = junction_pts[i];
        let mid = centre + (p - centre) * mx[1] + normal * my[1];
        let curve = BSplineCurve::new_rational(
            vec![pnt(p), pnt(mid), pnt(apex)],
            vec![1.0, mw[1], 1.0],
            vec![0.0, 1.0],
            vec![3, 3],
            2,
            false,
            true,
        )
        .map_err(|e| GeometryError::Failed(format!("dome: meridian curve: {e}")))?;
        let hc: HCurve = Arc::new(Curve::BSpline(curve));
        let edge = builder.make_edge(Some(hc), CONFUSION);
        add_edge_vertices(&builder, &edge, &rim_vertices[i], &apex_vertex)?;
        meridian_edges.push(edge);
    }

    let mut degenerate_edges: Vec<Edge> = Vec::with_capacity(n);
    for _ in 0..n {
        let edge = builder.make_edge(None, CONFUSION);
        add_edge_vertices(&builder, &edge, &apex_vertex, &apex_vertex)?;
        builder
            .range(&edge, 0.0, 1.0, false)
            .map_err(|e| GeometryError::Failed(format!("dome: degenerate edge: {e}")))?;
        builder
            .degenerated(&edge, true)
            .map_err(|e| GeometryError::Failed(format!("dome: degenerate edge: {e}")))?;
        degenerate_edges.push(edge);
    }

    // Cap faces: one rational tensor-product face per outline piece.
    let mut cap_faces: Vec<Face> = Vec::with_capacity(n);
    for i in 0..n {
        let piece = &pieces[i];
        let (u_knots, u_mults) = compact_knots(&piece.flat_knots);
        let v_knots = vec![0.0, 1.0];
        let v_mults = vec![3, 3];
        let mut poles: Vec<Pnt> = Vec::with_capacity(piece.poles.len() * 3);
        let mut weights: Vec<f64> = Vec::with_capacity(piece.poles.len() * 3);
        for (ui, &p) in piece.poles.iter().enumerate() {
            for j in 0..3 {
                let q = centre + (p - centre) * mx[j] + normal * my[j];
                poles.push(pnt(q));
                weights.push(piece.weights[ui] * mw[j]);
            }
        }
        let surface = BSplineSurface::new_rational(
            &poles,
            &weights,
            3,
            &u_knots,
            &v_knots,
            &u_mults,
            &v_mults,
            piece.degree,
            2,
            false,
            false,
        )
        .map_err(|e| GeometryError::Failed(format!("dome: cap surface: {e}")))?;
        let hsurf: HSurface = Arc::new(Surface::BSpline(surface));
        let wire = builder.make_wire();
        wire.set_closed(true);
        let wire_edges = [
            rim_edges[i].as_shape().clone(),
            meridian_edges[(i + 1) % n].as_shape().clone(),
            degenerate_edges[i].as_shape().clone(),
            meridian_edges[i]
                .as_shape()
                .clone()
                .oriented(Orientation::Reversed),
        ];
        for e in &wire_edges {
            builder
                .add(wire.as_shape(), e)
                .map_err(|e| GeometryError::Failed(format!("dome: cap wire: {e}")))?;
        }
        let face = builder.make_face(Some(hsurf), CONFUSION);
        builder
            .add(face.as_shape(), wire.as_shape())
            .map_err(|e| GeometryError::Failed(format!("dome: cap face: {e}")))?;
        // Rim pcurve: (u, v) = (t, 0).
        attach_pcurve(
            &builder,
            &rim_edges[i],
            &face,
            DVec2::new(0.0, 0.0),
            DVec2::new(1.0, 0.0),
        )?;
        // Right meridian: (u, v) = (1, t).
        attach_pcurve(
            &builder,
            &meridian_edges[(i + 1) % n],
            &face,
            DVec2::new(1.0, 0.0),
            DVec2::new(1.0, 1.0),
        )?;
        // Pole edge: (u, v) = (1 - t, 1).
        attach_pcurve(
            &builder,
            &degenerate_edges[i],
            &face,
            DVec2::new(1.0, 1.0),
            DVec2::new(0.0, 1.0),
        )?;
        // Left meridian: (u, v) = (0, t).
        attach_pcurve(
            &builder,
            &meridian_edges[i],
            &face,
            DVec2::new(0.0, 0.0),
            DVec2::new(0.0, 1.0),
        )?;
        cap_faces.push(face);
    }

    let face_area = face.area();
    let want_cap = match shape {
        DomeShape::Elliptical => 2.0 / 3.0 * face_area * height,
        DomeShape::Spherical => {
            let radius = circle_radius.expect("spherical checked above");
            PI * height * (3.0 * radius * radius + height * height) / 6.0
        }
    };

    // Sew the cap faces onto the body's remaining faces.
    let mut sewing = Sewing::new(1e-5, true, true, true, false);
    for (i, fb) in faces.iter().enumerate() {
        if i == face_index {
            continue;
        }
        for r in fb.thrivima_roots() {
            sewing
                .add(&r)
                .map_err(|e| GeometryError::Failed(format!("dome: sewing: {e}")))?;
        }
    }
    for cf in &cap_faces {
        sewing
            .add(cf.as_shape())
            .map_err(|e| GeometryError::Failed(format!("dome: sewing: {e}")))?;
    }
    sewing
        .perform()
        .map_err(|e| GeometryError::Failed(format!("dome: sewing the OCCT cap: {e}")))?;
    if sewing.nb_free_edges() != 0 {
        return Err(GeometryError::Failed(format!(
            "dome: sewing the OCCT cap left {} free edges",
            sewing.nb_free_edges()
        )));
    }
    let sewed = sewing.sewed_shape().clone();
    let mut shells: Vec<Shape> = Vec::new();
    collect_shells(&sewed, &mut shells);
    if shells.len() != 1 {
        return Err(GeometryError::Failed(format!(
            "dome: sewing produced {} shells (expected 1)",
            shells.len()
        )));
    }
    let shell = shells.remove(0).oriented(Orientation::Forward);
    shell.set_closed(true);
    let solid = builder.make_solid();
    builder
        .add(solid.as_shape(), &shell)
        .map_err(|e| GeometryError::Failed(format!("dome: solid: {e}")))?;
    let out = crate::occt_payload::body_from_thrivima(vec![Shape::from(solid)]);
    if out.nb_solids() != 1 {
        return Err(GeometryError::Failed(format!(
            "dome: the OCCT result has {} solids (expected 1)",
            out.nb_solids()
        )));
    }
    let original_volume = body.volume();
    let want_volume = original_volume + want_cap;
    let out_volume = out.volume();
    if !out_volume.is_finite()
        || (out_volume - want_volume).abs() > 1e-3 * want_volume.max(1.0)
    {
        return Err(GeometryError::Failed(format!(
            "dome: the OCCT result volume {out_volume} does not match {want_volume}"
        )));
    }
    Ok(out)
}

fn add_edge_vertices(
    builder: &Builder,
    edge: &Edge,
    v0: &Vertex,
    v1: &Vertex,
) -> Result<(), GeometryError> {
    for (v, orient) in [(v0, Orientation::Forward), (v1, Orientation::Reversed)] {
        let oriented = v.clone().oriented(orient);
        builder
            .add(edge.as_shape(), oriented.as_shape())
            .map_err(|e| GeometryError::Failed(format!("dome: edge vertex: {e}")))?;
    }
    Ok(())
}

fn attach_pcurve(
    builder: &Builder,
    edge: &Edge,
    face: &Face,
    a: DVec2,
    b: DVec2,
) -> Result<(), GeometryError> {
    let d = b - a;
    let dir = Dir2d::new(d.x, d.y)
        .map_err(|e| GeometryError::Failed(format!("dome: pcurve: {e}")))?;
    let line = Line2d::from_pnt_dir(Pnt2d::new(a.x, a.y), dir);
    let pc: HCurve2d = Arc::new(Curve2d::Line(line));
    builder
        .update_edge_pcurve_face(edge, Some(pc), face, CONFUSION)
        .map_err(|e| GeometryError::Failed(format!("dome: pcurve: {e}")))
}

fn collect_shells(s: &Shape, out: &mut Vec<Shape>) {
    if s.shape_type() == ShapeEnum::Shell {
        out.push(s.clone());
        return;
    }
    for c in crate::thrivima_bridge::shape_children(s) {
        collect_shells(&c, out);
    }
}

fn spherical_meridian(radius: f64, height: f64) -> Result<([f64; 3], [f64; 3], [f64; 3]), GeometryError> {
    let zc = (height * height - radius * radius) / (2.0 * height);
    let sphere_radius = (height * height + radius * radius) / (2.0 * height);
    if !zc.is_finite() || !sphere_radius.is_finite() || sphere_radius <= 0.0 {
        return Err(GeometryError::Invalid(
            "dome: invalid spherical dome meridian".into(),
        ));
    }
    let u0 = DVec2::new(radius / sphere_radius, -zc / sphere_radius);
    let u1 = DVec2::new(0.0, 1.0);
    let cos_half = ((1.0 + u0.dot(u1)) * 0.5).sqrt();
    let sum = u0 + u1;
    if cos_half <= 1e-12 || sum.length_squared() <= 1e-24 {
        return Err(GeometryError::Invalid(
            "dome: the spherical dome meridian is degenerate".into(),
        ));
    }
    let mid_dir = sum.normalize();
    let q_radius = mid_dir.x * sphere_radius / cos_half;
    let q_height = zc + mid_dir.y * sphere_radius / cos_half;
    let mx1 = q_radius / radius;
    if !mx1.is_finite() || !q_height.is_finite() {
        return Err(GeometryError::Invalid(
            "dome: the spherical dome meridian is non-finite".into(),
        ));
    }
    Ok(([1.0, mx1, 0.0], [0.0, q_height, height], [1.0, cos_half, 1.0]))
}

fn compact_knots(flat: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut knots: Vec<f64> = Vec::new();
    let mut mults: Vec<i32> = Vec::new();
    for &k in flat {
        if let (Some(last), Some(mult)) = (knots.last_mut(), mults.last_mut()) {
            if (*last - k).abs() <= 1e-12 {
                *mult += 1;
                continue;
            }
        }
        knots.push(k);
        mults.push(1);
    }
    (knots, mults)
}

fn order_outline(
    raw: Vec<RawSeg>,
    centre: DVec3,
) -> Result<(Vec<OrientedSeg>, f64), GeometryError> {
    if raw.is_empty() {
        return Err(GeometryError::Invalid(
            "dome: the face has no outline edges".into(),
        ));
    }
    let mut extent = 0.0f64;
    for seg in &raw {
        for t in [seg.t0, seg.t1] {
            let p = seg.point_at(t)?;
            extent = extent.max((p - centre).length());
        }
    }
    let scale = extent.max(1.0);
    let tol = 1e-6 * scale;
    let mut remaining = raw;
    let first = remaining.remove(0);
    let loop_start = first.start()?;
    let mut cursor = first.end()?;
    let mut ordered = vec![OrientedSeg {
        curve: first.curve,
        start: first.t0,
        end: first.t1,
    }];
    while !remaining.is_empty() {
        let mut found = None;
        for (idx, seg) in remaining.iter().enumerate() {
            if seg.start()?.distance(cursor) <= tol {
                found = Some((idx, false));
                break;
            }
            if seg.end()?.distance(cursor) <= tol {
                found = Some((idx, true));
                break;
            }
        }
        let Some((idx, flip)) = found else {
            return Err(GeometryError::Invalid(
                "dome: the face outline is open or disconnected".into(),
            ));
        };
        let seg = remaining.remove(idx);
        if flip {
            cursor = seg.start()?;
            ordered.push(OrientedSeg {
                curve: seg.curve,
                start: seg.t1,
                end: seg.t0,
            });
        } else {
            cursor = seg.end()?;
            ordered.push(OrientedSeg {
                curve: seg.curve,
                start: seg.t0,
                end: seg.t1,
            });
        }
    }
    if cursor.distance(loop_start) > tol {
        return Err(GeometryError::Invalid(
            "dome: the face outline is open".into(),
        ));
    }
    Ok((ordered, scale))
}

fn detect_circle_radius(ordered: &[OrientedSeg], centre: DVec3, scale: f64) -> Option<f64> {
    if ordered.len() != 1 {
        return None;
    }
    let seg = &ordered[0];
    let CurveValue::Circle {
        center,
        radius,
        ..
    } = &seg.curve
    else {
        return None;
    };
    let p0 = seg.point_at(seg.start).ok()?;
    let p1 = seg.point_at(seg.end).ok()?;
    let sweep = (seg.end - seg.start).abs();
    if p0.distance(p1) > 1e-6 * scale || (sweep - std::f64::consts::TAU).abs() > 1e-6 {
        return None;
    }
    if center.distance(centre) > 1e-6 * scale.max(1.0) || *radius <= 0.0 {
        return None;
    }
    Some(*radius)
}

fn build_pieces(
    ordered: &[OrientedSeg],
    centre: DVec3,
    normal: DVec3,
    _scale: f64,
) -> Result<Vec<Piece>, GeometryError> {
    // Flip the loop to counter-clockwise about normal.
    let mut segs: Vec<OrientedSeg> = ordered
        .iter()
        .map(|s| OrientedSeg {
            curve: s.curve.clone(),
            start: s.start,
            end: s.end,
        })
        .collect();
    if signed_area(&segs, normal)? < 0.0 {
        segs = segs.into_iter().rev().map(|s| s.reversed()).collect();
    }
    let mut pieces = Vec::new();
    let mut turn_sign: Option<f64> = None;
    let mut outline_scale = 1.0f64;
    for seg in &segs {
        let p = seg.start_point()?;
        outline_scale = outline_scale.max((p - centre).length());
    }
    let eps = 1e-10 * outline_scale * outline_scale;
    for seg in &segs {
        match &seg.curve {
            CurveValue::Line { .. } => {
                let p0 = seg.start_point()?;
                let p1 = seg.end_point()?;
                let d = p1 - p0;
                if d.length() <= 1e-12 * outline_scale {
                    return Err(GeometryError::Invalid(
                        "dome: the face outline has a zero-length edge".into(),
                    ));
                }
                let g = ((p0 - centre).cross(d)).dot(normal);
                record_turn(&mut turn_sign, g, g, eps)?;
                pieces.push(Piece {
                    degree: 1,
                    poles: vec![p0, p1],
                    weights: vec![1.0, 1.0],
                    flat_knots: vec![0.0, 0.0, 1.0, 1.0],
                    p0,
                    p1,
                });
            }
            CurveValue::Circle {
                center,
                normal: circle_normal,
                x_dir,
                radius,
            } => {
                let delta = seg.end - seg.start;
                if delta.abs() <= 1e-12 {
                    return Err(GeometryError::Invalid(
                        "dome: the face outline has a zero-length arc".into(),
                    ));
                }
                if delta.abs() > std::f64::consts::TAU + 1e-6 {
                    return Err(GeometryError::Invalid(
                        "dome: the face outline has an arc longer than a full turn".into(),
                    ));
                }
                let spans = (delta.abs() * 2.0 / PI).ceil().max(1.0) as usize;
                let d = delta / spans as f64;
                let y_dir = circle_normal.cross(*x_dir);
                for k in 0..spans {
                    let a0 = seg.start + d * k as f64;
                    let a1 = a0 + d;
                    let p0 = seg.point_at(a0)?;
                    let p1 = seg.point_at(a1)?;
                    let u0 = (p0 - *center) / *radius;
                    let u1 = (p1 - *center) / *radius;
                    let sum = u0 + u1;
                    if sum.length_squared() <= 1e-24 {
                        return Err(GeometryError::Invalid(
                            "dome: a half-turn arc piece is degenerate".into(),
                        ));
                    }
                    let cos_half = (d.abs() * 0.5).cos();
                    if cos_half <= 1e-12 {
                        return Err(GeometryError::Invalid(
                            "dome: an arc piece is degenerate".into(),
                        ));
                    }
                    let q = *center + sum.normalize() * (*radius / cos_half);
                    // Exact star-shape turn sign over the arc.
                    let dvec = *center - centre;
                    let cross_uv = x_dir.cross(y_dir).dot(normal);
                    let k_term = *radius * *radius * cross_uv;
                    let a_term = *radius * dvec.cross(y_dir).dot(normal);
                    let b_term = -(*radius) * dvec.cross(*x_dir).dot(normal);
                    let (mut lo, mut hi) = trig_range(k_term, a_term, b_term, a0, a1);
                    if d < 0.0 {
                        let nlo = -hi;
                        let nhi = -lo;
                        lo = nlo;
                        hi = nhi;
                    }
                    record_turn(&mut turn_sign, lo, hi, eps)?;
                    pieces.push(Piece {
                        degree: 2,
                        poles: vec![p0, q, p1],
                        weights: vec![1.0, cos_half, 1.0],
                        flat_knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                        p0,
                        p1,
                    });
                }
            }
            _ => {
                return Err(GeometryError::Invalid(
                    "dome: unsupported outline curve".into(),
                ))
            }
        }
    }
    Ok(pieces)
}

fn record_turn(
    slot: &mut Option<f64>,
    min_g: f64,
    max_g: f64,
    eps: f64,
) -> Result<(), GeometryError> {
    let sign = if min_g > eps {
        1.0
    } else if max_g < -eps {
        -1.0
    } else {
        return Err(GeometryError::Invalid(
            "dome: the face outline is not star-shaped about its centroid".into(),
        ));
    };
    match slot {
        Some(prev) if *prev * sign < 0.0 => Err(GeometryError::Invalid(
            "dome: the face outline is not star-shaped about its centroid".into(),
        )),
        Some(_) => Ok(()),
        None => {
            if sign < 0.0 {
                return Err(GeometryError::Invalid(
                    "dome: the face outline must wind counter-clockwise about the outward normal"
                        .into(),
                ));
            }
            *slot = Some(sign);
            Ok(())
        }
    }
}

fn trig_range(k: f64, a: f64, b: f64, lo: f64, hi: f64) -> (f64, f64) {
    let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi, lo) };
    let eval = |t: f64| k + a * t.cos() + b * t.sin();
    let mut min_v = eval(lo).min(eval(hi));
    let mut max_v = eval(lo).max(eval(hi));
    if a.abs() + b.abs() > 0.0 {
        let base = b.atan2(a);
        let k0 = ((lo - base) / PI).floor() as i32 - 1;
        let k1 = ((hi - base) / PI).ceil() as i32 + 1;
        for j in k0..=k1 {
            let th = base + j as f64 * PI;
            if th > lo && th < hi {
                let v = eval(th);
                min_v = min_v.min(v);
                max_v = max_v.max(v);
            }
        }
    }
    (min_v, max_v)
}

fn signed_area(segs: &[OrientedSeg], normal: DVec3) -> Result<f64, GeometryError> {
    let e1 = {
        let helper = if normal.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let a = normal.cross(helper);
        a.normalize()
    };
    let e2 = normal.cross(e1);
    let mut pts: Vec<DVec2> = Vec::new();
    for seg in segs {
        match &seg.curve {
            CurveValue::Line { .. } => {
                pts.push(project(seg.start_point()?, e1, e2));
                pts.push(project(seg.end_point()?, e1, e2));
            }
            CurveValue::Circle { .. } => {
                let steps = ((seg.end - seg.start).abs() * 2.0 / PI).ceil().max(1.0) as usize;
                for k in 0..=steps {
                    let t = seg.start + (seg.end - seg.start) * k as f64 / steps as f64;
                    pts.push(project(seg.point_at(t)?, e1, e2));
                }
            }
            _ => {}
        }
    }
    let mut area = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area += a.x * b.y - b.x * a.y;
    }
    Ok(0.5 * area)
}

fn project(p: DVec3, e1: DVec3, e2: DVec3) -> DVec2 {
    DVec2::new(p.dot(e1), p.dot(e2))
}
