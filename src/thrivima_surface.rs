//! The Thrivima surface-domain lanes (the surface-body architecture card):
//! planar rectangles, profile patches, sewing/knit, unstitch, thicken,
//! boundary patches, untrim holes and ruled strips. The neutral Body methods
//! in `surface.rs` dispatch here for the OcctRust payload.

use std::sync::Arc;

use glam::DVec3;
use occt_geom::geom2d::Curve2d;
use occt_geom::{
    BSplineCurve, Curve, GeomSurface, HCurve, HSurface, Surface, TrimmedCurve,
};
use occt_gp::{Ax2, Dir, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, Wire};

use crate::{Body, GeometryError, ProfileSegment, Result};

fn pnt(p: DVec3) -> Pnt {
    Pnt::new(p.x, p.y, p.z)
}

fn shape_body(shape: Shape) -> Body {
    crate::occt_payload::body_from_thrivima(vec![shape])
}

/// A planar rectangle face (the OCCT `make_planar_rect_brep` contract).
pub fn planar_rect(
    origin: DVec3,
    u_axis: DVec3,
    v_axis: DVec3,
    umin: f64,
    umax: f64,
    vmin: f64,
    vmax: f64,
) -> Result<Body> {
    let corners = [
        origin + u_axis * umin + v_axis * vmin,
        origin + u_axis * umax + v_axis * vmin,
        origin + u_axis * umax + v_axis * vmax,
        origin + u_axis * umin + v_axis * vmax,
    ];
    let wire = crate::thrivima_bridge::polygon_wire(&corners, true)?;
    let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
    Ok(shape_body(Shape::from(face)))
}

// ---------------------------------------------------------------------------
// Profile patch
// ---------------------------------------------------------------------------

fn segment_endpoint(seg: &ProfileSegment, start: bool) -> DVec3 {
    match seg {
        ProfileSegment::Line { p0, p1 } => {
            if start { *p0 } else { *p1 }
        }
        ProfileSegment::Arc { p0, p1, .. } => {
            if start { *p0 } else { *p1 }
        }
        ProfileSegment::Spline { curve } => {
            use crate::geom_math::CurveEval;
            let range = curve.default_domain();
            if start {
                curve.point_at(range[0])
            } else {
                curve.point_at(range[1])
            }
        }
    }
}

fn validate_closed_profile(profile: &[ProfileSegment], what: &str) -> Result<()> {
    if profile.is_empty() {
        return Err(GeometryError::Invalid(format!(
            "{what} needs at least one profile segment"
        )));
    }
    let first = segment_endpoint(&profile[0], true);
    let last = segment_endpoint(profile.last().expect("non-empty"), false);
    if (last - first).length() > 1e-7 {
        return Err(GeometryError::Invalid(format!(
            "{what} needs a closed profile"
        )));
    }
    Ok(())
}

fn reverse_profile(profile: &[ProfileSegment]) -> Vec<ProfileSegment> {
    profile
        .iter()
        .rev()
        .map(|seg| match seg {
            ProfileSegment::Line { p0, p1 } => ProfileSegment::Line { p0: *p1, p1: *p0 },
            ProfileSegment::Arc {
                p0,
                p1,
                center,
                normal,
                x_dir,
                y_dir,
                radius,
                t0,
                t1,
            } => ProfileSegment::Arc {
                p0: *p1,
                p1: *p0,
                center: *center,
                normal: *normal,
                x_dir: *x_dir,
                y_dir: *y_dir,
                radius: *radius,
                t0: *t1,
                t1: *t0,
            },
            ProfileSegment::Spline { curve } => {
                ProfileSegment::Spline { curve: curve.reversed() }
            }
        })
        .collect()
}

/// Fill a closed profile with a planar face (the `surface.patch` arm).
pub fn patch_profile(profile: &[ProfileSegment]) -> Result<Body> {
    validate_closed_profile(profile, "patch")?;
    let wire = crate::thrivima_bridge::wire_from_profile(profile)?;
    let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
    Ok(shape_body(Shape::from(face)))
}

/// Attach planar pcurves on the face to every edge of an added hole wire
/// (the projection the planar area integral reads).
fn attach_hole_pcurves(face: &Face, wire: &Wire) -> Result<()> {
    let (Some(s), face_loc) = bt::surface(face) else {
        return Err(GeometryError::Failed(
            "patch: the outer face carries no surface".into(),
        ));
    };
    let builder = Builder;
    let face_tol = bt::tolerance_face(face);
    for child in crate::thrivima_bridge::shape_children(wire.as_shape()) {
        if child.shape_type() != ShapeEnum::Edge {
            continue;
        }
        let edge = Edge::from_shape_unchecked(child);
        let (Some(curve), curve_loc, first, last) = bt::curve(&edge) else {
            continue;
        };
        let rel = face_loc.predivided(&curve_loc);
        let surf: HSurface = if rel.is_identity() {
            s.clone()
        } else {
            Arc::new(
                s.transformed(&rel.transformation())
                    .map_err(|e| GeometryError::Failed(format!("patch: surface frame: {e}")))?,
            )
        };
        let gas = occt_geom::adaptor_surface::GeomAdaptorSurface::new(&surf)
            .map_err(|e| GeometryError::Failed(format!("patch: surface adaptor: {e}")))?;
        let hc = occt_geom::GeomAdaptorCurve::with_bounds(&curve, first, last)
            .map_err(|e| GeometryError::Failed(format!("patch: curve adaptor: {e}")))?;
        let proj = occt_extrema::proj_lib::projected_curve::ProjectedCurve::with_default_tolerance(
            &gas, &hc,
        )
        .map_err(|e| GeometryError::Failed(format!("patch: curve projection: {e}")))?;
        let pc = proj
            .make_curve()
            .map_err(|e| GeometryError::Failed(format!("patch: pcurve: {e}")))?;
        builder
            .update_edge_pcurve_face(&edge, Some(pc), face, face_tol)
            .map_err(|e| GeometryError::Failed(format!("patch: pcurve attach: {e}")))?;
    }
    Ok(())
}

/// Fill multiple closed profiles with one planar face (outer + holes).
pub fn patch_profiles(profiles: &[Vec<ProfileSegment>]) -> Result<Body> {
    if profiles.is_empty() {
        return Err(GeometryError::Invalid(
            "patch needs at least one profile".into(),
        ));
    }
    for (index, profile) in profiles.iter().enumerate() {
        validate_closed_profile(profile, &format!("patch profile {index}"))?;
    }
    if profiles.len() == 1 {
        return patch_profile(&profiles[0]);
    }
    let outer_wire = crate::thrivima_bridge::wire_from_profile(&profiles[0])?;
    let outer_face = crate::occt_payload::thrivima_face_from_wire(&outer_wire)?;
    let mut face = outer_face;
    for inner in &profiles[1..] {
        let reversed = reverse_profile(inner);
        let hole_wire = crate::thrivima_bridge::wire_from_profile(&reversed)?;
        let m = occt_brepbuilder::MakeFace::face_wire(&face, &hole_wire)
            .map_err(|e| GeometryError::Failed(format!("patch: hole wire: {e}")))?;
        if !m.is_done() {
            return Err(GeometryError::Failed(
                "patch: the hole wire could not be attached".into(),
            ));
        }
        face = m
            .face_result()
            .map_err(|e| GeometryError::Failed(format!("patch: hole face: {e}")))?
            .clone();
        attach_hole_pcurves(&face, &hole_wire)?;
    }
    Ok(shape_body(Shape::from(face)))
}

// ---------------------------------------------------------------------------
// Unstitch / knit
// ---------------------------------------------------------------------------

/// Rebuild a shape tree, replacing faces keyed by their TShape address and
/// flipping selected face occurrences' orientations (the shared container
/// rebuilder for the surface edit lanes).
fn rebuild_tree(
    shape: &Shape,
    replacements: &std::collections::HashMap<usize, Shape>,
) -> Result<Shape> {
    match shape.shape_type() {
        ShapeEnum::Face => Ok(replacements
            .get(&shape.tshape_addr())
            .cloned()
            .unwrap_or_else(|| shape.clone())),
        ShapeEnum::Shell | ShapeEnum::Solid | ShapeEnum::Compound | ShapeEnum::Wire => {
            let builder = Builder;
            let new_shape = match shape.shape_type() {
                ShapeEnum::Shell => builder.make_shell().into_shape(),
                ShapeEnum::Solid => builder.make_solid().into_shape(),
                ShapeEnum::Compound => builder.make_compound().into_shape(),
                ShapeEnum::Wire => builder.make_wire().into_shape(),
                _ => unreachable!(),
            };
            for c in crate::thrivima_bridge::shape_children(shape) {
                let rc = rebuild_tree(&c, replacements)?;
                builder
                    .add(&new_shape, &rc)
                    .map_err(|e| GeometryError::Failed(format!("surface rebuild: {e}")))?;
            }
            new_shape.set_closed(shape.closed());
            Ok(new_shape.located(shape.location().clone()))
        }
        _ => Ok(shape.clone()),
    }
}

/// Take a body's faces apart into one-shell-per-face compound pieces.
pub fn unstitch(body: &Body) -> Result<Body> {
    if body.face_count() < 2 {
        return Err(GeometryError::Invalid(
            "unstitch needs a body carrying at least two faces".into(),
        ));
    }
    let occ = body
        .occurrences()
        .map_err(|e| GeometryError::Failed(format!("unstitch: {e}")))?;
    let roots = body.thrivima_roots();
    let builder = Builder;
    let compound = builder.make_compound();
    for fo in &occ.faces {
        let Some((face_shape, world)) =
            crate::thrivima_bridge::thrivima_nth_occurrence(&roots, fo.tshape_idx)
        else {
            continue;
        };
        let located = face_shape.located(crate::thrivima_bridge::location_of_affine(world));
        let shell = builder.make_shell();
        builder
            .add(shell.as_shape(), &located)
            .map_err(|e| GeometryError::Failed(format!("unstitch: shell: {e}")))?;
        builder
            .add(compound.as_shape(), shell.as_shape())
            .map_err(|e| GeometryError::Failed(format!("unstitch: compound: {e}")))?;
    }
    Ok(shape_body(compound.into_shape()))
}

/// Sew surface bodies into one shell (occt-sewing; the canonical result).
pub fn knit(bodies: &[Body], tolerance: f64) -> Result<Body> {
    let mut sewing = occt_sewing::Sewing::new(tolerance, true, true, true, false);
    for body in bodies {
        for root in body.thrivima_roots() {
            sewing
                .add(&root)
                .map_err(|e| GeometryError::Failed(format!("knit: sewing: {e}")))?;
        }
    }
    sewing
        .perform()
        .map_err(|e| GeometryError::Failed(format!("knit: sewing: {e}")))?;
    let sewed = sewing.sewed_shape().clone();
    if sewed.is_null() {
        return Err(GeometryError::Failed(
            "knit answered no sewed shape".into(),
        ));
    }
    let out = shape_body(sewed);
    if out.face_count() == 0 {
        return Err(GeometryError::Failed(format!(
            "knit answered no faces (shells {}, faces {})",
            out.nb_shells(),
            out.face_count()
        )));
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Thicken
// ---------------------------------------------------------------------------

fn flip_solid_shells(shape: &Shape) -> Result<Shape> {
    if shape.shape_type() == ShapeEnum::Solid {
        let builder = Builder;
        let solid = builder.make_solid();
        for c in crate::thrivima_bridge::shape_children(shape) {
            let child = if c.shape_type() == ShapeEnum::Shell {
                c.reversed()
            } else {
                c
            };
            builder
                .add(solid.as_shape(), &child)
                .map_err(|e| GeometryError::Failed(format!("thicken: flip: {e}")))?;
        }
        solid.as_shape().set_closed(shape.closed());
        return Ok(solid.into_shape().located(shape.location().clone()));
    }
    Ok(shape.clone())
}

/// Thicken a surface body along its surface normals into one solid.
pub fn thicken(body: &Body, thickness: f64, symmetric: bool) -> Result<Body> {
    use occt_offset::api::make_offset_shape::MakeOffsetShape;
    use occt_offset::api::make_thick_solid::MakeThickSolid;

    let roots = body.thrivima_roots();
    if roots.is_empty() {
        return Err(GeometryError::Failed("thicken on an empty shape".into()));
    }
    let root = crate::occt_payload::compound_or_single_pub(&roots);
    let result = if symmetric {
        let mut off = MakeOffsetShape::new();
        off.perform_by_simple(&root, -0.5 * thickness);
        if !off.is_done() {
            return Err(GeometryError::Failed(
                "symmetric thicken: the half-thickness offset did not build".into(),
            ));
        }
        let shifted = off.shape().clone();
        let mut mk = MakeThickSolid::new();
        mk.make_thick_solid_by_simple(&shifted, thickness);
        if !mk.is_done() {
            return Err(GeometryError::Failed(
                "symmetric thicken did not build (IsDone false)".into(),
            ));
        }
        mk.shape().clone()
    } else {
        let mut mk = MakeThickSolid::new();
        mk.make_thick_solid_by_simple(&root, thickness);
        if !mk.is_done() {
            return Err(GeometryError::Failed(
                "thicken did not build (IsDone false)".into(),
            ));
        }
        mk.shape().clone()
    };
    let mut out = shape_body(result);
    let mut v1 = out.volume();
    if v1 < 0.0 {
        let roots = out.thrivima_roots();
        let mut flipped = Vec::with_capacity(roots.len());
        for r in &roots {
            flipped.push(flip_solid_shells(r)?);
        }
        out = crate::occt_payload::body_from_thrivima(flipped);
        v1 = out.volume();
    }
    if !(v1 > 0.0) || out.nb_solids() != 1 {
        return Err(GeometryError::Failed(format!(
            "thicken did not answer a single positive-volume solid (volume {v1}, solids {})",
            out.nb_solids()
        )));
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Boundary patch
// ---------------------------------------------------------------------------

fn segment_to_bspline(seg: &ProfileSegment) -> Result<BSplineCurve> {
    match seg {
        ProfileSegment::Line { p0, p1 } => {
            let len = (*p1 - *p0).length();
            if len < 1e-9 {
                return Err(GeometryError::Invalid(
                    "boundary_patch: a boundary curve has no length".into(),
                ));
            }
            BSplineCurve::new(
                vec![pnt(*p0), pnt(*p1)],
                vec![0.0, len],
                vec![2, 2],
                1,
                false,
            )
            .map_err(|e| GeometryError::Failed(format!("boundary_patch: line curve: {e}")))
        }
        ProfileSegment::Arc {
            center,
            normal,
            x_dir,
            y_dir,
            radius,
            t0,
            t1,
            ..
        } => {
            let _ = y_dir;
            let n = Dir::new(normal.x, normal.y, normal.z)
                .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc axis: {e}")))?;
            let x = Dir::new(x_dir.x, x_dir.y, x_dir.z)
                .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc axis: {e}")))?;
            let ax = Ax2::new(pnt(*center), n, x)
                .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc frame: {e}")))?;
            let circle = occt_geom::Circle::new(ax, *radius)
                .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc circle: {e}")))?;
            let basis: Arc<Curve> = Arc::new(Curve::Circle(circle));
            let trimmed = TrimmedCurve::with_defaults(basis, *t0, *t1)
                .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc trim: {e}")))?;
            let curve = Curve::Trimmed(trimmed);
            occt_convert::geom_convert::curve_to_bspline_curve(
                &curve,
                occt_convert::ParameterisationType::TgtThetaOver2,
            )
            .map_err(|e| GeometryError::Failed(format!("boundary_patch: arc convert: {e}")))
        }
        ProfileSegment::Spline { curve } => {
            let mut knots: Vec<f64> = Vec::new();
            let mut mults: Vec<i32> = Vec::new();
            for &k in &curve.knots {
                if let (Some(last), Some(mult)) = (knots.last_mut(), mults.last_mut()) {
                    if (*last - k).abs() <= 1e-12 {
                        *mult += 1;
                        continue;
                    }
                }
                knots.push(k);
                mults.push(1);
            }
            let weights = if curve.weights.len() == curve.control_points.len() {
                curve.weights.clone()
            } else {
                vec![1.0; curve.control_points.len()]
            };
            BSplineCurve::new_rational(
                curve.control_points.iter().map(|&p| pnt(p)).collect(),
                weights,
                knots,
                mults,
                curve.degree as i32,
                curve.is_periodic,
                true,
            )
            .map_err(|e| GeometryError::Failed(format!("boundary_patch: spline: {e}")))
        }
    }
}

/// Fill the boundary loop (2..=4 curves) with a GeomFill BSpline surface
/// face (the `surface.boundary` arm).
pub fn boundary_patch(segments: &[ProfileSegment]) -> Result<Body> {
    use occt_geomfill::bspline_curves::GeomFillBSplineCurves;
    use occt_geomfill::filling::FillingStyle;

    if !(2..=4).contains(&segments.len()) {
        return Err(GeometryError::Invalid(format!(
            "boundary_patch joins 2 to 4 boundary curves, {} given",
            segments.len()
        )));
    }
    let mut curves = Vec::with_capacity(segments.len());
    for seg in segments {
        curves.push(segment_to_bspline(seg)?);
    }
    let filled = match curves.len() {
        2 => {
            let mut first = curves[0].clone();
            GeomFillBSplineCurves::from_2(&mut first, &curves[1], FillingStyle::StretchStyle)
        }
        3 => GeomFillBSplineCurves::from_3(
            &curves[0],
            &curves[1],
            &curves[2],
            FillingStyle::StretchStyle,
        ),
        _ => {
            let mut elevated = curves.clone();
            for c in &mut elevated {
                if c.degree() < 3 {
                    c.increase_degree(3).map_err(|e| {
                        GeometryError::Failed(format!("boundary_patch: degree: {e}"))
                    })?;
                }
            }
            GeomFillBSplineCurves::from_4(
                &elevated[0],
                &elevated[1],
                &elevated[2],
                &elevated[3],
                FillingStyle::CoonsStyle,
            )
        }
    }
    .map_err(|e| GeometryError::Failed(format!("boundary_patch: {e}")))?;
    let surface = filled
        .surface()
        .ok_or_else(|| {
            GeometryError::Failed("boundary_patch: the filling produced no surface".into())
        })?
        .clone();
    let (u_min, u_max, v_min, v_max) = surface.bounds();
    let hsurf: HSurface = Arc::new(Surface::BSpline(surface));
    let m = occt_brepbuilder::MakeFace::surface_bounds(
        &hsurf,
        u_min,
        u_max,
        v_min,
        v_max,
        1.0e-7,
    )
    .map_err(|e| GeometryError::Failed(format!("boundary_patch: face: {e}")))?;
    if !m.is_done() {
        return Err(GeometryError::Failed(
            "boundary_patch: the bounded face did not build".into(),
        ));
    }
    let face = m
        .face_result()
        .map_err(|e| GeometryError::Failed(format!("boundary_patch: face: {e}")))?
        .clone();
    Ok(shape_body(Shape::from(face)))
}

// ---------------------------------------------------------------------------
// Untrim holes
// ---------------------------------------------------------------------------

/// Remove selected inner loops from a body's faces (empty pick = all holes).
pub fn untrim_holes(body: &Body, at: &[usize]) -> Result<Body> {
    let roots = body.thrivima_roots();
    let occ = body
        .occurrences()
        .map_err(|e| GeometryError::Failed(format!("untrim: {e}")))?;
    // Holes enumerated per face occurrence in face order; each face's wires
    // after the first (outer) are the inner loops.
    let mut hole_ordinals: Vec<(usize, usize)> = Vec::new(); // (face ordinal, wire index)
    let mut face_shapes: Vec<(usize, Shape)> = Vec::new();
    for (fi, fo) in occ.faces.iter().enumerate() {
        let Some((face_shape, _)) =
            crate::thrivima_bridge::thrivima_nth_occurrence(&roots, fo.tshape_idx)
        else {
            continue;
        };
        let wires: Vec<Shape> = crate::thrivima_bridge::shape_children(&face_shape)
            .into_iter()
            .filter(|w| w.shape_type() == ShapeEnum::Wire)
            .collect();
        if wires.len() > 1 {
            for k in 1..wires.len() {
                hole_ordinals.push((fi, k));
            }
            face_shapes.push((fi, face_shape));
        }
    }
    if hole_ordinals.is_empty() {
        return Err(GeometryError::Invalid(
            "untrim: the body carries no holes to remove".into(),
        ));
    }
    let drop: std::collections::HashSet<(usize, usize)> = if at.is_empty() {
        hole_ordinals.iter().copied().collect()
    } else {
        let mut set = std::collections::HashSet::with_capacity(at.len());
        for &ordinal in at {
            let key = hole_ordinals.get(ordinal).ok_or_else(|| {
                GeometryError::Invalid(format!(
                    "untrim: hole {ordinal} does not exist (the body has {} holes)",
                    hole_ordinals.len()
                ))
            })?;
            set.insert(*key);
        }
        set
    };
    let builder = Builder;
    let mut replacements: std::collections::HashMap<usize, Shape> =
        std::collections::HashMap::new();
    for (fi, face_shape) in face_shapes {
        let face = Face::from_shape_unchecked(face_shape.clone());
        let wires: Vec<Shape> = crate::thrivima_bridge::shape_children(&face_shape)
            .into_iter()
            .filter(|w| w.shape_type() == ShapeEnum::Wire)
            .collect();
        let kept: Vec<Shape> = wires
            .iter()
            .enumerate()
            .filter(|(k, _)| *k == 0 || !drop.contains(&(fi, *k)))
            .map(|(_, w)| w.clone())
            .collect();
        let (s, loc) = bt::surface(&face);
        let tol = bt::tolerance_face(&face);
        let nf = builder.make_face_loc(s, &loc, tol);
        for w in &kept {
            builder
                .add(nf.as_shape(), w)
                .map_err(|e| GeometryError::Failed(format!("untrim: face wires: {e}")))?;
        }
        nf.as_shape().set_closed(face_shape.closed());
        replacements.insert(
            face_shape.tshape_addr(),
            nf.as_shape().clone().oriented(face_shape.orientation()),
        );
    }
    let mut out_roots = Vec::with_capacity(roots.len());
    for root in &roots {
        out_roots.push(rebuild_tree(root, &replacements)?);
    }
    Ok(crate::occt_payload::body_from_thrivima(out_roots))
}

// ---------------------------------------------------------------------------
// Ruled strip
// ---------------------------------------------------------------------------

/// A ruled strip between one edge occurrence and its translation.
pub fn ruled_strip(
    body: &Body,
    edge: usize,
    direction: DVec3,
    distance: f64,
) -> Result<Body> {
    let occ = body
        .occurrences()
        .map_err(|e| GeometryError::Failed(format!("ruled_strip: {e}")))?;
    let roots = body.thrivima_roots();
    let eo = occ.edges.get(edge).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "ruled_strip: edge occurrence {edge} does not exist (the body has {} edges)",
            occ.edges.len()
        ))
    })?;
    let (curve, range) = body
        .occurrence_edge_curve(*eo)
        .map_err(|e| GeometryError::Failed(format!("ruled_strip: {e}")))?
        .ok_or_else(|| {
            GeometryError::Invalid("ruled_strip: the edge carries no 3D curve".into())
        })?;
    let curve = curve.placed(eo.world);
    use crate::geom_value::CurveValue;
    let segment = match curve {
        CurveValue::Line { origin, direction: d } => {
            let p0 = origin + d * range[0];
            let p1 = origin + d * range[1];
            if (p1 - p0).length() < 1e-9 {
                return Err(GeometryError::Invalid(
                    "ruled_strip: the edge has no length".into(),
                ));
            }
            ProfileSegment::Line { p0, p1 }
        }
        CurveValue::Circle { center, normal, x_dir, radius, .. } => {
            let p0 = curve.point_at(range[0]).ok_or_else(|| {
                GeometryError::Invalid("ruled_strip: the edge has no curve point".into())
            })?;
            let p1 = curve.point_at(range[1]).ok_or_else(|| {
                GeometryError::Invalid("ruled_strip: the edge has no curve point".into())
            })?;
            let y_dir = normal.cross(x_dir);
            ProfileSegment::Arc {
                p0,
                p1,
                center,
                normal,
                x_dir,
                y_dir,
                radius,
                t0: range[0],
                t1: range[1],
            }
        }
        _ => {
            return Err(GeometryError::Invalid(
                "ruled_strip: the edge's curve is neither a line nor a circle".into(),
            ))
        }
    };
    let offset = direction * distance;
    let moved = match segment {
        ProfileSegment::Line { p0, p1 } => ProfileSegment::Line {
            p0: p0 + offset,
            p1: p1 + offset,
        },
        ProfileSegment::Arc {
            p0,
            p1,
            center,
            normal,
            x_dir,
            y_dir,
            radius,
            t0,
            t1,
        } => ProfileSegment::Arc {
            p0: p0 + offset,
            p1: p1 + offset,
            center: center + offset,
            normal,
            x_dir,
            y_dir,
            radius,
            t0,
            t1,
        },
        ProfileSegment::Spline { ref curve } => {
            let mut shifted = curve.clone();
            for c in &mut shifted.control_points {
                *c += offset;
            }
            ProfileSegment::Spline { curve: shifted }
        }
    };
    let _ = roots;
    boundary_patch(&[segment, moved])
}

/// A closed faceted solid from planar polygon loops: each polygon becomes a
/// planar face, the faces are sewn, and the sewn shell is wrapped into a
/// positive-volume solid.
pub fn solid_from_polygons(polygons: &[Vec<DVec3>]) -> Result<Body> {
    if polygons.len() < 4 {
        return Err(GeometryError::Invalid(
            "a closed faceted solid needs at least 4 facets".into(),
        ));
    }
    let mut faces = Vec::with_capacity(polygons.len());
    for poly in polygons {
        if poly.len() < 3 {
            return Err(GeometryError::Invalid(
                "a facet needs at least 3 points".into(),
            ));
        }
        let segments: Vec<ProfileSegment> = (0..poly.len())
            .map(|i| ProfileSegment::Line {
                p0: poly[i],
                p1: poly[(i + 1) % poly.len()],
            })
            .collect();
        let wire = crate::thrivima_bridge::wire_from_profile(&segments)?;
        let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
        faces.push(shape_body(Shape::from(face)));
    }
    let sewn = knit(&faces, 1.0e-6)?;
    let mut shells = Vec::new();
    for root in sewn.thrivima_roots() {
        if root.shape_type() == ShapeEnum::Shell {
            if let Ok(sh) = occt_topo::Shell::try_from(root.clone()) {
                shells.push(sh);
            }
        }
        for c in crate::thrivima_bridge::shape_children(&root) {
            if c.shape_type() == ShapeEnum::Shell {
                if let Ok(sh) = occt_topo::Shell::try_from(c) {
                    shells.push(sh);
                }
            }
        }
    }
    if shells.is_empty() {
        return Err(GeometryError::Failed(
            "the sewn facets did not produce a shell".into(),
        ));
    }
    let builder = Builder;
    let solid = builder.make_solid();
    for sh in &shells {
        builder
            .add(solid.as_shape(), sh.as_shape())
            .map_err(|e| GeometryError::Failed(format!("solid from polygons: {e}")))?;
    }
    let root = solid.into_shape();
    let mut out = shape_body(root.clone());
    if out.volume() < 0.0 {
        let flipped = flip_solid_shells(&root)?;
        out = shape_body(flipped);
    }
    if out.volume() <= 0.0 {
        return Err(GeometryError::Failed(
            "the faceted solid has non-positive volume".into(),
        ));
    }
    Ok(out)
}
