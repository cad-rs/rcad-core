//! Convex-hull shrinkwrap envelope.
//!
//! The source body's display tessellation gives the point cloud; a small
//! incremental 3D convex hull turns it into an outward-oriented triangle
//! mesh, and the hull facets are rebuilt as a closed faceted B-rep solid on
//! the source body's backend (OCCT faceted polys or SolidCore mesh
//! reconstruction).

use crate::{Body, GeometryError};
use glam::DVec3;
use std::collections::{BTreeMap, HashMap};

#[derive(Clone, Copy)]
struct Face {
    a: usize,
    b: usize,
    c: usize,
    normal: DVec3,
}

impl Face {
    /// Swap b/c so the face normal points outward from `interior`.
    fn oriented(points: &[DVec3], a: usize, b: usize, c: usize, interior: DVec3) -> Option<Self> {
        let pa = points[a];
        let pb = points[b];
        let pc = points[c];
        let normal = (pb - pa).cross(pc - pa);
        if normal.length_squared() <= 1e-24 {
            return None;
        }
        if normal.dot(interior - pa) > 0.0 {
            let flipped = (pc - pa).cross(pb - pa);
            if flipped.length_squared() <= 1e-24 {
                return None;
            }
            Some(Face { a, b: c, c: b, normal: flipped })
        } else {
            Some(Face { a, b, c, normal })
        }
    }

    fn signed_distance(&self, points: &[DVec3], p: DVec3) -> f64 {
        let len = self.normal.length();
        if len <= 1e-24 {
            0.0
        } else {
            self.normal.dot(p - points[self.a]) / len
        }
    }
}

/// Convex-hull envelope of `body`: a closed faceted solid on the same
/// backend enclosing the body's tessellated point cloud.
pub fn shrinkwrap_body(body: &Body) -> Result<Body, GeometryError> {
    shrinkwrap_body_with_tolerance(body, None)
}

/// [`shrinkwrap_body`] with an optional tessellation deflection in mm (the
/// finer the tolerance, the tighter the hull around curved surfaces; `None`
/// keeps the default `max(diag*1e-3, 1e-5)`).
pub fn shrinkwrap_body_with_tolerance(
    body: &Body,
    tolerance: Option<f64>,
) -> Result<Body, GeometryError> {
    if body.face_count() == 0 {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source body has no geometry".into(),
        ));
    }
    if let Some(t) = tolerance {
        if !t.is_finite() || t <= 0.0 {
            return Err(GeometryError::Invalid(
                "shrinkwrap: tolerance must be finite and positive".into(),
            ));
        }
    }
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        GeometryError::Invalid("shrinkwrap: the source body has no bounding box".into())
    })?;
    let diag = (mx - mn).length();
    if !diag.is_finite() || diag <= 1e-9 {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source body is degenerate".into(),
        ));
    }
    let mut opts = crate::TessellationOptions::default();
    let defl = tolerance.unwrap_or((diag * 1e-3).max(1e-5));
    opts.deflection = defl;
    opts.angle = 0.15;
    let mesh = body.tessellate(&opts);
    if mesh.nodes.is_empty() {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source body produced no tessellation".into(),
        ));
    }
    let raw: Vec<DVec3> = mesh
        .nodes
        .iter()
        .map(|p| DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
        .collect();
    let points = dedup_points(raw, diag * 1e-6);
    if points.len() < 4 {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source body has fewer than four distinct points".into(),
        ));
    }
    let eps = diag * 1e-7;
    let faces = convex_hull(&points, eps)?;
    let mut used: Vec<usize> = Vec::new();
    let mut remap: HashMap<usize, u32> = HashMap::new();
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(faces.len());
    let mut polygons: Vec<Vec<DVec3>> = Vec::with_capacity(faces.len());
    for face in &faces {
        let mut tri = [0u32; 3];
        for (slot, &idx) in [face.a, face.b, face.c].iter().enumerate() {
            let id = *remap.entry(idx).or_insert_with(|| {
                let id = used.len() as u32;
                used.push(idx);
                id
            });
            tri[slot] = id;
        }
        triangles.push(tri);
        polygons.push(vec![points[face.a], points[face.b], points[face.c]]);
    }
    let hull_points: Vec<DVec3> = used.into_iter().map(|i| points[i]).collect();
    let out = if body.is_solidcore() {
        Body::solidcore_from_mesh(&hull_points, &triangles, 1.0e-4)?
    } else if body.is_occt_rust() {
        solid_from_polygons_thrivima(&polygons)?
    } else {
        Body::solid_from_planar_polygons(&polygons)?
    };
    if out.nb_solids() != 1 {
        return Err(GeometryError::Failed(format!(
            "shrinkwrap: the hull produced {} solids (expected 1)",
            out.nb_solids()
        )));
    }
    let out_volume = out.volume();
    if !out_volume.is_finite() || out_volume <= 0.0 {
        return Err(GeometryError::Failed(format!(
            "shrinkwrap: the hull solid has invalid volume {out_volume}"
        )));
    }
    Ok(out)
}

/// The Thrivima faceted-solid builder: each polygon becomes a planar face
/// (`thrivima_face_from_wire`), the facets are sewn with `occt-sewing` and
/// the closed shell is wrapped as a solid.
fn solid_from_polygons_thrivima(polygons: &[Vec<DVec3>]) -> Result<Body, GeometryError> {
    if polygons.len() < 4 {
        return Err(GeometryError::Invalid(
            "a closed faceted solid needs at least 4 facets".into(),
        ));
    }
    let mut sewing = occt_sewing::Sewing::new(1e-6, true, true, true, false);
    for poly in polygons {
        if poly.len() < 3 {
            return Err(GeometryError::Invalid(
                "a facet needs at least 3 points".into(),
            ));
        }
        let wire = crate::thrivima_bridge::polygon_wire(poly, true)?;
        let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
        sewing
            .add(face.as_shape())
            .map_err(|e| GeometryError::Failed(format!("facet sewing: {e}")))?;
    }
    sewing
        .perform()
        .map_err(|e| GeometryError::Failed(format!("facet sewing: {e}")))?;
    if sewing.nb_free_edges() != 0 {
        return Err(GeometryError::Invalid(format!(
            "the facets do not close into a watertight shell ({} open edges)",
            sewing.nb_free_edges()
        )));
    }
    let sewed = sewing.sewed_shape().clone();
    let mut shells: Vec<occt_topo::Shape> = Vec::new();
    fn collect(s: &occt_topo::Shape, out: &mut Vec<occt_topo::Shape>) {
        if s.shape_type() == occt_topo::ShapeEnum::Shell {
            out.push(s.clone());
            return;
        }
        for c in crate::thrivima_bridge::shape_children(s) {
            collect(&c, out);
        }
    }
    collect(&sewed, &mut shells);
    if shells.len() != 1 {
        return Err(GeometryError::Failed(format!(
            "sewing produced {} shells (expected 1)",
            shells.len()
        )));
    }
    let shell = shells.remove(0).oriented(occt_topo::Orientation::Forward);
    shell.set_closed(true);
    let builder = occt_topo::Builder;
    let solid = builder.make_solid();
    builder
        .add(solid.as_shape(), &shell)
        .map_err(|e| GeometryError::Failed(format!("facet solid: {e}")))?;
    Ok(crate::occt_payload::body_from_thrivima(vec![occt_topo::Shape::from(
        solid,
    )]))
}

fn dedup_points(raw: Vec<DVec3>, tol: f64) -> Vec<DVec3> {
    let inv = 1.0 / tol.max(1e-12);
    let mut seen: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let mut out: Vec<DVec3> = Vec::new();
    for p in raw {
        if !p.is_finite() {
            continue;
        }
        let key = (
            (p.x * inv).round() as i64,
            (p.y * inv).round() as i64,
            (p.z * inv).round() as i64,
        );
        if let std::collections::hash_map::Entry::Vacant(slot) = seen.entry(key) {
            let id = out.len();
            slot.insert(id);
            out.push(p);
        }
    }
    out
}

fn convex_hull(points: &[DVec3], eps: f64) -> Result<Vec<Face>, GeometryError> {
    // Initial tetrahedron: farthest-apart pair, farthest from that line,
    // farthest from that plane.
    let i0 = 0usize;
    let p0 = points[i0];
    let mut i1 = 0usize;
    let mut d1 = -1.0f64;
    for (i, &p) in points.iter().enumerate() {
        let d = (p - p0).length_squared();
        if d > d1 {
            d1 = d;
            i1 = i;
        }
    }
    if d1 <= eps * eps {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source points are degenerate".into(),
        ));
    }
    let p1 = points[i1];
    let mut i2 = usize::MAX;
    let mut d2 = -1.0f64;
    for (i, &p) in points.iter().enumerate() {
        if i == i0 || i == i1 {
            continue;
        }
        let area2 = (p1 - p0).cross(p - p0).length_squared();
        if area2 > d2 {
            d2 = area2;
            i2 = i;
        }
    }
    if i2 == usize::MAX || d2 <= eps * eps * d1 {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source is flat and has no 3D convex hull".into(),
        ));
    }
    let p2 = points[i2];
    let plane_n = (p1 - p0).cross(p2 - p0);
    let mut i3 = usize::MAX;
    let mut d3 = -1.0f64;
    for (i, &p) in points.iter().enumerate() {
        if i == i0 || i == i1 || i == i2 {
            continue;
        }
        let dist = plane_n.dot(p - p0).abs();
        if dist > d3 {
            d3 = dist;
            i3 = i;
        }
    }
    if i3 == usize::MAX || d3 <= eps * plane_n.length() {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the source is flat and has no 3D convex hull".into(),
        ));
    }
    let interior = (p0 + p1 + p2 + points[i3]) / 4.0;
    let mut faces: Vec<Face> = Vec::new();
    for tri in [
        [i0, i1, i2],
        [i0, i3, i1],
        [i1, i3, i2],
        [i2, i3, i0],
    ] {
        if let Some(face) = Face::oriented(points, tri[0], tri[1], tri[2], interior) {
            faces.push(face);
        }
    }
    if faces.len() != 4 {
        return Err(GeometryError::Invalid(
            "shrinkwrap: the initial hull tetrahedron is degenerate".into(),
        ));
    }
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| {
        let da = (points[a] - interior).length_squared();
        let db = (points[b] - interior).length_squared();
        da.total_cmp(&db)
    });
    for idx in order {
        if idx == i0 || idx == i1 || idx == i2 || idx == i3 {
            continue;
        }
        let p = points[idx];
        let visible: Vec<usize> = faces
            .iter()
            .enumerate()
            .filter_map(|(fi, face)| (face.signed_distance(points, p) > eps).then_some(fi))
            .collect();
        if visible.is_empty() {
            continue;
        }
        let mut edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for &fi in &visible {
            let face = faces[fi];
            for (a, b) in [(face.a, face.b), (face.b, face.c), (face.c, face.a)] {
                let key = if a < b { (a, b) } else { (b, a) };
                *edges.entry(key).or_insert(0) += 1;
            }
        }
        let mut next: Vec<Face> = faces
            .iter()
            .enumerate()
            .filter_map(|(fi, face)| (!visible.contains(&fi)).then_some(*face))
            .collect();
        for ((u, v), count) in edges {
            if count != 1 {
                continue;
            }
            if let Some(face) = Face::oriented(points, u, v, idx, interior) {
                next.push(face);
            }
        }
        faces = next;
    }
    // A closed convex hull has every undirected edge shared by exactly two
    // faces.
    let mut edge_counts: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for face in &faces {
        for (a, b) in [(face.a, face.b), (face.b, face.c), (face.c, face.a)] {
            let key = if a < b { (a, b) } else { (b, a) };
            *edge_counts.entry(key).or_insert(0) += 1;
        }
    }
    if edge_counts.values().any(|&count| count != 2) {
        return Err(GeometryError::Failed(
            "shrinkwrap: the convex hull is not a closed manifold".into(),
        ));
    }
    Ok(faces)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_pair() -> [(Body, &'static str); 2] {
        [
            (
                Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 10.0, 6.0, 8.0)
                    .expect("occt box"),
                "occt",
            ),
            (
                Body::solidcore_box_at(DVec3::ZERO, 10.0, 6.0, 8.0)
                    .expect("solidcore box"),
                "solidcore",
            ),
        ]
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn shrinkwrap_hulls_the_box_on_both_backends() {
        for (body, backend) in box_pair() {
            let hull = shrinkwrap_body(&body)
                .unwrap_or_else(|e| panic!("{backend}: shrinkwrap failed: {e}"));
            assert_eq!(hull.nb_solids(), 1, "{backend}: hull solid");
            assert!(
                (hull.volume() - 480.0).abs() < 1e-2,
                "{backend}: hull volume {} vs 480",
                hull.volume()
            );
            let [mn, mx] = hull.bounding_box().expect("bbox");
            assert!(
                mn.distance(DVec3::ZERO) < 1e-3
                    && mx.distance(DVec3::new(10.0, 6.0, 8.0)) < 1e-3,
                "{backend}: hull bbox {mn:?}..{mx:?}"
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn shrinkwrap_fills_the_concave_l_prism_on_both_backends() {
        for (body, backend) in box_pair() {
            let (a, b) = if body.is_solidcore() {
                (
                    Body::solidcore_box_at(DVec3::ZERO, 10.0, 2.0, 2.0).expect("a"),
                    Body::solidcore_box_at(DVec3::ZERO, 2.0, 10.0, 2.0).expect("b"),
                )
            } else {
                (
                    Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 10.0, 2.0, 2.0).expect("a"),
                    Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 2.0, 10.0, 2.0).expect("b"),
                )
            };
            let l = a.boolean(&b, crate::BoolOp::Union).expect("L union");
            assert!(
                (l.volume() - 72.0).abs() < 1e-6,
                "{backend}: L volume {}",
                l.volume()
            );
            let hull = shrinkwrap_body(&l)
                .unwrap_or_else(|e| panic!("{backend}: L shrinkwrap failed: {e}"));
            assert!(
                (hull.volume() - 136.0).abs() < 1e-1,
                "{backend}: L hull volume {} vs 136",
                hull.volume()
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn shrinkwrap_encloses_the_cylinder_on_both_backends() {
        for (cyl, backend) in [
            (
                Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 2.0, 5.0).expect("occt cyl"),
                "occt",
            ),
            (
                Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("solidcore cyl"),
                "solidcore",
            ),
        ] {
            let hull = shrinkwrap_body(&cyl)
                .unwrap_or_else(|e| panic!("{backend}: cylinder shrinkwrap failed: {e}"));
            assert_eq!(hull.nb_solids(), 1, "{backend}: cylinder hull solid");
            let exact = 20.0 * std::f64::consts::PI;
            let vol = hull.volume();
            assert!(
                vol > exact * 0.9 && vol <= exact * 1.01,
                "{backend}: cylinder hull volume {vol} vs {exact}"
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn shrinkwrap_tolerance_tightens_the_cylinder_hull_and_rejects_bad_values() {
        for (cyl, backend) in [
            (
                Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 2.0, 5.0).expect("occt cyl"),
                "occt",
            ),
            (
                Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("solidcore cyl"),
                "solidcore",
            ),
        ] {
            let default = shrinkwrap_body(&cyl).expect("default hull");
            let tight = shrinkwrap_body_with_tolerance(&cyl, Some(1e-4))
                .unwrap_or_else(|e| panic!("{backend}: tight hull failed: {e}"));
            assert_eq!(tight.nb_solids(), 1, "{backend}: tight hull solid");
            let exact = 20.0 * std::f64::consts::PI;
            assert!(
                tight.volume() + 1e-6 >= default.volume(),
                "{backend}: tight hull volume {} below default {}",
                tight.volume(),
                default.volume()
            );
            assert!(
                tight.volume() <= exact * 1.02,
                "{backend}: tight hull volume {} vs {exact}",
                tight.volume()
            );
            for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
                let err = shrinkwrap_body_with_tolerance(&cyl, Some(bad))
                    .expect_err("bad tolerance");
                assert!(matches!(err, GeometryError::Invalid(_)), "{backend}/{bad}: {err:?}");
            }
        }
    }

    #[test]
    fn shrinkwrap_refuses_flat_sheets_and_empty_bodies() {
        let sheet = Body::planar_rect(DVec3::ZERO, DVec3::X, DVec3::Y, 0.0, 10.0, 0.0, 6.0)
            .expect("sheet");
        let err = shrinkwrap_body(&sheet).expect_err("flat sheet");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let empty = Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 0.1, 0.1, 0.1)
            .expect("tiny")
            .boolean(
                &Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 0.1, 0.1, 0.1).expect("tiny"),
                crate::BoolOp::Cut,
            )
            .expect("empty cut");
        let err = shrinkwrap_body(&empty).expect_err("empty body");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }
}
