//! The Thrivima display tessellation contract: triangulation nodes/triangles,
//! per-face index ranges, analytic node normals/UVs, topology edge line
//! streams (with periodic seam edges routed to the overlay stream) and the
//! edge-ordinal -> line-index range map.
//!
//! The mesher is `occt_mesh::IncrementalMesh`; this module assembles the
//! neutral [`crate::display_mesh::Tessellation`] from its `MeshResult` in the
//! canonical occurrence numbering (`thrivima_occurrences`: per-kind face and
//! edge ordinals), so face ranges and edge ranges align with the body's
//! face/edge occurrences.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::ops::Range;

use glam::DVec3;
use occt_topo::ShapeEnum;

use crate::display_mesh::{Tessellation, TessellationOptions};
use crate::geom_value::{CurveValue, SurfaceValue};
use crate::occt_payload::OcctRustPayload;
use crate::thrivima_bridge::{
    self, ThrivimaPlacedOccurrence,
};

/// The Thrivima display tessellation of a payload at the requested options.
pub fn tessellate(
    payload: &OcctRustPayload,
    options: &TessellationOptions,
) -> Tessellation {
    let roots = &payload.roots;
    if roots.is_empty() {
        return Tessellation::default();
    }
    let shape = crate::occt_payload::compound_or_single_pub(roots);
    let mut params = occt_mesh::Parameters::default();
    params.deflection = options.deflection;
    params.angle = options.angle;
    params.min_size = if options.min_size > 0.0 {
        options.min_size
    } else {
        -1.0
    };
    params.deflection_interior = options.deflection_interior;
    params.in_parallel = options.parallel;
    params.allow_quality_decrease = options.allow_quality_decrease;
    let mesher = occt_mesh::IncrementalMesh::with_parameters(&shape, params);
    let result = mesher.result();

    let (_, edges_occ, faces_occ) =
        thrivima_bridge::thrivima_placed_occurrences(roots);

    // Model face lookup by TShape address: MeshResult faces are stored in
    // the mesher's bucket order, while our face ranges follow the canonical
    // occurrence face order.
    let mut model_face_by_addr: HashMap<usize, usize> = HashMap::new();
    for (mi, (face, _)) in result.faces.iter().enumerate() {
        model_face_by_addr
            .entry(face.as_shape().tshape_addr())
            .or_insert(mi);
    }

    // Seam edges (an edge a single face's wires reference more than once)
    // and an adjacent face surface/orientation per edge (for line-node
    // normals).
    let (seam_edges, edge_surface) = edge_context(&faces_occ);

    let mut mesh = Tessellation::default();

    for face_occ in &faces_occ {
        let tri_start = mesh.indices.len();
        let Some(&mi) = model_face_by_addr.get(&face_occ.shape.tshape_addr()) else {
            mesh.face_ranges.push(tri_start..mesh.indices.len());
            continue;
        };
        let (model_face, tri_opt) = &result.faces[mi];
        if let Some(tri) = tri_opt
            && !tri.nodes.is_empty()
        {
            let base = mesh.nodes.len() as u32;
            let node_count = tri.nodes.len();
            let sign = face_occ.orientation_sign;
            let has_uv = tri.uv_nodes.len() == node_count;
            let adaptor = occt_brepadaptor::BRepAdaptorSurface::new(model_face, false).ok();
            let mut normals: Vec<Option<DVec3>> = Vec::with_capacity(node_count);
            for i in 0..node_count {
                let p = tri.nodes[i];
                mesh.nodes.push([p.x() as f32, p.y() as f32, p.z() as f32]);
                let uv = if has_uv {
                    let q = tri.uv_nodes[i];
                    Some((q.x(), q.y()))
                } else {
                    None
                };
                mesh.uvs.push(uv.map_or([0.0, 0.0], |(u, v)| [u as f32, v as f32]));
                let normal = match (&adaptor, uv) {
                    (Some(ad), Some((u, v))) => ad.d1(u, v).ok().and_then(|d1| {
                        let du = DVec3::new(d1.d1u.x(), d1.d1u.y(), d1.d1u.z());
                        let dv = DVec3::new(d1.d1v.x(), d1.d1v.y(), d1.d1v.z());
                        let cross = du.cross(dv);
                        (cross.length_squared() > 1e-24).then(|| cross.normalize() * sign)
                    }),
                    _ => None,
                };
                normals.push(normal);
            }
            let flip = sign < 0.0;
            let mut accum = vec![DVec3::ZERO; node_count];
            for t in &tri.triangles {
                if t.iter().any(|&idx| idx == 0 || idx > node_count) {
                    continue;
                }
                let (i0, i1, i2) = (t[0] - 1, t[1] - 1, t[2] - 1);
                let p = |i: usize| {
                    let q = tri.nodes[i];
                    DVec3::new(q.x(), q.y(), q.z())
                };
                let mut fnorm = (p(i1) - p(i0)).cross(p(i2) - p(i0));
                if flip {
                    fnorm = -fnorm;
                }
                if fnorm.length_squared() > 1e-24 {
                    accum[i0] += fnorm;
                    accum[i1] += fnorm;
                    accum[i2] += fnorm;
                }
                let (a, b, c) = (
                    base + i0 as u32,
                    base + i1 as u32,
                    base + i2 as u32,
                );
                if flip {
                    mesh.indices.extend_from_slice(&[a, c, b]);
                } else {
                    mesh.indices.extend_from_slice(&[a, b, c]);
                }
            }
            for (i, slot) in normals.into_iter().enumerate() {
                let n = slot.unwrap_or_else(|| {
                    let v = accum[i];
                    if v.length_squared() > 1e-24 {
                        v.normalize()
                    } else {
                        DVec3::Z
                    }
                });
                mesh.normals.push([n.x as f32, n.y as f32, n.z as f32]);
            }
        }
        mesh.face_ranges.push(tri_start..mesh.indices.len());
    }

    // Topology edge lines: sampled from the analytic edge curve (or from the
    // edge's vertices when the curve is unavailable/degenerate). Seam edges
    // feed the overlay stream only; regular edges feed `line_indices`.
    for edge_occ in &edges_occ {
        let addr = edge_occ.shape.tshape_addr();
        let is_seam = seam_edges.contains(&addr);
        let Some(points) = sample_edge_points(edge_occ) else {
            continue;
        };
        if points.len() < 2 {
            continue;
        }
        let base = mesh.nodes.len() as u32;
        let surf = edge_surface.get(&addr);
        for p in &points {
            mesh.nodes.push([p.x as f32, p.y as f32, p.z as f32]);
            let n = surf
                .and_then(|(sv, _)| surface_normal_at(sv, *p))
                .unwrap_or(DVec3::ZERO);
            mesh.normals.push([n.x as f32, n.y as f32, n.z as f32]);
            mesh.uvs.push([0.0, 0.0]);
        }
        for k in 0..(points.len() - 1) as u32 {
            if is_seam {
                mesh.seam_line_indices.extend_from_slice(&[base + k, base + k + 1]);
            } else {
                mesh.line_indices.extend_from_slice(&[base + k, base + k + 1]);
            }
        }
    }

    crate::occt::smooth_normals_across_coincident_vertices(
        &mesh.nodes,
        &mut mesh.normals,
        1e-5,
        0.95,
    );

    mesh
}

/// The edge ordinal -> line-index range map for an already-built mesh: the
/// same deterministic per-edge sampling the tessellation pass uses, so the
/// ranges match `Tessellation::line_indices` exactly.
pub fn edge_line_ranges(roots: &[occt_topo::Shape]) -> BTreeMap<usize, Range<usize>> {
    let (_, edges_occ, faces_occ) = thrivima_bridge::thrivima_placed_occurrences(roots);
    let (seam_edges, _) = edge_context(&faces_occ);
    let mut out = BTreeMap::new();
    let mut next = 0usize;
    for (ei, edge_occ) in edges_occ.iter().enumerate() {
        if seam_edges.contains(&edge_occ.shape.tshape_addr()) {
            continue;
        }
        let Some(points) = sample_edge_points(edge_occ) else {
            continue;
        };
        if points.len() < 2 {
            continue;
        }
        let count = (points.len() - 1) * 2;
        out.insert(ei, next..next + count);
        next += count;
    }
    out
}

/// The seam-edge set and one adjacent face surface/orientation per edge.
fn edge_context(
    faces_occ: &[ThrivimaPlacedOccurrence],
) -> (HashSet<usize>, HashMap<usize, (SurfaceValue, f64)>) {
    let mut seams = HashSet::new();
    let mut edge_surface: HashMap<usize, (SurfaceValue, f64)> = HashMap::new();
    for face_occ in faces_occ {
        let face_surface = thrivima_bridge::face_surface_value(&face_occ.shape)
            .map(|v| v.placed(face_occ.world));
        let mut counts: HashMap<usize, usize> = HashMap::new();
        for wire in thrivima_bridge::shape_children(&face_occ.shape) {
            if wire.shape_type() != ShapeEnum::Wire {
                continue;
            }
            for e in thrivima_bridge::shape_children(&wire) {
                if e.shape_type() != ShapeEnum::Edge {
                    continue;
                }
                let addr = e.tshape_addr();
                *counts.entry(addr).or_insert(0) += 1;
                if let Some(sv) = &face_surface {
                    edge_surface
                        .entry(addr)
                        .or_insert_with(|| (sv.clone(), face_occ.orientation_sign));
                }
            }
        }
        for (addr, count) in counts {
            if count > 1 {
                seams.insert(addr);
            }
        }
    }
    (seams, edge_surface)
}

/// Sample the display polyline of one edge occurrence (world-placed).
fn sample_edge_points(edge_occ: &ThrivimaPlacedOccurrence) -> Option<Vec<DVec3>> {
    let Some((curve, range)) = thrivima_bridge::edge_curve_local(&edge_occ.shape) else {
        return fallback_vertices(edge_occ);
    };
    let placed = curve.placed(edge_occ.world);
    let (mut a0, mut a1) = (range[0], range[1]);
    if !a0.is_finite() || !a1.is_finite() {
        return fallback_vertices(edge_occ);
    }
    let two_pi = std::f64::consts::TAU;
    let segments = match &placed {
        CurveValue::Line { .. } => {
            if (a1 - a0).abs() <= 1e-12 {
                return fallback_vertices(edge_occ);
            }
            1usize
        }
        CurveValue::Circle { .. } => {
            if (a1 - a0).abs() <= 1e-12 {
                a0 = 0.0;
                a1 = two_pi;
            }
            let span = (a1 - a0).abs();
            if !(span.is_finite() && span > 1e-12) {
                return fallback_vertices(edge_occ);
            }
            (((span / two_pi) * 64.0).ceil() as usize).clamp(2, 64)
        }
        CurveValue::Ellipse { .. } => {
            if (a1 - a0).abs() <= 1e-12 {
                a0 = 0.0;
                a1 = two_pi;
            }
            32usize
        }
        CurveValue::Hyperbola { .. } | CurveValue::Parabola { .. } => {
            if !(a1 - a0).abs().gt(&1e-12) {
                return fallback_vertices(edge_occ);
            }
            24usize
        }
        _ => return fallback_vertices(edge_occ),
    };
    let mut points = Vec::with_capacity(segments + 1);
    for k in 0..=segments {
        let t = a0 + (a1 - a0) * (k as f64 / segments as f64);
        match placed.point_at(t) {
            Some(p) if p.is_finite() => points.push(p),
            _ => return fallback_vertices(edge_occ),
        }
    }
    Some(points)
}

/// The endpoint-pair fallback for curves that cannot be evaluated (degenerate
/// pole edges, free-form carriers): the edge's vertex children, or a single
/// duplicated point so a degenerate edge still draws one segment.
fn fallback_vertices(edge_occ: &ThrivimaPlacedOccurrence) -> Option<Vec<DVec3>> {
    let mut points = Vec::new();
    for child in thrivima_bridge::shape_children(&edge_occ.shape) {
        if child.shape_type() != ShapeEnum::Vertex {
            continue;
        }
        let world = thrivima_bridge::compose_world(&edge_occ.world, &child);
        if let Some(p) = thrivima_bridge::vertex_point_placed(&child, world)
            && p.is_finite()
        {
            points.push(p);
        }
    }
    match points.len() {
        0 => None,
        1 => Some(vec![points[0], points[0]]),
        _ => Some(vec![points[0], points[points.len() - 1]]),
    }
}

/// The analytic outward-surface normal at a 3D point (the line-node normal
/// source for the neutral surface families).
fn surface_normal_at(value: &SurfaceValue, p: DVec3) -> Option<DVec3> {
    let finish = |v: DVec3| {
        let n = v.normalize_or_zero();
        (n.length_squared() > 1e-12).then_some(n)
    };
    match value {
        SurfaceValue::Plane { normal, .. } => finish(*normal),
        SurfaceValue::Cylinder {
            origin,
            axis,
            ref_dir,
            ..
        } => {
            let axis = axis.normalize_or_zero();
            let d = p - *origin;
            let radial = d - axis * d.dot(axis);
            let r = radial.normalize_or_zero();
            let r = if r.length_squared() > 1e-12 {
                r
            } else {
                ref_dir.normalize_or_zero()
            };
            finish(r)
        }
        SurfaceValue::Sphere { center, .. } => finish(p - *center),
        SurfaceValue::Cone {
            apex,
            axis,
            half_angle_rad,
            ..
        } => {
            let axis = axis.normalize_or_zero();
            let d = p - *apex;
            let h = d.dot(axis);
            let radial = d - axis * h;
            let r = radial.normalize_or_zero();
            if r.length_squared() <= 1e-12 {
                return None;
            }
            let s = if h >= 0.0 { 1.0 } else { -1.0 };
            finish(r * half_angle_rad.cos() - axis * (s * half_angle_rad.sin()))
        }
        SurfaceValue::Torus {
            center,
            axis,
            major_radius,
            ..
        } => {
            let axis = axis.normalize_or_zero();
            let d = p - *center;
            let h = d.dot(axis);
            let radial_vec = d - axis * h;
            let radial = radial_vec.normalize_or_zero();
            if radial.length_squared() <= 1e-12 {
                return None;
            }
            let ring = *center + radial * *major_radius;
            finish(p - ring)
        }
        SurfaceValue::Other => None,
    }
}
