//! The OCCT adapter door: the one place where kernel-form (`BRep` shape)
//! access is sanctioned above the parity chain.
//!
//! B-类 per the boundary rules: these doors exist for kernel-coupled
//! adapter work — meshers writing their triangulation cache back into the
//! shape, topology inspectors, exporters/importers, and the backend-form
//! modules rcad-core itself hosts (the surface operations, the graph
//! wrapper). Application code must go through the `Body` operations
//! instead; a new caller here needs a boundary-rules reason (AGENTS.md
//! kernel-replaceability discipline).
//!
//! When a second backend lands, this module is what gets swapped (or
//! feature-gated); the `Body` operations and the neutral vocabulary in
//! [`crate::backend`] are what stays.

use crate::Body;
use glam::DVec3;

/// The product-layer graph-topology capability (the BRep adjacency /
/// manifold wrapper re-hosted from rocct-kernel in round-46 batch E part 2;
/// the OCCT BRepGraph.hxx port itself is a separate untranslated card).
/// B-类: the build entries take the kernel form (`&BRep`), so the module
/// lives behind this adapter door; the graph queries themselves answer
/// neutral index data.
#[path = "brep_graph.rs"]
pub mod brep_graph;

/// The B-rep/triangulation -> Mesh converters and the BVH mesh query
/// (moved from rcad-mesh, 2026-12-11): B-类 — they read the kernel
/// triangulation pool and the kernel BVH.
#[path = "mesh_convert/mod.rs"]
pub mod mesh_convert;

/// The neutral topology JSON dump (the `tools/step-topo-dump` output form —
/// the cross-backend audit format of record). B-类: the OCCT arm walks the
/// kernel pool; see the module docs.
#[path = "topology_dump.rs"]
pub mod topology_dump;

/// The OCCT tessellator (the render layer's mesher): B-类 — it drives the
/// rocct-tess facade and mounts triangulations on the shape.
#[path = "tessellate_occt.rs"]
pub mod tessellate;

/// The selection-highlight mesh builders (kernel walk -> neutral mesh).
#[path = "display_highlight.rs"]
pub mod display_highlight;

/// Average the normals of coincident vertices (the smooth-shading seam
/// fix). Moved from rcad-render (kernel-free geometry math).
pub(crate) fn smooth_normals_across_coincident_vertices(
    nodes: &[[f32; 3]],
    normals: &mut [[f32; 3]],
    tolerance: f32,
    min_dot: f32,
) {
    use std::collections::HashMap;

    let scale = 1.0 / tolerance.max(1e-9);
    let mut groups: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (index, &[x, y, z]) in nodes.iter().enumerate() {
        let key = [
            (x * scale).round() as i64,
            (y * scale).round() as i64,
            (z * scale).round() as i64,
        ];
        groups.entry(key).or_default().push(index);
    }

    for indices in groups.values() {
        if indices.len() < 2 {
            continue;
        }
        let mut valid_normals = Vec::new();
        for &index in indices {
            let normal = glam::Vec3::from_array(normals[index]);
            if normal.length_squared() > 1e-12 {
                valid_normals.push(normal);
            }
        }
        if valid_normals.len() < 2 {
            continue;
        }
        let mut avg = glam::Vec3::ZERO;
        for n in &valid_normals {
            avg += *n;
        }
        let avg = avg.normalize_or_zero();
        if avg.length_squared() < 1e-12 {
            continue;
        }
        for &index in indices {
            let n = glam::Vec3::from_array(normals[index]);
            if n.length_squared() > 1e-12 && n.normalize().dot(avg) >= min_dot {
                normals[index] = avg.to_array();
            }
        }
    }
}

/// The neutral topology JSON of a body (the audit format of record). The
/// OCCT-arm walk lives in [`topology_dump`]; the dispatch half is on
/// `Body` (a topology-less backend answers the honest empty graph).
pub fn topology_dump_json(body: &Body) -> String {
    body.dump_topology_json()
}

/// The exact shape-to-shape minimum distance between two bodies, with the
/// closest points on both sides — the `measure.distance` tool's backend.
/// B-类: the OCCT arm runs the `BRepExtrema_DistShapeShape` port
/// (`rocct_algo::topalgo::brep_extrema::BRepExtremaDistShapeShape`) over the
/// two kernel roots; the neutral answer stays on this struct.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyPairDistance {
    /// The minimum distance, mm. Zero for touching or intersecting bodies.
    pub distance: f64,
    /// The closest point on the first body's root shape.
    pub point_on_a: glam::DVec3,
    /// The closest point on the second body's root shape.
    pub point_on_b: glam::DVec3,
}

/// The exact minimum distance between two bodies (OCCT
/// `BRepExtrema_DistShapeShape::Perform` / `Value` / `PointOnShape1/2`).
/// `None` when either body has no root or the solver reports no solution
/// (the OCCT IsDone=false form).
pub fn body_pair_min_distance(a: &Body, b: &Body) -> Option<BodyPairDistance> {
    if !(a.is_occt_rust() && b.is_occt_rust()) {
        return None;
    }
    let roots_a = a.with_occt_rust_payload(|p| p.roots.clone());
    let roots_b = b.with_occt_rust_payload(|p| p.roots.clone());
    thrivima_roots_min_distance(&roots_a, &roots_b)
}

/// The Thrivima pair distance over the payload roots (the occt-extrema2
/// `DistShapeShape` per root pair — the BRepExtrema_DistShapeShape port).
fn thrivima_roots_min_distance(
    roots_a: &[occt_topo::Shape],
    roots_b: &[occt_topo::Shape],
) -> Option<BodyPairDistance> {
    use occt_extrema2::brep_extrema::DistShapeShape;
    use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
    let mut best: Option<BodyPairDistance> = None;
    for root_a in roots_a {
        for root_b in roots_b {
            let Ok(tool) = DistShapeShape::new(root_a, root_b, ExtFlag::MinMax, ExtAlgo::Grad, 1) else {
                continue;
            };
            if !tool.is_done() || tool.nb_solution() == 0 {
                continue;
            }
            let Ok(distance) = tool.value() else { continue };
            if best.as_ref().is_none_or(|best| distance < best.distance) {
                let Ok(p1) = tool.point_on_shape1(1) else { continue };
                let Ok(p2) = tool.point_on_shape2(1) else { continue };
                best = Some(BodyPairDistance {
                    distance,
                    point_on_a: glam::DVec3::new(p1.x(), p1.y(), p1.z()),
                    point_on_b: glam::DVec3::new(p2.x(), p2.y(), p2.z()),
                });
            }
        }
    }
    best
}

/// The exact minimum distance over EVERY root pair of the two bodies (the
/// `measure.distance` tool's all-roots form: OCCT runs one
/// `BRepExtrema_DistShapeShape` per source-root x target-root pair and the
/// overall minimum is kept with both closest points). `None` when either
/// body carries no root or no pair produced a solution. Mixed-backend
/// bodies are the caller's responsibility (same contract as
/// [`body_pair_min_distance`]).
pub fn body_pair_min_distance_all_roots(a: &Body, b: &Body) -> Option<BodyPairDistance> {
    if !(a.is_occt_rust() && b.is_occt_rust()) {
        return None;
    }
    let roots_a = a.with_occt_rust_payload(|p| p.roots.clone());
    let roots_b = b.with_occt_rust_payload(|p| p.roots.clone());
    thrivima_roots_min_distance(&roots_a, &roots_b)
}

/// Edge endpoint geometry of the walk-order edge occurrence `idx`,
/// world-transformed by the caller's occurrence chain — the AP242 PMI
/// anchor read (the anchor identifies an edge by its endpoint pair). The
/// corners are read through the full location chain the caller carries.
/// `None` for a non-edge slot or a non-OCCT body.
pub fn walk_edge_endpoints(
    body: &Body,
    idx: usize,
    world: glam::DAffine3,
) -> Option<([f64; 3], [f64; 3])> {
    if !body.is_occt_rust() {
        return None;
    }
    let roots = body.with_occt_rust_payload(|p| p.roots.clone());
    let (shape, _) = crate::thrivima_bridge::thrivima_nth_occurrence(&roots, idx)?;
    if shape.shape_type() != occt_topo::ShapeEnum::Edge {
        return None;
    }
    let mut points = Vec::new();
    if let Some((cv, range)) = crate::thrivima_bridge::edge_curve_local(&shape) {
        if let (Some(p0), Some(p1)) = (cv.point_at(range[0]), cv.point_at(range[1])) {
            points.push(p0);
            points.push(p1);
        }
    }
    if points.is_empty() {
        for child in crate::thrivima_bridge::shape_children(&shape) {
            if child.shape_type() == occt_topo::ShapeEnum::Vertex {
                if let Some(vd) = child.tshape().and_then(|t| t.vertex_data()) {
                    points.push(DVec3::new(vd.pnt.x(), vd.pnt.y(), vd.pnt.z()));
                }
            }
        }
    }
    if points.len() < 2 {
        return None;
    }
    let p1 = world.transform_point3(points[0]);
    let p2 = world.transform_point3(points[points.len() - 1]);
    Some(([p1.x, p1.y, p1.z], [p2.x, p2.y, p2.z]))
}

/// Face boundary centroid of the walk-order face occurrence `idx`: the
/// average of every boundary edge endpoint (each corner contributes once
/// per incident edge end), world-transformed.
pub fn walk_face_boundary_centroid(
    body: &Body,
    idx: usize,
    world: glam::DAffine3,
) -> Option<[f64; 3]> {
    if !body.is_occt_rust() {
        return None;
    }
    let roots = body.with_occt_rust_payload(|p| p.roots.clone());
    let (shape, _) = crate::thrivima_bridge::thrivima_nth_occurrence(&roots, idx)?;
    if shape.shape_type() != occt_topo::ShapeEnum::Face {
        return None;
    }
    let mut sum = DVec3::ZERO;
    let mut count = 0usize;
    for wire in crate::thrivima_bridge::shape_children(&shape) {
        if wire.shape_type() != occt_topo::ShapeEnum::Wire {
            continue;
        }
        for edge in crate::thrivima_bridge::shape_children(&wire) {
            if edge.shape_type() != occt_topo::ShapeEnum::Edge {
                continue;
            }
            let mut pts = Vec::new();
            if let Some((cv, range)) = crate::thrivima_bridge::edge_curve_local(&edge) {
                if let (Some(p0), Some(p1)) = (cv.point_at(range[0]), cv.point_at(range[1])) {
                    pts.push(p0);
                    pts.push(p1);
                }
            }
            if pts.is_empty() {
                for v in crate::thrivima_bridge::shape_children(&edge) {
                    if v.shape_type() == occt_topo::ShapeEnum::Vertex {
                        if let Some(vd) = v.tshape().and_then(|t| t.vertex_data()) {
                            pts.push(DVec3::new(vd.pnt.x(), vd.pnt.y(), vd.pnt.z()));
                        }
                    }
                }
            }
            for p in pts {
                sum += world.transform_point3(p);
                count += 1;
            }
        }
    }
    if count == 0 {
        return None;
    }
    let c = sum / count as f64;
    Some([c.x, c.y, c.z])
}
