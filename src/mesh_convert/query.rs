//! Mesh geometry queries: the triangle set of a [`Mesh`] stored once and
//! scanned linearly for ray / nearest queries.
//!
//! Two consumer shapes are provided:
//!   - [`MeshQuery::new`] — every `Triangle3` element of a mesh, in element
//!     order;
//!   - [`MeshQuery::from_triangle_soup`] — an explicit triangle list, for a
//!     caller that already filtered the surface (the deviation boundary test).
//!
//! The triangle test below is the edge-inclusive Moller-Trumbore form: the
//! barycentric test is widened by `RAY_TRIANGLE_EPS`, so a ray running along a
//! shared edge reports the hit on BOTH adjacent triangles (the pair
//! contributes two crossings and the parity is preserved). The nearest-point
//! query uses the Voronoi-region triangle projection; the outside flag is the
//! triangle normal dotted with the direction from the projection toward the
//! query point.

use glam::DVec3;

use rcad_mesh::{ElementType, Mesh};

/// The ray-triangle tolerance: the barycentric test is widened by `EPS`, so a
/// ray running along a shared edge reports the hit on BOTH adjacent triangles
/// (the pair contributes two crossings and the parity is preserved).
const RAY_TRIANGLE_EPS: f64 = 1.0e-9;

/// A ray hit on a mesh triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshRayHit {
    /// Distance along the (normalized) ray direction.
    pub t: f64,
    /// The hit position.
    pub point: DVec3,
    /// The caller-side triangle index (see [`MeshQuery::source_of`]).
    pub triangle: usize,
}

/// One stored triangle with its caller-side index.
struct MeshTriangle {
    vertices: [DVec3; 3],
    source: usize,
}

/// The triangle set of a mesh, scanned linearly by the queries.
pub struct MeshQuery {
    triangles: Vec<MeshTriangle>,
}

impl MeshQuery {
    /// Mounts every `Triangle3` element of `mesh` (element order).
    pub fn new(mesh: &Mesh) -> Self {
        let mut triangles = Vec::new();
        for (element_index, element) in mesh.elements.iter().enumerate() {
            if element.etype != ElementType::Triangle3 || element.node_ids.len() != 3 {
                continue;
            }
            let mut vertices = [DVec3::ZERO; 3];
            let mut is_ok = true;
            for k in 0..3 {
                let Some(node) = mesh.nodes.get(&element.node_ids[k]) else {
                    is_ok = false;
                    break;
                };
                vertices[k] = DVec3::new(node.position.x, node.position.y, node.position.z);
            }
            if is_ok {
                triangles.push(MeshTriangle {
                    vertices,
                    source: element_index,
                });
            }
        }
        MeshQuery { triangles }
    }

    /// Mounts an indexed triangle mesh (`triangles` index into `vertices`),
    /// without duplicating the vertex array; the caller-side index is the
    /// triangle position.
    pub fn from_indexed(vertices: Vec<DVec3>, triangles: &[[u32; 3]]) -> Self {
        let mut stored = Vec::with_capacity(triangles.len());
        for (i, triangle) in triangles.iter().enumerate() {
            let a_v0 = vertices.get(triangle[0] as usize);
            let a_v1 = vertices.get(triangle[1] as usize);
            let a_v2 = vertices.get(triangle[2] as usize);
            if let (Some(&v0), Some(&v1), Some(&v2)) = (a_v0, a_v1, a_v2) {
                stored.push(MeshTriangle {
                    vertices: [v0, v1, v2],
                    source: i,
                });
            }
        }
        MeshQuery { triangles: stored }
    }

    /// Mounts an explicit triangle soup; the caller-side index is the soup
    /// position.
    pub fn from_triangle_soup(the_triangles: &[[DVec3; 3]]) -> Self {
        MeshQuery {
            triangles: the_triangles
                .iter()
                .enumerate()
                .map(|(i, a_triangle)| MeshTriangle {
                    vertices: *a_triangle,
                    source: i,
                })
                .collect(),
        }
    }

    /// The caller-side triangle index of a triangle.
    pub fn source_of(&self, the_triangle: i32) -> usize {
        self.triangles[the_triangle as usize].source
    }

    /// How many triangles the query covers.
    pub fn triangle_count(&self) -> i32 {
        self.triangles.len() as i32
    }

    /// Casts `the_ray` and counts the triangle crossings (the parity test).
    ///
    /// The count needs every crossing, so the scan visits every triangle.
    pub fn ray_crossings(&mut self, the_origin: DVec3, the_direction: DVec3) -> usize {
        self.triangles
            .iter()
            .filter(|a_triangle| {
                let v = a_triangle.vertices;
                ray_triangle(the_origin, the_direction, v[0], v[1], v[2]).is_some()
            })
            .count()
    }

    /// Casts `the_ray` and returns the nearest triangle hit.
    pub fn ray_intersect(&mut self, the_origin: DVec3, the_direction: DVec3) -> Option<MeshRayHit> {
        let mut best_t = f64::INFINITY;
        let mut best_triangle = usize::MAX;
        for a_triangle in &self.triangles {
            let v = a_triangle.vertices;
            if let Some(a_t) = ray_triangle(the_origin, the_direction, v[0], v[1], v[2]) {
                if a_t < best_t {
                    best_t = a_t;
                    best_triangle = a_triangle.source;
                }
            }
        }
        if best_triangle == usize::MAX {
            return None;
        }
        Some(MeshRayHit {
            t: best_t,
            point: the_origin + the_direction * best_t,
            triangle: best_triangle,
        })
    }

    /// The nearest point on the triangle set: `(point, distance, triangle,
    /// is_outside)`, where `is_outside` is the distance field's flag (`false`
    /// = inside).
    pub fn nearest_point(&mut self, the_point: DVec3) -> Option<(DVec3, f64, usize, bool)> {
        let mut best_sq = f64::INFINITY;
        let mut best_point = DVec3::ZERO;
        let mut best_triangle = usize::MAX;
        let mut is_outside = true;
        for a_triangle in &self.triangles {
            let v = a_triangle.vertices;
            let a_projection = point_triangle_projection(the_point, v[0], v[1], v[2]);
            let a_vector = a_projection - the_point;
            let a_distance_sq = a_vector.dot(a_vector);
            if a_distance_sq < best_sq {
                best_sq = a_distance_sq;
                best_point = a_projection;
                best_triangle = a_triangle.source;
                let a_normal = (v[1] - v[0]).cross(v[2] - v[0]);
                is_outside = a_normal.dot(the_point - a_projection) > 0.0;
            }
        }
        if best_triangle == usize::MAX {
            return None;
        }
        Some((best_point, best_sq.sqrt(), best_triangle, is_outside))
    }

    /// The distance from `the_point` to the nearest triangle, with the
    /// inside/outside flag the distance field reports (`false` = inside).
    pub fn nearest_surface_distance(&mut self, the_point: DVec3) -> Option<(f64, bool)> {
        let (_, a_distance, _, is_outside) = self.nearest_point(the_point)?;
        Some((a_distance, is_outside))
    }
}

/// Closest point on a triangle (Voronoi-region projection): the vertex, edge
/// or interior projection nearest the query point.
fn point_triangle_projection(
    the_point: DVec3,
    the_node0: DVec3,
    the_node1: DVec3,
    the_node2: DVec3,
) -> DVec3 {
    let a_ab = the_node1 - the_node0;
    let a_ac = the_node2 - the_node0;
    let a_bc = the_node2 - the_node1;
    let a_ap = the_point - the_node0;
    let a_bp = the_point - the_node1;
    let a_cp = the_point - the_node2;

    let a_ab_dot_ap = a_ab.dot(a_ap);
    let a_ac_dot_ap = a_ac.dot(a_ap);
    if a_ab_dot_ap <= 0.0 && a_ac_dot_ap <= 0.0 {
        return the_node0;
    }

    let a_ba_dot_bp = -a_ab.dot(a_bp);
    let a_bc_dot_bp = a_bc.dot(a_bp);
    if a_ba_dot_bp <= 0.0 && a_bc_dot_bp <= 0.0 {
        return the_node1;
    }

    let a_cb_dot_cp = -a_bc.dot(a_cp);
    let a_ca_dot_cp = -a_ac.dot(a_cp);
    if a_ca_dot_cp <= 0.0 && a_cb_dot_cp <= 0.0 {
        return the_node2;
    }

    let a_ac_dot_bp = a_ac.dot(a_bp);
    let a_vc = a_ab_dot_ap * a_ac_dot_bp + a_ba_dot_bp * a_ac_dot_ap;
    if a_vc <= 0.0 && a_ab_dot_ap > 0.0 && a_ba_dot_bp > 0.0 {
        return project_to_edge(the_node0, a_ab, a_ab_dot_ap, a_ba_dot_bp);
    }

    let a_ab_dot_cp = a_ab.dot(a_cp);
    let a_va = a_ba_dot_bp * a_ca_dot_cp - a_ab_dot_cp * a_ac_dot_bp;
    if a_va <= 0.0 && a_bc_dot_bp > 0.0 && a_cb_dot_cp > 0.0 {
        return project_to_edge(the_node1, a_bc, a_bc_dot_bp, a_cb_dot_cp);
    }

    let a_vb = a_ab_dot_cp * a_ac_dot_ap + a_ab_dot_ap * a_ca_dot_cp;
    if a_vb <= 0.0 && a_ac_dot_ap > 0.0 && a_ca_dot_cp > 0.0 {
        return project_to_edge(the_node0, a_ac, a_ac_dot_ap, a_ca_dot_cp);
    }

    let a_norm = a_va + a_vb + a_vc;
    if a_norm <= f64::EPSILON * (a_va.abs() + a_vb.abs() + a_vc.abs()) {
        return (the_node0 + the_node1 + the_node2) / 3.0;
    }

    (the_node0 * a_va + the_node1 * a_vb + the_node2 * a_vc) / a_norm
}

fn project_to_edge(
    the_edge_start: DVec3,
    the_edge: DVec3,
    the_dot1: f64,
    the_dot2: f64,
) -> DVec3 {
    let a_t = the_dot1 / (the_dot1 + the_dot2);
    the_edge_start + the_edge * a_t
}

/// The Moller-Trumbore test with the edge-inclusive barycentric tolerance
/// (see the module note): returns the ray parameter of the hit.
fn ray_triangle(
    the_origin: DVec3,
    the_direction: DVec3,
    the_vertex0: DVec3,
    the_vertex1: DVec3,
    the_vertex2: DVec3,
) -> Option<f64> {
    let a_edge1 = the_vertex1 - the_vertex0;
    let a_edge2 = the_vertex2 - the_vertex0;
    let a_h = the_direction.cross(a_edge2);
    let a_determinant = a_edge1.dot(a_h);
    if a_determinant.abs() < 1.0e-14 {
        return None;
    }
    let a_inverse = 1.0 / a_determinant;
    let a_s = the_origin - the_vertex0;
    let a_u = a_inverse * a_s.dot(a_h);
    if a_u < -RAY_TRIANGLE_EPS || a_u > 1.0 + RAY_TRIANGLE_EPS {
        return None;
    }
    let a_q = a_s.cross(a_edge1);
    let a_v = a_inverse * the_direction.dot(a_q);
    if a_v < -RAY_TRIANGLE_EPS || a_u + a_v > 1.0 + RAY_TRIANGLE_EPS {
        return None;
    }
    let a_t = a_inverse * a_edge2.dot(a_q);
    (a_t > 1.0e-12).then_some(a_t)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The 12 triangles of the [-1, 1]^3 box.
    fn box_soup() -> Vec<[DVec3; 3]> {
        let p = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
        vec![
            // z = +1
            [p(-1.0, -1.0, 1.0), p(1.0, -1.0, 1.0), p(1.0, 1.0, 1.0)],
            [p(-1.0, -1.0, 1.0), p(1.0, 1.0, 1.0), p(-1.0, 1.0, 1.0)],
            // z = -1
            [p(-1.0, -1.0, -1.0), p(1.0, 1.0, -1.0), p(1.0, -1.0, -1.0)],
            [p(-1.0, -1.0, -1.0), p(-1.0, 1.0, -1.0), p(1.0, 1.0, -1.0)],
            // y = +1
            [p(-1.0, 1.0, -1.0), p(1.0, 1.0, -1.0), p(1.0, 1.0, 1.0)],
            [p(-1.0, 1.0, -1.0), p(1.0, 1.0, 1.0), p(-1.0, 1.0, 1.0)],
            // y = -1
            [p(-1.0, -1.0, -1.0), p(1.0, -1.0, 1.0), p(1.0, -1.0, -1.0)],
            [p(-1.0, -1.0, -1.0), p(-1.0, -1.0, 1.0), p(1.0, -1.0, 1.0)],
            // x = +1
            [p(1.0, -1.0, -1.0), p(1.0, 1.0, -1.0), p(1.0, 1.0, 1.0)],
            [p(1.0, -1.0, -1.0), p(1.0, 1.0, 1.0), p(1.0, -1.0, 1.0)],
            // x = -1
            [p(-1.0, -1.0, -1.0), p(-1.0, 1.0, 1.0), p(-1.0, 1.0, -1.0)],
            [p(-1.0, -1.0, -1.0), p(-1.0, -1.0, 1.0), p(-1.0, 1.0, 1.0)],
        ]
    }

    #[test]
    fn nearest_surface_distance_reports_the_plane_height() {
        let soup = vec![[
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(0.0, 2.0, 0.0),
        ]];
        let mut a_query = MeshQuery::from_triangle_soup(&soup);
        let (a_distance, a_is_outside) = a_query
            .nearest_surface_distance(DVec3::new(0.5, 0.5, 1.0))
            .expect("the triangle set is not empty");
        assert!((a_distance - 1.0).abs() < 1.0e-12, "distance {a_distance}");
        assert!(a_is_outside, "the +z side is outside");
    }

    #[test]
    fn a_closed_box_parity_separates_inside_from_outside() {
        let soup = box_soup();
        let mut a_query = MeshQuery::from_triangle_soup(&soup);
        let a_direction = DVec3::new(
            0.577_350_269_189_625_8,
            0.632_455_532_033_675_9,
            0.514_495_755_427_526_5,
        );

        assert_eq!(
            a_query.ray_crossings(DVec3::ZERO, a_direction) % 2,
            1,
            "the centre is inside"
        );
        assert_eq!(
            a_query.ray_crossings(DVec3::new(5.0, 0.0, 0.0), a_direction) % 2,
            0,
            "a point beyond the box is outside"
        );
    }

    #[test]
    fn ray_intersect_returns_the_nearest_face() {
        let soup = box_soup();
        let mut a_query = MeshQuery::from_triangle_soup(&soup);
        let a_hit = a_query
            .ray_intersect(DVec3::new(0.0, 0.0, 5.0), DVec3::new(0.0, 0.0, -1.0))
            .expect("the ray crosses the box");
        assert!((a_hit.t - 4.0).abs() < 1.0e-12, "t {}", a_hit.t);
        assert!((a_hit.point.z - 1.0).abs() < 1.0e-12, "point {}", a_hit.point);
    }

    #[test]
    fn nearest_point_reports_the_projection_and_the_triangle() {
        let soup = vec![[
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(0.0, 2.0, 0.0),
        ]];
        let mut a_query = MeshQuery::from_triangle_soup(&soup);
        let (a_point, a_distance, a_triangle, a_is_outside) = a_query
            .nearest_point(DVec3::new(0.5, 0.5, 2.0))
            .expect("one triangle");
        assert!((a_distance - 2.0).abs() < 1.0e-12, "distance {a_distance}");
        assert_eq!(a_triangle, 0);
        assert!(a_is_outside, "the +z side is outside");
        assert!((a_point.z).abs() < 1.0e-12, "point {a_point}");
    }

    #[test]
    fn a_mesh_mounted_query_keeps_the_element_order() {
        let mut a_mesh = Mesh::new();
        for (i, (x, y, z)) in [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
            .iter()
            .enumerate()
        {
            a_mesh.add_node(rcad_mesh::Node::new(i as u64 + 1, *x, *y, *z));
        }
        a_mesh.add_element(rcad_mesh::Element::new(7, ElementType::Triangle3, vec![1, 2, 3]));
        let mut a_query = MeshQuery::new(&a_mesh);
        assert_eq!(a_query.triangle_count(), 1);
        assert_eq!(a_query.source_of(0), 0);
        let (a_distance, _) = a_query
            .nearest_surface_distance(DVec3::new(0.25, 0.25, 2.0))
            .expect("one triangle");
        assert!((a_distance - 2.0).abs() < 1.0e-12, "distance {a_distance}");
    }
}
