//! Surface-mesh conversion: tessellated triangles -> [`rcad_mesh::Mesh`] of
//! Triangle3 elements.
//!
//! # Node-id policy (global position dedupe — documented adjudication)
//!
//! Faces are tessellated independently, so every shared edge carries one copy
//! of the same node coordinates inside each adjacent face's triangulation.
//! [`mesh_from_triangles`] deduplicates nodes GLOBALLY by quantized position
//! (1e-7 grid), producing a single mesh node per geometric point. The
//! resulting mesh is edge-manifold for closed solids and therefore directly
//! consumable by volume meshers (which key connectivity on node ids) and by
//! the mesh writers.
//!
//! # Per-face physical tags (adjudicated: none in v1)
//!
//! `rcad_mesh::Element` carries `physical_tag`, and v1 leaves it `None`: the
//! tessellation carries no face-to-group metadata a tag could be derived
//! from. Revisit when a tag source exists.
//!
//! # Degenerate triangles
//!
//! Triangles whose three corners dedupe to fewer than three distinct nodes (a
//! pole row, for example) carry no area; the conversion drops them so the
//! edge-manifold contract holds for closed curved solids.
//!
//! # Element / node id allocation
//!
//! Mesh node ids are allocated densely from 1 in first-encounter order
//! (deterministic for a fixed input triangle order); element ids densely from
//! 1 in input order. Ids carry no kernel meaning — they are mesh-local
//! handles.

use std::collections::HashMap;

use glam::DVec3;
use rcad_mesh::{Element, ElementType, Mesh, Node};

/// Quantization grid of the node dedupe.
pub(crate) const NODE_QUANT_STEP: f64 = 1.0e-7;

/// Quantized world position of a tessellation node (the dedupe key).
pub(crate) fn position_key(p: DVec3) -> (i64, i64, i64) {
    let q = |c: f64| (c / NODE_QUANT_STEP).round() as i64;
    (q(p.x), q(p.y), q(p.z))
}

/// Tessellate `body` at the default tessellation options and convert the
/// resulting triangle set into a deduplicated surface mesh.
pub fn surface_mesh(body: &crate::Body) -> Mesh {
    let a_tessellation =
        body.tessellate(&crate::display_mesh::TessellationOptions::default());
    let a_nodes: Vec<[f64; 3]> = a_tessellation
        .nodes
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    mesh_from_triangles(&a_nodes, &a_tessellation.indices)
}

/// Build the deduplicated triangle mesh straight from a node/triangle list
/// (the tessellation's output form): the same global position-quantization
/// node policy as [`surface_mesh`], one mesh node per geometric point,
/// dropped degenerate triangles.
pub fn mesh_from_triangles(nodes: &[[f64; 3]], indices: &[u32]) -> Mesh {
    let mut mesh = Mesh::new();
    let mut next_node_id: u64 = 1;
    let mut next_elem_id: u64 = 1;
    let mut node_by_pos: HashMap<(i64, i64, i64), u64> = HashMap::new();
    let mut id_of = |p: [f64; 3], mesh: &mut Mesh| -> u64 {
        let key = position_key(DVec3::new(p[0], p[1], p[2]));
        if let Some(&id) = node_by_pos.get(&key) {
            return id;
        }
        let id = next_node_id;
        next_node_id += 1;
        node_by_pos.insert(key, id);
        mesh.add_node(Node::new(id, p[0], p[1], p[2]));
        id
    };
    for tri in indices.chunks_exact(3) {
        let (a, b, c) = match (
            nodes.get(tri[0] as usize),
            nodes.get(tri[1] as usize),
            nodes.get(tri[2] as usize),
        ) {
            (Some(a), Some(b), Some(c)) => (*a, *b, *c),
            _ => continue,
        };
        let nids = [id_of(a, &mut mesh), id_of(b, &mut mesh), id_of(c, &mut mesh)];
        // A degenerate triangle carries no area (the pole-row collapse);
        // drop it so the edge-manifold contract holds.
        if nids[0] == nids[1] || nids[1] == nids[2] || nids[0] == nids[2] {
            continue;
        }
        mesh.add_element(Element::new(next_elem_id, ElementType::Triangle3, nids.to_vec()));
        next_elem_id += 1;
    }
    mesh
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use rcad_mesh::ElementType;

    use super::surface_mesh;

    /// The surface mesh of a unit box: triangle-only, dense ids from 1, every
    /// element node resolving, and edge-manifold connectivity (every
    /// undirected triangle edge shared by exactly two triangles — the
    /// watertight pin the node-dedupe policy exists for).
    #[test]
    fn box_surface_mesh_is_a_deduped_manifold_triangle_mesh() {
        let body = crate::Body::box_solid(1.0, 1.0, 1.0).expect("the box builds");
        let mesh = surface_mesh(&body);

        assert_eq!(mesh.elements.len(), 12, "the box tessellates to 12 triangles");
        assert_eq!(
            mesh.node_count(),
            8,
            "node count pinned to the deduped corner set (NOT 3 per triangle)"
        );

        let mut edge_faces: HashMap<[u64; 2], usize> = HashMap::new();
        for (i, elem) in mesh.elements.iter().enumerate() {
            assert_eq!(elem.etype, ElementType::Triangle3, "triangle-only output");
            assert_eq!(elem.id, (i + 1) as u64, "element ids dense from 1");
            assert_eq!(elem.node_ids.len(), 3);
            for nid in &elem.node_ids {
                assert!(
                    mesh.nodes.contains_key(nid),
                    "element {} references missing node {}",
                    elem.id,
                    nid
                );
            }
            for w in 0..3 {
                let mut key = [elem.node_ids[w], elem.node_ids[(w + 1) % 3]];
                key.sort_unstable();
                *edge_faces.entry(key).or_insert(0) += 1;
            }
        }
        let bad: Vec<_> = edge_faces.iter().filter(|(_, c)| **c != 2).collect();
        assert!(
            bad.is_empty(),
            "edge-manifold (every edge exactly 2 triangles); offenders: {:?}",
            &bad[..bad.len().min(8)]
        );
        let node_ids: Vec<u64> = {
            let mut ids: Vec<u64> = mesh.nodes.keys().copied().collect();
            ids.sort_unstable();
            ids
        };
        assert_eq!(
            node_ids,
            (1..=mesh.nodes.len() as u64).collect::<Vec<_>>(),
            "node ids dense from 1 (first-encounter allocation)"
        );
    }
}
