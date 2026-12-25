//! The BRepGraph product-capability pins over a neutral Body.

use rcad_core::brep_graph::BRepGraph;
use rcad_core::Body;

#[test]
fn box_graph_is_closed_and_manifold() {
    let body = Body::box_solid(1.0, 1.0, 1.0).expect("box");
    let graph = BRepGraph::from_body(&body);
    assert_eq!(graph.face_count, 6, "cube has 6 faces");
    assert_eq!(graph.edge_count, 12, "cube has 12 edges");
    assert_eq!(graph.vertex_count, 8, "cube has 8 vertices");
    assert!(graph.is_manifold(), "a box is manifold");
    assert!(graph.is_closed(), "a box is closed");
    for ei in 0..graph.edge_count {
        assert_eq!(graph.edge_adjacent_faces(ei).len(), 2, "edge {ei}");
    }
}

#[test]
fn box_graph_traversal_and_checkpoint_round_trip() {
    let body = Body::box_solid(2.0, 3.0, 4.0).expect("box");
    let graph = BRepGraph::from_body(&body);
    let visited: Vec<usize> = graph.bfs_faces(0).collect();
    assert_eq!(visited.len(), 6, "every face is reachable");
    let cp = graph.checkpoint_data();
    let mut copy = graph.clone();
    copy.restore_from_data(&cp);
    assert_eq!(copy.face_count, graph.face_count);
    assert_eq!(copy.edge_count, graph.edge_count);
    assert!(!graph.vertex_to_edges_table().is_empty());
}
