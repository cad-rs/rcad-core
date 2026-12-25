use glam::DVec3;
use rcad_core::Body;

fn split_box() -> (Body, usize) {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    for edge in 0..body.edge_count() {
        if let Ok(split) = body.solidcore_split_edges_at(&[(edge, [5.0, 0.0, 0.0])]) {
            let verts = split.solidcore_vertex_positions().expect("vertices");
            let v = verts
                .iter()
                .position(|p| DVec3::from_array(*p).distance(DVec3::new(5.0, 0.0, 0.0)) < 1e-6)
                .expect("the midpoint vertex");
            return (split, v);
        }
    }
    panic!("no edge accepted the split at (5, 0, 0)");
}

#[test]
fn joining_a_split_edge_vertex_restores_the_box_vertex_count() {
    let (split, vertex) = split_box();
    assert_eq!(split.solidcore_vertex_positions().expect("verts").len(), 9);
    let joined = split.solidcore_join_edges_at(&[vertex]).expect("join edges");
    let verts = joined.solidcore_vertex_positions().expect("verts");
    assert_eq!(verts.len(), 8, "the split vertex is gone: {verts:?}");
    assert!((joined.volume() - 240.0).abs() < 1e-3, "volume {}", joined.volume());
    assert_eq!(joined.face_count(), 6);
    assert!(split.solidcore_join_edges_at(&[]).is_err());
    assert!(split.solidcore_join_edges_at(&[9999]).is_err());
    let corner = split
        .solidcore_vertex_positions()
        .expect("verts")
        .iter()
        .position(|p| DVec3::from_array(*p).distance(DVec3::ZERO) < 1e-6)
        .expect("origin corner");
    assert!(
        split.solidcore_join_edges_at(&[corner]).is_err(),
        "three edges meet at a corner: no join"
    );
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_join_edges_at(&[0]).is_err());
}
