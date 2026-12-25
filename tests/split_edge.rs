use rcad_core::Body;

fn split_one_edge(body: &Body, point: [f64; 3]) -> Option<Body> {
    for edge in 0..body.edge_count() {
        if let Ok(split) = body.solidcore_split_edges_at(&[(edge, point)]) {
            return Some(split);
        }
    }
    None
}

#[test]
fn splitting_a_box_edge_at_its_midpoint_adds_a_vertex() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let before = body.solidcore_vertex_positions().expect("vertices");
    assert_eq!(before.len(), 8);
    let split = split_one_edge(&body, [5.0, 0.0, 0.0]).expect("the x-edge splits at x = 5");
    let after = split.solidcore_vertex_positions().expect("vertices");
    assert_eq!(after.len(), 9, "the midpoint vertex was added");
    assert!(
        after
            .iter()
            .any(|p| (p[0] - 5.0).abs() < 1e-6 && p[1].abs() < 1e-6 && p[2].abs() < 1e-6),
        "{after:?}"
    );
    assert!((split.volume() - 240.0).abs() < 1e-3, "volume {}", split.volume());
    assert_eq!(split.face_count(), body.face_count(), "faces stay");
    assert!(body.solidcore_split_edges_at(&[]).is_err());
    assert!(body.solidcore_split_edges_at(&[(0, [f64::NAN, 0.0, 0.0])]).is_err());
    assert!(
        body.solidcore_split_edges_at(&[(0, [100.0, 100.0, 100.0])]).is_err(),
        "a point on no edge cuts nothing"
    );
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_split_edges_at(&[(0, [5.0, 0.0, 0.0])]).is_err());
}
