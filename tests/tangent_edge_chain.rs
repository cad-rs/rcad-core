use rcad_core::Body;

#[test]
fn a_box_edge_chain_contains_only_itself() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let chain = body
        .solidcore_tangent_edges(&[0], 0.01)
        .expect("tangent edges");
    assert_eq!(chain.members, vec![0], "box corners turn 90 degrees");
    assert!(body.solidcore_tangent_edges(&[], 0.01).is_err());
    assert!(body.solidcore_tangent_edges(&[0], 0.0).is_err());
    assert!(body.solidcore_tangent_edges(&[0], std::f64::consts::FRAC_PI_2).is_err());
    assert!(body.solidcore_tangent_edges(&[9999], 0.01).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_tangent_edges(&[0], 0.01).is_err());
}

#[test]
fn a_split_edge_chain_joins_the_two_collinear_pieces() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let split = (0..body.edge_count())
        .find_map(|edge| body.solidcore_split_edges_at(&[(edge, [5.0, 0.0, 0.0])]).ok())
        .expect("the x-edge splits at x = 5");
    let mut found = false;
    for edge in 0..split.edge_count() {
        if let Ok(chain) = split.solidcore_tangent_edges(&[edge], 0.01) {
            if chain.members.len() == 2 {
                assert_eq!(chain.members[0], edge);
                found = true;
                break;
            }
        }
    }
    assert!(found, "the two split pieces continue one another");
}
