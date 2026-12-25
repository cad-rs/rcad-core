use rcad_core::{Body, WallRelationSummary};

#[test]
fn a_box_reports_its_facing_wall_pairs() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let pairs = body
        .solidcore_wall_pairs(&[], 0.01, 10.0, 2.0, 0.01, 0.05)
        .expect("wall pairs");
    assert!(!pairs.is_empty(), "the box has facing walls");
    let mut thicknesses: Vec<f64> = pairs
        .iter()
        .filter_map(|p| p.thickness.map(|t| t[0]))
        .collect();
    thicknesses.sort_by(f64::total_cmp);
    assert!(
        thicknesses.iter().any(|t| (t - 4.0).abs() < 0.05),
        "a 4 mm wall: {thicknesses:?}"
    );
    assert!(
        thicknesses.iter().any(|t| (t - 6.0).abs() < 0.05),
        "a 6 mm wall: {thicknesses:?}"
    );
    assert!(
        thicknesses.iter().any(|t| (t - 10.0).abs() < 0.05),
        "a 10 mm wall: {thicknesses:?}"
    );
    for pair in &pairs {
        assert!(
            matches!(pair.relation, WallRelationSummary::Unproved)
                || matches!(pair.relation, WallRelationSummary::Exact { .. } | WallRelationSummary::Certified { .. }),
            "relation {:?}",
            pair.relation
        );
    }
}

#[test]
fn wall_pairs_refuses_bad_limits_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_wall_pairs(&[], 2.0, 1.0, 2.0, 0.01, 0.05).is_err());
    assert!(body.solidcore_wall_pairs(&[], 0.01, 10.0, 90.0, 0.01, 0.05).is_err());
    assert!(body.solidcore_wall_pairs(&[9999], 0.01, 10.0, 2.0, 0.01, 0.05).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_wall_pairs(&[], 0.01, 10.0, 2.0, 0.01, 0.05).is_err());
}
