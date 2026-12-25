use glam::DVec3;
use rcad_core::{Body, BoolOp};

#[test]
fn a_box_has_no_inside_corner_edge_and_an_l_shape_has_one() {
    let cube = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(
        cube.solidcore_inner_corner_edges().expect("corners").is_empty(),
        "a box has only outside corners"
    );
    let plate = Body::solidcore_box_at(DVec3::ZERO, 20.0, 10.0, 2.0).expect("plate");
    let wall = Body::solidcore_box_at(DVec3::ZERO, 2.0, 10.0, 12.0).expect("wall");
    let l_body = plate.boolean(&wall, BoolOp::Union).expect("union");
    let corners = l_body.solidcore_inner_corner_edges().expect("corners");
    assert_eq!(corners.len(), 1, "one inside edge: {corners:?}");
    assert!(!corners[0].corners.is_empty());
    assert!(
        (corners[0].angle_deg - 90.0).abs() < 1e-3,
        "inside corner angle {}",
        corners[0].angle_deg
    );
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_inner_corner_edges().is_err());
}
