//! The SolidCore like-features query door: round holes/bosses grouped by size.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_cylinder_body_reports_its_round_feature() {
    let cylinder = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let groups = cylinder.solidcore_like_features().expect("like features");
    assert_eq!(groups.len(), 1, "one round boss group: {groups:?}");
    let group = &groups[0];
    assert!(!group.inward, "the outer cylinder is a boss: {group:?}");
    assert!((group.diameter - 4.0).abs() < 1e-6, "diameter {}", group.diameter);
    assert!((group.length - 10.0).abs() < 1e-6, "length {}", group.length);
    assert_eq!(group.count, 1);
}

#[test]
fn a_box_reports_no_round_features() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let groups = box_body.solidcore_like_features().expect("like features");
    assert!(groups.is_empty(), "a box has no round features: {groups:?}");
}

#[test]
fn like_features_refuse_an_occt_body() {
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt.solidcore_like_features().is_err());
}
