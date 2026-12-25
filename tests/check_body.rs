//! The SolidCore check door: a valid box passes every level.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_valid_box_passes_the_solidcore_check() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    for level in ["basic", "geometry", "all", ""] {
        let report = box_body.solidcore_check(level).expect("check");
        assert_eq!(report.failures, 0, "level '{level}': {}", report.text);
        assert!(report.text.is_empty(), "no failure lines at level '{level}'");
    }
}

#[test]
fn check_refuses_bad_levels_and_occt_bodies() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    assert!(box_body.solidcore_check("bogus").is_err());
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt.solidcore_check("geometry").is_err());
    let _ = DVec3::ZERO;
}
