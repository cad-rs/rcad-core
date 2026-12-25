//! The SolidCore exact mirror-symmetry check: join, reflect, subtract.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_box_is_symmetric_about_its_mid_plane() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(
        box_body
            .solidcore_mirror_symmetric(DVec3::new(0.0, 0.0, 2.0), DVec3::Z)
            .expect("symmetric check"),
        "the mid plane z = 2 mirrors the box onto itself"
    );
    assert!(
        box_body
            .solidcore_mirror_symmetric(DVec3::new(5.0, 0.0, 0.0), DVec3::X)
            .expect("symmetric check"),
        "the mid plane x = 5 mirrors the box onto itself"
    );
}

#[test]
fn an_off_center_plane_is_not_a_symmetry() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(
        !box_body
            .solidcore_mirror_symmetric(DVec3::new(0.0, 0.0, 1.0), DVec3::Z)
            .expect("asymmetric check"),
        "the plane z = 1 does not mirror the box onto itself"
    );
}

#[test]
fn mirror_symmetry_refuses_bad_inputs() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(box_body.solidcore_mirror_symmetric(DVec3::ZERO, DVec3::ZERO).is_err());
    assert!(box_body
        .solidcore_mirror_symmetric(DVec3::ZERO, DVec3::new(f64::NAN, 0.0, 1.0))
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_mirror_symmetric(DVec3::ZERO, DVec3::Z).is_err());
}
