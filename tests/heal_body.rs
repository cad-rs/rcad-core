//! The SolidCore heal door: a valid box heals to an equivalent body; the
//! door refuses non-SolidCore bodies.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_valid_box_heals_to_an_equivalent_body() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let healed = box_body.solidcore_heal().expect("heal");
    let volume = healed.volume();
    assert!((volume - 1000.0).abs() < 1e-6, "healed volume {volume}");
    assert_eq!(healed.face_count(), box_body.face_count(), "the six faces stay");
    let [lo, hi] = healed.bounding_box().expect("bbox");
    assert!((hi.x - lo.x - 10.0).abs() < 1e-6, "x extent {}", hi.x - lo.x);
    assert!((hi.z - lo.z - 10.0).abs() < 1e-6, "z extent {}", hi.z - lo.z);
}

#[test]
fn heal_refuses_an_occt_body() {
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt.solidcore_heal().is_err());
    let _ = DVec3::ZERO;
}

#[test]
fn a_valid_box_passes_the_gap_repair_and_bad_gaps_are_refused() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let healed = box_body.solidcore_heal_gaps(0.1).expect("heal gaps");
    let volume = healed.volume();
    assert!((volume - 1000.0).abs() < 1e-6, "gap-healed volume {volume}");
    assert!(box_body.solidcore_heal_gaps(0.0).is_err());
    assert!(box_body.solidcore_heal_gaps(f64::NAN).is_err());
}

#[test]
fn a_valid_box_passes_the_cusp_and_seam_heals() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let cusps = box_body.solidcore_heal_curve_cusps().expect("heal cusps");
    assert!((cusps.volume() - 1000.0).abs() < 1e-6, "cusps volume {}", cusps.volume());
    let seams = box_body.solidcore_heal_periodic_seams().expect("heal seams");
    assert!((seams.volume() - 1000.0).abs() < 1e-6, "seams volume {}", seams.volume());
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt.solidcore_heal_curve_cusps().is_err());
    assert!(occt.solidcore_heal_periodic_seams().is_err());
}
