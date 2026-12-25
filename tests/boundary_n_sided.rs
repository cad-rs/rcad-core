//! The SolidCore boundary patch now joins 5..=8 curves through the kernel's
//! n-sided fill patch.

use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn pentagon() -> Vec<ProfileSegment> {
    let mut pts = Vec::new();
    for k in 0..5 {
        let a = std::f64::consts::TAU * k as f64 / 5.0;
        pts.push(DVec3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0));
    }
    (0..5)
        .map(|i| ProfileSegment::Line {
            p0: pts[i],
            p1: pts[(i + 1) % 5],
        })
        .collect()
}

#[test]
fn a_five_curve_pentagon_fills_through_the_n_sided_patch() {
    let segments = pentagon();
    let patch = Body::solidcore_boundary_patch(&segments).expect("n-sided pentagon patch");
    assert!(patch.face_count() >= 1, "the patch carries a face");
    let area = patch.area();
    let expected = 2.5 * 100.0 * (std::f64::consts::TAU / 5.0).sin();
    assert!(
        (area - expected).abs() < 0.1 * expected,
        "pentagon patch area {area} vs {expected}"
    );
}

#[test]
fn a_nine_curve_patch_is_refused() {
    let segments: Vec<ProfileSegment> = (0..9)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / 9.0;
            let b = std::f64::consts::TAU * (i + 1) as f64 / 9.0;
            ProfileSegment::Line {
                p0: DVec3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0),
                p1: DVec3::new(10.0 * b.cos(), 10.0 * b.sin(), 0.0),
            }
        })
        .collect();
    assert!(Body::solidcore_boundary_patch(&segments).is_err());
}
