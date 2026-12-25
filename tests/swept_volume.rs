//! The SolidCore swept-volume door: exact slide/turn/screw envelopes.

use glam::DVec3;
use rcad_core::{Body, SweptMotion, SweptPathPiece};

#[test]
fn a_slide_sweeps_the_box_into_a_prism() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let swept = box_body
        .solidcore_swept_volume(&SweptMotion::Slide {
            by: DVec3::new(0.0, 0.0, 10.0),
        })
        .expect("slide swept volume");
    let volume = swept.volume();
    assert!((volume - 2000.0).abs() < 1e-3, "swept volume {volume}");
    let [lo, hi] = swept.bounding_box().expect("bbox");
    assert!(lo.z.abs() < 1e-6, "min z {}", lo.z);
    assert!((hi.z - 20.0).abs() < 1e-6, "max z {}", hi.z);
}

#[test]
fn a_turn_and_a_screw_sweep_positive_solids() {
    let box_body = Body::solidcore_box_at(DVec3::new(10.0, 0.0, 0.0), 2.0, 2.0, 4.0)
        .expect("offset box");
    let turned = box_body
        .solidcore_swept_volume(&SweptMotion::Turn {
            point: DVec3::ZERO,
            axis: DVec3::Z,
            angle_deg: 90.0,
        })
        .expect("turn swept volume");
    let vt = turned.volume();
    assert!(vt > 16.0, "turned volume {vt}");
    let [_, hi] = turned.bounding_box().expect("bbox");
    assert!(hi.x > 11.0, "the turn reaches past the box's start: max x {}", hi.x);

    let screwed = box_body
        .solidcore_swept_volume(&SweptMotion::Screw {
            point: DVec3::ZERO,
            axis: DVec3::Z,
            angle_deg: 45.0,
            rise: 5.0,
        })
        .expect("screw swept volume");
    assert!(screwed.volume() > 16.0, "screwed volume {}", screwed.volume());
}

#[test]
fn swept_volume_refuses_bad_motions_and_non_solidcore() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    assert!(box_body
        .solidcore_swept_volume(&SweptMotion::Slide { by: DVec3::ZERO })
        .is_err());
    assert!(box_body
        .solidcore_swept_volume(&SweptMotion::Turn {
            point: DVec3::ZERO,
            axis: DVec3::Z,
            angle_deg: 360.0,
        })
        .is_err());
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt
        .solidcore_swept_volume(&SweptMotion::Slide {
            by: DVec3::new(0.0, 0.0, 1.0),
        })
        .is_err());
}

#[test]
fn an_along_path_unites_the_piece_envelopes() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let swept = box_body
        .solidcore_swept_volume_along(&[
            SweptPathPiece::Line {
                by: DVec3::new(0.0, 0.0, 10.0),
            },
            SweptPathPiece::Line {
                by: DVec3::new(10.0, 0.0, 0.0),
            },
        ])
        .expect("path swept volume");
    let volume = swept.volume();
    assert!((volume - 3000.0).abs() < 1e-2, "path swept volume {volume}");
    let [lo, hi] = swept.bounding_box().expect("bbox");
    assert!(lo.x.abs() < 1e-4, "min x {}", lo.x);
    assert!((hi.x - 20.0).abs() < 1e-4, "max x {}", hi.x);
    assert!((hi.z - 20.0).abs() < 1e-4, "max z {}", hi.z);
    assert!(box_body
        .solidcore_swept_volume_along(&[SweptPathPiece::Arc {
            center: DVec3::ZERO,
            axis: DVec3::Z,
            angle_deg: 90.0,
        }])
        .is_err());
}

#[test]
fn an_arc_piece_sweeps_a_solid_of_revolution() {
    let cylinder =
        Body::solidcore_cylinder(DVec3::new(10.0, 0.0, 0.0), 2.0, 10.0).expect("cylinder");
    let swept = cylinder
        .solidcore_swept_volume_along(&[SweptPathPiece::Arc {
            center: DVec3::ZERO,
            axis: DVec3::Z,
            angle_deg: 90.0,
        }])
        .expect("arc swept volume");
    let volume = swept.volume();
    // A disk of radius r carried round an arc of angle theta at radius R
    // sweeps: 2 r (R theta) + pi r^2 per unit height (the curved capsule).
    let r = 2.0_f64;
    let big_r = 10.0_f64;
    let height = 10.0_f64;
    let theta = std::f64::consts::FRAC_PI_2;
    let expected = (2.0 * r * big_r * theta + std::f64::consts::PI * r * r) * height;
    assert!(
        (volume - expected).abs() < 0.02 * expected,
        "arc swept volume {volume} vs curved capsule {expected}"
    );
    let [_, hi] = swept.bounding_box().expect("bbox");
    assert!(hi.y > 10.0, "the arc carries the cylinder to +Y: max y {}", hi.y);
}
