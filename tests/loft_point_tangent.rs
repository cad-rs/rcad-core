use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn rect_profile() -> Vec<ProfileSegment> {
    let pts = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    (0..4)
        .map(|i| ProfileSegment::Line {
            p0: pts[i],
            p1: pts[(i + 1) % 4],
        })
        .collect()
}

#[test]
fn a_tangent_loft_to_point_differs_from_the_plain_form() {
    let profile = rect_profile();
    let apex = DVec3::new(5.0, 5.0, 5.0);
    let plain = Body::solidcore_loft_to_point(&profile, apex).expect("plain loft");
    let tangent = Body::solidcore_loft_to_point_tangent(&profile, apex).expect("tangent loft");
    assert_eq!(plain.nb_solids(), 1, "plain is one solid");
    assert_eq!(tangent.nb_solids(), 1, "tangent is one solid");
    let (vp, vt) = (plain.volume(), tangent.volume());
    assert!(vp.is_finite() && vp > 0.0, "plain volume {vp}");
    assert!(vt.is_finite() && vt > 0.0, "tangent volume {vt}");
    assert!(
        (vp - vt).abs() > 1.0,
        "tangent volume {vt} should differ from plain {vp}"
    );
}
