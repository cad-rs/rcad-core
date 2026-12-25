use glam::DVec3;
use rcad_core::{Body, NetKnotCheck};

fn lofted_body() -> Body {
    let base = vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    let mid = vec![
        DVec3::new(1.0, 1.0, 5.0),
        DVec3::new(9.0, 1.0, 5.0),
        DVec3::new(9.0, 9.0, 5.0),
        DVec3::new(1.0, 9.0, 5.0),
    ];
    let top = vec![
        DVec3::new(0.0, 0.0, 10.0),
        DVec3::new(10.0, 0.0, 10.0),
        DVec3::new(10.0, 10.0, 10.0),
        DVec3::new(0.0, 10.0, 10.0),
    ];
    Body::solidcore_loft(&[base, mid, top], false).expect("loft")
}

#[test]
fn a_loft_face_net_check_reports_its_net_and_knots() {
    let body = lofted_body();
    let mut checked = 0;
    for face in 0..body.face_count() {
        if let Ok(summary) = body.solidcore_face_net_check(face, 4096, 1e-6) {
            checked += 1;
            assert!(summary.rows >= 2 && summary.cols >= 2, "{summary:?}");
            assert!(summary.spacing > 0.0, "{summary:?}");
            match &summary.knots {
                NetKnotCheck::Removable { count, bound, .. } => {
                    assert!(count[0] >= 1 && count[1] >= 1);
                    assert!(bound.is_finite() && *bound >= 0.0 && *bound <= 1e-6);
                }
                NetKnotCheck::NoneRemovable => {}
                NetKnotCheck::Skipped(reason) => panic!("unexpected skip: {reason}"),
            }
        }
    }
    assert!(checked > 0, "the loft has B-spline faces to check");
}

#[test]
fn net_check_refuses_plane_faces_and_bad_inputs() {
    let cube = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let err = cube.solidcore_face_net_check(0, 4096, 1e-6).unwrap_err();
    assert!(format!("{err}").contains("plane"), "{err}");
    assert!(cube.solidcore_face_net_check(0, 0, 1e-6).is_err());
    assert!(cube.solidcore_face_net_check(0, 4096, 0.0).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_net_check(0, 4096, 1e-6).is_err());
}
