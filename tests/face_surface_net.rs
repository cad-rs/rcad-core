use glam::DVec3;
use rcad_core::Body;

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
fn a_loft_face_reads_its_own_spline_net_info() {
    let body = lofted_body();
    let mut found = false;
    for face in 0..body.face_count() {
        if let Ok(info) = body.solidcore_face_surface_net(face, 4096) {
            found = true;
            assert!(info.rows >= 2 && info.cols >= 2, "{info:?}");
            assert!(matches!(info.same_sense, Some(true) | Some(false)), "{info:?}");
        }
    }
    assert!(found, "the loft has B-spline faces of their own");
}

#[test]
fn face_surface_net_refuses_planes_and_bad_inputs() {
    let cube = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let err = cube.solidcore_face_surface_net(0, 4096).unwrap_err();
    assert!(format!("{err}").contains("plane"), "{err}");
    assert!(cube.solidcore_face_surface_net(0, 0).is_err());
    assert!(cube.solidcore_face_surface_net(9999, 4096).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_surface_net(0, 4096).is_err());
}
