use rcad_core::Body;

#[test]
fn a_box_top_face_has_the_expected_tight_box() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let (mn, mx) = body
        .solidcore_face_box(top)
        .expect("face box")
        .expect("a readable box");
    assert!(mn[0].abs() < 1e-6 && mn[1].abs() < 1e-6 && (mn[2] - 4.0).abs() < 1e-6, "{mn:?}");
    assert!((mx[0] - 10.0).abs() < 1e-6 && (mx[1] - 6.0).abs() < 1e-6 && (mx[2] - 4.0).abs() < 1e-6, "{mx:?}");
    assert!(body.solidcore_face_box(9999).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_box(0).is_err());
}
