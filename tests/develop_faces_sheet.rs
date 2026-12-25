use rcad_core::Body;

#[test]
fn two_adjacent_box_faces_unfold_into_one_flat_sheet() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("top face");
    let side = body
        .solidcore_face_at([5.0, 0.0, 2.0], 1e-6)
        .expect("face at")
        .expect("side face");
    let sheet = body
        .solidcore_develop_faces_sheet(&[top, side], 0.0, 1e-3)
        .expect("develop faces sheet");
    let expected = 10.0 * 6.0 + 10.0 * 4.0;
    assert!(
        (sheet.area() - expected).abs() < 0.02 * expected,
        "flat sheet area {} vs {expected}",
        sheet.area()
    );
    let [mn, mx] = sheet.bounding_box().expect("bbox");
    assert!(mn.z.abs() < 1e-6 && mx.z.abs() < 1e-6, "sheet lies on z = 0");
    assert!(body.solidcore_develop_faces_sheet(&[], 0.0, 1e-3).is_err());
    assert!(body.solidcore_develop_faces_sheet(&[top, 9999], 0.0, 1e-3).is_err());
    assert!(body.solidcore_develop_faces_sheet(&[top], 0.0, 0.0).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_develop_faces_sheet(&[0], 0.0, 1e-3).is_err());
}
