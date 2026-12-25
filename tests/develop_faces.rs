use rcad_core::Body;

#[test]
fn two_box_faces_flatten_together() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("top face");
    let side = body
        .solidcore_face_at([5.0, 0.0, 2.0], 1e-6)
        .expect("face at")
        .expect("side face");
    assert!(top != side);
    let entries = body
        .solidcore_develop_faces(&[top, side], 0.0, 1e-3)
        .expect("develop faces");
    assert_eq!(entries.len(), 2, "one entry per face");
    for entry in &entries {
        assert_eq!(entry.loops, 1, "{entry:?}");
        assert_eq!(entry.edges, 4, "{entry:?}");
        assert!(entry.bound >= 0.0 && (entry.bound <= 1e-3), "{entry:?}");
        assert!(entry.face < 6, "{entry:?}");
    }
    assert!(entries[0].face != entries[1].face, "distinct faces");
    assert!(body.solidcore_develop_faces(&[], 0.0, 1e-3).is_err());
    assert!(body.solidcore_develop_faces(&[9999], 0.0, 1e-3).is_err());
    assert!(body.solidcore_develop_faces(&[0], 0.0, 0.0).is_err());
    assert!(body.solidcore_develop_faces(&[0], f64::NAN, 1e-3).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_develop_faces(&[0], 0.0, 1e-3).is_err());
}
