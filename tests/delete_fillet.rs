use rcad_core::Body;

fn rounded_box() -> (Body, usize) {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let filleted = body.solidcore_fillet(&[2], 1.0).expect("fillet edge 2");
    let round = (0..filleted.face_count())
        .find(|&i| filleted.solidcore_face_plane(i).is_none())
        .expect("the fillet's curved face");
    (filleted, round)
}

#[test]
fn deleting_the_fillet_face_restores_the_sharp_box() {
    let (filleted, round) = rounded_box();
    assert!(filleted.face_count() > 6, "the fillet adds a face");
    assert!(filleted.volume() < 240.0, "the round removes material");
    let restored = filleted
        .solidcore_delete_fillet_chain(&[round])
        .expect("delete fillet");
    assert_eq!(restored.face_count(), 6, "the sharp box is back");
    assert!(
        (restored.volume() - 240.0).abs() < 1e-3,
        "volume {}",
        restored.volume()
    );
    let _ = filleted.solidcore_delete_fillet_chain(&[]).unwrap_err();
    let planar = (0..filleted.face_count())
        .find(|&i| filleted.solidcore_face_plane(i).is_some())
        .expect("a planar face");
    assert!(
        filleted.solidcore_delete_fillet_chain(&[planar]).is_err(),
        "a planar face is not a removable fillet"
    );
    assert!(filleted.solidcore_delete_fillet_chain(&[9999]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_delete_fillet_chain(&[0]).is_err());
}
