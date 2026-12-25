use rcad_core::Body;

#[test]
fn a_box_face_grows_only_to_itself() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let chain = body
        .solidcore_tangent_faces(&[0], 0.01)
        .expect("tangent faces");
    assert_eq!(chain.members, vec![0], "no smooth neighbour on a box");
    assert!(chain.members.iter().all(|&f| f < body.face_count()));
    assert!(body.solidcore_tangent_faces(&[], 0.01).is_err());
    assert!(body.solidcore_tangent_faces(&[0], 0.0).is_err());
    assert!(body.solidcore_tangent_faces(&[0], std::f64::consts::FRAC_PI_2).is_err());
    assert!(body.solidcore_tangent_faces(&[9999], 0.01).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_tangent_faces(&[0], 0.01).is_err());
}

#[test]
fn a_fillet_face_grows_into_its_two_tangent_planes() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let filleted = body.solidcore_fillet(&[2], 1.0).expect("fillet edge 2");
    let round = (0..filleted.face_count())
        .find(|&i| filleted.solidcore_face_plane(i).is_none())
        .expect("the fillet's curved face");
    let chain = filleted
        .solidcore_tangent_faces(&[round], 0.02)
        .expect("tangent faces");
    assert_eq!(
        chain.members.len(),
        3,
        "the fillet face and its two tangent planes: {:?}",
        chain.members
    );
    assert_eq!(chain.members[0], round);
}
