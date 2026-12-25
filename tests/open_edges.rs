use rcad_core::Body;

#[test]
fn a_closed_box_has_no_open_edges_and_a_shell_shows_its_boundary() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_open_edges().expect("open edges").is_empty());
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(_origin, normal)| normal.z > 0.99)
        })
        .expect("the top face");
    let shell = body.solidcore_remove_faces(&[top]).expect("remove top");
    let open = shell.solidcore_open_edges().expect("shell open edges");
    assert_eq!(open.len(), 4, "the removed top leaves its four edges open: {open:?}");
}

#[test]
fn open_edges_refuses_an_occt_body() {
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_open_edges().is_err());
}
