use rcad_core::Body;

#[test]
fn stored_face_and_edge_checks_accept_their_own_points() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("top face");
    let check = body
        .solidcore_stored_pick_check(Some(top), None, [5.0, 3.0, 4.0])
        .expect("check");
    assert_eq!(check.face_hit, Some(true), "{check:?}");
    assert_eq!(check.edge_hit, None);
    let wrong_face = (top + 1) % body.face_count();
    let miss = body
        .solidcore_stored_pick_check(Some(wrong_face), None, [5.0, 3.0, 4.0])
        .expect("check");
    assert_eq!(miss.face_hit, Some(false), "{miss:?}");
    let mut edge_found = None;
    for edge in 0..body.edge_count() {
        let check = body
            .solidcore_stored_pick_check(None, Some(edge), [0.0, 0.0, 0.0])
            .expect("edge check");
        if check.edge_hit == Some(true) {
            edge_found = Some(edge);
            break;
        }
    }
    let edge = edge_found.expect("a box edge meets the origin");
    let off = body
        .solidcore_stored_pick_check(None, Some(edge), [5.0, 3.0, 4.0])
        .expect("edge check");
    assert_eq!(off.edge_hit, Some(false), "{off:?}");
    assert!(body.solidcore_stored_pick_check(None, None, [0.0, 0.0, 0.0]).is_err());
    assert!(body.solidcore_stored_pick_check(Some(9999), None, [0.0, 0.0, 0.0]).is_err());
    assert!(body.solidcore_stored_pick_check(Some(top), None, [f64::NAN, 0.0, 0.0]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_stored_pick_check(Some(0), None, [0.0, 0.0, 0.0]).is_err());
}
