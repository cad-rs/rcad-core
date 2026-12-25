use rcad_core::{Body, PickOutcome};

#[test]
fn picking_at_a_box_point_names_face_edge_and_vertex() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let center = body.solidcore_pick_at([5.0, 3.0, 4.0], 0.1).expect("pick center");
    assert_eq!(center.face, PickOutcome::Hit(top), "{center:?}");
    assert_eq!(center.edge, PickOutcome::Miss, "{center:?}");
    assert_eq!(center.vertex, PickOutcome::Miss, "{center:?}");
    let mid_edge = body.solidcore_pick_at([5.0, 0.0, 4.0], 0.1).expect("pick edge");
    assert_eq!(mid_edge.face, PickOutcome::Ambiguous, "two faces meet at the edge");
    assert!(matches!(mid_edge.edge, PickOutcome::Hit(_)), "{mid_edge:?}");
    assert_eq!(mid_edge.vertex, PickOutcome::Miss, "{mid_edge:?}");
    let corner = body.solidcore_pick_at([0.0, 0.0, 0.0], 0.1).expect("pick corner");
    assert!(matches!(corner.vertex, PickOutcome::Hit(_)), "{corner:?}");
    assert_eq!(corner.edge, PickOutcome::Ambiguous, "three edges meet at the corner");
    assert_eq!(corner.face, PickOutcome::Ambiguous, "three faces meet at the corner");
    let far = body.solidcore_pick_at([50.0, 50.0, 50.0], 0.1).expect("pick far");
    assert_eq!(far.face, PickOutcome::Miss);
    assert_eq!(far.edge, PickOutcome::Miss);
    assert_eq!(far.vertex, PickOutcome::Miss);
}

#[test]
fn pick_refuses_bad_inputs_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_pick_at([f64::NAN, 0.0, 0.0], 0.1).is_err());
    assert!(body.solidcore_pick_at([0.0, 0.0, 0.0], 0.0).is_err());
    assert!(body.solidcore_pick_at([0.0, 0.0, 0.0], 1.0e6).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_pick_at([5.0, 3.0, 4.0], 0.1).is_err());
}
