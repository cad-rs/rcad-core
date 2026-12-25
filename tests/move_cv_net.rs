use rcad_core::{Body, CvFalloffShape, CvNetPicks};

fn top_face(body: &Body) -> usize {
    (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face")
}

#[test]
fn moving_a_control_row_shears_the_box_top() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = top_face(&body);
    let net = body.solidcore_face_net(top).expect("net");
    let moved = body
        .solidcore_move_face_net(
            top,
            CvNetPicks::Rows(vec![0]),
            [0.0, 0.0, 1.0],
            None,
        )
        .expect("move row");
    let delta = moved.volume() - body.volume();
    assert!(delta.abs() > 0.01, "moving row 0 changes the volume: {delta}");
    let [_, hi] = moved.bounding_box().expect("bbox");
    assert!(hi.z > 4.0 + 1e-4, "some top corner rose above z = 4: {}", hi.z);
    assert!(net.rows >= 2 && net.cols >= 2);
}

#[test]
fn a_falloff_move_moves_nearby_points_by_weight() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = top_face(&body);
    let plain = body
        .solidcore_move_face_net(
            top,
            CvNetPicks::Cvs(vec![(0, 0)]),
            [0.0, 0.0, 1.0],
            None,
        )
        .expect("plain cv move");
    let soft = body
        .solidcore_move_face_net(
            top,
            CvNetPicks::Cvs(vec![(0, 0)]),
            [0.0, 0.0, 1.0],
            Some((2, CvFalloffShape::Smooth)),
        )
        .expect("soft cv move");
    assert!((plain.volume() - body.volume()).abs() > 0.01);
    assert!(
        (soft.volume() - body.volume()).abs() > 0.01,
        "the soft move changes the volume"
    );
    assert!(soft.volume() != plain.volume(), "falloff moves more points");
    assert!(body
        .solidcore_move_face_net(top, CvNetPicks::Rows(vec![]), [0.0, 0.0, 1.0], None)
        .is_err());
    assert!(body
        .solidcore_move_face_net(top, CvNetPicks::Rows(vec![99]), [0.0, 0.0, 1.0], None)
        .is_err());
    assert!(body
        .solidcore_move_face_net(top, CvNetPicks::Rows(vec![0]), [f64::NAN, 0.0, 0.0], None)
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt
        .solidcore_move_face_net(0, CvNetPicks::Rows(vec![0]), [0.0, 0.0, 1.0], None)
        .is_err());
}
