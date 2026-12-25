//! The SolidCore control-net summary door.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_box_top_face_answers_its_editable_control_net() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..box_body.face_count())
        .find(|&i| {
            box_body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let net = box_body.solidcore_face_net(top).expect("face net");
    assert!(net.rows >= 2 && net.cols >= 2, "grid {} x {}", net.rows, net.cols);
    assert!(net.degree[0] >= 1 && net.degree[1] >= 1, "degree {:?}", net.degree);
    assert!(net.knots[0] >= net.rows + net.degree[0] + 1, "u knots {}", net.knots[0]);
    assert!(net.domain[0][1] > net.domain[0][0], "u domain {:?}", net.domain[0]);
}

#[test]
fn face_net_refuses_bad_faces_and_occt() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(box_body.solidcore_face_net(999).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_net(0).is_err());
    let _ = DVec3::ZERO;
}
