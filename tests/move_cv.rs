//! The SolidCore control-point move door.

use glam::DVec3;
use rcad_core::Body;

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
fn moving_a_top_face_control_point_raises_the_corner() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = top_face(&box_body);
    let before = box_body.volume();
    let moved = box_body
        .solidcore_move_face_cvs_delta(top, &[(0, 0, [0.0, 0.0, 1.0])])
        .expect("move cv");
    let after = moved.volume();
    assert!(
        after > before + 0.1,
        "raising a corner adds volume: {after} vs {before}"
    );
    let [_, hi] = moved.bounding_box().expect("bbox");
    assert!((hi.z - 5.0).abs() < 1e-3, "the corner rose to z = 5: max z {}", hi.z);
}

#[test]
fn move_cv_refuses_bad_inputs_and_occt() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = top_face(&box_body);
    assert!(box_body.solidcore_move_face_cvs_delta(top, &[]).is_err());
    assert!(box_body
        .solidcore_move_face_cvs_delta(top, &[(9, 9, [0.0, 0.0, 1.0])])
        .is_err());
    assert!(box_body
        .solidcore_move_face_cvs_delta(top, &[(0, 0, [f64::NAN, 0.0, 0.0])])
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt
        .solidcore_move_face_cvs_delta(0, &[(0, 0, [0.0, 0.0, 1.0])])
        .is_err());
    let _ = DVec3::ZERO;
}
