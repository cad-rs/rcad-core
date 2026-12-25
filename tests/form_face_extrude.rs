//! The SolidCore form face-extrude door: one control-cage quad face is moved
//! along the cage face normal and the appended walls close the cage before
//! subdivision.

use rcad_core::Body;

fn volume(body: &Body) -> f64 {
    body.volume()
}

#[test]
fn extruding_a_form_cage_face_grows_and_shrinks_the_body() {
    let base = Body::solidcore_form("box", 10.0, 10.0, 10.0, 0).expect("form box");
    let base_vol = volume(&base);
    assert!((base_vol - 1000.0).abs() < 1e-6, "base box volume {base_vol}");

    let grown = Body::solidcore_form_path_face_extrude(
        "box",
        10.0,
        10.0,
        10.0,
        0,
        &[],
        0,
        2.0,
    )
    .expect("grown form");
    let grown_vol = volume(&grown);
    assert!(
        grown_vol > base_vol + 100.0,
        "grown volume {grown_vol} vs base {base_vol}"
    );

    let shrunk = Body::solidcore_form_path_face_extrude(
        "box",
        10.0,
        10.0,
        10.0,
        0,
        &[],
        0,
        -2.0,
    )
    .expect("shrunk form");
    let shrunk_vol = volume(&shrunk);
    assert!(
        shrunk_vol < base_vol - 100.0,
        "shrunk volume {shrunk_vol} vs base {base_vol}"
    );

    assert!(Body::solidcore_form_path_face_extrude(
        "box",
        10.0,
        10.0,
        10.0,
        0,
        &[],
        0,
        0.0
    )
    .is_err());
    assert!(Body::solidcore_form_path_face_extrude(
        "box",
        10.0,
        10.0,
        10.0,
        0,
        &[],
        99,
        1.0
    )
    .is_err());
}
