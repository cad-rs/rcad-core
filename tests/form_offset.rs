use rcad_core::Body;

#[test]
fn offsetting_the_form_cage_grows_the_box() {
    let base = Body::solidcore_form("box", 60.0, 40.0, 20.0, 0).expect("base form");
    let grown = Body::solidcore_form_path_with_offset(
        "box",
        60.0,
        40.0,
        20.0,
        0,
        &[],
        2.0,
    )
    .expect("offset form");
    let shrunk = Body::solidcore_form_path_with_offset(
        "box",
        60.0,
        40.0,
        20.0,
        0,
        &[],
        -2.0,
    )
    .expect("negative offset form");
    let (vb, vg, vs) = (base.volume(), grown.volume(), shrunk.volume());
    assert!(vb.is_finite() && vb > 0.0, "base volume {vb}");
    assert!(vg > vb + 1.0, "grown volume {vg} vs {vb}");
    assert!(vs > 0.0 && vs < vb - 1.0, "shrunk volume {vs} vs {vb}");
}
