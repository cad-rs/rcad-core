use rcad_core::Body;

#[test]
fn an_inside_corner_carries_a_weld_bead_body() {
    let plate = Body::solidcore_box_at(glam::DVec3::ZERO, 20.0, 10.0, 2.0).expect("plate");
    let wall = Body::solidcore_box_at(glam::DVec3::ZERO, 2.0, 10.0, 12.0).expect("wall");
    let l_body = plate.boolean(&wall, rcad_core::BoolOp::Union).expect("union");
    let mut built = None;
    for edge in 0..l_body.edge_count() {
        if let Ok(bead) = l_body.solidcore_weld_bead(&[edge], 1.0, 1.0, 0.0, &[]) {
            let volume = bead.volume();
            if volume > 0.1 {
                built = Some((edge, volume));
                break;
            }
        }
    }
    let (edge, full_volume) = built.expect("the inside corner carries a weld bead");
    assert!(
        (full_volume - 5.0).abs() < 0.3,
        "legs 1x1 over the 10 mm corner: {full_volume}"
    );
    let partial = l_body
        .solidcore_weld_bead(&[edge], 1.0, 1.0, 0.0, &[[0.25, 0.75]])
        .expect("partial span");
    assert!(
        partial.volume() > 0.0 && partial.volume() < full_volume,
        "a half span is shorter: {} vs {full_volume}",
        partial.volume()
    );
    let round = l_body
        .solidcore_weld_bead(&[edge], 1.0, 1.0, 0.4, &[])
        .expect("round bead");
    assert!(round.volume() > full_volume, "a convex arc adds volume");
}

#[test]
fn weld_bead_refuses_bad_inputs_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_weld_bead(&[], 1.0, 1.0, 0.0, &[]).is_err());
    assert!(body.solidcore_weld_bead(&[0], 0.0, 1.0, 0.0, &[]).is_err());
    assert!(body.solidcore_weld_bead(&[0], 1.0, 1.0, f64::NAN, &[]).is_err());
    assert!(body.solidcore_weld_bead(&[0], 1.0, 1.0, 0.0, &[[0.7, 0.2]]).is_err());
    assert!(body.solidcore_weld_bead(&[9999], 1.0, 1.0, 0.0, &[]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_weld_bead(&[0], 1.0, 1.0, 0.0, &[]).is_err());
}
