use glam::DVec3;
use rcad_core::Body;

fn ring_with_groove() -> Body {
    let profile = vec![
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(20.0, 0.0, 0.0),
        DVec3::new(20.0, 0.0, 4.0),
        DVec3::new(18.0, 0.0, 4.0),
        DVec3::new(18.0, 0.0, 6.0),
        DVec3::new(20.0, 0.0, 6.0),
        DVec3::new(20.0, 0.0, 10.0),
        DVec3::new(10.0, 0.0, 10.0),
    ];
    Body::solidcore_revolve(&profile, DVec3::ZERO, DVec3::Z, std::f64::consts::TAU)
        .expect("grooved ring revolve")
}

fn face_at(body: &Body, r: f64, deg: f64, z: f64) -> usize {
    let rad = deg.to_radians();
    let p = [r * rad.cos(), r * rad.sin(), z];
    body.solidcore_face_at(p, 1e-4)
        .expect("face at")
        .unwrap_or_else(|| panic!("no face at r={r} deg={deg} z={z}"))
}

#[test]
fn removing_the_ring_groove_closes_the_outer_wall() {
    let body = ring_with_groove();
    let floor = face_at(&body, 18.0, 37.0, 5.0);
    let low = face_at(&body, 19.0, 37.0, 4.0);
    let high = face_at(&body, 19.0, 37.0, 6.0);
    let out = body
        .solidcore_remove_ring_groove(&[floor, low, high])
        .expect("remove ring groove");
    let expected = std::f64::consts::PI * (20.0 * 20.0 - 10.0 * 10.0) * 10.0;
    assert!(
        (out.volume() - expected).abs() < 0.01 * expected,
        "volume {} vs outer ring {expected}",
        out.volume()
    );
    assert_eq!(out.solidcore_open_edges().expect("open edges").len(), 0);
}

#[test]
fn ring_groove_refuses_bad_selections_and_occt() {
    let body = ring_with_groove();
    assert!(body.solidcore_remove_ring_groove(&[]).is_err());
    let top = face_at(&body, 15.0, 37.0, 10.0);
    assert!(
        body.solidcore_remove_ring_groove(&[top]).is_err(),
        "the top annulus is not a ring groove"
    );
    assert!(body.solidcore_remove_ring_groove(&[9999]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_remove_ring_groove(&[0]).is_err());
}
