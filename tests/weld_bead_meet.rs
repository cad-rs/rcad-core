use glam::DVec3;
use rcad_core::Body;

fn face_at(body: &Body, p: [f64; 3]) -> usize {
    body.solidcore_face_at(p, 1e-4)
        .expect("face at")
        .unwrap_or_else(|| panic!("no face at {p:?}"))
}

fn tube_on_plate() -> (Body, usize, Body, usize) {
    let plate = Body::solidcore_box_at(DVec3::ZERO, 20.0, 20.0, 2.0).expect("plate");
    let tube = Body::solidcore_cylinder(DVec3::new(10.0, 10.0, 2.0), 4.0, 10.0).expect("tube");
    let plate_top = face_at(&plate, [2.0, 2.0, 2.0]);
    let off = 4.0 * 0.70710678;
    let tube_side = face_at(&tube, [10.0 + off, 10.0 + off, 7.0]);
    (plate, plate_top, tube, tube_side)
}

#[test]
fn a_tube_on_a_plate_carries_a_foot_weld_bead() {
    let (plate, plate_top, tube, tube_side) = tube_on_plate();
    let bead = plate
        .solidcore_weld_bead_meet(plate_top, &tube, tube_side, 1.0, 1.0, 0.0, &[])
        .expect("foot weld bead");
    let volume = bead.volume();
    let circumference = 2.0 * std::f64::consts::PI * 4.0;
    let expected = circumference * 0.5;
    assert!(
        (volume - expected).abs() < 0.15 * expected,
        "foot bead volume {volume} vs triangle area * circumference {expected}"
    );
    let partial = plate
        .solidcore_weld_bead_meet(plate_top, &tube, tube_side, 1.0, 1.0, 0.0, &[[0.0, 0.5]])
        .expect("half foot bead");
    assert!(
        partial.volume() > 0.0 && partial.volume() < volume,
        "a half span is shorter: {} vs {volume}",
        partial.volume()
    );
    assert!(plate
        .solidcore_weld_bead_meet(9999, &tube, tube_side, 1.0, 1.0, 0.0, &[])
        .is_err());
    assert!(plate
        .solidcore_weld_bead_meet(plate_top, &tube, tube_side, 0.0, 1.0, 0.0, &[])
        .is_err());
    assert!(plate
        .solidcore_weld_bead_meet(plate_top, &tube, tube_side, 1.0, 1.0, 0.0, &[[0.8, 0.2]])
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(plate
        .solidcore_weld_bead_meet(plate_top, &occt, 0, 1.0, 1.0, 0.0, &[])
        .is_err());
}
