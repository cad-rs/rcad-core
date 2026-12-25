//! The SolidCore develop door: developable faces lay flat.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_cylinder_side_develops_to_a_rectangle() {
    let cylinder = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let side = (0..cylinder.face_count())
        .find(|&i| cylinder.solidcore_face_plane(i).is_none())
        .expect("the cylindrical side face");
    let flat = cylinder
        .solidcore_develop_face(side, 0.0, 1.0e-3)
        .expect("develop cylinder side");
    assert!(flat.loops >= 1, "loops {}", flat.loops);
    assert!(flat.edges >= 2, "edges {}", flat.edges);
    let width = flat.max[0] - flat.min[0];
    let height = flat.max[1] - flat.min[1];
    let expected = 2.0 * std::f64::consts::PI * 2.0;
    assert!(
        (width - expected).abs() < 0.05 * expected || (height - expected).abs() < 0.05 * expected,
        "flat extents {width} x {height} (circumference {expected})"
    );
    assert!(flat.bound.is_finite() && flat.bound >= 0.0, "bound {}", flat.bound);
}

#[test]
fn a_plane_face_develops_to_itself() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..box_body.face_count())
        .find(|&i| {
            box_body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let flat = box_body
        .solidcore_develop_face(top, 0.0, 1.0e-3)
        .expect("develop top face");
    let width = flat.max[0] - flat.min[0];
    let height = flat.max[1] - flat.min[1];
    assert!(
        (width - 10.0).abs() < 1e-3 && (height - 6.0).abs() < 1e-3,
        "flat extents {width} x {height}"
    );
}

#[test]
fn develop_refuses_bad_inputs_and_occt() {
    let cylinder = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let side = (0..cylinder.face_count())
        .find(|&i| cylinder.solidcore_face_plane(i).is_none())
        .expect("side face");
    assert!(cylinder.solidcore_develop_face(side, 0.0, 0.0).is_err());
    assert!(cylinder.solidcore_develop_face(side, f64::NAN, 1.0e-3).is_err());
    assert!(cylinder.solidcore_develop_face(999, 0.0, 1.0e-3).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_develop_face(0, 0.0, 1.0e-3).is_err());
}

#[test]
fn a_cylinder_side_develops_to_a_planar_sheet() {
    let cylinder = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let side = (0..cylinder.face_count())
        .find(|&i| cylinder.solidcore_face_plane(i).is_none())
        .expect("the cylindrical side face");
    let sheet = cylinder
        .solidcore_develop_face_sheet(side, 0.0, 1.0e-3)
        .expect("develop sheet");
    let area = sheet.area();
    let expected = 2.0 * std::f64::consts::PI * 2.0 * 10.0;
    assert!(
        (area - expected).abs() < 0.02 * expected,
        "flat sheet area {area} vs side area {expected}"
    );
    let [lo, hi] = sheet.bounding_box().expect("bbox");
    assert!(lo.z.abs() < 1e-6 && hi.z.abs() < 1e-6, "the sheet lies in z = 0: {lo} {hi}");
}

#[test]
fn a_box_top_face_develops_to_a_10_by_6_sheet() {
    let box_body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..box_body.face_count())
        .find(|&i| {
            box_body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let sheet = box_body
        .solidcore_develop_face_sheet(top, 0.0, 1.0e-3)
        .expect("develop sheet");
    assert!((sheet.area() - 60.0).abs() < 1e-3, "area {}", sheet.area());
    let [lo, hi] = sheet.bounding_box().expect("bbox");
    assert!((hi.x - lo.x - 10.0).abs() < 1e-3, "x extent {}", hi.x - lo.x);
    assert!((hi.y - lo.y - 6.0).abs() < 1e-3, "y extent {}", hi.y - lo.y);
}

#[test]
fn a_plate_with_a_hole_develops_with_its_void() {
    let plate = Body::solidcore_box(20.0, 10.0, 2.0).expect("plate");
    let punch = Body::solidcore_cylinder(DVec3::new(10.0, 5.0, -1.0), 2.0, 4.0)
        .expect("punch");
    let holed = plate.boolean(&punch, rcad_core::BoolOp::Cut).expect("cut");
    let top = (0..holed.face_count())
        .find(|&i| {
            holed.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 2.0).abs() < 1e-6
            })
        })
        .expect("the holed top face");
    let sheet = holed
        .solidcore_develop_face_sheet(top, 0.0, 1.0e-3)
        .expect("develop holed top");
    let area = sheet.area();
    let expected = 200.0 - std::f64::consts::PI * 4.0;
    assert!(
        (area - expected).abs() < 0.03 * expected,
        "holed sheet area {area} vs {expected}"
    );
}
