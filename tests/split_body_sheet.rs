use glam::{DAffine3, DVec3};
use rcad_core::Body;

#[test]
fn a_sheet_inside_a_box_splits_it_into_two_halves() {
    let plate = Body::solidcore_box_at(DVec3::ZERO, 10.0, 6.0, 4.0).expect("box");
    let top = (0..plate.face_count())
        .find(|&i| {
            plate.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("top face");
    let flat = plate.solidcore_develop_face_sheet(top, 0.0, 1e-3).expect("sheet");
    let sheet = flat
        .transformed(DAffine3::from_translation(DVec3::new(0.0, 0.0, 2.0)))
        .expect("move sheet");
    let (behind, front) = plate
        .solidcore_split_body_by_sheet(&sheet, 0)
        .expect("split")
        .expect("the sheet divides the box");
    assert!((behind.volume() - 120.0).abs() < 0.01, "behind {}", behind.volume());
    assert!((front.volume() - 120.0).abs() < 0.01, "front {}", front.volume());
    assert_eq!(behind.face_count(), 6);
    assert_eq!(front.face_count(), 6);
    let outside = flat
        .transformed(DAffine3::from_translation(DVec3::new(0.0, 0.0, 10.0)))
        .expect("move outside");
    assert!(
        plate.solidcore_split_body_by_sheet(&outside, 0).expect("split outside").is_none(),
        "an outside sheet does not divide the box"
    );
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_split_body_by_sheet(&sheet, 0).is_err());
    assert!(plate.solidcore_split_body_by_sheet(&sheet, 99).is_err());
}
