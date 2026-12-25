use rcad_core::Body;

#[test]
fn a_box_top_and_bottom_face_each_other_across_four_mm() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("top");
    let bottom = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z.abs() > 0.99 && origin.z.abs() < 1e-6
            })
        })
        .expect("bottom");
    let found = body
        .solidcore_facing_planes(top, bottom)
        .expect("facing planes")
        .expect("top and bottom face each other");
    assert!((found.thickness - 4.0).abs() < 1e-6, "thickness {}", found.thickness);
    assert!((found.mid_point[2] - 2.0).abs() < 1e-6, "mid point {:?}", found.mid_point);
    let side = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.x > 0.99 && (origin.x - 10.0).abs() < 1e-6
            })
        })
        .expect("side");
    assert!(
        body.solidcore_facing_planes(top, side).expect("adjacent").is_none(),
        "adjacent faces do not face each other"
    );
    assert!(body.solidcore_facing_planes(top, top).is_err());
    assert!(body.solidcore_facing_planes(top, 9999).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_facing_planes(0, 1).is_err());
}
