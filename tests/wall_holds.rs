use rcad_core::Body;

fn face_at(body: &Body, p: [f64; 3]) -> usize {
    body.solidcore_face_at(p, 1e-4)
        .expect("face at")
        .unwrap_or_else(|| panic!("no face at {p:?}"))
}

#[test]
fn box_points_inside_and_outside_the_thickness_wall() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = face_at(&body, [5.0, 3.0, 4.0]);
    let bottom = face_at(&body, [5.0, 3.0, 0.0]);
    assert!(
        body.solidcore_points_in_wall([top, bottom], 4.0, 0.01, &[[5.0, 3.0, 2.0]])
            .expect("holds"),
        "the mid-plane point lies inside the 4 mm wall"
    );
    assert!(
        !body
            .solidcore_points_in_wall([top, bottom], 4.0, 0.01, &[[5.0, 3.0, 5.0]])
            .expect("holds"),
        "a point 1 mm above the top face is outside"
    );
    assert!(
        !body
            .solidcore_points_in_wall(
                [top, bottom],
                4.0,
                0.01,
                &[[5.0, 3.0, 2.0], [5.0, 3.0, 5.0]]
            )
            .expect("holds"),
        "all points must lie inside"
    );
    assert!(body.solidcore_points_in_wall([top, bottom], 0.0, 0.01, &[[5.0, 3.0, 2.0]]).is_err());
    assert!(body.solidcore_points_in_wall([top, bottom], 4.0, 0.0, &[[5.0, 3.0, 2.0]]).is_err());
    assert!(body.solidcore_points_in_wall([top, 9999], 4.0, 0.01, &[[5.0, 3.0, 2.0]]).is_err());
    assert!(body.solidcore_points_in_wall([top, bottom], 4.0, 0.01, &[[f64::NAN, 0.0, 0.0]]).is_err());
    assert!(body.solidcore_points_in_wall([top, bottom], 4.0, 0.01, &[]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_points_in_wall([0, 1], 4.0, 0.01, &[[5.0, 3.0, 2.0]]).is_err());
}
