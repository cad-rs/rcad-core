use rcad_core::Body;

#[test]
fn a_box_face_net_lists_rows_times_cols_points() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("the top face");
    let summary = body.solidcore_face_net(top).expect("face net summary");
    let points = body.solidcore_face_net_points(top).expect("face net points");
    assert_eq!(points.len(), summary.rows * summary.cols);
    assert!(!points.is_empty(), "the net has points");
    assert!(points.iter().flatten().all(|v| v.is_finite()), "{points:?}");
    assert_eq!(body.solidcore_face_net_points(9999).is_err(), true);
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_net_points(0).is_err());
}
