use rcad_core::Body;

#[test]
fn a_downward_ray_through_a_box_hits_top_and_bottom() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let hits = body
        .solidcore_ray_hits([5.0, 3.0, 10.0], [0.0, 0.0, -1.0])
        .expect("ray hits");
    assert_eq!(hits.len(), 2, "top and bottom: {hits:?}");
    let mut sorted = hits.clone();
    sorted.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    assert!((sorted[0].distance - 6.0).abs() < 1e-6, "top at z=4: {sorted:?}");
    assert!((sorted[0].point[2] - 4.0).abs() < 1e-6, "{sorted:?}");
    assert!((sorted[1].distance - 10.0).abs() < 1e-6, "bottom at z=0: {sorted:?}");
    assert!((sorted[1].point[2]).abs() < 1e-6, "{sorted:?}");
    assert!(sorted[0].face.is_some() && sorted[1].face.is_some());
    assert_ne!(sorted[0].face, sorted[1].face);
    let miss = body
        .solidcore_ray_hits([50.0, 50.0, 50.0], [0.0, 0.0, -1.0])
        .expect("miss");
    assert!(miss.is_empty(), "a ray beside the box misses: {miss:?}");
}

#[test]
fn ray_hits_refuses_bad_inputs_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_ray_hits([f64::NAN, 0.0, 0.0], [0.0, 0.0, -1.0]).is_err());
    assert!(body.solidcore_ray_hits([0.0, 0.0, 10.0], [0.0, 0.0, 0.0]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_ray_hits([5.0, 3.0, 10.0], [0.0, 0.0, -1.0]).is_err());
}
