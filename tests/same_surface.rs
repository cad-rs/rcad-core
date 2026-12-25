use glam::DVec3;
use rcad_core::direct_edit::imprint_segments_on_face;
use rcad_core::{Body, ProfileSegment};

#[test]
fn a_box_point_classifies_to_its_face_and_grows_alone() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let face = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("the point is on the top face");
    assert!(face < body.face_count());
    let grown = body
        .solidcore_faces_on_one_surface(&[face], &[])
        .expect("grow");
    assert_eq!(grown, vec![face], "no box neighbour continues the top plane");
    assert_eq!(
        body.solidcore_face_at([5.0, 0.0, 4.0], 1e-6).expect("edge point"),
        None,
        "a point on an edge lies on two faces"
    );
    assert_eq!(
        body.solidcore_face_at([50.0, 50.0, 50.0], 1e-6).expect("far point"),
        None
    );
}

#[test]
fn an_imprinted_top_grows_across_its_imprint_edge() {
    let body = Body::solidcore_box(10.0, 6.0, 8.0).expect("box");
    let top = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i)
                .is_some_and(|(origin, normal)| normal.z > 0.99 && (origin.z - 8.0).abs() < 1e-6)
        })
        .expect("the top face");
    let corners = [
        DVec3::new(2.0, 1.0, 8.0),
        DVec3::new(8.0, 1.0, 8.0),
        DVec3::new(8.0, 5.0, 8.0),
        DVec3::new(2.0, 5.0, 8.0),
    ];
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: corners[i],
            p1: corners[(i + 1) % 4],
        })
        .collect();
    let imprinted = imprint_segments_on_face(&body, top, &segments, 1e-6).expect("imprint");
    assert_eq!(imprinted.face_count(), 7);
    let seed = imprinted
        .solidcore_face_at([5.0, 3.0, 8.0], 1e-6)
        .expect("face at")
        .expect("the inner square face");
    let grown = imprinted
        .solidcore_faces_on_one_surface(&[seed], &[])
        .expect("grow");
    assert_eq!(grown.len(), 2, "the inner and outer top faces share one plane: {grown:?}");
    assert_eq!(grown[0], seed);
    assert!(imprinted.solidcore_faces_on_one_surface(&[], &[]).is_err());
    assert!(imprinted.solidcore_faces_on_one_surface(&[9999], &[]).is_err());
}

#[test]
fn same_surface_refuses_bad_inputs_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_face_at([f64::NAN, 0.0, 0.0], 1e-6).is_err());
    assert!(body.solidcore_face_at([0.0, 0.0, 0.0], 0.0).is_err());
    assert!(body.solidcore_faces_on_one_surface(&[0], &[9999]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_face_at([5.0, 3.0, 4.0], 1e-6).is_err());
    assert!(occt.solidcore_faces_on_one_surface(&[0], &[]).is_err());
}
