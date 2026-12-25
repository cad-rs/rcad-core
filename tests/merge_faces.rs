use glam::DVec3;
use rcad_core::direct_edit::imprint_segments_on_face;
use rcad_core::{Body, ProfileSegment};

fn top_face(body: &Body) -> usize {
    (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(_origin, normal)| normal.z > 0.99)
        })
        .expect("the top face")
}

#[test]
fn merging_an_imprinted_box_top_restores_the_six_face_box() {
    let body = Body::solidcore_box(10.0, 6.0, 8.0).expect("box");
    let top = top_face(&body);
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
    assert_eq!(imprinted.face_count(), 7, "the imprint splits the top face");
    let merged = imprinted.solidcore_merge_faces(&[]).expect("merge faces");
    assert_eq!(merged.face_count(), 6, "the split top merges back to one face");
    assert!((merged.volume() - 480.0).abs() < 1e-3, "volume {}", merged.volume());
}

#[test]
fn merge_faces_refuses_bad_inputs_and_occt() {
    let a = Body::solidcore_box_at(DVec3::ZERO, 2.0, 2.0, 2.0).expect("box");
    let err = a.solidcore_merge_faces(&[9999]).unwrap_err();
    assert!(
        format!("{err}").contains("merge faces"),
        "unexpected error: {err}"
    );
    let occt = Body::box_solid(2.0, 2.0, 2.0).expect("occt box");
    assert!(occt.solidcore_merge_faces(&[]).is_err());
}
