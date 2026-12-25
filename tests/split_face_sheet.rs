use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn vertical_plane_sheet() -> Body {
    let p = [
        DVec3::new(5.0, 0.0, 0.0),
        DVec3::new(5.0, 10.0, 0.0),
        DVec3::new(5.0, 10.0, 10.0),
        DVec3::new(5.0, 0.0, 10.0),
    ];
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&segments).expect("plane sheet")
}

#[test]
fn a_top_face_splits_by_a_cylinder_wall() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let top = (0..box_body.face_count())
        .find(|&i| {
            box_body
                .solidcore_face_plane(i)
                .is_some_and(|(origin, normal)| normal.z > 0.99 && (origin.z - 10.0).abs() < 1e-6)
        })
        .expect("top face");
    let sheet = vertical_plane_sheet();
    assert_eq!(sheet.face_count(), 1, "the wall is one face");
    let split = box_body
        .solidcore_split_faces_by_sheet(&[top], &sheet)
        .expect("split top face");
    assert_eq!(split.nb_solids(), 1, "the solid stays one solid");
    assert!(split.face_count() > box_body.face_count(), "the top face is split");
    assert!(
        (split.volume() - 1000.0).abs() < 1e-3,
        "volume {} vs 1000",
        split.volume()
    );
}
