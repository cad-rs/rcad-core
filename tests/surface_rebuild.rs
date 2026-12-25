use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn rectangle_patch() -> Body {
    let p = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    let rect: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&rect).expect("boundary patch")
}

#[test]
fn a_planar_boundary_patch_rebuilds_cleanly() {
    let patch = rectangle_patch();
    assert_eq!(patch.face_count(), 1);
    let (rebuilt, bound) = patch
        .solidcore_rebuild_surface_sheet(3, 3, 2, 2, 1e-6)
        .expect("surface rebuild");
    assert!(bound <= 1e-6, "certified bound {bound}");
    assert_eq!(rebuilt.face_count(), 1, "still one face");
    assert_eq!(rebuilt.nb_solids(), 0, "still a sheet");
    assert!(
        (rebuilt.area() - 100.0).abs() < 0.1,
        "area {} vs 100",
        rebuilt.area()
    );
    let toggled = patch
        .solidcore_rebuild_surface_sheet(2, 2, 1, 1, 1e-6)
        .expect("lower degree rebuild");
    assert!((toggled.0.area() - 100.0).abs() < 0.1);
    assert!(patch.solidcore_rebuild_surface_sheet(3, 3, 2, 2, -1.0).is_err());
    assert!(patch.solidcore_rebuild_surface_sheet(0, 3, 2, 2, 1e-6).is_err());
}

#[test]
fn a_rebuild_on_a_multi_face_body_is_refused() {
    let solid = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    assert!(solid.solidcore_rebuild_surface_sheet(3, 3, 2, 2, 1e-6).is_err());
}
