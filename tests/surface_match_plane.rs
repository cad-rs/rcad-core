use glam::DVec3;
use rcad_core::{Body, ProfileSegment, SurfaceMatchOrder, SurfaceSeamBounds};

/// A flat 10x10 patch spanning x in [0, 10], y in [2, 12] at z = 0: its
/// y = 2 edge sits off the mirror plane y = 0.
fn offset_patch() -> Body {
    let p = [
        DVec3::new(0.0, 2.0, 0.0),
        DVec3::new(10.0, 2.0, 0.0),
        DVec3::new(10.0, 12.0, 0.0),
        DVec3::new(0.0, 12.0, 0.0),
    ];
    let rect: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&rect).expect("boundary patch")
}

fn held() -> SurfaceSeamBounds {
    SurfaceSeamBounds {
        gap: 1e-9,
        angle: 1e-9,
        curvature: 1e-9,
    }
}

#[test]
fn a_sheet_edge_matches_its_mirror_plane() {
    let patch = offset_patch();
    assert_eq!(patch.face_count(), 1);
    let mut matched = None;
    for edge in 0..4 {
        if let Ok((body, seam)) = patch.solidcore_match_surface_plane(
            edge,
            DVec3::ZERO,
            DVec3::Y,
            SurfaceMatchOrder::G1,
            2,
            0.5,
            held(),
        ) {
            matched = Some((edge, body, seam));
            break;
        }
    }
    let (edge, body, seam) = matched.expect("some edge matches the plane");
    assert_eq!(edge, 1, "the bottom boundary is record edge 1");
    assert!(seam.gap <= 1e-9, "edge {edge} gap {}", seam.gap);
    assert!(seam.angle <= 1e-9, "edge {edge} angle {}", seam.angle);
    assert_eq!(body.face_count(), 1, "still one face");
    assert_eq!(body.nb_solids(), 0, "still a sheet");
    assert!(body.area() > 1.0, "area {}", body.area());
}

#[test]
fn a_bad_plane_match_is_refused() {
    let patch = offset_patch();
    assert!(patch
        .solidcore_match_surface_plane(
            0,
            DVec3::ZERO,
            DVec3::ZERO,
            SurfaceMatchOrder::G1,
            2,
            0.5,
            held(),
        )
        .is_err());
    assert!(patch
        .solidcore_match_surface_plane(
            0,
            DVec3::ZERO,
            DVec3::Y,
            SurfaceMatchOrder::G1,
            0,
            0.5,
            held(),
        )
        .is_err());
    assert!(patch
        .solidcore_match_surface_plane(
            0,
            DVec3::ZERO,
            DVec3::Y,
            SurfaceMatchOrder::G1,
            2,
            0.5,
            SurfaceSeamBounds {
                gap: -1.0,
                ..held()
            },
        )
        .is_err());
}
