use glam::DVec3;
use rcad_core::{Body, ProfileSegment, SurfaceMatchOrder, SurfaceSeamBounds};

/// A flat 10x6 boundary patch in z = h spanning x in [0, 10], y in [0, 6].
fn flat(h: f64) -> Body {
    let p = [
        DVec3::new(0.0, 0.0, h),
        DVec3::new(10.0, 0.0, h),
        DVec3::new(10.0, 6.0, h),
        DVec3::new(0.0, 6.0, h),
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
fn a_sheet_edge_matches_a_neighbour_sheet_edge() {
    let a = flat(0.0);
    let b = flat(1.0);
    let mut matched = None;
    for edge in 0..4 {
        if let Ok((body, seam)) = a.solidcore_match_surface_edge(
            edge,
            &b,
            edge,
            SurfaceMatchOrder::G0,
            2,
            0.5,
            held(),
        ) {
            matched = Some((edge, body, seam));
            break;
        }
    }
    let (edge, body, seam) = matched.expect("an edge matches the parallel sheet edge");
    assert_eq!(edge, 0, "the first record edge matches its neighbour");
    assert!(seam.gap <= 1e-9, "edge {edge} gap {}", seam.gap);
    assert_eq!(body.face_count(), 1, "still one face");
    assert_eq!(body.nb_solids(), 0, "still a sheet");
    assert!(body.area() > 1.0, "area {}", body.area());
}

#[test]
fn a_bad_edge_match_is_refused() {
    let a = flat(0.0);
    let b = flat(1.0);
    assert!(a
        .solidcore_match_surface_edge(
            99,
            &b,
            0,
            SurfaceMatchOrder::G0,
            1,
            0.5,
            held(),
        )
        .is_err());
    assert!(a
        .solidcore_match_surface_edge(
            0,
            &b,
            0,
            SurfaceMatchOrder::G1,
            1,
            0.5,
            held(),
        )
        .is_err());
    assert!(a
        .solidcore_match_surface_edge(
            0,
            &b,
            0,
            SurfaceMatchOrder::G0,
            1,
            0.5,
            SurfaceSeamBounds {
                gap: -1.0,
                ..held()
            },
        )
        .is_err());
}
