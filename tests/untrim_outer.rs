use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn rect_sheet(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Body {
    let p = [
        DVec3::new(x0, y0, z),
        DVec3::new(x1, y0, z),
        DVec3::new(x1, y1, z),
        DVec3::new(x0, y1, z),
    ];
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&segments).expect("sheet")
}

fn vertical_sheet(x: f64) -> Body {
    let p = [
        DVec3::new(x, 0.0, 0.0),
        DVec3::new(x, 10.0, 0.0),
        DVec3::new(x, 10.0, 10.0),
        DVec3::new(x, 0.0, 10.0),
    ];
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&segments).expect("vertical sheet")
}

#[test]
fn an_untrimmed_outer_restores_the_whole_sheet() {
    let sheet = rect_sheet(0.0, 0.0, 10.0, 10.0, 0.0);
    let cutter = vertical_sheet(5.0);
    let half = sheet
        .solidcore_trim_sheet_by_sheet(&cutter, &[DVec3::new(2.0, 5.0, 0.0)])
        .expect("trim half");
    assert!((half.area() - 50.0).abs() < 1e-6, "half area {}", half.area());
    let full = half.solidcore_untrim_outer(0).expect("untrim outer");
    assert_eq!(full.face_count(), 1, "one face");
    assert_eq!(full.nb_solids(), 0, "still a sheet");
    assert!((full.area() - 100.0).abs() < 1e-6, "area {}", full.area());
    assert!(half.solidcore_untrim_outer(99).is_err());
}
