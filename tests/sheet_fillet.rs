use glam::DVec3;
use rcad_core::{Body, ProfileSegment, SeamContinuityTolerances, SheetFilletSection};

fn sheet(points: [DVec3; 4]) -> Body {
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: points[i],
            p1: points[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&segments).expect("sheet")
}

fn corner() -> (Body, Body) {
    let a = sheet([
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ]);
    let b = sheet([
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 10.0),
        DVec3::new(0.0, 0.0, 10.0),
    ]);
    (a, b)
}

#[test]
fn a_round_between_two_sheets_is_a_quarter_cylinder() {
    let (a, b) = corner();
    let (fillet, trimmed) = a
        .solidcore_fillet_sheets(
            &b,
            SheetFilletSection::Radius(5.0),
            true,
            1e-6,
            9,
            SeamContinuityTolerances::default(),
        )
        .expect("fillet sheets");
    assert_eq!(fillet.nb_solids(), 0, "the fillet is a sheet");
    assert_eq!(fillet.face_count(), 1, "one fillet face");
    let expected = std::f64::consts::PI * 5.0 / 2.0 * 10.0;
    assert!(
        (fillet.area() - expected).abs() < 0.1,
        "fillet area {} vs {expected}",
        fillet.area()
    );
    let (ta, tb) = trimmed.expect("trimmed sheets");
    for sheet in [&ta, &tb] {
        assert!((sheet.area() - 50.0).abs() < 0.1, "area {}", sheet.area());
    }
}
