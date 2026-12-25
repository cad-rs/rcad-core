use glam::DVec3;
use rcad_core::{Body, LoftEndHandle};

fn sections() -> Vec<Vec<DVec3>> {
    let base = vec![
        DVec3::new(-5.0, -5.0, 0.0),
        DVec3::new(5.0, -5.0, 0.0),
        DVec3::new(5.0, 5.0, 0.0),
        DVec3::new(-5.0, 5.0, 0.0),
    ];
    let top = vec![
        DVec3::new(-3.0, -3.0, 10.0),
        DVec3::new(3.0, -3.0, 10.0),
        DVec3::new(3.0, 3.0, 10.0),
        DVec3::new(-3.0, 3.0, 10.0),
    ];
    vec![base, top]
}

#[test]
fn loft_handles_shape_the_solid_ends() {
    let rings = sections();
    let square_one = Body::solidcore_loft_with_handles(
        &rings,
        true,
        [
            LoftEndHandle::Square {
                weight: 1.0,
                order: 1,
            },
            LoftEndHandle::Square {
                weight: 1.0,
                order: 1,
            },
        ],
    )
    .expect("square both ends");
    let square_heavy = Body::solidcore_loft_with_handles(
        &rings,
        true,
        [
            LoftEndHandle::Square {
                weight: 4.0,
                order: 1,
            },
            LoftEndHandle::Square {
                weight: 4.0,
                order: 1,
            },
        ],
    )
    .expect("heavy square ends");
    let drafted = Body::solidcore_loft_with_handles(
        &rings,
        true,
        [
            LoftEndHandle::Drafted {
                angle_deg: 12.0,
                weight: 1.0,
                order: 1,
            },
            LoftEndHandle::Free,
        ],
    )
    .expect("drafted start");
    for (name, body) in [
        ("square_one", &square_one),
        ("square_heavy", &square_heavy),
        ("drafted", &drafted),
    ] {
        assert_eq!(body.nb_solids(), 1, "{name} is one solid");
        let v = body.volume();
        assert!(v.is_finite() && v > 100.0, "{name} volume {v}");
    }
    let v = square_one.volume();
    let heavy = square_heavy.volume();
    let draft = drafted.volume();
    assert!(
        (heavy - v).abs() > 1.0,
        "handle weight changes the shape: {heavy} vs {v}"
    );
    assert!(
        (draft - v).abs() > 1.0,
        "drafted handle changes the shape: {draft} vs {v}"
    );
}

#[test]
fn loft_handles_build_an_open_sheet_and_refuse_bad_ends() {
    let rings = sections();
    let sheet = Body::solidcore_loft_with_handles(
        &rings,
        false,
        [
            LoftEndHandle::Square {
                weight: 2.0,
                order: 2,
            },
            LoftEndHandle::Free,
        ],
    )
    .expect("open sheet");
    assert_eq!(sheet.nb_solids(), 0, "an open sheet has no solid");
    assert!(sheet.face_count() >= 1, "the sheet carries faces");
    assert!(sheet.area() > 100.0, "area {}", sheet.area());

    assert!(Body::solidcore_loft_with_handles(
        &rings,
        true,
        [LoftEndHandle::Free, LoftEndHandle::Free],
    )
    .is_err());
    assert!(Body::solidcore_loft_with_handles(
        &rings,
        true,
        [
            LoftEndHandle::Square {
                weight: 0.0,
                order: 1,
            },
            LoftEndHandle::Free,
        ],
    )
    .is_err());
    assert!(Body::solidcore_loft_with_handles(
        &rings,
        true,
        [
            LoftEndHandle::Square {
                weight: 1.0,
                order: 4,
            },
            LoftEndHandle::Free,
        ],
    )
    .is_err());
    assert!(Body::solidcore_loft_with_handles(
        &rings[..1],
        true,
        [
            LoftEndHandle::Square {
                weight: 1.0,
                order: 1,
            },
            LoftEndHandle::Free,
        ],
    )
    .is_err());
}
