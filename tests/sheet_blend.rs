use glam::DVec3;
use rcad_core::{
    BlendContinuity, Body, PickOutcome, ProfileSegment, SeamContinuityTolerances,
};

fn sheet(x0: f64, x1: f64) -> Body {
    let p = [
        DVec3::new(x0, 0.0, 0.0),
        DVec3::new(x1, 0.0, 0.0),
        DVec3::new(x1, 10.0, 0.0),
        DVec3::new(x0, 10.0, 0.0),
    ];
    let segments: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_boundary_patch(&segments).expect("sheet")
}

fn edge_at(body: &Body, point: [f64; 3]) -> usize {
    match body.solidcore_pick_at(point, 1e-6).expect("pick edge").edge {
        PickOutcome::Hit(index) => index,
        other => panic!("edge pick: {other:?}"),
    }
}

#[test]
fn a_flat_strip_blends_two_facing_edges() {
    let a = sheet(0.0, 10.0);
    let b = sheet(15.0, 25.0);
    let ea = edge_at(&a, [10.0, 5.0, 0.0]);
    let eb = edge_at(&b, [15.0, 5.0, 0.0]);
    let blend = a
        .solidcore_blend_sheet_edges(
            ea,
            &b,
            eb,
            BlendContinuity::G0,
            BlendContinuity::G0,
            9,
            [0.0, 0.0],
            1e-6,
            SeamContinuityTolerances::default(),
        )
        .expect("blend edges");
    assert_eq!(blend.nb_solids(), 0, "blend is a sheet");
    assert_eq!(blend.face_count(), 1, "one blend face");
    assert!((blend.area() - 50.0).abs() < 0.2, "area {}", blend.area());
    let g1 = a
        .solidcore_blend_sheet_edges(
            ea,
            &b,
            eb,
            BlendContinuity::G1,
            BlendContinuity::G1,
            9,
            [0.0, 0.0],
            1e-6,
            SeamContinuityTolerances::default(),
        )
        .expect("tangent blend");
    assert!(g1.area() > 1.0, "tangent blend area {}", g1.area());
}
