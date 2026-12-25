use rcad_core::{Body, EdgeEndSummary};

#[test]
fn an_edge_pick_reports_its_ending_face_or_edge_state() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("top face");
    let center = body
        .solidcore_edge_end([5.0, 3.0, 4.0], [0.0, 0.0, 1.0], 0.1)
        .expect("center pick");
    assert_eq!(center, EdgeEndSummary::NotEdge);
    let on_edge = body
        .solidcore_edge_end([5.0, 0.0, 4.0], [0.0, 0.0, 1.0], 0.1)
        .expect("edge pick");
    assert_eq!(on_edge, EdgeEndSummary::Face(top));
    let far = body
        .solidcore_edge_end([5.0, 3.0, 20.0], [0.0, 0.0, 1.0], 0.1)
        .expect("far pick");
    assert_eq!(far, EdgeEndSummary::NotEdge);
    assert!(body.solidcore_edge_end([f64::NAN, 0.0, 0.0], [0.0, 0.0, 1.0], 0.1).is_err());
    assert!(body.solidcore_edge_end([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.1).is_err());
    assert!(body.solidcore_edge_end([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_edge_end([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.1).is_err());
}
