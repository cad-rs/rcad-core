//! Regression test: cutting a cylinder out of a box must leave a closed
//! manifold solid.

use glam::DVec3;
use rcad_core::brep_graph::BRepGraph;
use rcad_core::{Body, BoolOp};

fn plate_with_hole() -> Body {
    let plate = Body::box_solid(60.0, 40.0, 12.0).expect("plate");
    let drill = Body::cylinder(
        DVec3::new(30.0, 20.0, -5.0),
        DVec3::Z,
        DVec3::X,
        5.0,
        20.0,
    )
    .expect("drill");
    plate.boolean(&drill, BoolOp::Cut).expect("cut")
}

#[test]
fn cylinder_cut_is_manifold() {
    let result = plate_with_hole();
    let graph = BRepGraph::from_body(&result);
    assert!(graph.is_manifold(), "the cut result must be a manifold solid");
    let summary = graph.non_manifold_summary();
    assert!(summary.is_clean(), "non-manifold summary: {summary:?}");
}

#[test]
fn cylinder_cut_geometry_is_correct() {
    let result = plate_with_hole();
    assert_eq!(result.nb_solids(), 1, "one solid");
    let expected = 28_800.0 - std::f64::consts::PI * 25.0 * 12.0;
    let actual = result.volume();
    assert!((actual - expected).abs() < 1e-3, "volume {actual}");
}

#[test]
fn box_fuse_is_clean() {
    let a = Body::box_solid(60.0, 40.0, 12.0).unwrap();
    let b = Body::box_solid(20.0, 20.0, 10.0).unwrap();
    let fused = a.boolean(&b, BoolOp::Union).expect("fuse");
    let graph = BRepGraph::from_body(&fused);
    assert!(graph.is_manifold());
    assert!(graph.non_manifold_summary().is_clean());
}
