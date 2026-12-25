use glam::DVec3;
use rcad_core::Body;

fn max_curvature(body: &Body, edge: usize, teeth: usize) -> f64 {
    body.solidcore_edge_comb(edge, teeth)
        .expect("edge comb")
        .iter()
        .map(|t| DVec3::from_array(t.curvature).length())
        .fold(0.0f64, f64::max)
}

#[test]
fn a_cylinder_circular_edge_combs_at_one_over_radius() {
    let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let mut best = 0.0f64;
    for edge in 0..cyl.edge_count() {
        if let Ok(teeth) = cyl.solidcore_edge_comb(edge, 8) {
            assert_eq!(teeth.len(), 8, "eight teeth on edge {edge}");
            let k = teeth
                .iter()
                .map(|t| DVec3::from_array(t.curvature).length())
                .fold(0.0f64, f64::max);
            best = best.max(k);
        }
    }
    assert!(
        (best - 0.5).abs() < 0.02,
        "the radius-2 circles curve at 0.5 1/mm, best {best}"
    );
}

#[test]
fn a_box_edges_are_straight_and_bad_inputs_are_refused() {
    let cube = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    for edge in 0..cube.edge_count() {
        assert!(
            max_curvature(&cube, edge, 4) < 1e-9,
            "box edge {edge} is straight"
        );
    }
    assert!(cube.solidcore_edge_comb(0, 1).is_err(), "teeth below 2");
    assert!(cube.solidcore_edge_comb(0, 2001).is_err(), "teeth above 2000");
    assert!(cube.solidcore_edge_comb(9999, 4).is_err(), "edge out of range");
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_edge_comb(0, 4).is_err());
}
