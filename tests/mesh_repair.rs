//! The SolidCore mesh-repair door: a damaged tetra soup closes back up.

use glam::DVec3;
use rcad_core::Body;

fn tetra_nodes() -> Vec<DVec3> {
    vec![
        DVec3::ZERO,
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(0.0, 6.0, 0.0),
        DVec3::new(0.0, 0.0, 2.0),
    ]
}

// Outward-wound closed tetra (volume 20).
const TETRA: [[u32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

fn triangle_count(body: &Body) -> usize {
    body.tessellate(&Default::default()).indices.len() / 3
}

#[test]
fn a_missing_facet_is_filled_back_into_a_closed_tetra() {
    let nodes = tetra_nodes();
    let open = Body::from_triangle_soup(&nodes, &TETRA[..3]).expect("open tetra soup");
    let repaired = open.solidcore_repair_mesh().expect("mesh repair");
    assert_eq!(triangle_count(&repaired), 4, "the hole is filled back");
    let volume = repaired.volume();
    assert!((volume - 20.0).abs() < 1e-3, "repaired tetra volume {volume}");
}

#[test]
fn a_flipped_facet_is_reoriented() {
    let nodes = tetra_nodes();
    let flipped = [
        [0, 1, 2],
        [0, 1, 3],
        [0, 3, 2],
        [1, 2, 3],
    ];
    let soup = Body::from_triangle_soup(&nodes, &flipped).expect("flipped soup");
    let repaired = soup.solidcore_repair_mesh().expect("mesh repair");
    let volume = repaired.volume();
    assert!((volume - 20.0).abs() < 1e-3, "reoriented tetra volume {volume}");
}

#[test]
fn a_clean_tetra_stays_a_tetra() {
    let nodes = tetra_nodes();
    let closed = Body::from_triangle_soup(&nodes, &TETRA).expect("tetra");
    let repaired = closed.solidcore_repair_mesh().expect("mesh repair");
    assert_eq!(triangle_count(&repaired), 4, "the clean tetra stays closed");
    assert!((repaired.volume() - 20.0).abs() < 1e-3, "volume {}", repaired.volume());
}
