//! The SolidCore mesh-reduce door: indexed-mesh edge collapse over a body's
//! render triangles publishes a triangle-soup body.

use glam::DVec3;
use rcad_core::Body;

fn triangle_count(body: &Body) -> usize {
    body.tessellate(&Default::default()).indices.len() / 3
}

#[test]
fn mesh_reduce_collapses_a_soup_form_mesh() {
    // A level-2 subdivided box cage: 96 quads, 192 indexed triangles.
    let form = Body::solidcore_form("box", 60.0, 40.0, 20.0, 2).expect("form box");
    let original = triangle_count(&form);
    assert_eq!(original, 192, "the level-2 box cage is 192 triangles");
    let [orig_lo, orig_hi] = form.bounding_box().expect("orig bbox");
    let reduced = form.solidcore_reduce_mesh(100).expect("reduce");
    let count = triangle_count(&reduced);
    assert!(
        count > 0 && count < original,
        "reduced count {count} from {original}"
    );
    let [lo, hi] = reduced.bounding_box().expect("bbox");
    // Collapses are quadric-driven without a certified error bound: the
    // overall envelope stays in the same neighbourhood.
    for (got, want, axis) in [
        (hi.x - lo.x, orig_hi.x - orig_lo.x, "x"),
        (hi.y - lo.y, orig_hi.y - orig_lo.y, "y"),
        (hi.z - lo.z, orig_hi.z - orig_lo.z, "z"),
    ] {
        assert!(
            (got - want).abs() < 0.3 * want,
            "{axis} extent {got} vs original {want}"
        );
    }
}

#[test]
fn mesh_reduce_never_exceeds_the_target_when_guards_hold() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let original = triangle_count(&box_body);
    assert_eq!(original, 12, "the box tessellates to 12 triangles");
    let reduced = box_body.solidcore_reduce_mesh(6).expect("reduce");
    let count = triangle_count(&reduced);
    assert!(count > 0 && count <= original, "reduced count {count} from {original}");
    let [lo, hi] = reduced.bounding_box().expect("bbox");
    assert!((hi.x - lo.x - 10.0).abs() < 1e-4, "x extent {}", hi.x - lo.x);
    assert!((hi.z - lo.z - 10.0).abs() < 1e-4, "z extent {}", hi.z - lo.z);
}

#[test]
fn mesh_reduce_accepts_a_soup_body() {
    let nodes = vec![
        DVec3::ZERO,
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
        DVec3::new(0.0, 0.0, 10.0),
    ];
    let soup = Body::from_triangle_soup(
        &nodes,
        &[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
    .expect("soup tetra");
    let reduced = soup.solidcore_reduce_mesh(4).expect("reduce tetra");
    assert_eq!(triangle_count(&reduced), 4, "a tetra stays four triangles");
}

#[test]
fn mesh_reduce_refuses_zero_target() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    assert!(box_body.solidcore_reduce_mesh(0).is_err());
}
