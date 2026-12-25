//! The neutral display-tessellation door: every backend answers a
//! tessellatable display mesh for the scene feed.

use glam::DVec3;
use rcad_core::Body;

fn extents(tess: &rcad_mesh::display::Tessellation) -> [f32; 3] {
    let mut min = [f32::MAX; 3];
    let mut max = [f32::MIN; 3];
    for node in &tess.nodes {
        for k in 0..3 {
            min[k] = min[k].min(node[k]);
            max[k] = max[k].max(node[k]);
        }
    }
    [max[0] - min[0], max[1] - min[1], max[2] - min[2]]
}

#[test]
fn a_solidcore_body_tessellates() {
    let body = Body::solidcore_box(10.0, 6.0, 2.0).expect("solidcore box");
    let tess = body.tessellate(&rcad_mesh::display::TessellationOptions::default());
    assert_eq!(tess.indices.len(), 36, "the box's 12 triangles");
    let e = extents(&tess);
    for (got, want) in e.iter().zip([10.0_f32, 6.0, 2.0]) {
        assert!((got - want).abs() < 1e-4, "extents {e:?}");
    }
}

#[test]
fn a_triangle_soup_body_tessellates() {
    let nodes = vec![
        DVec3::ZERO,
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(0.0, 6.0, 0.0),
        DVec3::new(0.0, 0.0, 2.0),
    ];
    let soup = Body::from_triangle_soup(
        &nodes,
        &[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
    .expect("soup tetra");
    let tess = soup.tessellate(&rcad_mesh::display::TessellationOptions::default());
    assert_eq!(tess.indices.len(), 12, "the four tetra triangles");
    let e = extents(&tess);
    for (got, want) in e.iter().zip([10.0_f32, 6.0, 2.0]) {
        assert!((got - want).abs() < 1e-4, "extents {e:?}");
    }
}

#[test]
fn an_occt_body_tessellates() {
    let body = Body::box_solid(10.0, 6.0, 2.0).expect("occt box");
    let tess = body.tessellate(&rcad_mesh::display::TessellationOptions::default());
    assert!(!tess.indices.is_empty());
}
