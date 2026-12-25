use glam::DVec3;
use rcad_core::direct_edit::cell_grid_on;
use rcad_core::Body;

fn top_face(body: &Body) -> usize {
    (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - 4.0).abs() < 1e-6
            })
        })
        .expect("top face")
}

#[test]
fn a_2x2_cell_grid_adds_cross_ribs_on_the_box_top() {
    let body = Body::solidcore_box_at(DVec3::ZERO, 10.0, 6.0, 4.0).expect("box");
    let top = top_face(&body);
    let out = cell_grid_on(&body, top, 2, 2, 1.0, 2.0).expect("cell grid");
    // vertical rib 1 x 6 x 2 = 12, horizontal 10 x 1 x 2 = 20, minus overlap 1x1x2 = 2.
    let expected = 240.0 + 30.0;
    assert!(
        (out.volume() - expected).abs() < 0.02 * expected,
        "cell grid volume {} vs {expected}",
        out.volume()
    );
    let [_, hi] = out.bounding_box().expect("bbox");
    assert!((hi.z - 6.0).abs() < 1e-3, "ribs rise to z = 6: max z {}", hi.z);
    assert!(out.face_count() > 6, "ribs add faces");
    assert!(cell_grid_on(&body, top, 1, 1, 1.0, 2.0).is_err());
    assert!(cell_grid_on(&body, top, 2, 2, 0.0, 2.0).is_err());
    assert!(cell_grid_on(&body, top, 2, 2, 1.0, 0.0).is_err());
    assert!(cell_grid_on(&body, top, 2, 2, 6.0, 2.0).is_err());
    let side = (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.x > 0.99 && (origin.x - 10.0).abs() < 1e-6
            })
        })
        .expect("side face");
    let side_grid = cell_grid_on(&body, side, 2, 2, 1.0, 2.0).expect("side cell grid");
    assert!(side_grid.volume() > 240.0 + 1.0);
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(cell_grid_on(&occt, 0, 2, 2, 1.0, 2.0).is_err());
}
