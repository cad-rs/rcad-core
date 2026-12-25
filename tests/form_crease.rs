//! Form cage edits: edge creases and control-point moves (SolidCore arm).

use glam::DVec3;
use rcad_core::Body;

/// The box cage's 12 edge midpoints (40 × 30 × 20, centred at the origin).
fn box_edge_midpoints() -> Vec<DVec3> {
    let (hx, hy, hz) = (20.0, 15.0, 10.0);
    let mut midpoints = Vec::new();
    for &z in &[-hz, hz] {
        for &y in &[-hy, hy] {
            midpoints.push(DVec3::new(0.0, y, z));
        }
    }
    for &z in &[-hz, hz] {
        for &x in &[-hx, hx] {
            midpoints.push(DVec3::new(x, 0.0, z));
        }
    }
    for &x in &[-hx, hx] {
        for &y in &[-hy, hy] {
            midpoints.push(DVec3::new(x, y, 0.0));
        }
    }
    midpoints
}

#[test]
fn creasing_every_cage_edge_keeps_more_of_the_box_than_a_smooth_subdivision() {
    let smooth = Body::solidcore_form_path("box", 40.0, 30.0, 20.0, 3, &[])
        .expect("smooth form");
    let creases: Vec<(DVec3, f64)> = box_edge_midpoints()
        .into_iter()
        .map(|mid| (mid, 10.0))
        .collect();
    let creased = Body::solidcore_form_path_creased(
        "box",
        40.0,
        30.0,
        20.0,
        3,
        &[],
        &creases,
        1.0e-6,
    )
    .expect("creased form");

    assert!(
        creased.volume() > smooth.volume(),
        "creased {} should exceed smooth {}",
        creased.volume(),
        smooth.volume()
    );
    // A fully creased cage keeps the authored silhouette much closer to the
    // 24 000 mm³ box than the smooth limit surface.
    let box_volume = 40.0 * 30.0 * 20.0;
    assert!(
        creased.volume() > 0.8 * box_volume,
        "creased volume {} should stay near the authored box {box_volume}",
        creased.volume()
    );
}

#[test]
fn moving_a_cage_control_grows_the_subdivided_body() {
    let smooth = Body::solidcore_form_path("box", 40.0, 30.0, 20.0, 2, &[])
        .expect("smooth form");
    let moved = Body::solidcore_form_path_control_moved(
        "box",
        40.0,
        30.0,
        20.0,
        2,
        &[],
        &[(DVec3::new(20.0, 15.0, 10.0), DVec3::new(6.0, 0.0, 0.0))],
        1.0e-6,
    )
    .expect("moved form");

    let smooth_max = smooth.bounding_box().expect("smooth bounds")[1];
    let moved_max = moved.bounding_box().expect("moved bounds")[1];
    assert!(
        moved_max.x > smooth_max.x + 1.0,
        "moved max x {} should exceed smooth max x {}",
        moved_max.x,
        smooth_max.x
    );
    assert!(
        moved.volume() > smooth.volume(),
        "moved {} should exceed smooth {}",
        moved.volume(),
        smooth.volume()
    );
}

#[test]
fn crease_and_control_move_reject_bad_authors() {    // Sharpness outside 0..=10.
    assert!(
        Body::solidcore_form_path_creased(
            "box",
            40.0,
            30.0,
            20.0,
            1,
            &[],
            &[(DVec3::new(0.0, 15.0, 10.0), 11.0)],
            1.0e-6,
        )
        .is_err()
    );
    // No cage edge near the authored midpoint.
    assert!(
        Body::solidcore_form_path_creased(
            "box",
            40.0,
            30.0,
            20.0,
            1,
            &[],
            &[(DVec3::new(0.0, 0.0, 999.0), 10.0)],
            1.0e-6,
        )
        .is_err()
    );
    // Zero move vector.
    assert!(
        Body::solidcore_form_path_control_moved(
            "box",
            40.0,
            30.0,
            20.0,
            1,
            &[],
            &[(DVec3::new(20.0, 15.0, 10.0), DVec3::ZERO)],
            1.0e-6,
        )
        .is_err()
    );
    // No cage control near the authored point.
    assert!(
        Body::solidcore_form_path_control_moved(
            "box",
            40.0,
            30.0,
            20.0,
            1,
            &[],
            &[(DVec3::new(999.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0))],
            1.0e-6,
        )
        .is_err()
    );
}

#[test]
fn mirroring_the_form_cage_reflects_the_limit_surface_about_the_plane() {
    let original = Body::solidcore_form_path("box", 40.0, 30.0, 20.0, 2, &[])
        .expect("original form");
    let mirrored = Body::solidcore_form_path_mirrored(
        "box",
        40.0,
        30.0,
        20.0,
        2,
        &[],
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::X,
    )
    .expect("mirrored form");

    let original_bounds = original.bounding_box().expect("original bounds");
    let mirrored_bounds = mirrored.bounding_box().expect("mirrored bounds");
    assert!(
        (original_bounds[0].x + mirrored_bounds[1].x - 20.0).abs() < 1.0e-6,
        "mirror symmetry about x = 10: {} + {}",
        original_bounds[0].x,
        mirrored_bounds[1].x
    );
    assert!(
        (original_bounds[1].x + mirrored_bounds[0].x - 20.0).abs() < 1.0e-6,
        "mirror symmetry about x = 10: {} + {}",
        original_bounds[1].x,
        mirrored_bounds[0].x
    );
    assert!(
        (mirrored.volume() - original.volume()).abs() < 1.0e-6,
        "mirroring preserves volume: {} vs {}",
        mirrored.volume(),
        original.volume()
    );

    assert!(
        Body::solidcore_form_path_mirrored(
            "box",
            40.0,
            30.0,
            20.0,
            1,
            &[],
            DVec3::ZERO,
            DVec3::ZERO,
        )
        .is_err()
    );
}
