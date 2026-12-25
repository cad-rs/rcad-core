use glam::DVec3;
use rcad_core::Body;

#[test]
fn probing_a_box_top_gives_its_normal_and_zero_curvature() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let top = body
        .solidcore_face_at([5.0, 3.0, 4.0], 1e-6)
        .expect("face at")
        .expect("the top face");
    let probe = body
        .solidcore_surface_probe(top, [5.0, 3.0, 4.0], 1e-6)
        .expect("surface probe");
    assert!(probe.planar, "{probe:?}");
    assert!(probe.lies_on_face, "{probe:?}");
    assert_eq!(probe.within_outline, Some(true), "{probe:?}");
    let n = DVec3::from_array(probe.outward_normal.expect("normal"));
    assert!(n.normalize().distance(DVec3::Z) < 1e-6, "normal {n:?}");
    let (k1, k2) = probe.curvatures.expect("curvatures");
    assert!(k1.abs() < 1e-9 && k2.abs() < 1e-9, "plane curvature {k1}, {k2}");
    let off = body
        .solidcore_surface_probe(top, [5.0, 3.0, 5.0], 0.01)
        .expect("off-face probe");
    assert!(!off.lies_on_face, "{off:?}");
    assert!(off.outward_normal.is_none(), "{off:?}");
}

#[test]
fn probing_a_cylinder_side_reads_one_over_radius() {
    let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let p = [2.0f64 * 0.70710678, 2.0 * 0.70710678, 5.0];
    let side = cyl
        .solidcore_face_at(p, 1e-6)
        .expect("face at")
        .expect("the cylindrical side face");
    let probe = cyl.solidcore_surface_probe(side, p, 1e-6).expect("probe");
    assert!(!probe.planar, "{probe:?}");
    assert!(probe.lies_on_face, "{probe:?}");
    let (k1, k2) = probe.curvatures.expect("curvatures");
    assert!((k1 - 0.5).abs() < 1e-3, "convex curvature {k1}");
    assert!(k2.abs() < 1e-3, "axial curvature {k2}");
    let n = DVec3::from_array(probe.outward_normal.expect("normal")).normalize();
    let radial = DVec3::new(p[0], p[1], 0.0).normalize();
    assert!(n.distance(radial) < 1e-3, "outward normal {n:?} vs {radial:?}");
    assert!(cyl.solidcore_surface_probe(9999, p, 1e-6).is_err());
}

#[test]
fn surface_probe_refuses_bad_inputs_and_occt() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    assert!(body.solidcore_surface_probe(0, [f64::NAN, 0.0, 0.0], 1e-6).is_err());
    assert!(body.solidcore_surface_probe(0, [0.0, 0.0, 0.0], 0.0).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_surface_probe(0, [5.0, 3.0, 4.0], 1e-6).is_err());
}
