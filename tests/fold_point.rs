use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_flat_point_folds_back_onto_the_cylinder_side() {
    let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 10.0).expect("cylinder");
    let mut side = None;
    for face in 0..cyl.face_count() {
        if cyl.solidcore_develop_face(face, 0.0, 1e-3).is_ok() {
            side = Some(face);
            break;
        }
    }
    let side = side.expect("a developable cylinder side face");
    let p = cyl
        .solidcore_fold_point(side, 0.0, 1e-3, [1.0, 5.0], 0.0)
        .expect("fold point");
    let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
    assert!((r - 2.0).abs() < 1e-3, "radius {r} at {p:?}");
    assert!(p[2] >= -1e-3 && p[2] <= 10.0 + 1e-3, "height {}", p[2]);
    let off = cyl
        .solidcore_fold_point(side, 0.0, 1e-3, [1.0, 5.0], 0.25)
        .expect("offset fold point");
    let r_off = (off[0] * off[0] + off[1] * off[1]).sqrt();
    assert!((r_off - 2.25).abs() < 1e-3, "offset radius {r_off}");
    assert!(cyl.solidcore_fold_point(9999, 0.0, 1e-3, [0.0, 0.0], 0.0).is_err());
    assert!(cyl.solidcore_fold_point(side, 0.0, 0.0, [0.0, 0.0], 0.0).is_err());
    assert!(cyl.solidcore_fold_point(side, 0.0, 1e-3, [f64::NAN, 0.0], 0.0).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_fold_point(0, 0.0, 1e-3, [0.0, 0.0], 0.0).is_err());
}
