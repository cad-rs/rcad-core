//! The SolidCore mesh-to-solid door: a triangle-soup form body reconstructs
//! into a SolidCore B-rep solid.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_form_cage_mesh_reconstructs_into_a_solid() {
    let form = Body::solidcore_form("box", 60.0, 40.0, 20.0, 0).expect("form cage box");
    let soup_volume = form.volume();
    assert!((soup_volume - 48000.0).abs() < 1e-6 * 48000.0, "cage volume {soup_volume}");
    let solid = form.solidcore_mesh_to_solid(1.0e-2).expect("mesh to solid");
    assert!(
        rcad_core::solidcore::is_solidcore(&solid),
        "the reconstructed body is a SolidCore B-rep"
    );
    assert!(solid.face_count() > 0, "the solid carries faces");
    let volume = solid.volume();
    assert!(
        (volume - 48000.0).abs() < 0.05 * 48000.0,
        "reconstructed volume {volume} vs cage {soup_volume}"
    );
    let [lo, hi] = solid.bounding_box().expect("bbox");
    assert!((hi.x - lo.x - 60.0).abs() < 1e-2, "x extent {}", hi.x - lo.x);
    assert!((hi.z - lo.z - 20.0).abs() < 1e-2, "z extent {}", hi.z - lo.z);
}

#[test]
fn mesh_to_solid_refuses_bad_inputs() {
    let form = Body::solidcore_form("box", 20.0, 20.0, 20.0, 1).expect("form box");
    assert!(form.solidcore_mesh_to_solid(0.0).is_err());
    assert!(form.solidcore_mesh_to_solid(f64::NAN).is_err());
    let empty = Body::box_solid(1.0, 1.0, 1.0).expect("occt box");
    // OCCT body yields tessellation triangles; a positive tolerance works.
    assert!(empty.solidcore_mesh_to_solid(1.0e-2).is_ok());
    let _ = DVec3::ZERO;
}
