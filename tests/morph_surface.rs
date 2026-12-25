//! The SolidCore surface-to-surface morph door: mapping the target box's top
//! face onto a lifted control box's top face translates the box along +Z.

use glam::DVec3;
use rcad_core::Body;

fn top_face_at(body: &Body, z: f64) -> usize {
    (0..body.face_count())
        .find(|&i| {
            body.solidcore_face_plane(i).is_some_and(|(origin, normal)| {
                normal.z > 0.99 && (origin.z - z).abs() < 1e-6
            })
        })
        .expect("a +Z face at the requested height")
}

#[test]
fn morph_by_surface_lifts_the_box_onto_the_control_face() {
    let target = Body::solidcore_box(10.0, 10.0, 10.0).expect("target");
    let control = Body::solidcore_box_at(DVec3::new(0.0, 0.0, 10.0), 10.0, 10.0, 10.0)
        .expect("control");
    let base = top_face_at(&target, 10.0);
    let control_face = top_face_at(&control, 20.0);
    let morphed = target
        .solidcore_morph_by_surface(base, &control, control_face, 1.0)
        .expect("morph");
    let [lo, hi] = morphed.bounding_box().expect("bbox");
    assert!((lo.z - 10.0).abs() < 1e-4, "min z {}", lo.z);
    assert!((hi.z - 20.0).abs() < 1e-4, "max z {}", hi.z);
    assert!((hi.x - lo.x - 10.0).abs() < 1e-4, "x extent {}", hi.x - lo.x);
    assert!((hi.y - lo.y - 10.0).abs() < 1e-4, "y extent {}", hi.y - lo.y);
    let volume = morphed.volume();
    assert!((volume - 1000.0).abs() < 1e-3, "translated volume {volume}");
}

#[test]
fn morph_zero_scale_is_the_identity() {
    let target = Body::solidcore_box(10.0, 10.0, 10.0).expect("target");
    let control = Body::solidcore_box_at(DVec3::new(0.0, 0.0, 10.0), 10.0, 10.0, 10.0)
        .expect("control");
    let base = top_face_at(&target, 10.0);
    let control_face = top_face_at(&control, 20.0);
    let morphed = target
        .solidcore_morph_by_surface(base, &control, control_face, 0.0)
        .expect("identity morph");
    let volume = morphed.volume();
    assert!((volume - 1000.0).abs() < 1e-6, "identity volume {volume}");
    let [lo, hi] = morphed.bounding_box().expect("bbox");
    assert!(lo.z.abs() < 1e-6 && (hi.z - 10.0).abs() < 1e-6, "identity bbox {lo} {hi}");
}

#[test]
fn morph_refuses_bad_inputs() {
    let target = Body::solidcore_box(10.0, 10.0, 10.0).expect("target");
    let control = Body::solidcore_box(10.0, 10.0, 10.0).expect("control");
    // A face index past the body is refused.
    assert!(target.solidcore_morph_by_surface(99, &control, 0, 1.0).is_err());
    // Non-finite scale is refused.
    assert!(target.solidcore_morph_by_surface(0, &control, 0, f64::NAN).is_err());
    // OCCT bodies are refused (the deform layer is SolidCore's capability).
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(target.solidcore_morph_by_surface(0, &occt, 0, 1.0).is_err());
}

#[test]
fn morph_translate_map_mode_option_lifts_the_box() {
    use rcad_core::MorphOptions;
    let target = Body::solidcore_box(10.0, 10.0, 10.0).expect("target");
    let control = Body::solidcore_box_at(DVec3::new(0.0, 0.0, 10.0), 10.0, 10.0, 10.0)
        .expect("control");
    let base = top_face_at(&target, 10.0);
    let control_face = top_face_at(&control, 20.0);
    let options = MorphOptions {
        translate: true,
        flip_u: false,
        flip_v: false,
        swap_uv: false,
    };
    let morphed = target
        .solidcore_morph_by_surface_with(base, &control, control_face, 1.0, &options)
        .expect("translate morph");
    let [lo, hi] = morphed.bounding_box().expect("bbox");
    assert!((lo.z - 10.0).abs() < 1e-4, "min z {}", lo.z);
    assert!((hi.z - 20.0).abs() < 1e-4, "max z {}", hi.z);
    assert!((morphed.volume() - 1000.0).abs() < 1e-3, "volume {}", morphed.volume());
}
