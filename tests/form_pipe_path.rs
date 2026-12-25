//! The form pipe primitive with an explicit sampled 3D path.

use glam::DVec3;
use rcad_core::Body;

#[test]
fn a_pipe_path_follows_the_sampled_spine() {
    let path = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(50.0, 0.0, 0.0),
        DVec3::new(50.0, 50.0, 0.0),
    ];
    let pipe = Body::solidcore_form_path("pipe", 10.0, 10.0, 100.0, 1, &path)
        .expect("form pipe on a custom path");
    let volume = pipe.volume();
    assert!(volume > 0.0, "pipe volume {volume}");
    let [_, hi] = pipe.bounding_box().expect("bbox");
    assert!(hi.x > 50.0, "the spine reaches x = 50 (+radius): max x {}", hi.x);
    assert!(hi.y >= 50.0 - 1e-6, "the spine reaches y = 50: max y {}", hi.y);
}

#[test]
fn a_bad_pipe_path_is_refused() {
    let single = [DVec3::ZERO];
    assert!(Body::solidcore_form_path("pipe", 10.0, 10.0, 100.0, 1, &single).is_err());
    let repeated = [DVec3::ZERO, DVec3::ZERO];
    assert!(Body::solidcore_form_path("pipe", 10.0, 10.0, 100.0, 1, &repeated).is_err());
}
