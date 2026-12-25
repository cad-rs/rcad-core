use glam::DVec3;
use rcad_core::Body;

#[test]
fn an_outward_shell_grows_the_box_outside() {
    let box_body = Body::solidcore_box(10.0, 10.0, 10.0).expect("box");
    let top = (0..box_body.face_count())
        .find(|&i| {
            box_body
                .solidcore_face_plane(i)
                .is_some_and(|(origin, normal)| normal.z > 0.99 && (origin.z - 10.0).abs() < 1e-6)
        })
        .expect("top face");
    let inward = box_body
        .solidcore_shell(1.0, &[top])
        .expect("inward shell");
    let outward = box_body
        .solidcore_shell_outward(1.0, &[top])
        .expect("outward shell");
    assert_eq!(inward.nb_solids(), 1, "inward shell is one solid");
    assert_eq!(outward.nb_solids(), 1, "outward shell is one solid");
    assert!(
        inward.volume() > 0.0,
        "inward volume {}",
        inward.volume()
    );
    assert!(
        outward.volume() > inward.volume(),
        "outward {} must exceed inward {}",
        outward.volume(),
        inward.volume()
    );
    assert!(outward.face_count() > 6, "outward shell adds faces");
}
