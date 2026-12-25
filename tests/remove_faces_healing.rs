use glam::DVec3;
use rcad_core::{Body, BoolOp};

fn face_at(body: &Body, p: [f64; 3]) -> usize {
    body.solidcore_face_at(p, 1e-4)
        .expect("face at")
        .unwrap_or_else(|| panic!("no face at {p:?}"))
}

#[test]
fn removing_a_pocket_heals_the_top_face_flat() {
    let plate = Body::solidcore_box_at(DVec3::ZERO, 10.0, 6.0, 4.0).expect("box");
    let tool = Body::solidcore_box_at(DVec3::new(2.0, 1.0, 2.0), 6.0, 4.0, 2.0).expect("tool");
    let pocketed = plate.boolean(&tool, BoolOp::Cut).expect("pocket cut");
    assert!(pocketed.face_count() > 6, "the pocket adds faces");
    let floor = face_at(&pocketed, [5.0, 3.0, 2.0]);
    let west = face_at(&pocketed, [2.0, 3.0, 3.0]);
    let east = face_at(&pocketed, [8.0, 3.0, 3.0]);
    let south = face_at(&pocketed, [5.0, 1.0, 3.0]);
    let north = face_at(&pocketed, [5.0, 5.0, 3.0]);
    let healed = pocketed
        .solidcore_remove_faces_healing(&[floor, west, east, south, north])
        .expect("heal pocket");
    assert_eq!(healed.face_count(), 6, "the box is back to six faces");
    assert!(
        (healed.volume() - 240.0).abs() < 1e-3,
        "volume {}",
        healed.volume()
    );
    assert!(healed.solidcore_open_edges().expect("open edges").is_empty());
}

#[test]
fn healing_refuses_unclosable_selections_and_occt() {
    let plate = Body::solidcore_box_at(DVec3::ZERO, 10.0, 6.0, 4.0).expect("box");
    let top = face_at(&plate, [5.0, 3.0, 4.0]);
    assert!(plate.solidcore_remove_faces_healing(&[top]).is_err());
    assert!(plate.solidcore_remove_faces_healing(&[]).is_err());
    assert!(plate.solidcore_remove_faces_healing(&[9999]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_remove_faces_healing(&[0]).is_err());
}
