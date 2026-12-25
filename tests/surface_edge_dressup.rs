use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn square_tube() -> Body {
    let p = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    let rect: Vec<ProfileSegment> = (0..4)
        .map(|i| ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    Body::solidcore_extrude_walls(&rect, DVec3::new(0.0, 0.0, 1.0), 10.0).expect("tube")
}

#[test]
fn a_sheet_edge_fillets_and_chamfers() {
    let tube = square_tube();
    assert_eq!(tube.nb_solids(), 0, "the tube is a sheet");
    assert_eq!(tube.face_count(), 4, "four walls");
    let body = tube.solidcore_fillet(&[1], 1.0).expect("sheet edge fillets");
    assert!(body.face_count() > 4, "the fillet adds a face");
    assert_eq!(body.nb_solids(), 0, "still a sheet");
    let body = tube.solidcore_chamfer(&[1], 1.0).expect("sheet edge chamfers");
    assert!(body.face_count() > 4, "the chamfer adds a face");
    assert_eq!(body.nb_solids(), 0, "still a sheet");
}
