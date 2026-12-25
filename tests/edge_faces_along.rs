use rcad_core::Body;

#[test]
fn a_top_edge_reads_its_top_and_side_faces_along_z() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let mut found = false;
    for edge in 0..body.edge_count() {
        if let Ok(pair) = body.solidcore_edge_faces_along(edge, [0.0, 0.0, 1.0]) {
            let mut cos = [pair[0].1, pair[1].1];
            assert!(pair[0].0 < body.face_count() && pair[1].0 < body.face_count());
            assert_ne!(pair[0].0, pair[1].0, "an edge bounds two faces");
            for c in &mut cos {
                *c = c.abs();
            }
            cos.sort_by(f64::total_cmp);
            if (cos[0]).abs() < 1e-6 && (cos[1] - 1.0).abs() < 1e-6 {
                found = true;
                break;
            }
        }
    }
    assert!(found, "a horizontal edge has a top face and a side face along Z");
    assert!(body.solidcore_edge_faces_along(9999, [0.0, 0.0, 1.0]).is_err());
    assert!(body
        .solidcore_edge_faces_along(0, [f64::NAN, 0.0, 0.0])
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_edge_faces_along(0, [0.0, 0.0, 1.0]).is_err());
}

#[test]
fn all_box_edges_share_one_right_angle_wedge() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let all: Vec<usize> = (0..body.edge_count()).collect();
    assert!(body.solidcore_edges_share_wedge(&all).expect("share wedge"));
    assert!(body.solidcore_edges_share_wedge(&[]).expect("vacuously true"));
    assert!(body.solidcore_edges_share_wedge(&[9999]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_edges_share_wedge(&[0]).is_err());
}
