use rcad_core::Body;

#[test]
fn a_solidcore_box_lists_eight_record_vertices() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let verts = body.solidcore_vertex_positions().expect("vertices");
    assert_eq!(verts.len(), 8, "a box has eight vertices");
    let mut seen: Vec<[i64; 3]> = verts
        .iter()
        .map(|p| [p[0].round() as i64, p[1].round() as i64, p[2].round() as i64])
        .collect();
    seen.sort();
    assert_eq!(
        seen,
        vec![
            [0, 0, 0],
            [0, 0, 4],
            [0, 6, 0],
            [0, 6, 4],
            [10, 0, 0],
            [10, 0, 4],
            [10, 6, 0],
            [10, 6, 4]
        ]
    );
}

#[test]
fn vertex_positions_refuses_an_occt_body() {
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_vertex_positions().is_err());
}
