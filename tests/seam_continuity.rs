use rcad_core::{Body, SeamContinuityTolerances, SeamG1AllAlong};

#[test]
fn a_box_reports_right_angle_seams_as_g0_only() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let report = body
        .solidcore_seam_continuity(&[], 3, SeamContinuityTolerances::default())
        .expect("continuity report");
    assert!(!report.seams.is_empty(), "the box has seams");
    assert!(report.unmeasured.is_empty(), "every seam measures");
    for seam in &report.seams {
        assert_eq!(seam.stations, 3, "three stations per seam");
        assert_eq!(
            seam.order_at_stations,
            Some(0),
            "edge {}: gap ~0 but 90 degrees fails G1",
            seam.edge
        );
        assert_eq!(seam.g1_all_along, SeamG1AllAlong::NotTangent);
        assert!(seam.worst[0] < 1e-6, "gap {} mm", seam.worst[0]);
        assert!(
            (seam.worst[1].to_degrees() - 90.0).abs() < 1e-3,
            "normal angle {} deg",
            seam.worst[1].to_degrees()
        );
    }
}

#[test]
fn seam_continuity_can_pick_one_edge_and_refuses_bad_inputs() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let all = body
        .solidcore_seam_continuity(&[], 3, SeamContinuityTolerances::default())
        .expect("all seams");
    let first = all.seams[0].edge;
    let one = body
        .solidcore_seam_continuity(&[first], 5, SeamContinuityTolerances::default())
        .expect("one seam");
    assert_eq!(one.seams.len(), 1);
    assert_eq!(one.seams[0].edge, first);
    assert_eq!(one.seams[0].stations, 5);
    assert!(body
        .solidcore_seam_continuity(&[], 2, SeamContinuityTolerances::default())
        .is_err());
    let mut bad_tol = SeamContinuityTolerances::default();
    bad_tol.angle_rad = -1.0;
    assert!(body.solidcore_seam_continuity(&[], 3, bad_tol).is_err());
    assert!(body
        .solidcore_seam_continuity(&[9999], 3, SeamContinuityTolerances::default())
        .is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt
        .solidcore_seam_continuity(&[], 3, SeamContinuityTolerances::default())
        .is_err());
}
