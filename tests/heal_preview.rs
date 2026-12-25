use rcad_core::Body;

#[test]
fn a_valid_box_needs_no_tolerance_heal() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let summary = body.solidcore_heal_tolerance_preview().expect("preview");
    assert!(!summary.changed, "{summary:?}");
    assert!(!summary.kept, "{summary:?}");
    assert_eq!(summary.tightened_edges, 0);
    assert_eq!(summary.tightened_vertices, 0);
    assert_eq!(summary.squeezed_edges, 0);
    assert_eq!(summary.re_ended_edges, 0);
    assert_eq!(summary.collapsed_faces, 0);
    assert_eq!(summary.folded_hairpins, 0);
    assert_eq!(summary.rebuilt_trims, 0);
    assert_eq!(summary.cut_pieces, 0);
    assert_eq!(summary.refused, 0);
    assert!(summary.largest_bound.abs() < 1e-12, "{summary:?}");
    assert!(
        summary.why_not.is_none()
            || summary.why_not.as_deref() == Some("nothing the heal takes could be proved"),
        "{summary:?}"
    );
    assert_eq!(body.face_count(), 6, "the body is unchanged");
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_heal_tolerance_preview().is_err());
}
