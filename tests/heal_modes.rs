use rcad_core::Body;

#[test]
fn a_valid_box_needs_no_heal_in_any_mode() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    for mode in ["tolerance", "gaps", "cusps", "seams"] {
        let preview = body
            .solidcore_heal_mode_preview(mode, 0.01)
            .unwrap_or_else(|e| panic!("{mode}: {e}"));
        assert_eq!(preview.mode, mode);
        assert!(!preview.changed, "{preview:?}");
        assert!(!preview.kept, "{preview:?}");
        assert_eq!(preview.refused, 0, "{preview:?}");
        assert!(
            preview.items.iter().all(|(_, n)| *n == 0),
            "{preview:?}"
        );
        if let Some(l) = preview.largest {
            assert!(l.abs() < 1e-12, "{preview:?}");
        }
    }
    let tol = body.solidcore_heal_mode_preview("", 0.01).expect("default");
    assert_eq!(tol.mode, "tolerance");
    assert!(body.solidcore_heal_mode_preview("bogus", 0.01).is_err());
    assert!(body.solidcore_heal_mode_preview("gaps", 0.0).is_err());
    assert!(body.solidcore_heal_mode_preview("gaps", f64::NAN).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_heal_mode_preview("tolerance", 0.01).is_err());
}
