//! End-to-end proofs of the OCCT-arm doors: construct and measure a body
//! seeing only `rcad_core` types - no kernel-stack crate appears here.
//!
//! The backend-agnostic contract points (measures, topology inventory,
//! booleans, identity, tessellation, invalid input, container transfer)
//! run per-arm in `contract_matrix.rs`; this file keeps the doors only the
//! OCCT arm serves - profile features, wire topology, the faceted
//! constructor and the boolean-result transfer depth.

use rcad_core::{Body, GeometryError};

// 形态 A (2026-12-10): the STEP round-trip contract tests moved to
// rcad-io-step/tests/step_contract.rs alongside their doors.

// The mass/inertia/principal anchors run per-arm in contract_matrix.rs
// (measures_and_inertia_of_the_shared_cube).

/// The edge-endpoint door must apply the vertex OCCURRENCE's location.
/// `extrude_profile` stores the top vertices of the vertical sweep edges
/// with the extrusion translation as their location, so reading the raw
/// vertex point answers the unlocated bottom vertex for BOTH slots and
/// collapses the four vertical edges to zero length.  The CadQuery-compat
/// `|Z` selector then read them as closed edges and raised; the fillet /
/// chamfer door (`edge_occurrence_points`) always composed the location,
/// so the two doors disagreed.  Same composition now.
#[test]
fn profile_extrusion_edges_carry_their_length() {
    use rcad_core::ProfileSegment;
    use glam::DVec3;

    let body = Body::extrude_profile(
        &[
            ProfileSegment::Line { p0: DVec3::new(0.0, 0.0, 0.0), p1: DVec3::new(20.0, 0.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(20.0, 0.0, 0.0), p1: DVec3::new(20.0, 20.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(20.0, 20.0, 0.0), p1: DVec3::new(0.0, 20.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(0.0, 20.0, 0.0), p1: DVec3::new(0.0, 0.0, 0.0) },
        ],
        DVec3::Z,
        10.0,
    )
    .expect("extrude profile");

    let mut vertical = 0;
    let mut horizontal = 0;
    for e in body.edge_bodies() {
        let (a, b) = e.first_edge_endpoints().expect("edge carries vertices");
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        assert!(len > 1e-9, "degenerate edge: {a:?} -> {b:?}");
        if (len - 10.0).abs() < 1e-9 {
            vertical += 1;
        }
        if (len - 20.0).abs() < 1e-9 {
            horizontal += 1;
        }
    }
    assert_eq!(vertical, 4, "four vertical sweep edges of length 10");
    assert_eq!(horizontal, 8, "eight profile edges of length 20");
}

/// The CadQuery-compat `Shape.Wires()` door: a solid answers one outer wire
/// per face (OCCT's `TopExp_Explorer` on `TopAbs_WIRE` descends through the
/// shell into each face), and each adopted wire carries its own edges.
#[test]
fn wire_bodies_answer_one_outer_wire_per_face() {
    let b = Body::box_solid(10.0, 10.0, 10.0).unwrap();
    let wires = b.wire_bodies();
    assert_eq!(wires.len(), 6, "one outer wire per box face");
    for w in &wires {
        assert_eq!(w.edge_bodies().len(), 4, "each box face wire has four edges");
    }
}

/// The CadQuery-compat `Solid.revolve` door: a closed meridian revolved about
/// an axis.  A 4x2 rectangle at x in [8,12] swept a full turn about Y is a
/// rectangular torus — Pappus gives V = (4*2) * 2*pi*10 = 502.65482457436696,
/// the value real CadQuery 2.8.0 answers (the corpus oracle).
#[test]
fn revolve_profile_matches_the_pappus_volume() {
    use glam::DVec3;
    use rcad_core::ProfileSegment;

    let rect = vec![
        ProfileSegment::Line { p0: DVec3::new(8.0, -1.0, 0.0), p1: DVec3::new(12.0, -1.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(12.0, -1.0, 0.0), p1: DVec3::new(12.0, 1.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(12.0, 1.0, 0.0), p1: DVec3::new(8.0, 1.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(8.0, 1.0, 0.0), p1: DVec3::new(8.0, -1.0, 0.0) },
    ];

    let full = Body::revolve_profile(&rect, DVec3::ZERO, DVec3::Y, 360.0).expect("full turn");
    assert_eq!(full.nb_solids(), 1, "a full turn closes into one solid");
    assert!(
        (full.volume() - 502.65482457436696).abs() < 1e-9,
        "full-turn volume {}",
        full.volume()
    );

    // A quarter turn is a quarter of the swept volume (the partial-turn caps
    // carry a ~6e-7 absolute gprop deviation from real CadQuery, far inside
    // the corpus 1e-4 relative bar).
    let quarter = Body::revolve_profile(&rect, DVec3::ZERO, DVec3::Y, 90.0).expect("quarter turn");
    assert!(
        (quarter.volume() - 125.66370614359172).abs() < 1e-6,
        "quarter-turn volume {}",
        quarter.volume()
    );
}

// The container-transfer contract (encode -> decode -> volume, and the
// decoded body staying boolean-usable) runs per-arm in contract_matrix.rs
// (container_transfer_roundtrip).

// ---------------------------------------------------------------------------
// Solids from closed planar polygons (the faceted B-rep form).
// ---------------------------------------------------------------------------

/// The six outward-wound faces of the unit [0,10]³ cube.
fn cube_facets() -> Vec<Vec<glam::DVec3>> {
    use glam::DVec3;
    let p = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
    vec![
        vec![p(0.0, 0.0, 0.0), p(0.0, 10.0, 0.0), p(10.0, 10.0, 0.0), p(10.0, 0.0, 0.0)],
        vec![p(0.0, 0.0, 10.0), p(10.0, 0.0, 10.0), p(10.0, 10.0, 10.0), p(0.0, 10.0, 10.0)],
        vec![p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 0.0, 10.0), p(0.0, 0.0, 10.0)],
        vec![p(0.0, 10.0, 0.0), p(0.0, 10.0, 10.0), p(10.0, 10.0, 10.0), p(10.0, 10.0, 0.0)],
        vec![p(0.0, 0.0, 0.0), p(0.0, 0.0, 10.0), p(0.0, 10.0, 10.0), p(0.0, 10.0, 0.0)],
        vec![p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(10.0, 10.0, 10.0), p(10.0, 0.0, 10.0)],
    ]
}

#[test]
fn facets_build_a_solid_with_the_exact_volume() {
    let b = Body::solid_from_planar_polygons(&cube_facets()).expect("faceted cube");
    assert_eq!(b.nb_solids(), 1, "the facets wrap into one solid");
    assert_eq!(b.face_count(), 6);
    assert!((b.volume() - 1000.0).abs() < 1e-9, "volume: {}", b.volume());
    assert!((b.area() - 600.0).abs() < 1e-9, "area: {}", b.area());
}

#[test]
fn inward_wound_facets_still_measure_positive() {
    let flipped: Vec<Vec<glam::DVec3>> = cube_facets()
        .into_iter()
        .map(|f| f.into_iter().rev().collect())
        .collect();
    let b = Body::solid_from_planar_polygons(&flipped).expect("faceted cube");
    assert!((b.volume() - 1000.0).abs() < 1e-9, "volume: {}", b.volume());
}

#[test]
fn open_facet_shells_are_honest_errors() {
    // Drop the top face: the shell cannot close.
    let mut faces = cube_facets();
    faces.pop();
    assert!(matches!(
        Body::solid_from_planar_polygons(&faces),
        Err(GeometryError::Invalid(_))
    ));
}

#[test]
fn faceted_solid_transfers_through_the_container_form() {
    let b = Body::solid_from_planar_polygons(&cube_facets()).expect("faceted cube");
    let text = b.to_container_string().expect("container encode");
    let back = Body::from_container_string(&text).expect("container decode");
    assert_eq!(back.face_count(), 6);
    assert!((back.volume() - 1000.0).abs() < 1e-9, "volume: {}", back.volume());
}
