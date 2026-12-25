//! The backend contract matrix — the kernel-replaceability proof surface of
//! rcad-core (the mechanism lives in `src/repr.rs`, the semantics in
//! `src/backend.rs`).
//!
//! One shared probe list, one `#[test]` per `ShapeRepr` backend arm. A probe
//! is the SAME assertion for every arm: it builds the shared [0, 10]^3 cube
//! through the arm's own builder and checks the doors against the arm's
//! declared answers. Running the matrix over a new backend arm is therefore
//! the acceptance run against `backend.rs`: every failing probe names a
//! contract gap, and the runner reports the complete gap list in one pass
//! (no fail-fast) instead of stopping at the first red.
//!
//! Layers:
//! - **Probes** (shared, one per contract point): pure assertions over
//!   `&dyn ContractArm`, answering a gap report on failure.
//! - **Arm profiles** (per-backend declarations): the topology inventory the
//!   topology doors must answer, and which operation doors serve versus
//!   honestly refuse. Two arms today — `Occt` and `Soup`; a second backend
//!   lands by adding one `ContractArm` impl and one `#[test]` — the probes
//!   are reused untouched.
//! - **The runner**: aggregates the failures into the gap ledger. A probe
//!   failure always turns the arm's test red with the full list; a door the
//!   arm declares as not-wired-yet (`DoorCap::Refuse(note)` with a non-empty
//!   note) is pinned to its honest refusal, printed into the ledger on
//!   every run, and its wiring breaks the pin — the ratchet holds both
//!   ways. A by-design refusal (`Refuse("")`) is contract-honoring
//!   (`backend.rs`: a topology-less backend refuses the boolean doors) and
//!   never enters the ledger.
//!
//! Probe inventory (the `backend.rs` semantic contract, one probe per
//! clause plus the operation-surface groups):
//! 1. `measures_and_inertia_of_the_shared_cube` — the metric doors answer
//!    identical anchors on identical geometry, backend-independent.
//! 2. `topology_inventory_answers_the_declared_counts` — the topology doors
//!    answer the declared inventory (real counts on OCCT, honest zeros on a
//!    topology-less backend), never wrong values.
//! 3. `booleans_of_identical_cubes` — served with exact volumes, or refused
//!    through the guard with the model unchanged (contract §4 containment).
//! 4. `identity_sharing_and_deep_clone` — contract §1: a clone shares the
//!    repr cell (a transform write is visible through it), `deep_clone` is
//!    the value-semantics copy, `handle_id` tells them apart.
//! 5. `tessellation_serves_a_display_mesh` — contract §1's mesher-cache
//!    clause: triangles come out and a clone re-tessellates to the same
//!    count.
//! 6. `invalid_input_is_an_honest_error` — constructor validation answers
//!    `GeometryError::Invalid`, never a panic (contract §4).
//! 7. `container_transfer_roundtrip` — contract §5: the byte-stable
//!    transfer round-trips and stays boolean-usable (OCCT), or refuses
//!    honestly where the door is not wired yet.
//!
//! The STEP round-trip contract tests live in `rcad-io-step`
//! (`tests/step_contract.rs`) per the 形态 A ruling; §5 is covered here
//! through the container form, the backend-neutral transfer door.

use glam::{DVec2, DVec3};
use rcad_core::{Body, BoolOp, GeometryError};

/// One contract probe: the same assertion over any arm.
type ProbeFn = fn(&dyn ContractArm) -> Result<(), String>;

// ---------------------------------------------------------------------------
// The per-arm declared answers (the profile layer).
// ---------------------------------------------------------------------------

/// The topology inventory the topology doors must answer on this arm: real
/// counts for a topology-capable backend, honest zeros for a topology-less
/// one (the soup contract: the doors answer empty, never wrong values).
struct TopologyCounts {
    vertices: usize,
    edges: usize,
    faces: usize,
    wires: usize,
    solids: usize,
    shells: usize,
    /// The linear-measure door's declared answer (`Body::length`): the OCCT
    /// gprop linear walk accumulates the shape's edge lengths, a
    /// topology-less soup answers 0.
    linear_measure: f64,
}

/// An operation door's capability on one arm.
///
/// - `Serve`: the door computes; the probe asserts the full semantics.
/// - `Refuse("")`: the door refuses honestly *by design* (a
///   contract-honoring answer per `backend.rs`) — no ledger entry.
/// - `Refuse(note)`: the door refuses honestly today but the contract wants
///   it eventually — a **declared gap**; the note is printed into the gap
///   ledger on every run and the refusal behavior is pinned.
enum DoorCap {
    Serve,
    Refuse(&'static str),
}

impl DoorCap {
    fn gap_note(&self) -> Option<&'static str> {
        match self {
            DoorCap::Serve => None,
            DoorCap::Refuse(note) if note.is_empty() => None,
            DoorCap::Refuse(note) => Some(note),
        }
    }
}

/// What one arm declares about the contract points. The profile is the
/// backend's statement of what it honors; the probes hold it to the
/// statement.
struct ArmProfile {
    topology: TopologyCounts,
    /// Whether the indexed vertex door (`vertex_point`) can answer live
    /// positions. `false` pins the honest `None`.
    indexed_vertex_access: bool,
    booleans: DoorCap,
    container: DoorCap,
    /// The tessellation carries edge/seam lines (real topology behind it).
    tess_edge_lines: bool,
    /// The soup passthrough invariants: the display mesh IS the soup (8
    /// nodes / 36 indices / 12 pick faces on the shared cube, no smooth
    /// normals, no lines).
    tess_soup_passthrough: bool,
    /// The tessellate door refuses on this arm (honest panic — an empty
    /// mesh would be a wrong answer). The probe asserts the refusal form
    /// instead of the mesh invariants.
    tess_refuses: bool,
    /// The sub-shape adoption BODIES answer on this arm: face bodies
    /// (each face stripped into its own single-face brep) and wire bodies
    /// (the edge-level build). `false` pins the honest refusal per kind.
    adopt_face_bodies: bool,
    adopt_wire_bodies: bool,
    /// The per-edge summary door (`edges()`) answers on this arm.
    edge_summaries: bool,
    /// The identical-operand boolean triple (u 1000 / c 0 / i 1000) is
    /// asserted on this arm. `false` pins the observed behavior instead —
    /// a shape whose own metric door refuses the result (an empty-cut
    /// non-manifold form the honest-zero resolution has not reached yet)
    /// keeps its pin until that arm's metric doors answer the honest
    /// zeros.
    boolean_identical: bool,
    /// The transform write-back serves on this arm. `true` pins the
    /// honest refusal — an arm without a delta-correct placement write
    /// must not write at all (a wrong write is worse than no write; the
    /// SolidCore arm's tranche-1 half-application was exactly that).
    transform_refuses: bool,
}

impl ArmProfile {
    /// The declared gaps of this arm, as (door, note) ledger entries.
    fn gap_notes(&self) -> Vec<(&'static str, &'static str)> {
        [
            ("booleans_of_identical_cubes", self.booleans.gap_note()),
            ("container_transfer_roundtrip", self.container.gap_note()),
        ]
        .into_iter()
        .filter_map(|(door, note)| note.map(|n| (door, n)))
        .collect()
    }
}

/// The per-arm harness: how to build the shared shapes and what the arm
/// declares. A second backend adds one impl — the probes and the runner
/// are reused untouched.
trait ContractArm {
    fn name(&self) -> &'static str;
    fn profile(&self) -> ArmProfile;
    /// The shared anchor shape, the [0, 10]^3 cube, on this backend. Both
    /// arms carry the same geometry, so the metric anchors are identical.
    fn cube10(&self) -> Body;
    /// The same cube shifted by (5, 5, 5) — the boolean twin ([5, 15]^3),
    /// built WITHOUT the transform door (an arm may refuse it).
    fn cube10_shifted(&self) -> Body;
    /// This arm's constructor calls with deliberately invalid input — the
    /// honest-error probe asserts `GeometryError::Invalid` on each.
    fn invalid_constructors(&self) -> Vec<Result<Body, GeometryError>>;
    /// The container probe's boolean tool, built by the arm's own
    /// constructor (the decoded body stays boolean-usable with ITS OWN
    /// backend — the door refuses cross-backend booleans): the
    /// [0, 5] x [0, 10] x [0, 10] box, whose cut from the cube10 is 500.
    fn tool_box(&self) -> Body;
}

// ---------------------------------------------------------------------------
// The probes (the shared assertion layer). Each answers Err(gap report) on
// failure — the runner collects the whole list before judging.
// ---------------------------------------------------------------------------

fn close(tag: &str, got: f64, want: f64, tol: f64) -> Result<(), String> {
    if (got - want).abs() <= tol {
        Ok(())
    } else {
        Err(format!("{tag}: {got} != {want} (tol {tol})"))
    }
}

fn vec_close(tag: &str, got: DVec3, want: DVec3, tol: f64) -> Result<(), String> {
    let d = got.distance(want);
    if d <= tol {
        Ok(())
    } else {
        Err(format!("{tag}: {got:?} != {want:?} (distance {d}, tol {tol})"))
    }
}

/// The metric doors answer the cube10 anchors identically on every arm —
/// the core contract: same geometry, same measures, independent of backend.
fn measures_and_inertia_of_the_shared_cube(arm: &dyn ContractArm) -> Result<(), String> {
    let b = arm.cube10();
    close("volume", b.volume(), 1000.0, 1e-9)?;
    close("volume_eps", b.volume_eps(1e-9), 1000.0, 1e-9)?;
    close("area", b.area(), 600.0, 1e-9)?;
    close("area_eps(1.0)", b.area_eps(1.0), 600.0, 1e-6)?;
    vec_close("centroid", b.centroid(), DVec3::new(5.0, 5.0, 5.0), 1e-9)?;
    // 10 mm steel cube (S355JR): V = 1000 mm^3 -> 7.85e-3 kg.
    close("mass_kg", b.mass_kg(7850.0), 7850.0 * 1.0e-6, 1e-15)?;
    // I = V/12 (b^2 + c^2) on the diagonal; products vanish (axis-aligned).
    let expected_mm5 = 1000.0 / 12.0 * (10.0 * 10.0 + 10.0 * 10.0);
    let t = b.inertia_tensor();
    for (tag, v) in [("ixx", t.ixx), ("iyy", t.iyy), ("izz", t.izz)] {
        close(tag, v, expected_mm5, 1e-6)?;
    }
    for (tag, v) in [("ixy", t.ixy), ("ixz", t.ixz), ("iyz", t.iyz)] {
        close(tag, v, 0.0, 1e-6)?;
    }
    // A cube's three principal moments are equal: the symmetry flag sets.
    let p = b.principal_properties();
    if !p.has_symmetry_axis {
        return Err("principal_properties: a cube must have a symmetry axis".into());
    }
    for (k, m) in p.moments.iter().enumerate() {
        close(&format!("principal moment {k}"), *m, expected_mm5, 1e-6)?;
    }
    let [mn, mx] = b
        .bounding_box()
        .ok_or_else(|| "bounding_box: None on a solid".to_string())?;
    vec_close("bbox min", mn, DVec3::ZERO, 1e-9)?;
    vec_close("bbox max", mx, DVec3::new(10.0, 10.0, 10.0), 1e-9)?;
    Ok(())
}

/// The topology doors answer the arm's declared inventory — real counts on
/// a topology-capable backend, honest zeros on a topology-less one. The
/// doors never answer wrong values.
fn topology_inventory_answers_the_declared_counts(arm: &dyn ContractArm) -> Result<(), String> {
    let b = arm.cube10();
    let t = &arm.profile().topology;
    // The per-edge summary door: answered count, or the pinned refusal.
    if arm.profile().edge_summaries {
        if b.edges().len() != t.edges {
            return Err(format!("edges: {} != declared {}", b.edges().len(), t.edges));
        }
    } else if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| b.edges())).is_err() {
        // the pinned refusal form
    } else {
        return Err("the edge-summary door must refuse on this arm (it answered)".into());
    }
    // The sub-shape adoption bodies, per kind: answered counts, or the
    // pinned honest refusal.
    let refused = |kind: &str| match kind {
        "wire" => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| b.wire_bodies())).is_err(),
        _ => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| b.face_bodies())).is_err(),
    };
    if arm.profile().adopt_face_bodies {
        if b.face_bodies().len() != t.faces {
            return Err(format!(
                "face_bodies: {} != declared {}",
                b.face_bodies().len(),
                t.faces
            ));
        }
    } else if !refused("face") {
        return Err("the face adoption must refuse on this arm (it answered)".into());
    }
    if arm.profile().adopt_wire_bodies {
        if b.wire_bodies().len() != t.wires {
            return Err(format!(
                "wire_bodies: {} != declared {}",
                b.wire_bodies().len(),
                t.wires
            ));
        }
    } else if !refused("wire") {
        return Err("the wire adoption must refuse on this arm (it answered)".into());
    }
    let got = [
        ("vertex_count", b.vertex_count(), t.vertices),
        ("edge_count", b.edge_count(), t.edges),
        ("face_count", b.face_count(), t.faces),
        ("nb_solids", b.nb_solids(), t.solids),
        ("nb_shells", b.nb_shells(), t.shells),
    ];
    for (door, g, want) in got {
        if g != want {
            return Err(format!("{door}: {g} != declared {want}"));
        }
    }
    // The linear-measure door answers the arm's declared value: the OCCT
    // gprop walk accumulates the solid's edge lengths (12 × 10 mm on the
    // shared cube), the topology-less soup honestly answers 0.
    close("length", b.length(), t.linear_measure, 1e-9)?;    // The indexed vertex door: honest None where no topology exists.
    if !arm.profile().indexed_vertex_access && b.vertex_point(0).is_some() {
        return Err("vertex_point(0): must answer None on a topology-less arm".into());
    }
    Ok(())
}

/// The boolean door: served with the exact identical-box volumes, or
/// refused through the guard as `GeometryError::Internal` — and the refusal
/// leaves the model unchanged (contract §4 containment).
fn booleans_of_identical_cubes(arm: &dyn ContractArm) -> Result<(), String> {
    let a = arm.cube10();
    let twin = arm.cube10();
    match arm.profile().booleans {
        DoorCap::Serve => {
            // The real-world pair: the twin shifted by (5, 5, 5) — the
            // two-cube fuse anchors (1875 / 875 / 125, the DRAW batch-3a
            // OCCT truths every serving kernel must answer).
            let twin_shifted = arm.cube10_shifted();
            let u = a
                .boolean(&twin_shifted, BoolOp::Union)
                .map_err(|e| format!("union refused: {e}"))?;
            close("union volume", u.volume(), 1875.0, 1e-6)?;
            let c = a
                .boolean(&twin_shifted, BoolOp::Cut)
                .map_err(|e| format!("cut refused: {e}"))?;
            close("cut volume", c.volume(), 875.0, 1e-6)?;
            let i = a
                .boolean(&twin_shifted, BoolOp::Intersection)
                .map_err(|e| format!("intersection refused: {e}"))?;
            close("intersection volume", i.volume(), 125.0, 1e-6)?;

            // The identical-operand triple: a sub-case the arm declares.
            // `boolean_identical` asserts the full triple (u 1000 / c ~0 /
            // i 1000); otherwise the empty-cut refusal pins — the arm's
            // gap-ledger entry (SolidCore: union and intersection serve
            // the identical pair exactly, the empty cut answers a
            // non-manifold brep its own mass door refuses).
            if arm.profile().boolean_identical {
                let u = a
                    .boolean(&twin, BoolOp::Union)
                    .map_err(|e| format!("identical union refused: {e}"))?;
                close("identical union volume", u.volume(), 1000.0, 1e-6)?;
                let c = a
                    .boolean(&twin, BoolOp::Cut)
                    .map_err(|e| format!("identical cut refused: {e}"))?;
                close("identical cut volume", c.volume(), 0.0, 1e-9)?;
                let i = a
                    .boolean(&twin, BoolOp::Intersection)
                    .map_err(|e| format!("identical intersection refused: {e}"))?;
                close("identical intersection volume", i.volume(), 1000.0, 1e-6)?;
            } else {
                let served = a.boolean(&twin, BoolOp::Union).is_ok();
                if !served {
                    return Err("the identical union must serve on this arm".into());
                }
                let cut_refused = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let _ = a.boolean(&twin, BoolOp::Cut).unwrap().volume();
                }))
                .is_err();
                if !cut_refused {
                    return Err("the identical cut must refuse on this arm (the pinned empty-cut gap)".into());
                }
                let i = a
                    .boolean(&twin, BoolOp::Intersection)
                    .map_err(|e| format!("identical intersection refused: {e}"))?;
                close("identical intersection volume", i.volume(), 1000.0, 1e-6)?;
            }
        }
        DoorCap::Refuse(_) => {
            // The partner is the OCCT form (the primitive door is
            // arm-neutral): the topology-less arm must refuse the pipeline.
            let partner = Body::box_solid(10.0, 10.0, 10.0).expect("the occt partner cube");
            match a.boolean(&partner, BoolOp::Union) {
                Err(GeometryError::Internal(_)) => {}
                Err(e) => {
                    return Err(format!(
                        "the boolean door must refuse as Internal, got {e}"
                    ))
                }
                Ok(b) => return Err(format!("the boolean door must refuse, computed {}", b.volume())),
            }
            // Contract §4: the refusal leaves the model unchanged.
            close("post-refusal volume", a.volume(), 1000.0, 1e-6)?;
            let [mn, mx] = a
                .bounding_box()
                .ok_or_else(|| "post-refusal bounding_box: None".to_string())?;
            vec_close("post-refusal bbox min", mn, DVec3::ZERO, 1e-9)?;
            vec_close("post-refusal bbox max", mx, DVec3::new(10.0, 10.0, 10.0), 1e-9)?;
        }
    }
    Ok(())
}

/// Contract §1: a clone is the shared handle (the transform write is
/// visible through it), `deep_clone` is the value-semantics copy,
/// `handle_id` tells them apart. The same assertions on every arm.
fn identity_sharing_and_deep_clone(arm: &dyn ContractArm) -> Result<(), String> {
    let a = arm.cube10();
    let shared = a.clone();
    if a.handle_id() != shared.handle_id() {
        return Err("clone must share the repr cell (handle_id differs)".into());
    }
    if a.handle_id() == a.deep_clone().handle_id() {
        return Err("deep_clone must be a fresh repr cell (handle_id matches)".into());
    }
    if !arm.profile().transform_refuses {
        // The transform writes through the shared repr cell: the clone
        // sees it.
        a.apply_transform(glam::DAffine3::from_translation(DVec3::new(2.0, 0.0, 0.0)));
    } else {
        let refused = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            a.apply_transform(glam::DAffine3::from_translation(DVec3::new(2.0, 0.0, 0.0)));
        }))
        .is_err();
        if !refused {
            return Err("the transform door must refuse on this arm (it wrote)".into());
        }
        // The refusal containment: the model unchanged.
        close("post-refusal volume", a.volume(), 1000.0, 1e-6)?;
        return Ok(());
    }
    close("shared volume (translation-invariant)", shared.volume(), 1000.0, 1e-6)?;
    let [mn, _] = shared
        .bounding_box()
        .ok_or_else(|| "shared bounding_box: None".to_string())?;
    vec_close("clone saw the transform", mn, DVec3::new(2.0, 0.0, 0.0), 1e-9)?;
    // The deep clone is the value-semantics copy of the moved state: its
    // transform leaves the original put.
    let deep = shared.deep_clone();
    deep.apply_transform(glam::DAffine3::from_translation(DVec3::new(0.0, 5.0, 0.0)));
    let [mn, _] = shared
        .bounding_box()
        .ok_or_else(|| "shared bounding_box: None".to_string())?;
    vec_close("deep clone stays independent", mn, DVec3::new(2.0, 0.0, 0.0), 1e-9)?;
    let [mn, _] = deep
        .bounding_box()
        .ok_or_else(|| "deep bounding_box: None".to_string())?;
    vec_close("deep clone moved", mn, DVec3::new(2.0, 5.0, 0.0), 1e-9)?;
    Ok(())
}

/// The display mesh comes out on every arm, and contract §1's mesher-cache
/// clause holds: a clone re-tessellates to the same triangle count (the
/// triangulations are written back into the shared shape).
fn tessellation_serves_a_display_mesh(arm: &dyn ContractArm) -> Result<(), String> {
    let a = arm.cube10();
    let options = rcad_mesh::display::TessellationOptions::default();
    if arm.profile().tess_refuses {
        let refused = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _ = a.tessellate(&options);
        }))
        .is_err();
        if !refused {
            return Err("the tessellate door must refuse on this arm (it answered a mesh)".into());
        }
        return Ok(());
    }
    let t = a.tessellate(&options);
    if t.indices.is_empty() || t.indices.len() % 3 != 0 {
        return Err(format!("no triangle soup in the display mesh ({} indices)", t.indices.len()));
    }
    if t.nodes.is_empty() {
        return Err("no nodes in the display mesh".into());
    }
    let clone = a.clone();
    let t2 = clone.tessellate(&options);
    if t2.indices.len() != t.indices.len() {
        return Err(format!(
            "the clone's re-tessellation disagrees ({} vs {} indices) — the mesher-cache clause of contract §1",
            t2.indices.len(),
            t.indices.len()
        ));
    }
    let profile = arm.profile();
    if profile.tess_edge_lines && t.line_indices.is_empty() {
        return Err("the tessellation carries no edge lines on a topology-capable arm".into());
    }
    if profile.tess_soup_passthrough {
        // The soup IS the display tessellation: exact passthrough counts on
        // the shared cube, no smooth normals, no lines.
        let shape = (t.nodes.len(), t.indices.len(), t.face_ranges.len());
        if shape != (8, 36, 12) {
            return Err(format!("soup passthrough counts {shape:?} != (8, 36, 12)"));
        }
        if !t.normals.is_empty() {
            return Err("the soup must not answer smooth normals".into());
        }
        if !t.line_indices.is_empty() {
            return Err("the soup must not answer edge lines".into());
        }
    }
    Ok(())
}

/// Constructor validation answers `GeometryError::Invalid` — honest input
/// errors at the boundary, never a panic (contract §4).
fn invalid_input_is_an_honest_error(arm: &dyn ContractArm) -> Result<(), String> {
    for (k, case) in arm.invalid_constructors().into_iter().enumerate() {
        if !matches!(case, Err(GeometryError::Invalid(_))) {
            return Err(format!("invalid-constructor case {k}: must answer Invalid"));
        }
    }
    Ok(())
}

/// Contract §5: the container transfer round-trips byte-stably and the
/// decoded body stays usable (the payload tables survive), or the door is
/// an honest refusal on this arm.
fn container_transfer_roundtrip(arm: &dyn ContractArm) -> Result<(), String> {
    let a = arm.cube10();
    match arm.profile().container {
        DoorCap::Serve => {
            let text = a
                .to_container_string()
                .map_err(|e| format!("container encode refused: {e}"))?;
            let back = Body::from_container_string(&text)
                .map_err(|e| format!("container decode refused: {e}"))?;
            if back.face_count() != a.face_count() {
                return Err(format!(
                    "the decoded body lost faces ({} vs {})",
                    back.face_count(),
                    a.face_count()
                ));
            }
            close("decoded volume", back.volume(), 1000.0, 1e-9)?;
            // The decoded body stays boolean-usable with ITS OWN backend:
            // a dangling payload table breaks the DS ingestion of the
            // next boolean (the door refuses cross-backend booleans).
            let tool = arm.tool_box();
            let cut = back
                .boolean(&tool, BoolOp::Cut)
                .map_err(|e| format!("boolean after decode refused: {e}"))?;
            close("post-decode cut volume", cut.volume(), 500.0, 1e-9)?;
        }
        DoorCap::Refuse(_) => {
            match a.to_container_string() {
                Err(GeometryError::Internal(_)) => {}
                Err(e) => {
                    return Err(format!(
                        "the container door must refuse as Internal, got {e}"
                    ))
                }
                Ok(_) => {
                    return Err(
                        "the container door now serves on this arm — retire the ledger note"
                            .into(),
                    )
                }
            }
        }
    }
    Ok(())
}

const PROBES: &[(&str, ProbeFn)] = &[
    ("measures_and_inertia_of_the_shared_cube", measures_and_inertia_of_the_shared_cube),
    ("topology_inventory_answers_the_declared_counts", topology_inventory_answers_the_declared_counts),
    ("booleans_of_identical_cubes", booleans_of_identical_cubes),
    ("identity_sharing_and_deep_clone", identity_sharing_and_deep_clone),
    ("tessellation_serves_a_display_mesh", tessellation_serves_a_display_mesh),
    ("invalid_input_is_an_honest_error", invalid_input_is_an_honest_error),
    ("container_transfer_roundtrip", container_transfer_roundtrip),
];

// ---------------------------------------------------------------------------
// The runner (the gap-ledger layer).
// ---------------------------------------------------------------------------

/// Run the whole probe list over one arm and judge once: every failure is
/// collected first, so one run exposes the COMPLETE contract gap list. The
/// declared gaps are printed into the ledger on every run (a green run
/// still shows what the arm owes the contract); any probe failure turns the
/// arm's test red with the full list.
fn run_arm(arm: &dyn ContractArm) {
    let mut failures: Vec<(String, String)> = Vec::new();
    for (name, probe) in PROBES {
        // A probe panic IS a gap (an unhandled door refusal behind the
        // probe's own pins): catch it and enter it, so one run still
        // exposes the complete list.
        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| probe(arm)));
        match outcome {
            Ok(Ok(())) => {}
            Ok(Err(report)) => failures.push(((*name).to_string(), report)),
            Err(payload) => {
                let msg = payload
                    .downcast_ref::<&str>()
                    .map(|s| s.to_string())
                    .or_else(|| payload.downcast_ref::<String>().cloned())
                    .unwrap_or_else(|| "panic (no message)".to_string());
                failures.push(((*name).to_string(), format!("PANIC: {msg}")));
            }
        }
    }
    let ledger = arm.profile().gap_notes();
    if !ledger.is_empty() {
        let lines = ledger
            .iter()
            .map(|(door, note)| format!("  [declared gap] {door}: {note}"))
            .collect::<Vec<_>>()
            .join("\n");
        eprintln!("contract gap ledger [{}]:\n{lines}", arm.name());
    }
    assert!(
        failures.is_empty(),
        "contract gaps on the {} arm (the same probes pass on their declared arms):\n{}",
        arm.name(),
        failures
            .iter()
            .map(|(probe, report)| format!("  {probe}: {report}"))
            .collect::<Vec<_>>()
            .join("\n")
    );
}

// ---------------------------------------------------------------------------
// The arms (the profile layer's two implementations).
// ---------------------------------------------------------------------------

/// The OCCT-aligned translation chain (the incumbent backend): full
/// topology, booleans and exchange serve.
struct OcctArm;

impl ContractArm for OcctArm {
    fn name(&self) -> &'static str {
        "occt"
    }

    fn profile(&self) -> ArmProfile {
        ArmProfile {
            // The box10 inventory: 8 vertices, 12 edges, 6 faces, one outer
            // wire per face, wrapped in one shell and one solid; the linear
            // walk accumulates the 12 edge lengths.
            topology: TopologyCounts { vertices: 8, edges: 12, faces: 6, wires: 6, solids: 1, shells: 1, linear_measure: 120.0 },
            indexed_vertex_access: true,
            booleans: DoorCap::Serve,
            container: DoorCap::Serve,
            tess_edge_lines: true,
            tess_soup_passthrough: false,
            tess_refuses: false,
            adopt_face_bodies: true,
            adopt_wire_bodies: true,
            edge_summaries: true,
            boolean_identical: true,
            transform_refuses: false,
        }
    }

    fn cube10(&self) -> Body {
        Body::box_solid(10.0, 10.0, 10.0).expect("the occt cube10")
    }

    fn cube10_shifted(&self) -> Body {
        let b = self.cube10();
        b.apply_transform(glam::DAffine3::from_translation(DVec3::new(5.0, 5.0, 5.0)));
        b
    }

    fn invalid_constructors(&self) -> Vec<Result<Body, GeometryError>> {
        vec![
            Body::box_solid(-1.0, 1.0, 1.0),
            Body::box_solid(0.0, 1.0, 1.0),
        ]
    }

    fn tool_box(&self) -> Body {
        Body::box_solid(5.0, 10.0, 10.0).expect("the occt tool box")
    }
}

/// The triangle-soup backend (the display-level second arm): the metric
/// doors serve exact triangle integrals, the topology doors answer honest
/// zeros, the boolean door refuses by design, the container door is the
/// declared gap.
struct SoupArm;

impl ContractArm for SoupArm {
    fn name(&self) -> &'static str {
        "soup"
    }

    fn profile(&self) -> ArmProfile {
        ArmProfile {
            // No topology exists in a soup: every topology door answers the
            // honest zero.
            topology: TopologyCounts { vertices: 0, edges: 0, faces: 0, wires: 0, solids: 0, shells: 0, linear_measure: 0.0 },
            indexed_vertex_access: false,
            // By design (contract-honoring): a topology-less backend refuses
            // the boolean pipeline through the guard — no ledger entry.
            booleans: DoorCap::Refuse(""),
            // Not wired yet: the one declared gap of this arm.
            container: DoorCap::Refuse(
                "the soup container transfer is not wired (backend.rs exchange clause)",
            ),
            tess_edge_lines: false,
            tess_soup_passthrough: true,
            tess_refuses: false,
            adopt_face_bodies: true,
            adopt_wire_bodies: true,
            edge_summaries: true,
            boolean_identical: true,
            transform_refuses: false,
        }
    }

    fn cube10(&self) -> Body {
        soup_cube10()
    }

    fn cube10_shifted(&self) -> Body {
        let b = soup_cube10();
        b.apply_transform(glam::DAffine3::from_translation(DVec3::new(5.0, 5.0, 5.0)));
        b
    }

    fn invalid_constructors(&self) -> Vec<Result<Body, GeometryError>> {
        let nodes = [DVec3::ZERO, DVec3::X * 10.0, DVec3::Y * 10.0];
        vec![
            Body::from_triangle_soup(&nodes, &[]),
            Body::from_triangle_soup(&nodes, &[[0, 1, 7]]),
        ]
    }

    fn tool_box(&self) -> Body {
        let corner = |x: f64, y: f64, z: f64| DVec3::new(x * 5.0, y * 10.0, z * 10.0);
        let nodes = [
            corner(0.0, 0.0, 0.0),
            corner(1.0, 0.0, 0.0),
            corner(1.0, 1.0, 0.0),
            corner(0.0, 1.0, 0.0),
            corner(0.0, 0.0, 1.0),
            corner(1.0, 0.0, 1.0),
            corner(1.0, 1.0, 1.0),
            corner(0.0, 1.0, 1.0),
        ];
        Body::from_triangle_soup(&nodes, &tool_triangles()).expect("the soup tool box")
    }
}

/// The tool box's 12 outward-wound triangles (the [0, 5] x [0, 10]^2 box).
fn tool_triangles() -> [[u32; 3]; 12] {
    [
        [0, 3, 2], [0, 2, 1], // -Z
        [4, 5, 6], [4, 6, 7], // +Z
        [0, 1, 5], [0, 5, 4], // -Y
        [1, 2, 6], [1, 6, 5], // +X
        [2, 3, 7], [2, 7, 6], // +Y
        [3, 0, 4], [3, 4, 7], // -X
    ]
}

/// The [0, 10]^3 cube as a triangle soup: 8 corners, 12 outward-wound
/// triangles (the unit-cube soup scaled by ten — every f64 product stays
/// exact, so the metric anchors hold to the same tolerances).
fn soup_cube10() -> Body {
    let corner = |x: f64, y: f64, z: f64| DVec3::new(x * 10.0, y * 10.0, z * 10.0);
    let nodes = [
        corner(0.0, 0.0, 0.0),
        corner(1.0, 0.0, 0.0),
        corner(1.0, 1.0, 0.0),
        corner(0.0, 1.0, 0.0),
        corner(0.0, 0.0, 1.0),
        corner(1.0, 0.0, 1.0),
        corner(1.0, 1.0, 1.0),
        corner(0.0, 1.0, 1.0),
    ];
    let quads: [[u32; 4]; 6] = [
        [0, 3, 2, 1], // -Z
        [4, 5, 6, 7], // +Z
        [0, 1, 5, 4], // -Y
        [1, 2, 6, 5], // +X
        [2, 3, 7, 6], // +Y
        [3, 0, 4, 7], // -X
    ];
    let mut triangles = Vec::new();
    for quad in &quads {
        triangles.push([quad[0], quad[1], quad[2]]);
        triangles.push([quad[0], quad[2], quad[3]]);
    }
    Body::from_triangle_soup(&nodes, &triangles).expect("the soup cube10")
}

/// The second backend: SolidCore, the SMLib Rust port (crates.io
/// `solidcore`, Apache-2.0). The measures, the topology counts and the
/// booleans serve through its own kernel; the container transfer, the
/// tessellation and the indexed vertex door are the registered gaps of
/// this tranche.
struct SolidCoreArm;

impl ContractArm for SolidCoreArm {
    fn name(&self) -> &'static str {
        "solidcore"
    }

    fn profile(&self) -> ArmProfile {
        ArmProfile {
            // The box10 inventory on the SolidCore kernel: the same
            // solid, shell and face structure as the OCCT arm.
            topology: TopologyCounts {
                vertices: 8,
                edges: 12,
                faces: 6,
                wires: 6,
                solids: 1,
                // The kernel's real shell census: every boundary is
                // modeled twice (material + void mirror) — the pinned
                // cross-kernel structural finding.
                shells: 2,
                linear_measure: 120.0,
            },
            // The arena-order indexed vertex read serves.
            indexed_vertex_access: true,
            booleans: DoorCap::Serve,
            // The SMLib native ASCII brep-file round trip (the owner
            // restamp before the write — the writer's surface/curve
            // tables walk the provenance filter).
            container: DoorCap::Serve,
            // The boundary edges ride the mesh as polylines since the
            // tessellate_boundaries wiring (the box10 answers 24 line
            // indices — one segment per straight edge).
            tess_edge_lines: true,
            tess_soup_passthrough: false,
            tess_refuses: false,
            // The face bodies serve (the strip-to-face build); the wire
            // bodies serve since the edge-level build landed (the direct
            // notification-env route — each face's outer loop edges, as
            // made, on a fresh arena).
            adopt_face_bodies: true,
            adopt_wire_bodies: true,
            // The arena-order edge summaries serve.
            edge_summaries: true,
            // The identical triple serves since the honest-zero resolution
            // (the empty cut answers volume 0 through the census guard —
            // the probe facts: census (0, 0), no shells, no vertices; the
            // OCCT arm's identical cut answers the same ~0 form).
            boolean_identical: true,
            transform_refuses: false,
        }
    }

    fn cube10(&self) -> Body {
        Body::solidcore_box(10.0, 10.0, 10.0).expect("the solidcore cube10")
    }

    fn cube10_shifted(&self) -> Body {
        Body::solidcore_box_at(DVec3::new(5.0, 5.0, 5.0), 10.0, 10.0, 10.0)
            .expect("the solidcore shifted cube10")
    }

    fn invalid_constructors(&self) -> Vec<Result<Body, GeometryError>> {
        vec![
            Body::solidcore_box(-1.0, 1.0, 1.0),
            Body::solidcore_box(0.0, 1.0, 1.0),
        ]
    }

    fn tool_box(&self) -> Body {
        Body::solidcore_box(5.0, 10.0, 10.0).expect("the solidcore tool box")
    }
}

#[test]
fn occt_arm_contract_matrix() {
    run_arm(&OcctArm);
}

#[test]
fn solidcore_arm_contract_matrix() {
    run_arm(&SolidCoreArm);
}

#[test]
fn soup_arm_contract_matrix() {
    run_arm(&SoupArm);
}

/// The adopted face bodies: six single-face bodies off the box10, each
/// a non-solid body (no material — the mass doors answer the honest
/// zero form) carrying its face's area, bbox, counts and dump.
#[test]
/// The solidcore one-shot primitive producers: the FAST pins only — the
/// apex/truncated cone volumes (the analytic fast path answers instantly)
/// and the placement. The curved-surface mass pins (sphere / torus — the
/// numeric ODE integrator at the door's 1e-9 audit accuracy costs ~90s
/// per brep on the fitted patches, where the OCCT gprop path is
/// analytic-instant) run on demand in
/// [`solidcore_curved_primitive_mass_pins`], NOT in this battery.
#[test]
fn solidcore_primitive_producers_answer_analytic_volumes() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;

    // The apex cone: V = pi r^2 h / 3. The truncated cone:
    // V = pi h / 3 (r1^2 + r1 r2 + r2^2).
    let apex = Body::solidcore_cone(DVec3::ZERO, 10.0, 0.0, 30.0).map_err(|e| e.to_string())?;
    close("apex cone volume", apex.volume(), pi * 100.0 * 30.0 / 3.0, eps)?;
    let frustum =
        Body::solidcore_cone(DVec3::ZERO, 10.0, 5.0, 30.0).map_err(|e| e.to_string())?;
    close(
        "frustum volume",
        frustum.volume(),
        pi * 30.0 / 3.0 * (100.0 + 50.0 + 25.0),
        eps,
    )?;
    let [mn, mx] = apex.bounding_box().ok_or("apex cone: no bbox")?;
    if (mn.z).abs() > eps || (mx.z - 30.0).abs() > eps {
        return Err(format!("apex cone z span {mn:?}..{mx:?}"));
    }
    Ok(())
}

/// The solidcore sweep producers (the C2 batch): the extrude/revolve doors
/// over the sketch lowering's profile forms, pinned against the analytic
/// volumes. The rectangle prism, the cylinder (the arc-profile opt-in
/// `linear_sweep_arc_is_cylinder`), the half-disk (the two-segment
/// arc+chord wire), Pappus's ring (a full turn) and its half-turn sector.
#[test]
fn solidcore_sweep_producers_answer_analytic_volumes() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;

    // The rectangle prism: 10 x 20 x 5 = 1000, the z span 0..5.
    let rect = vec![
        rcad_core::ProfileSegment::Line {
            p0: DVec3::ZERO,
            p1: DVec3::new(10.0, 0.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(10.0, 0.0, 0.0),
            p1: DVec3::new(10.0, 20.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(10.0, 20.0, 0.0),
            p1: DVec3::new(0.0, 20.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(0.0, 20.0, 0.0),
            p1: DVec3::ZERO,
        },
    ];
    let prism = rcad_core::Body::solidcore_extrude(&rect, DVec3::Z, 5.0)
        .map_err(|e| e.to_string())?;
    close("rect prism volume", prism.volume(), 1000.0, eps)?;
    assert_eq!(prism.nb_solids(), 1, "the rect prism is one solid");
    let [mn, mx] = prism.bounding_box().ok_or("rect prism: no bbox")?;
    if (mn.z).abs() > eps || (mx.z - 5.0).abs() > eps {
        return Err(format!("rect prism z span {mn:?}..{mx:?}"));
    }

    // The cylinder: a full-circle profile r 10 extruded 5 — V = 500 pi.
    let circle = vec![rcad_core::ProfileSegment::Arc {
        p0: DVec3::new(10.0, 0.0, 0.0),
        p1: DVec3::new(10.0, 0.0, 0.0),
        center: DVec3::ZERO,
        normal: DVec3::Z,
        x_dir: DVec3::X,
        y_dir: DVec3::Y,
        radius: 10.0,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let cyl = rcad_core::Body::solidcore_extrude(&circle, DVec3::Z, 5.0)
        .map_err(|e| e.to_string())?;
    close("cylinder volume", cyl.volume(), 500.0 * pi, eps)?;
    assert_eq!(cyl.nb_solids(), 1, "the cylinder is one solid");

    // The half-disk: arc r 10 over 0..pi closed by its chord, extruded 5 —
    // V = 250 pi (the OCCT door's closed two-segment form).
    let half_disk = vec![
        rcad_core::ProfileSegment::Arc {
            p0: DVec3::new(10.0, 0.0, 0.0),
            p1: DVec3::new(-10.0, 0.0, 0.0),
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: 10.0,
            t0: 0.0,
            t1: pi,
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(-10.0, 0.0, 0.0),
            p1: DVec3::new(10.0, 0.0, 0.0),
        },
    ];
    let dome = rcad_core::Body::solidcore_extrude(&half_disk, DVec3::Z, 5.0)
        .map_err(|e| e.to_string())?;
    close("half-disk volume", dome.volume(), 250.0 * pi, eps)?;
    assert_eq!(dome.nb_solids(), 1, "the half-disk prism is one solid");

    // Pappus's ring: a 10 x 10 square profile with its centroid at r 25
    // (x 20..30, z 0..10) revolved a full turn about z — V = 100 * 2 pi * 25.
    let square = vec![
        DVec3::new(20.0, 0.0, 0.0),
        DVec3::new(30.0, 0.0, 0.0),
        DVec3::new(30.0, 0.0, 10.0),
        DVec3::new(20.0, 0.0, 10.0),
    ];
    let ring = rcad_core::Body::solidcore_revolve(&square, DVec3::ZERO, DVec3::Z, std::f64::consts::TAU)
        .map_err(|e| e.to_string())?;
    close("ring volume", ring.volume(), 5000.0 * pi, 1e-6)?;
    assert_eq!(ring.nb_solids(), 1, "the ring is one solid");

    // The half-turn sector: V = pi * 25 * 100 (Pappus over 180 degrees),
    // capped at both flat ends.
    let sector = rcad_core::Body::solidcore_revolve(&square, DVec3::ZERO, DVec3::Z, pi)
        .map_err(|e| e.to_string())?;
    close("sector volume", sector.volume(), 2500.0 * pi, 1e-6)?;
    assert_eq!(sector.nb_solids(), 1, "the sector is one solid");
    Ok(())
}

/// The segments-form revolve (the arc-meridian arm): the full-circle
/// meridian answers the analytic torus, the half-disk (arc + closing chord)
/// revolved about its diameter answers the sphere in BOTH chain windings
/// (the mirrored arc re-traces the same points), and a spline meridian
/// agrees with the OCCT segments door cross-kernel (the same poles/knots
/// through `from_data` vs the carried-through `Curve3::BSpline`).
#[test]
fn solidcore_revolve_segments_answer_analytic_volumes() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;

    // The torus: a full-circle meridian r 2 centred at R 10 from the z
    // axis, in the XZ plane (the sketch lowering's XZ-datum frame: x_dir X,
    // y_dir Z, normal -Y) — V = 2 pi^2 R r^2 = 80 pi^2.
    let torus_meridian = vec![rcad_core::ProfileSegment::Arc {
        p0: DVec3::new(12.0, 0.0, 0.0),
        p1: DVec3::new(12.0, 0.0, 0.0),
        center: DVec3::new(10.0, 0.0, 0.0),
        normal: DVec3::new(0.0, -1.0, 0.0),
        x_dir: DVec3::X,
        y_dir: DVec3::Z,
        radius: 2.0,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let torus = rcad_core::Body::solidcore_revolve_profile(
        &torus_meridian,
        DVec3::ZERO,
        DVec3::Z,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    close("torus volume", torus.volume(), 80.0 * pi * pi, eps)?;
    assert_eq!(torus.nb_solids(), 1, "the torus is one solid");

    // The sphere: a half-disk meridian (arc r 5 over 0..pi + the closing
    // chord) revolved about the chord (the x axis through the origin) —
    // V = 4/3 pi r^3 = 500 pi / 3, both chain windings.
    for flipped in [false, true] {
        let mut half_disk = vec![
            rcad_core::ProfileSegment::Arc {
                p0: DVec3::new(5.0, 0.0, 0.0),
                p1: DVec3::new(-5.0, 0.0, 0.0),
                center: DVec3::ZERO,
                normal: DVec3::new(0.0, -1.0, 0.0),
                x_dir: DVec3::X,
                y_dir: DVec3::Z,
                radius: 5.0,
                t0: 0.0,
                t1: pi,
            },
            rcad_core::ProfileSegment::Line {
                p0: DVec3::new(-5.0, 0.0, 0.0),
                p1: DVec3::new(5.0, 0.0, 0.0),
            },
        ];
        if flipped {
            // The reversed chain: swap the order and each segment's ends —
            // the arc's t0/t1 swap puts it in the clockwise form whose
            // mirror (the lowering's OCCT-verbatim normalization)
            // re-traces the same points in the reversed order.
            half_disk.reverse();
            for seg in &mut half_disk {
                match seg {
                    rcad_core::ProfileSegment::Line { p0, p1 } => std::mem::swap(p0, p1),
                    rcad_core::ProfileSegment::Arc { p0, p1, t0, t1, .. } => {
                        std::mem::swap(p0, p1);
                        std::mem::swap(t0, t1);
                    }
                    _ => unreachable!("line/arc meridian"),
                }
            }
        }
        let sphere = rcad_core::Body::solidcore_revolve_profile(
            &half_disk,
            DVec3::ZERO,
            DVec3::X,
            std::f64::consts::TAU,
        )
        .map_err(|e| e.to_string())?;
        close(
            "sphere volume",
            sphere.volume(),
            500.0 * pi / 3.0,
            eps,
        )?;
        assert_eq!(sphere.nb_solids(), 1, "the sphere is one solid");
    }

    // The spline meridian: a clamped cubic interpolated through four XZ
    // points (all poles at x > 0, the meridian never crosses the axis),
    // closed by its chord, revolved a full turn — the solidcore sweep and
    // the OCCT segments door answer the SAME volume cross-kernel.
    let curve = rcad_core::spline_curve(
        &[
            DVec3::new(5.0, 0.0, 0.0),
            DVec3::new(8.0, 0.0, 5.0),
            DVec3::new(8.0, 0.0, 10.0),
            DVec3::new(5.0, 0.0, 15.0),
        ],
        None,
        false,
        None,
        false,
        1e-6,
    )
    .map_err(|e| e.to_string())?;
    let spline_meridian = vec![
        rcad_core::ProfileSegment::Spline { curve },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 15.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
        },
    ];
    let sc = rcad_core::Body::solidcore_revolve_profile(
        &spline_meridian,
        DVec3::ZERO,
        DVec3::Z,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let occt = rcad_core::Body::revolve_profile(
        &spline_meridian,
        DVec3::ZERO,
        DVec3::Z,
        360.0,
    )
    .map_err(|e| e.to_string())?;
    // The judge probe (a dense numerical Pappus integral over the rcad
    // spline itself) fixed the truth at 1378.3794040: the solidcore arm
    // answers it to 3.6e-9 relative (the from_data translation is exact),
    // while the OCCT arm's DEFAULT-eps gprop runs 8.9e-4 coarse on a
    // surface of revolution — the cross-check rides the eps form, which
    // converges to within 5e-7 of the same truth.
    let sc_v = sc.volume();
    let oc_v = occt.volume_eps(1e-9);
    if (sc_v - oc_v).abs() > 1e-6 * oc_v.abs() {
        return Err(format!("spline meridian cross-kernel {sc_v} vs {oc_v}"));
    }
    assert_eq!(sc.nb_solids(), 1, "the spline revolve is one solid");
    Ok(())
}

/// The solidcore product doors (the C2.5 integration round): the fillet,
/// chamfer, shell, mirror and loft doors over a box10, pinned against the
/// analytic volumes; the walls/revolve-shell surface bodies against the
/// analytic areas (no material — nb_solids 0).
#[test]
fn solidcore_product_doors_answer_analytic_values() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;
    let box10 = || rcad_core::Body::solidcore_box(10.0, 10.0, 10.0).map_err(|e| e.to_string());

    // The fillet along ONE vertical edge r 2: the corner-sweep loss
    // (4 - pi r^2... the squared-corner minus the quarter cylinder)
    // V = 1000 - (r^2 - pi r^2/4) * 10 = 1000 - (4 - pi) * 10.
    let filleted = box10()?.solidcore_fillet(&[2usize], 2.0).map_err(|e| e.to_string())?;
    close(
        "fillet r2 one-edge volume",
        filleted.volume(),
        1000.0 - (4.0 - pi) * 10.0,
        eps,
    )?;
    assert_eq!(filleted.nb_solids(), 1, "the filleted box is one solid");

    // The chamfer along the SAME edge d 2: V = 1000 - d^2/2 * 10 = 980.
    let chamfered = box10()?.solidcore_chamfer(&[2usize], 2.0).map_err(|e| e.to_string())?;
    close("chamfer d2 one-edge volume", chamfered.volume(), 980.0, eps)?;
    assert_eq!(chamfered.nb_solids(), 1, "the chamfered box is one solid");

    // The shell: thickness 1, the TOP face (z = 10, occurrence 2 in the
    // arena order bottom/top/sides...) — the pin probes the census first:
    // whichever face index the enumeration gives for z=10, the hollow is
    // 1000 - 8*8*9 = 424 when the top is the removed face. Find it from
    // the bbox of each face instead of hard-coding the ordinal.
    let plain = box10()?;
    let faces = plain.face_bodies();
    let mut top_face = None;
    for (i, fb) in faces.iter().enumerate() {
        let Some([mn, mx]) = fb.bounding_box() else {
            continue;
        };
        if (mx.z - 10.0).abs() < 1e-9 && (mn.z - 10.0).abs() < 1e-9 {
            top_face = Some(i);
            break;
        }
    }
    let top = top_face.ok_or("no top face found")?;
    let hollowed = box10()?.solidcore_shell(1.0, &[top]).map_err(|e| e.to_string())?;
    close("shell t1 open-top volume", hollowed.volume(), 424.0, eps)?;
    assert_eq!(hollowed.nb_solids(), 1, "the hollowed box is one solid");

    // The mirror about the x = 0 plane: the box moves to -10..0, V 1000.
    let mirrored = box10()?
        .solidcore_mirrored(DVec3::ZERO, DVec3::X)
        .map_err(|e| e.to_string())?;
    close("mirrored box volume", mirrored.volume(), 1000.0, eps)?;
    let [mn, mx] = mirrored.bounding_box().ok_or("mirror bbox")?;
    if (mn.x + 10.0).abs() > eps || (mx.x).abs() > eps {
        return Err(format!("mirrored box x span {mn:?}..{mx:?}"));
    }

    // The loft: two 10x10 square sections 10 apart, ruled — V = 1000.
    let lo = vec![
        DVec3::new(-5.0, -5.0, 0.0),
        DVec3::new(5.0, -5.0, 0.0),
        DVec3::new(5.0, 5.0, 0.0),
        DVec3::new(-5.0, 5.0, 0.0),
    ];
    let hi: Vec<DVec3> = lo.iter().map(|p| *p + DVec3::new(0.0, 0.0, 10.0)).collect();
    let lofted = rcad_core::Body::solidcore_loft(&[lo.clone(), hi.clone()], true)
        .map_err(|e| e.to_string())?;
    close("ruled loft volume", lofted.volume(), 1000.0, eps)?;
    assert_eq!(lofted.nb_solids(), 1, "the loft is one solid");

    // The smooth (degree 3) loft over the same parallel congruent
    // sections keeps the same volume (no shape change mid-run).
    let smooth = rcad_core::Body::solidcore_loft(&[lo, hi], false).map_err(|e| e.to_string())?;
    close("smooth loft volume", smooth.volume(), 1000.0, eps)?;

    // The extrude WALLS: the rect profile swept 5 uncapped — a sheet of
    // area = perimeter * depth = (2*(10+20)) * 5 = 300, NO material.
    let rect = vec![
        rcad_core::ProfileSegment::Line { p0: DVec3::ZERO, p1: DVec3::new(10.0, 0.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(10.0, 0.0, 0.0), p1: DVec3::new(10.0, 20.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(10.0, 20.0, 0.0), p1: DVec3::new(0.0, 20.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(0.0, 20.0, 0.0), p1: DVec3::ZERO },
    ];
    let walls = rcad_core::Body::solidcore_extrude_walls(&rect, DVec3::Z, 5.0)
        .map_err(|e| e.to_string())?;
    close("walls area", walls.area(), 300.0, eps)?;
    assert_eq!(walls.nb_solids(), 0, "the walls carry no material");

    // The per-axis scale: the box10 scaled (2, 1, 1) about the origin —
    // V = 2000, the x span 0..20.
    let scaled = box10()?.solidcore_scale_factors([2.0, 1.0, 1.0], DVec3::ZERO)
        .map_err(|e| e.to_string())?;
    close("per-axis scale volume", scaled.volume(), 2000.0, eps)?;
    let [mn, mx] = scaled.bounding_box().ok_or("scale bbox")?;
    if (mx.x - 20.0).abs() > eps {
        return Err(format!("scaled x span {mn:?}..{mx:?}"));
    }

    // The variable-radius fillet: ONE edge with a linear law 1 -> 3
    // along its length. The loss integrates the law; the pin cross-checks
    // against the CONSTANT endpoints: V between the r1 and r3 fillets of
    // the same edge (the bounds pin — the exact integral is the kernel's
    // own law evaluation).
    let r1 = 1000.0 - (1.0 - pi / 4.0) * 10.0;
    let r3 = 1000.0 - (9.0 - 9.0 * pi / 4.0) * 10.0;
    let vfillet = box10()?.solidcore_fillet_variable(
        &[2usize],
        1.0,
        &[Some(vec![(0.0, 1.0), (1.0, 3.0)])],
    ).map_err(|e| e.to_string())?;
    let v = vfillet.volume();
    if v <= r3 - eps * r3.abs() || v >= r1 + eps * r1.abs() {
        return Err(format!(
            "variable fillet volume {v} outside the r1..r3 bounds [{r3}, {r1}]"
        ));
    }
    // The 1-sample spec is the constant law: the same volume as the
    // constant door's r2 answer.
    let c2 = box10()?.solidcore_fillet_variable(
        &[2usize],
        2.0,
        &[Some(vec![(0.0, 2.0)])],
    ).map_err(|e| e.to_string())?;
    close("1-sample constant law volume", c2.volume(), 1000.0 - (4.0 - pi) * 10.0, eps)?;

    // The face-plane probe: the box's z=10 face reads (origin z 10, n Z).
    let plain = box10()?;
    let mut plane_probe = None;
    for i in 0..plain.face_count() {
        if let Some((origin, normal)) = plain.solidcore_face_plane(i) {
            if (origin.z - 10.0).abs() < 1e-9 && normal.dot(DVec3::Z).abs() > 0.999 {
                plane_probe = Some((origin, normal));
                break;
            }
        }
    }
    let (po, pn) = plane_probe.ok_or("no z=10 plane face found")?;
    if (pn.z - 1.0).abs() > 1e-9 {
        return Err(format!("top face normal {pn:?}"));
    }
    let _ = po;

    // The revolve SHELL: the 10x10 square at r 20..30 swept a full turn
    // uncapped — the closed band of the four swept edges (two annuli
    // 500*pi each, the cylinders 600*pi + 400*pi) = 2000*pi, the SAME
    // area the OCCT revolve_open_wire_shell arm answers for the closed
    // meridian (probed 2026-12-12). The census is backend vocabulary:
    // the OCCT shell answers solids 0, the SMLib closed-tube census wraps
    // a material region (solids 1) — the same divergence the shell
    // adoption door documents.
    let square = vec![
        DVec3::new(20.0, 0.0, 0.0),
        DVec3::new(30.0, 0.0, 0.0),
        DVec3::new(30.0, 0.0, 10.0),
        DVec3::new(20.0, 0.0, 10.0),
    ];
    let band = rcad_core::Body::solidcore_revolve_shell(&square, DVec3::ZERO, DVec3::Z, std::f64::consts::TAU)
        .map_err(|e| e.to_string())?;
    close("revolve shell area", band.area(), 2000.0 * pi, eps)?;
    Ok(())
}

/// The curved-surface mass pins for the solidcore producers: the sphere
/// (no-pole fitted patches) and the torus against the analytic values.
/// The pre-#14460 RK integrator cost ~90 seconds PER brep at the door's
/// 1e-9 audit accuracy and kept the pin on demand; the #14460 banded
/// Gauss-Kronrod rewrite moved the economics (the 2026-12-12 re-time:
/// BOTH breps green in 7.5 s total, ~24x), so the pin rides the battery.
#[test]
fn solidcore_curved_primitive_mass_pins() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;

    // The full sphere: V = 4/3 pi r^3, A = 4 pi r^2, placed at the centre.
    // The no-pole producer's default construction tolerance leaves a
    // ~1e-7 relative deviation on the fitted patches, so the pin is a
    // relative one.
    let sphere = Body::solidcore_sphere(DVec3::new(1.0, 2.0, 3.0), 10.0)
        .map_err(|e| e.to_string())?;
    close(
        "sphere volume",
        sphere.volume(),
        4.0 / 3.0 * pi * 1000.0,
        4.0 / 3.0 * pi * 1000.0 * eps,
    )?;
    close("sphere area", sphere.area(), 4.0 * pi * 100.0, 4.0 * pi * 100.0 * eps)?;
    let [mn, mx] = sphere.bounding_box().ok_or("sphere: no bbox")?;
    let centre = DVec3::new(1.0, 2.0, 3.0);
    for axis in 0..3 {
        if (mn[axis] - (centre[axis] - 10.0)).abs() > eps
            || (mx[axis] - (centre[axis] + 10.0)).abs() > eps
        {
            return Err(format!("sphere bbox axis {axis}: {mn:?}..{mx:?}"));
        }
    }

    // The torus: V = 2 pi^2 R r^2, A = 4 pi^2 R r — the same relative pin
    // class as the sphere (the analytic integration over the swept surface).
    let torus = Body::solidcore_torus(DVec3::ZERO, 20.0, 5.0).map_err(|e| e.to_string())?;
    close(
        "torus volume",
        torus.volume(),
        2.0 * pi * pi * 20.0 * 25.0,
        2.0 * pi * pi * 20.0 * 25.0 * eps,
    )?;
    close(
        "torus area",
        torus.area(),
        4.0 * pi * pi * 20.0 * 5.0,
        4.0 * pi * pi * 20.0 * 5.0 * eps,
    )?;
    Ok(())
}

fn solidcore_face_adoption_bodies() -> Result<(), String> {
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let adopted = b.face_bodies();
    if adopted.len() != 6 {
        return Err(format!("face_bodies: {} != 6", adopted.len()));
    }
    for (i, f) in adopted.iter().enumerate() {
        if f.face_count() != 1 {
            return Err(format!("adopted {i}: face_count {} != 1", f.face_count()));
        }
        close(&format!("adopted {i} area"), f.area(), 100.0, 1e-9)?;
        close(&format!("adopted {i} volume"), f.volume(), 0.0, 1e-9)?;
        let [mn, mx] = f.bounding_box().ok_or_else(|| format!("adopted {i}: no bbox"))?;
        let diag = (mx - mn).length();
        let sqrt2 = 2.0f64.sqrt();
        let sqrt3 = 3.0f64.sqrt();
        if (diag - 10.0 * sqrt2).abs() > 1e-9 && (diag - 10.0 * sqrt3).abs() > 1e-9 {
            return Err(format!("adopted {i}: odd bbox {mn:?}..{mx:?}"));
        }
        let d = serde_json::from_str::<serde_json::Value>(&f.dump_topology_json())
            .map_err(|e| format!("adopted {i}: dump: {e}"))?;
        if d["summary"]["faces"] != 1 {
            return Err(format!("adopted {i}: dump faces {}", d["summary"]["faces"]));
        }
    }
    Ok(())
}

/// The arena-order edge summaries carry the real content: twelve box
/// edges, distinct endpoint slots, the [0, 10] parameter range, all
/// Line curves.
#[test]
fn solidcore_edge_summaries() -> Result<(), String> {
    use rcad_core::EdgeCurve;
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let edges = b.edges();
    if edges.len() != 12 {
        return Err(format!("edges: {} != 12", edges.len()));
    }
    for (i, e) in edges.iter().enumerate() {
        if e.start == e.end || e.start == usize::MAX || e.end == usize::MAX {
            return Err(format!("edge {i}: bad endpoint slots {}-{}", e.start, e.end));
        }
        if (e.range[1] - e.range[0] - 10.0).abs() > 1e-9 {
            return Err(format!("edge {i}: range {:?} is not a 10-span", e.range));
        }
        if !matches!(e.curve, EdgeCurve::Line { .. }) {
            return Err(format!("edge {i}: not a Line: {:?}", e.curve));
        }
    }
    Ok(())
}

/// The adopted edge bodies: twelve edge-only bodies off the box10, each
/// a non-solid body (no material — the mass doors answer the honest zero
/// form) carrying its edge's length (10 mm), its two corner endpoints,
/// the parameter range and the Line summary.
#[test]
fn solidcore_edge_adoption_bodies() -> Result<(), String> {
    use rcad_core::EdgeCurve;
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let adopted = b.edge_bodies();
    if adopted.len() != 12 {
        return Err(format!("edge_bodies: {} != 12", adopted.len()));
    }
    let corner = |p: DVec3| p.x == 0.0 || p.x == 10.0;
    for (i, e) in adopted.iter().enumerate() {
        if e.edge_count() != 1 {
            return Err(format!("adopted {i}: edge_count {} != 1", e.edge_count()));
        }
        if e.vertex_count() != 2 {
            return Err(format!("adopted {i}: vertex_count {} != 2", e.vertex_count()));
        }
        close(&format!("adopted {i} length"), e.length(), 10.0, 1e-9)?;
        close(&format!("adopted {i} volume"), e.volume(), 0.0, 1e-9)?;
        let [mn, mx] = e.bounding_box().ok_or_else(|| format!("adopted {i}: no bbox"))?;
        if (mx - mn).length() < 10.0 - 1e-9 {
            return Err(format!("adopted {i}: degenerate bbox {mn:?}..{mx:?}"));
        }
        let edges = e.edges();
        if edges.len() != 1 || !matches!(edges[0].curve, EdgeCurve::Line { .. }) {
            return Err(format!("adopted {i}: not a single Line summary"));
        }
        let v0 = e.vertex_point(0).ok_or("no vertex 0")?;
        let v1 = e.vertex_point(1).ok_or("no vertex 1")?;
        for v in [v0, v1] {
            if !corner(v) {
                return Err(format!("adopted {i}: endpoint {v:?} off the box"));
            }
        }
        if (v0 - v1).length() < 10.0 - 1e-9 {
            return Err(format!("adopted {i}: endpoints too close: {v0:?} {v1:?}"));
        }
    }
    Ok(())
}

/// The adopted wire bodies: one per box face — six bodies, each carrying
/// its face's outer loop as four connected edges (shared corners map to
/// one built vertex), the loop's 40 mm accumulated length, and the
/// recursion the OCCT arm's boundary test holds (wire → four edge
/// bodies). A periodic face's seam walks its loop twice, once per
/// direction — the first-seen dedupe answers it once (the cylinder: the
/// side wire carries three edges, the caps one each).
#[test]
fn solidcore_wire_adoption_bodies() -> Result<(), String> {
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let wires = b.wire_bodies();
    if wires.len() != 6 {
        return Err(format!("wire_bodies: {} != 6", wires.len()));
    }
    for (i, w) in wires.iter().enumerate() {
        if w.edge_count() != 4 {
            return Err(format!("wire {i}: edge_count {} != 4", w.edge_count()));
        }
        if w.vertex_count() != 4 {
            return Err(format!("wire {i}: vertex_count {} != 4 (the loop does not connect)", w.vertex_count()));
        }
        close(&format!("wire {i} length"), w.length(), 40.0, 1e-9)?;
        if w.edge_bodies().len() != 4 {
            return Err(format!("wire {i}: recursion answered {} edges", w.edge_bodies().len()));
        }
    }
    // The cylinder: the caps' rim circles (one closed edge, one vertex)
    // and the side face's seam deduped to three.
    let cyl = Body::solidcore_cylinder(DVec3::ZERO, 5.0, 10.0).unwrap();
    let edges = cyl.edge_bodies();
    if edges.len() != 3 {
        return Err(format!("cylinder edge_bodies: {} != 3", edges.len()));
    }
    let closed_rims = edges
        .iter()
        .filter(|e| e.vertex_count() == 1)
        .count();
    if closed_rims != 2 {
        return Err(format!("cylinder: {closed_rims} closed-rim edge bodies != 2"));
    }
    let wires = cyl.wire_bodies();
    if wires.len() != 3 {
        return Err(format!("cylinder wire_bodies: {} != 3", wires.len()));
    }
    let mut side_wires = 0;
    for (i, w) in wires.iter().enumerate() {
        match w.edge_count() {
            1 => close(&format!("cap wire {i} length"), w.length(), 2.0 * std::f64::consts::PI * 5.0, 1e-6)?,
            3 => {
                side_wires += 1;
                // seam 10 + two rim circles 2·31.4159
                close(&format!("side wire {i} length"), w.length(), 10.0 + 2.0 * 2.0 * std::f64::consts::PI * 5.0, 1e-6)?;
            }
            n => return Err(format!("cylinder wire {i}: edge_count {n} is neither a cap nor the side")),
        }
    }
    if side_wires != 1 {
        return Err(format!("cylinder: {side_wires} side wires != 1"));
    }
    Ok(())
}

/// The adopted vertex bodies: eight vertex-only bodies off the box10,
/// each carrying its corner as the live single vertex and the honest
/// zero/empty forms everywhere else (no material, no edges, no faces, no
/// length). The cylinder collapses to its two rim points — the closed
/// rims share the seam's endpoints.
#[test]
fn solidcore_vertex_adoption_bodies() -> Result<(), String> {
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let adopted = b.vertex_bodies();
    if adopted.len() != 8 {
        return Err(format!("vertex_bodies: {} != 8", adopted.len()));
    }
    let corners: Vec<DVec3> = (0..8)
        .map(|i| {
            DVec3::new(
                if i & 1 == 1 { 10.0 } else { 0.0 },
                if i & 2 == 2 { 10.0 } else { 0.0 },
                if i & 4 == 4 { 10.0 } else { 0.0 },
            )
        })
        .collect();
    for (i, v) in adopted.iter().enumerate() {
        if v.vertex_count() != 1 {
            return Err(format!("adopted {i}: vertex_count {} != 1", v.vertex_count()));
        }
        let p = v
            .vertex_point(0)
            .ok_or_else(|| format!("adopted {i}: no live vertex"))?;
        if !corners.iter().any(|c| (*c - p).length() < 1e-9) {
            return Err(format!("adopted {i}: point {p:?} off the box corners"));
        }
        if v.edge_count() != 0 {
            return Err(format!("adopted {i}: edge_count {} != 0", v.edge_count()));
        }
        if v.face_count() != 0 {
            return Err(format!("adopted {i}: face_count {} != 0", v.face_count()));
        }
        if !v.edges().is_empty() {
            return Err(format!("adopted {i}: edge summaries answered"));
        }
        close(&format!("adopted {i} length"), v.length(), 0.0, 1e-9)?;
        close(&format!("adopted {i} volume"), v.volume(), 0.0, 1e-9)?;
    }
    // The cylinder: two rim points (top and bottom), not four — the rims'
    // closed single vertices coincide with the seam's endpoints in the
    // source arena.
    let cyl = Body::solidcore_cylinder(DVec3::ZERO, 5.0, 10.0).unwrap();
    let vs = cyl.vertex_bodies();
    if vs.len() != 2 {
        return Err(format!("cylinder vertex_bodies: {} != 2", vs.len()));
    }
    Ok(())
}

/// The adopted solid bodies: one per material region (the census
/// semantics, the OCCT `subshapes(Solid)` alignment). The box answers
/// its own single solid; the fused disjoint pair answers two solids of
/// 1000 each; the cavity cut answers one solid of 784. The void-side
/// regions and their mirror shells are not adopted.
#[test]
fn solidcore_solid_adoption_bodies() -> Result<(), String> {
    let box10 = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let solids = box10.solid_bodies();
    if solids.len() != 1 {
        return Err(format!("box solid_bodies: {} != 1", solids.len()));
    }
    close("box solid volume", solids[0].volume(), 1000.0, 1e-9)?;
    if solids[0].face_count() != 6 {
        return Err(format!("box solid: face_count {} != 6", solids[0].face_count()));
    }
    // The fused disjoint pair: two material regions, two solid bodies.
    let a = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let b = Body::solidcore_box_at(DVec3::new(20.0, 0.0, 0.0), 10.0, 10.0, 10.0).unwrap();
    let fused = a.boolean(&b, BoolOp::Union).expect("the disjoint fuse");
    let solids = fused.solid_bodies();
    if solids.len() != 2 {
        return Err(format!("fused solid_bodies: {} != 2", solids.len()));
    }
    for (i, s) in solids.iter().enumerate() {
        close(&format!("fused solid {i} volume"), s.volume(), 1000.0, 1e-9)?;
    }
    // The cavity cut: one material region (two shells), one solid body.
    let outer = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let inner = Body::solidcore_box_at(DVec3::new(2.0, 2.0, 2.0), 6.0, 6.0, 6.0).unwrap();
    let cavity = outer.boolean(&inner, BoolOp::Cut).expect("the cavity cut");
    let solids = cavity.solid_bodies();
    if solids.len() != 1 {
        return Err(format!("cavity solid_bodies: {} != 1", solids.len()));
    }
    close("cavity solid volume", solids[0].volume(), 784.0, 1e-9)?;
    if solids[0].face_count() != 12 {
        return Err(format!("cavity solid: face_count {} != 12", solids[0].face_count()));
    }
    Ok(())
}

/// The adopted shell bodies: one per shell of a material region (the
/// OCCT `subshapes(Shell)` alignment — the adoption doors answer the
/// OCCT contract, the census doors carry the structural honesty). The
/// box answers one shell body; the cavity cut answers two (outer +
/// cavity, the OCCT solid-with-hole form). The documented per-arm
/// divergences, both census-level: (a) the strip keeps the region
/// wrapper, so the adopted shell body's `nb_solids` answers 1 where the
/// OCCT Shell body answers 0 (the same vein as the pinned nb_shells
/// 2-vs-1); (b) a stripped shell loses the region's material census, so
/// the cavity shells answer the honest zero volume where the OCCT arm's
/// gprop bare signed integral answers +1000 / -216 (probed 2026-12-12 —
/// the box's shell body aligns at 1000 on both arms, the cavity shells
/// do not, and the honest zero form beats mimicking a signed integral).
#[test]
fn solidcore_shell_adoption_bodies() -> Result<(), String> {
    let box10 = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let shells = box10.shell_bodies();
    if shells.len() != 1 {
        return Err(format!("box shell_bodies: {} != 1", shells.len()));
    }
    close("box shell volume", shells[0].volume(), 1000.0, 1e-9)?;
    close("box shell area", shells[0].area(), 600.0, 1e-9)?;
    if shells[0].face_count() != 6 {
        return Err(format!("box shell: face_count {} != 6", shells[0].face_count()));
    }
    if shells[0].nb_solids() != 1 {
        return Err(format!("box shell body: nb_solids {} != 1 (the documented census divergence)", shells[0].nb_solids()));
    }
    // The cavity cut: two material shells, the honest zero form (see the
    // divergence note above).
    let outer = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let inner = Body::solidcore_box_at(DVec3::new(2.0, 2.0, 2.0), 6.0, 6.0, 6.0).unwrap();
    let cavity = outer.boolean(&inner, BoolOp::Cut).expect("the cavity cut");
    let shells = cavity.shell_bodies();
    if shells.len() != 2 {
        return Err(format!("cavity shell_bodies: {} != 2", shells.len()));
    }
    // The region's native shell order: the outer boundary first, the
    // cavity second. Both answer the honest zero volume (see the
    // divergence note); the areas distinguish them (6×100 outer, 6×36
    // cavity).
    let want_areas = [600.0, 216.0];
    for (i, s) in shells.iter().enumerate() {
        if s.face_count() != 6 {
            return Err(format!("cavity shell {i}: face_count {} != 6", s.face_count()));
        }
        close(&format!("cavity shell {i} volume"), s.volume(), 0.0, 1e-9)?;
        close(&format!("cavity shell {i} area"), s.area(), want_areas[i], 1e-9)?;
    }
    // The fused disjoint pair: two shells (one per region), each the
    // full boundary of its own region (no removal — the census holds).
    let a = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let b = Body::solidcore_box_at(DVec3::new(20.0, 0.0, 0.0), 10.0, 10.0, 10.0).unwrap();
    let fused = a.boolean(&b, BoolOp::Union).expect("the disjoint fuse");
    let shells = fused.shell_bodies();
    if shells.len() != 2 {
        return Err(format!("fused shell_bodies: {} != 2", shells.len()));
    }
    for (i, s) in shells.iter().enumerate() {
        close(&format!("fused shell {i} volume"), s.volume(), 1000.0, 1e-9)?;
    }
    Ok(())
}

/// The display tessellation serves a BOOLEAN RESULT (the realistic
/// path: the shifted twin fuse — the DS-built faces with their UV trims),
/// with the exact mesh bbox and the per-face ranges.
#[test]
fn solidcore_tess_serves_boolean_results() -> Result<(), String> {
    let a = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let b = Body::solidcore_box_at(DVec3::new(5.0, 5.0, 5.0), 10.0, 10.0, 10.0).unwrap();
    let fused = a.boolean(&b, BoolOp::Union).expect("the shifted fuse");
    close("fuse volume", fused.volume(), 1875.0, 1e-6)?;
    let t = fused.tessellate(&rcad_mesh::display::TessellationOptions::default());
    if t.indices.is_empty() || t.indices.len() % 3 != 0 {
        return Err("no triangle soup in the boolean result's mesh".into());
    }
    if t.line_indices.is_empty() {
        return Err("the boolean result's mesh carries no edge lines".into());
    }
    let mut mn = [f32::MAX; 3];
    let mut mx = [f32::MIN; 3];
    for n in &t.nodes {
        for d in 0..3 {
            mn[d] = mn[d].min(n[d]);
            mx[d] = mx[d].max(n[d]);
        }
    }
    vec_close("mesh bbox min", DVec3::new(mn[0] as f64, mn[1] as f64, mn[2] as f64), DVec3::ZERO, 1e-6)?;
    vec_close(
        "mesh bbox max",
        DVec3::new(mx[0] as f64, mx[1] as f64, mx[2] as f64),
        DVec3::new(15.0, 15.0, 15.0),
        1e-6,
    )?;
    Ok(())
}

/// The SolidCore transform forms beyond the shared translation probe: a
/// rotation composes as the delta map (the placement semantics nailed over
/// p5::transform — `point' = origin + u*X + v*Y + w*Z`, the rotation
/// columns map straight in), a uniform scale rides the scale argument, and
/// the non-rigid forms (mirror / shear) are the honest refusal — a wrong
/// write is worse than no write.
#[test]
fn solidcore_transform_forms() -> Result<(), String> {
    // rotZ90 of the box10 at the origin: x' = -y, y' = x ->
    // [-10, 0] x [0, 10] x [0, 10].
    let b = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    b.apply_transform(glam::DAffine3::from_rotation_z(std::f64::consts::FRAC_PI_2));
    let [mn, mx] = b.bounding_box().expect("the rotated bbox");
    vec_close("rotZ90 min", mn, DVec3::new(-10.0, 0.0, 0.0), 1e-9)?;
    vec_close("rotZ90 max", mx, DVec3::new(0.0, 10.0, 10.0), 1e-9)?;
    close("rotZ90 volume", b.volume(), 1000.0, 1e-6)?;

    // A rotation followed by a translation on the same body: the delta
    // composition M2*M1*p (the probe evidence sequence).
    b.apply_transform(glam::DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0)));
    let [mn, _] = b.bounding_box().expect("the composed bbox");
    vec_close("composed min", mn, DVec3::new(10.0, 0.0, 0.0), 1e-9)?;

    // Uniform scale 2: the volume scales by 8, the box spans [0, 20].
    let s = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    s.apply_transform(glam::DAffine3::from_scale(glam::DVec3::splat(2.0)));
    close("scaled volume", s.volume(), 8000.0, 1e-6)?;
    let [mn, mx] = s.bounding_box().expect("the scaled bbox");
    vec_close("scaled min", mn, DVec3::ZERO, 1e-9)?;
    vec_close("scaled max", mx, DVec3::new(20.0, 20.0, 20.0), 1e-9)?;

    // A clone of the scaled body transforms independently (the owner
    // re-issue makes the placement filter pass on a cloned arena — the
    // tranche-1 half-application was a clone with cleared curve owners).
    let c = s.deep_clone();
    c.apply_transform(glam::DAffine3::from_translation(DVec3::new(5.0, 0.0, 0.0)));
    let [mn, _] = c.bounding_box().expect("the clone bbox");
    vec_close("clone moved min", mn, DVec3::new(5.0, 0.0, 0.0), 1e-9)?;
    let [mn, _] = s.bounding_box().expect("the source bbox");
    vec_close("source stayed min", mn, DVec3::ZERO, 1e-9)?;

    // The non-rigid forms refuse (panics), leaving the body unchanged.
    let m = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let mirror_refused = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        m.apply_transform(glam::DAffine3::from_scale(glam::DVec3::new(-1.0, 1.0, 1.0)));
    }))
    .is_err();
    assert!(mirror_refused, "the mirror must refuse");
    let sheared = glam::DAffine3::from_mat3(glam::DMat3::from_cols(
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(1.0, 1.0, 0.0),
        DVec3::new(0.0, 0.0, 1.0),
    ));
    let shear_refused = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        m.apply_transform(sheared);
    }))
    .is_err();
    assert!(shear_refused, "the shear must refuse");
    close("post-refusal volume", m.volume(), 1000.0, 1e-6)?;

    Ok(())
}



/// The asymmetric (two-distance) chamfer on solidcore: the top-front edge
/// of a 10 x 6 x 8 box chamfered d1 = 1 (along the named top face) /
/// d2 = 0.5 removes the triangular prism V = 10 * (1 * 0.5 / 2) — 477.5
/// (the OCCT `Add(Dis1, Dis2, E, F)` form's analytic contract; the OCCT
/// lane's own scenario is one of the recorded chfi3d standing reds, so
/// this pin is single-end). The symmetric-via-asymmetric equivalence pins
/// the LEG convention: d1 = d2 = d answers the same volume the C2.5
/// symmetric door answers at the same legs (two conventions, two doors,
/// one geometry).
#[test]
fn solidcore_asymmetric_chamfer_answers_the_analytic_prism() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    // The top-front edge (y = 0, z = 8, x 0..10) and the top face
    // (z = 8), discovered from the bodies' own bounding boxes (the C2.5
    // shell pin's ordinal discovery form).
    let mut edge_ord = None;
    for (i, eb) in body.edge_bodies().iter().enumerate() {
        let Some([mn, mx]) = eb.bounding_box() else {
            continue;
        };
        if mn.y.abs() < 1e-9
            && mx.y.abs() < 1e-9
            && (mn.z - 8.0).abs() < 1e-9
            && (mx.z - 8.0).abs() < 1e-9
            && mn.x.abs() < 1e-9
            && (mx.x - 10.0).abs() < 1e-9
        {
            edge_ord = Some(i);
        }
    }
    let edge_ord = edge_ord.ok_or("the top-front edge ordinal was not found")?;
    let mut face_ord = None;
    for (i, fb) in body.face_bodies().iter().enumerate() {
        let Some([mn, mx]) = fb.bounding_box() else {
            continue;
        };
        if (mn.z - 8.0).abs() < 1e-9 && (mx.z - 8.0).abs() < 1e-9 {
            face_ord = Some(i);
        }
    }
    let face_ord = face_ord.ok_or("the top face ordinal was not found")?;

    let chamfered = body
        .solidcore_chamfer_asymmetric(&[edge_ord], face_ord, 1.0, 0.5)
        .map_err(|e| e.to_string())?;
    close("asymmetric chamfer volume", chamfered.volume(), 477.5, 1e-6)?;
    assert_eq!(chamfered.nb_solids(), 1, "the chamfered box is one solid");

    // d1 = d2 = 2: the 45-degree chamfer both doors answer at legs 2.
    let both = body
        .solidcore_chamfer_asymmetric(&[edge_ord], face_ord, 2.0, 2.0)
        .map_err(|e| e.to_string())?;
    let sym = body
        .solidcore_chamfer(&[edge_ord], 2.0)
        .map_err(|e| e.to_string())?;
    close(
        "symmetric-via-asymmetric equivalence",
        both.volume(),
        sym.volume(),
        1e-9,
    )?;
    close("symmetric legs volume", both.volume(), 480.0 - 10.0 * 2.0, 1e-6)?;
    Ok(())
}

/// The distance-angle chamfer on solidcore: the top-front edge of a
/// 10 x 6 x 8 box with distance 1 (along the named top face) and angle
/// 45 degrees answers the same legs as the symmetric chamfer at 1, and a
/// 30-degree angle gives the right-wedge second leg d * tan(30 deg).
#[test]
fn solidcore_distance_angle_chamfer_answers_the_analytic_prism() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    let mut edge_ord = None;
    for (i, eb) in body.edge_bodies().iter().enumerate() {
        let Some([mn, mx]) = eb.bounding_box() else {
            continue;
        };
        if mn.y.abs() < 1e-9
            && mx.y.abs() < 1e-9
            && (mn.z - 8.0).abs() < 1e-9
            && (mx.z - 8.0).abs() < 1e-9
            && mn.x.abs() < 1e-9
            && (mx.x - 10.0).abs() < 1e-9
        {
            edge_ord = Some(i);
        }
    }
    let edge_ord = edge_ord.ok_or("the top-front edge ordinal was not found")?;
    let mut face_ord = None;
    for (i, fb) in body.face_bodies().iter().enumerate() {
        let Some([mn, mx]) = fb.bounding_box() else {
            continue;
        };
        if (mn.z - 8.0).abs() < 1e-9 && (mx.z - 8.0).abs() < 1e-9 {
            face_ord = Some(i);
        }
    }
    let face_ord = face_ord.ok_or("the top face ordinal was not found")?;
    let deg = std::f64::consts::PI / 180.0;

    let forty_five = body
        .solidcore_chamfer_distance_angle(&[edge_ord], face_ord, 1.0, 45.0 * deg)
        .map_err(|e| e.to_string())?;
    close(
        "distance-angle 45 volume",
        forty_five.volume(),
        480.0 - 10.0 * 1.0 * 1.0 / 2.0,
        1e-6,
    )?;
    assert_eq!(forty_five.nb_solids(), 1, "the chamfered box is one solid");

    let thirty = body
        .solidcore_chamfer_distance_angle(&[edge_ord], face_ord, 1.0, 30.0 * deg)
        .map_err(|e| e.to_string())?;
    let leg2 = 30.0_f64.to_radians().tan();
    close(
        "distance-angle 30 volume",
        thirty.volume(),
        480.0 - 10.0 * 1.0 * leg2 / 2.0,
        1e-6,
    )?;

    let refused = body.solidcore_chamfer_distance_angle(&[edge_ord], face_ord, 1.0, 0.0);
    assert!(refused.is_err(), "zero angle must be refused");
    Ok(())
}

/// The segments-form revolve SHELL (the surface variant's walls upgrade):
/// the full-circle meridian r 2 at R 10 about z swept UNCAPPED answers the
/// analytic torus surface 4 pi^2 R r = 80 pi^2 on BOTH backends (the OCCT
/// wire-form sweep / the solidcore uncapped rotational sweep) — the same
/// segments both kernels' document surface variants route through. The
/// census stays backend vocabulary (the SMLib closed tube answers one
/// solid, the OCCT wire sweep a shell with zero solids); the pin reads
/// the area.
#[test]
fn revolve_segments_shell_answers_the_analytic_area() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;
    let torus_meridian = vec![rcad_core::ProfileSegment::Arc {
        p0: DVec3::new(12.0, 0.0, 0.0),
        p1: DVec3::new(12.0, 0.0, 0.0),
        center: DVec3::new(10.0, 0.0, 0.0),
        normal: DVec3::new(0.0, -1.0, 0.0),
        x_dir: DVec3::X,
        y_dir: DVec3::Z,
        radius: 2.0,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let occt = rcad_core::Body::revolve_segments_surface(
        &torus_meridian,
        DVec3::ZERO,
        DVec3::Z,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    close("occt torus shell area", occt.area(), 80.0 * pi * pi, eps)?;
    let sc = rcad_core::Body::solidcore_revolve_profile_shell(
        &torus_meridian,
        DVec3::ZERO,
        DVec3::Z,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    close("solidcore torus shell area", sc.area(), 80.0 * pi * pi, eps)?;
    Ok(())
}


/// The solidcore derived-face MATCHER: the rectangle prism's four walls
/// match their own segments (distinct arena ordinals) and the two caps
/// classify start/end by the sweep offset; the cylinder's single
/// full-circle segment matches its one lateral wall. The construction
/// order never enters (the sampling distances decide).
#[test]
fn solidcore_extrude_face_matches_answer_the_arena_ordinals() -> Result<(), String> {
    let rect = vec![
        rcad_core::ProfileSegment::Line { p0: DVec3::ZERO, p1: DVec3::new(10.0, 0.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(10.0, 0.0, 0.0), p1: DVec3::new(10.0, 20.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(10.0, 20.0, 0.0), p1: DVec3::new(0.0, 20.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(0.0, 20.0, 0.0), p1: DVec3::ZERO },
    ];
    let prism = rcad_core::Body::solidcore_extrude(&rect, DVec3::Z, 5.0).map_err(|e| e.to_string())?;
    let (walls, start, end) = prism
        .solidcore_extrude_face_matches(&rect, DVec3::Z, 5.0, DVec3::ZERO)
        .map_err(|e| e.to_string())?;
    assert!(walls.iter().all(|w| w.is_some()), "all four walls match: {walls:?}");
    let mut ordinals: Vec<usize> = walls.iter().filter_map(|w| *w).collect();
    ordinals.sort_unstable();
    ordinals.dedup();
    assert_eq!(ordinals.len(), 4, "the walls are distinct faces: {ordinals:?}");
    let (s_cap, e_cap) = (start.expect("start cap"), end.expect("end cap"));
    assert!(!ordinals.contains(&s_cap) && !ordinals.contains(&e_cap), "the caps are not walls");
    assert_ne!(s_cap, e_cap, "the caps are distinct");

    // The cylinder: one full-circle segment, one lateral wall, two caps.
    let circle = vec![rcad_core::ProfileSegment::Arc {
        p0: DVec3::new(10.0, 0.0, 0.0),
        p1: DVec3::new(10.0, 0.0, 0.0),
        center: DVec3::ZERO,
        normal: DVec3::Z,
        x_dir: DVec3::X,
        y_dir: DVec3::Y,
        radius: 10.0,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let cyl = rcad_core::Body::solidcore_extrude(&circle, DVec3::Z, 5.0).map_err(|e| e.to_string())?;
    let (walls, start, end) = cyl
        .solidcore_extrude_face_matches(&circle, DVec3::Z, 5.0, DVec3::ZERO)
        .map_err(|e| e.to_string())?;
    assert_eq!(walls.len(), 1);
    assert!(walls[0].is_some(), "the lateral wall matches");
    assert!(start.is_some() && end.is_some(), "both caps classify");
    Ok(())
}

/// The solidcore revolve's derived-face matches (the analytic matcher):
/// the sweep puts the native analytic surfaces on the faces, so the SAME
/// criteria family the OCCT arm runs names every wall from its segment's
/// expected revolution family — the axial lines the cylinders, the radial
/// lines the planes, the slanted line the cone, the axis-centred arc the
/// sphere, the off-axis circle the torus — and the partial-turn caps
/// classify by their plane's angle about the axis. A segment with no
/// analytic family (the spline) mints no name.
#[test]
fn solidcore_revolve_face_matches_answer_the_analytic_family() -> Result<(), String> {
    let rect = vec![
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(2.0, 0.0, 0.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 0.0),
            p1: DVec3::new(5.0, 0.0, 8.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 8.0),
            p1: DVec3::new(2.0, 0.0, 8.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(2.0, 0.0, 8.0),
            p1: DVec3::new(2.0, 0.0, 0.0),
        },
    ];
    let world_normal = DVec3::new(0.0, -1.0, 0.0);
    let axis_origin = DVec3::ZERO;
    let axis = DVec3::Z;

    // Full turn: the four walls (bottom plane, outer cylinder, top plane,
    // inner cylinder) and NO caps — the profile plane is internal.
    let full = rcad_core::Body::solidcore_revolve_profile(
        &rect,
        axis_origin,
        axis,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = full
        .solidcore_revolve_face_matches(&rect, axis_origin, axis, std::f64::consts::TAU, world_normal)
        .map_err(|e| e.to_string())?;
    assert!(walls.iter().all(|w| w.is_some()), "all four walls match: {walls:?}");
    let mut ordinals: Vec<usize> = walls.iter().filter_map(|w| *w).collect();
    ordinals.sort_unstable();
    ordinals.dedup();
    assert_eq!(ordinals.len(), 4, "the walls are distinct faces: {ordinals:?}");
    assert!(start.is_none() && end.is_none(), "a full turn has no caps");

    // Quarter turn: the four walls keep their matches and the two caps
    // classify apart from them (the start plane carries the profile, the
    // end plane its rotation).
    let quarter = rcad_core::Body::solidcore_revolve_profile(
        &rect,
        axis_origin,
        axis,
        std::f64::consts::FRAC_PI_2,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = quarter
        .solidcore_revolve_face_matches(
            &rect,
            axis_origin,
            axis,
            std::f64::consts::FRAC_PI_2,
            world_normal,
        )
        .map_err(|e| e.to_string())?;
    assert!(walls.iter().all(|w| w.is_some()), "all four walls match: {walls:?}");
    let mut ordinals: Vec<usize> = walls.iter().filter_map(|w| *w).collect();
    ordinals.sort_unstable();
    ordinals.dedup();
    assert_eq!(ordinals.len(), 4, "the walls are distinct faces: {ordinals:?}");
    let (s_cap, e_cap) = (start.expect("start cap"), end.expect("end cap"));
    assert!(!ordinals.contains(&s_cap) && !ordinals.contains(&e_cap), "the caps are not walls");
    assert_ne!(s_cap, e_cap, "the caps are distinct");

    // The slant triangle: the slanted line answers the cone, the axial
    // line the cylinder, the radial line the plane — three distinct walls.
    let tri = vec![
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(2.0, 0.0, 0.0),
            p1: DVec3::new(5.0, 0.0, 8.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 8.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 0.0),
            p1: DVec3::new(2.0, 0.0, 0.0),
        },
    ];
    let cone_body = rcad_core::Body::solidcore_revolve_profile(
        &tri,
        axis_origin,
        axis,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = cone_body
        .solidcore_revolve_face_matches(&tri, axis_origin, axis, std::f64::consts::TAU, world_normal)
        .map_err(|e| e.to_string())?;
    assert!(walls.iter().all(|w| w.is_some()), "all three walls match: {walls:?}");
    let mut ordinals: Vec<usize> = walls.iter().filter_map(|w| *w).collect();
    ordinals.sort_unstable();
    ordinals.dedup();
    assert_eq!(ordinals.len(), 3, "the walls are distinct faces: {ordinals:?}");
    assert!(start.is_none() && end.is_none());

    // The torus (the closed circle meridian r 2 @ R 10): one wall, no caps
    // on the full turn; wall + two caps on the quarter.
    let circle = vec![rcad_core::ProfileSegment::Arc {
        p0: DVec3::new(12.0, 0.0, 0.0),
        p1: DVec3::new(12.0, 0.0, 0.0),
        center: DVec3::new(10.0, 0.0, 0.0),
        normal: world_normal,
        x_dir: DVec3::X,
        y_dir: DVec3::Z,
        radius: 2.0,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let torus = rcad_core::Body::solidcore_revolve_profile(
        &circle,
        axis_origin,
        axis,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = torus
        .solidcore_revolve_face_matches(&circle, axis_origin, axis, std::f64::consts::TAU, world_normal)
        .map_err(|e| e.to_string())?;
    assert_eq!(walls.len(), 1);
    assert!(walls[0].is_some(), "the torus wall matches");
    assert!(start.is_none() && end.is_none(), "a full turn has no caps");
    let torus_quarter = rcad_core::Body::solidcore_revolve_profile(
        &circle,
        axis_origin,
        axis,
        std::f64::consts::FRAC_PI_2,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = torus_quarter
        .solidcore_revolve_face_matches(
            &circle,
            axis_origin,
            axis,
            std::f64::consts::FRAC_PI_2,
            world_normal,
        )
        .map_err(|e| e.to_string())?;
    assert!(walls[0].is_some(), "the torus wall matches");
    let (s_cap, e_cap) = (start.expect("start cap"), end.expect("end cap"));
    assert_ne!(s_cap, e_cap, "the caps are distinct");
    assert!(Some(s_cap) != walls[0] && Some(e_cap) != walls[0], "the caps are not the wall");

    // The sphere (the half-disk meridian about its chord axis): the arc
    // centred ON the axis answers the sphere, the chord rides the axis and
    // sweeps no wall.
    let half_disk = vec![
        rcad_core::ProfileSegment::Arc {
            p0: DVec3::new(5.0, 0.0, 0.0),
            p1: DVec3::new(-5.0, 0.0, 0.0),
            center: DVec3::ZERO,
            normal: world_normal,
            x_dir: DVec3::X,
            y_dir: DVec3::Z,
            radius: 5.0,
            t0: 0.0,
            t1: std::f64::consts::PI,
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(-5.0, 0.0, 0.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
        },
    ];
    let sphere = rcad_core::Body::solidcore_revolve_profile(
        &half_disk,
        axis_origin,
        DVec3::X,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let (walls, start, end) = sphere
        .solidcore_revolve_face_matches(&half_disk, axis_origin, DVec3::X, std::f64::consts::TAU, world_normal)
        .map_err(|e| e.to_string())?;
    assert!(walls[0].is_some(), "the sphere wall matches");
    assert!(walls[1].is_none(), "the on-axis chord sweeps no wall: {walls:?}");
    assert!(start.is_none() && end.is_none());

    // The spline meridian: no analytic family — the matcher mints no wall
    // for it (the chord's cylinder still matches).
    let curve = rcad_core::spline_curve(
        &[
            DVec3::new(5.0, 0.0, 0.0),
            DVec3::new(8.0, 0.0, 5.0),
            DVec3::new(8.0, 0.0, 10.0),
            DVec3::new(5.0, 0.0, 15.0),
        ],
        None,
        false,
        None,
        false,
        1e-6,
    )
    .map_err(|e| e.to_string())?;
    let spline_meridian = vec![
        rcad_core::ProfileSegment::Spline { curve },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(5.0, 0.0, 15.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
        },
    ];
    let sc = rcad_core::Body::solidcore_revolve_profile(
        &spline_meridian,
        axis_origin,
        axis,
        std::f64::consts::TAU,
    )
    .map_err(|e| e.to_string())?;
    let (walls, _start, _end) = sc
        .solidcore_revolve_face_matches(&spline_meridian, axis_origin, axis, std::f64::consts::TAU, world_normal)
        .map_err(|e| e.to_string())?;
    assert!(walls[0].is_none(), "the spline mints no wall: {walls:?}");
    assert!(walls[1].is_some(), "the chord's cylinder matches");

    Ok(())
}

/// The boolean carry's same-surface predicate (the shared
/// `surfaces_equivalent`): the analytic family agrees on its parameters —
/// planes in sign-free normal and offset, cylinders/cones in axis and
/// on-axis placement plus their radii (the cone also in the signed
/// semi-angle), spheres in centre and radius, tori in axis, on-axis
/// placement and both radii — and everything else misses.
#[test]
fn surfaces_equivalent_answers_the_analytic_family() {
    use rcad_core::profile_features::surfaces_equivalent;
    use rcad_core::geom_math::{
        ConicalSurface, CylindricalSurface, Plane, SphericalSurface, Surface3, ToroidalSurface,
    };
    let plane = |ox: f64, oy: f64, oz: f64| {
        Surface3::Plane(Plane::new(
            glam::DVec3::new(ox, oy, oz),
            glam::DVec3::Y,
        ))
    };
    assert!(
        surfaces_equivalent(Some(&plane(2.0, 0.0, 3.0)), Some(&plane(-1.0, 0.0, 1.0))),
        "the same plane, any in-plane origin"
    );
    assert!(
        !surfaces_equivalent(Some(&plane(2.0, 0.0, 3.0)), Some(&plane(2.0, 1.0, 3.0))),
        "a different offset misses"
    );

    let cyl = |ox: f64, oz: f64, r: f64| {
        Surface3::Cylinder(CylindricalSurface {
            origin: glam::DVec3::new(ox, 0.0, oz),
            axis: glam::DVec3::Z,
            radius: r,
            ref_dir: glam::DVec3::X,
            y_dir: None,
        })
    };
    assert!(
        surfaces_equivalent(Some(&cyl(3.0, 0.0, 2.0)), Some(&cyl(3.0, 7.0, 2.0))),
        "the same cylinder, any axial origin"
    );
    assert!(
        !surfaces_equivalent(Some(&cyl(3.0, 0.0, 2.0)), Some(&cyl(4.0, 0.0, 2.0))),
        "a shifted axis misses"
    );
    assert!(
        !surfaces_equivalent(Some(&cyl(3.0, 0.0, 2.0)), Some(&cyl(3.0, 0.0, 2.5))),
        "a different radius misses"
    );

    let cone = |r: f64, half: f64| {
        Surface3::Cone(ConicalSurface {
            apex: glam::DVec3::ZERO,
            axis: glam::DVec3::Z,
            radius: r,
            half_angle_rad: half,
            ref_dir: glam::DVec3::X,
            y_dir: None,
        })
    };
    assert!(
        surfaces_equivalent(Some(&cone(2.0, 0.3)), Some(&cone(2.0, 0.3))),
        "the same cone matches"
    );
    assert!(
        !surfaces_equivalent(Some(&cone(2.0, 0.3)), Some(&cone(2.0, 0.4))),
        "a different semi-angle misses"
    );
    assert!(
        !surfaces_equivalent(Some(&cone(2.0, 0.3)), Some(&cone(2.5, 0.3))),
        "a different reference radius misses"
    );

    let sphere = |cx: f64, r: f64| {
        Surface3::Sphere(SphericalSurface {
            center: glam::DVec3::new(cx, 0.0, 0.0),
            axis: glam::DVec3::Z,
            radius: r,
            ref_dir: glam::DVec3::X,
            y_dir: None,
        })
    };
    assert!(
        surfaces_equivalent(Some(&sphere(1.0, 5.0)), Some(&sphere(1.0, 5.0))),
        "the same sphere matches"
    );
    assert!(
        !surfaces_equivalent(Some(&sphere(1.0, 5.0)), Some(&sphere(2.0, 5.0))),
        "a shifted centre misses"
    );

    let torus = |major: f64, minor: f64| {
        Surface3::Torus(ToroidalSurface {
            center: glam::DVec3::ZERO,
            axis: glam::DVec3::Z,
            ref_dir: glam::DVec3::X,
            major_radius: major,
            minor_radius: minor,
            y_dir: None,
        })
    };
    assert!(
        surfaces_equivalent(Some(&torus(10.0, 2.0)), Some(&torus(10.0, 2.0))),
        "the same torus matches"
    );
    assert!(
        !surfaces_equivalent(Some(&torus(10.0, 2.0)), Some(&torus(10.0, 2.5))),
        "a different tube radius misses"
    );

    // Cross-kind faces never match, and non-analytic answers miss.
    assert!(!surfaces_equivalent(
        Some(&cyl(3.0, 0.0, 2.0)),
        Some(&cone(2.0, 0.3))
    ));
    assert!(!surfaces_equivalent(None, Some(&plane(0.0, 0.0, 0.0))));
    assert!(!surfaces_equivalent(Some(&plane(0.0, 0.0, 0.0)), None));
}

/// The drafted extrude (the taper producer): the walls taper by the
/// authored angle over the depth, so the exact volume is the base square
/// integrated over the linearly-scaling cross-section — inner (positive)
/// shrinks, outer (negative) grows, both closed forms over t = tan(5 deg).
#[test]
fn solidcore_extrude_draft_answers_the_analytic_taper() -> Result<(), String> {
    let sq = vec![
        rcad_core::ProfileSegment::Line {
            p0: DVec3::ZERO,
            p1: DVec3::new(10.0, 0.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(10.0, 0.0, 0.0),
            p1: DVec3::new(10.0, 10.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(10.0, 10.0, 0.0),
            p1: DVec3::new(0.0, 10.0, 0.0),
        },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(0.0, 10.0, 0.0),
            p1: DVec3::ZERO,
        },
    ];
    let t = 5.0f64.to_radians().tan();
    // Inner (+5 deg): A(z) = (10 - 2 z t)^2, V = 1000 - 2000 t + (4000/3) t^2.
    let inner = rcad_core::Body::solidcore_extrude_draft(&sq, DVec3::Z, 10.0, 5.0)
        .map_err(|e| e.to_string())?;
    let want_inner = 1000.0 - 2000.0 * t + (4000.0 / 3.0) * t * t;
    close(
        "inner draft volume",
        inner.volume(),
        want_inner,
        1e-6,
    )?;
    assert_eq!(inner.nb_solids(), 1, "one drafted solid");
    // Outer (-5 deg): A(z) = (10 + 2 z t)^2.
    let outer = rcad_core::Body::solidcore_extrude_draft(&sq, DVec3::Z, 10.0, -5.0)
        .map_err(|e| e.to_string())?;
    let want_outer = 1000.0 + 2000.0 * t + (4000.0 / 3.0) * t * t;
    close(
        "outer draft volume",
        outer.volume(),
        want_outer,
        1e-6,
    )?;
    Ok(())
}

/// The real STEP arm: the crate's own native writer
/// (`solidcore_step_export::brep_to_model` + `write`, AP203) through
/// [`Body::solidcore_step_text`] — the analytic primitives (the box's
/// planes and lines, the cylinder's cone-kind lateral and ellipse edges,
/// the torus) export as real ISO-10303-21 text and the OCCT STEP reader
/// parses them back to the same analytic volumes — the cross-kernel
/// STEP round-trip, the exchange form the whole runway stood on.
#[test]
fn solidcore_step_text_roundtrips_across_the_kernel() -> Result<(), String> {
    let pi = std::f64::consts::PI;
    let eps = 1e-6;
    let cases: [(&str, rcad_core::Body, f64); 3] = [
        (
            "box",
            rcad_core::Body::solidcore_box(10.0, 10.0, 10.0).map_err(|e| e.to_string())?,
            1000.0,
        ),
        (
            "cylinder",
            rcad_core::Body::solidcore_cylinder(DVec3::ZERO, 10.0, 5.0)
                .map_err(|e| e.to_string())?,
            500.0 * pi,
        ),
        (
            "torus",
            rcad_core::Body::solidcore_torus(DVec3::ZERO, 20.0, 5.0).map_err(|e| e.to_string())?,
            2.0 * pi * pi * 20.0 * 25.0,
        ),
    ];
    for (label, body, expected) in cases {
        let text = body.solidcore_step_text().map_err(|e| e.to_string())?;
        assert!(
            text.contains("ISO-10303-21"),
            "{label}: a real STEP text"
        );
        assert!(
            text.contains("MANIFOLD_SOLID_BREP"),
            "{label}: a solid product"
        );
        let back = rcad_io_step::import_step_string(&text)
            .map_err(|e| format!("{label} reparse: {e}"))?;
        close(
            &format!("{label} cross-kernel step volume"),
            back.volume(),
            expected,
            eps,
        )?;
    }
    Ok(())
}

// ---- the analysis view family's solidcore half (the outline bridge over
// the solidcore-ops hidden-line feeding chain + the grouped curvature
// grids). The outline's screen frame is the view's own (`View::new`:
// screen x = normalize(dir x up), screen y = x x dir), so for dir = +Y,
// up = Z the screen reads (p.x, p.z). ----

/// The box 10 x 6 x 8 at the origin corner in the +Y view: the visible
/// outline is the near face's (y = 0) four edges — the screen rectangle
/// [0, 10] x [0, 8] — the far face's edges hidden, the four side edges
/// degenerate (parallel to the view). Every visible endpoint lies on the
/// rectangle boundary and all four corners are covered.
#[test]
fn solidcore_outline_answers_the_projected_rectangle() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    let segs = body
        .solidcore_outline_segments(DVec3::new(0.0, 1.0, 0.0), DVec3::new(0.0, 0.0, 1.0))
        .map_err(|e| e.to_string())?;
    assert!(!segs.is_empty(), "the box outline is not empty");
    let mut ends: Vec<DVec2> = Vec::new();
    for [a, b] in &segs {
        for p in [a, b] {
            let on_x = p.x.abs() < 1e-9 || (p.x - 10.0).abs() < 1e-9;
            let on_z = p.y.abs() < 1e-9 || (p.y - 8.0).abs() < 1e-9;
            assert!(
                (on_x || on_z)
                    && (-1e-9..=10.0 + 1e-9).contains(&p.x)
                    && (-1e-9..=8.0 + 1e-9).contains(&p.y),
                "endpoint {p:?} off the projected rectangle"
            );
            if !ends.iter().any(|c| c.distance(*p) < 1e-9) {
                ends.push(*p);
            }
        }
    }
    for (cx, cz) in [(0.0, 0.0), (10.0, 0.0), (0.0, 8.0), (10.0, 8.0)] {
        assert!(
            ends.iter()
                .any(|c| (c.x - cx).abs() < 1e-9 && (c.y - cz).abs() < 1e-9),
            "corner ({cx}, {cz}) not covered: {ends:?}"
        );
    }
    Ok(())
}

/// The cylinder r 5 h 10 (axis z, origin corner base) in the +X view
/// (screen x = -p.y, screen y = p.z): the two wall silhouette generator
/// lines stand at screen x = ∓5 spanning z 0..10, the two rim circles
/// project edge-on to the horizontal segments at z = 0 and z = 10
/// spanning screen x -5..5 (the near half, the far half hidden — both
/// halves project onto the same segment).
#[test]
fn solidcore_outline_answers_the_cylinder_silhouette() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_cylinder(DVec3::ZERO, 5.0, 10.0)
        .map_err(|e| e.to_string())?;
    let segs = body
        .solidcore_outline_segments(DVec3::new(1.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 1.0))
        .map_err(|e| e.to_string())?;
    assert!(!segs.is_empty(), "the cylinder outline is not empty");
    // The silhouette walls: vertical segments standing at screen x ±5.
    let mut walls = 0;
    for sx in [-5.0f64, 5.0] {
        let stand = segs.iter().any(|[a, b]| {
            (a.x - sx).abs() < 1e-6
                && (b.x - sx).abs() < 1e-6
                && ((a.y - 0.0).abs() < 1e-6 && (b.y - 10.0).abs() < 1e-6
                    || (a.y - 10.0).abs() < 1e-6 && (b.y - 0.0).abs() < 1e-6)
        });
        if stand {
            walls += 1;
        }
    }
    assert_eq!(walls, 2, "two wall silhouette lines at screen x ±5: {segs:?}");
    // The rims: horizontal segments at z = 0 and z = 10 spanning the diameter.
    for sz in [0.0f64, 10.0] {
        assert!(
            segs.iter().any(|[a, b]| {
                (a.y - sz).abs() < 1e-6
                    && (b.y - sz).abs() < 1e-6
                    && ((a.x + 5.0).abs() < 1e-6)
                    && ((b.x - 5.0).abs() < 1e-6)
            }),
            "no rim segment at z = {sz}: {segs:?}"
        );
    }
    Ok(())
}

/// The sphere r 12 at the origin in the +Y view: the fitted-analytic
/// recognition turns the no-pole spline patches into their sphere, and
/// the silhouette is the r 12 circle — every visible endpoint on it, the
/// full extent covered (the flattening answers the arc endpoints
/// exactly, so the pin reads the endpoint distance).
#[test]
fn solidcore_outline_answers_the_sphere_silhouette() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_sphere(DVec3::ZERO, 12.0).map_err(|e| e.to_string())?;
    let segs = body
        .solidcore_outline_segments(DVec3::new(0.0, 1.0, 0.0), DVec3::new(0.0, 0.0, 1.0))
        .map_err(|e| e.to_string())?;
    assert!(!segs.is_empty(), "the sphere outline is not empty");
    let mut max_len = 0.0f64;
    for [a, b] in &segs {
        for p in [a, b] {
            let len = p.length();
            assert!(
                (len - 12.0).abs() < 1e-5,
                "endpoint {p:?} off the r 12 silhouette (|p| = {len})"
            );
            max_len = max_len.max(len);
        }
    }
    assert!((max_len - 12.0).abs() < 1e-6, "full extent reached: {max_len}");
    Ok(())
}

/// A spline scene (the smooth loft's BSpline faces) refuses the outline
/// structured: the crate draws the analytic rest but the spline faces'
/// silhouettes are missing and their occlusion only uncertain — the
/// bridge never presents that partial visibility as a whole answer (the
/// caller renders the note the refusal becomes).
#[test]
fn solidcore_outline_refuses_the_spline_scene() -> Result<(), String> {
    // Three DIFFERENT sections, smooth-skinned: two sections (or aligned
    // ones) collapse the skin to planar/ruled analytic walls (the probe's
    // own lesson — the outline answered a prism there), three off-plane
    // sections force the degree-3 BSpline walls the refusal is about.
    let square = |half: f64, z: f64| {
        vec![
            DVec3::new(5.0 - half, 5.0 - half, z),
            DVec3::new(5.0 + half, 5.0 - half, z),
            DVec3::new(5.0 + half, 5.0 + half, z),
            DVec3::new(5.0 - half, 5.0 + half, z),
        ]
    };
    let body = rcad_core::Body::solidcore_loft(
        &[square(5.0, 0.0), square(2.0, 10.0), square(4.0, 20.0)],
        false,
    )
    .map_err(|e| e.to_string())?;
    let err = body
        .solidcore_outline_segments(DVec3::new(0.0, 1.0, 0.0), DVec3::new(0.0, 0.0, 1.0))
        .expect_err("the spline scene refuses the outline")
        .to_string();
    assert!(err.contains("analytic subset"), "{err}");
    Ok(())
}

/// The grouped curvature grids: the flat sampler's grouped form. The box
/// answers six faces of 4 x 4 finite domains and full sample counts; the
/// flatten equals the flat gate name-for-name (the refactor's
/// byte-stability pin); the sphere's four fitted patches carry [0, 1]^2
/// domains and the 1/144 gaussian (the fit grade); a rebuilt grid
/// coordinate matches a sample's uv bit-exactly (the isocurve
/// reconstruction contract).
#[test]
fn solidcore_face_curvature_grids_answer_grouped() -> Result<(), String> {
    let box_body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    let grids = box_body
        .solidcore_face_curvature_grids(4)
        .map_err(|e| e.to_string())?;
    assert_eq!(grids.len(), 6, "six faces");
    for g in &grids {
        assert_eq!(g.n, 4, "the grid side rides along");
        assert_eq!(g.samples.len(), 16, "a plane answers its full 4 x 4");
        let [u0, u1, v0, v1] = g.domain;
        assert!(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite());
        // The uv coordinates are the exact inclusive grid the callers
        // recompute from (domain, n).
        for s in &g.samples {
            let i = ((s.uv[0] - u0) / ((u1 - u0) / (g.n - 1) as f64)).round() as usize;
            let j = ((s.uv[1] - v0) / ((v1 - v0) / (g.n - 1) as f64)).round() as usize;
            let ur = u0 + (u1 - u0) * i as f64 / (g.n - 1) as f64;
            let vr = v0 + (v1 - v0) * j as f64 / (g.n - 1) as f64;
            assert_eq!(s.uv[0], ur, "uv u is the rebuilt grid value");
            assert_eq!(s.uv[1], vr, "uv v is the rebuilt grid value");
        }
    }
    // The flatten equals the flat gate (CurvatureSample is PartialEq).
    let flat: Vec<rcad_core::solidcore::CurvatureSample> = grids
        .clone()
        .into_iter()
        .flat_map(|g| g.samples)
        .map(|s| rcad_core::solidcore::CurvatureSample {
            point: s.point,
            normal: s.normal,
            gaussian: s.gaussian,
            mean: s.mean,
            k1: s.k1,
            k2: s.k2,
        })
        .collect();
    let direct = box_body
        .solidcore_curvature_samples(4)
        .map_err(|e| e.to_string())?;
    assert_eq!(flat, direct, "the grouped gate flattens to the flat gate");

    // The sphere: four fitted patches on [0, 1]^2, the gaussian 1/144
    // (the fit-grade tolerance), degenerate samples absent (never zero).
    let sphere = rcad_core::Body::solidcore_sphere(DVec3::ZERO, 12.0).map_err(|e| e.to_string())?;
    let grids = sphere
        .solidcore_face_curvature_grids(4)
        .map_err(|e| e.to_string())?;
    assert_eq!(grids.len(), 4, "four fitted patches");
    for g in &grids {
        let [u0, u1, v0, v1] = g.domain;
        assert!(
            (u0 - 0.0).abs() < 1e-9 && (u1 - 1.0).abs() < 1e-9,
            "patch u domain [0, 1]: {g:?}"
        );
        assert!(
            (v0 - 0.0).abs() < 1e-9 && (v1 - 1.0).abs() < 1e-9,
            "patch v domain [0, 1]: {g:?}"
        );
        assert!(
            !g.samples.is_empty() && g.samples.len() <= 16,
            "degenerate samples skipped, the rest answer: {}",
            g.samples.len()
        );
        for s in &g.samples {
            close(
                "fitted patch gaussian",
                s.gaussian,
                1.0 / 144.0,
                1e-7,
            )?;
        }
    }
    Ok(())
}

// ---- the DXF flat projection's solidcore read (`boundary_edge_polylines`
// — the whole-body boundary-edge walk feeding the shared flat emitter).
// The walk answers every face's boundary edge USE (a shared edge projects
// once per adjacent face, the OCCT arm's face-wire form). ----

/// The box 10 x 6 x 8 at the origin corner: 24 edge-use polylines (12
/// edges x 2 adjacent faces), each sampled at 25 points (24 segments);
/// every point inside the box bounds; the 8 vertical-edge runs are
/// XY-degenerate (all points share their (x, y)) spanning z 0..8; the 16
/// horizontal runs sit at z exactly 0 or 8 with their XY on the rectangle
/// boundary.
#[test]
fn solidcore_boundary_polylines_answer_the_box_edge_uses() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    let polys = body
        .solidcore_boundary_edge_polylines(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(polys.len(), 24, "12 edges x 2 adjacent faces, got {}", polys.len());
    let mut degenerate_runs = 0usize;
    let mut horizontal_runs = 0usize;
    for pts in &polys {
        assert_eq!(pts.len(), 25, "24 samples per edge run");
        for p in pts {
            assert!(
                (-1e-9..=10.0 + 1e-9).contains(&p.x)
                    && (-1e-9..=6.0 + 1e-9).contains(&p.y)
                    && (-1e-9..=8.0 + 1e-9).contains(&p.z),
                "point {p:?} outside the box bounds"
            );
        }
        let xy_degenerate = pts.iter().all(|p| {
            (p.x - pts[0].x).abs() < 1e-9 && (p.y - pts[0].y).abs() < 1e-9
        });
        let z_constant = pts.iter().all(|p| (p.z - pts[0].z).abs() < 1e-9);
        if xy_degenerate {
            degenerate_runs += 1;
            assert!(
                pts.iter().all(|p| (-1e-9..=8.0 + 1e-9).contains(&p.z)),
                "the vertical run spans the box height"
            );
        } else if z_constant {
            horizontal_runs += 1;
            let z = pts[0].z;
            assert!(
                z.abs() < 1e-9 || (z - 8.0).abs() < 1e-9,
                "the horizontal run rides the top or bottom face: {z}"
            );
        }
    }
    assert_eq!(degenerate_runs, 8, "4 vertical edges x 2 uses");
    assert_eq!(horizontal_runs, 16, "the top and bottom rectangles' runs");
    Ok(())
}

/// The cylinder r 5 h 10: six polylines, each 25 points — the two rims
/// answer 4 uses (each rim shared by the wall and its cap), the wall's
/// parameter seam answers 2 uses (the wall loop repeats the seam edge,
/// the crate's "retaining repeated edges" read). The rim circles sample
/// exactly onto the rim radius (|xy| = 5, z exactly 0 or 10) — the
/// curved edges answer, the line-edges-only `face_line_segments` form
/// cannot; the seam runs are XY-degenerate (constant (5, 0) down the
/// wall), what drops them in the DXF emitter.
#[test]
fn solidcore_boundary_polylines_answer_the_cylinder_rims() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_cylinder(DVec3::ZERO, 5.0, 10.0)
        .map_err(|e| e.to_string())?;
    let polys = body
        .solidcore_boundary_edge_polylines(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(polys.len(), 6, "4 rim uses + 2 seam uses, got {}", polys.len());
    let mut rim_runs = 0usize;
    let mut seam_runs = 0usize;
    for pts in &polys {
        assert_eq!(pts.len(), 25, "24 samples per edge run");
        let z_const = pts.iter().all(|p| (p.z - pts[0].z).abs() < 1e-9);
        let xy_const = pts
            .iter()
            .all(|p| (p.x - pts[0].x).abs() < 1e-9 && (p.y - pts[0].y).abs() < 1e-9);
        if z_const {
            rim_runs += 1;
            let z = pts[0].z;
            assert!(
                (z.abs() < 1e-9 || (z - 10.0).abs() < 1e-9)
                    && pts
                        .iter()
                        .all(|p| ((p.x * p.x + p.y * p.y).sqrt() - 5.0).abs() < 1e-9),
                "the rim run rides z = 0 or 10 at radius 5: {z}"
            );
        } else {
            assert!(
                xy_const
                    && (pts[0].x - 5.0).abs() < 1e-9
                    && pts[0].y.abs() < 1e-9
                    && pts[0].z.abs() < 1e-9
                    && (pts[24].z - 10.0).abs() < 1e-9,
                "the seam run stands at (5, 0) spanning z 0..10: {:?}..{:?}",
                pts[0],
                pts[24]
            );
            seam_runs += 1;
        }
    }
    assert_eq!(rim_runs, 4, "2 rims x 2 adjacent faces");
    assert_eq!(seam_runs, 2, "the wall loop repeats the seam edge");
    Ok(())
}

/// The no-pole fitted sphere answers its patch-boundary arcs: the crate's
/// sphere is 4 fitted patches (the curvature grids' own finding), 12
/// boundary edge-use polylines, every sampled point riding the radius
/// exactly (|p| = 12, the fit grade). This is the documented FORK from
/// the OCCT arm (whose sphere face carries one parameterization seam wire
/// and projects it): each arm answers its kernel's true boundary-edge
/// set.
#[test]
fn solidcore_boundary_polylines_answer_the_fitted_sphere_arcs() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_sphere(DVec3::ZERO, 12.0).map_err(|e| e.to_string())?;
    let polys = body
        .solidcore_boundary_edge_polylines(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(
        polys.len(),
        12,
        "the 4 fitted patches' boundary edge uses, got {}",
        polys.len()
    );
    for pts in &polys {
        assert_eq!(pts.len(), 25, "24 samples per edge run");
        for p in pts {
            close(
                "the fitted sphere's boundary point radius",
                p.length(),
                12.0,
                1e-6,
            )?;
        }
    }
    Ok(())
}

/// The pole-form sphere's mass card CLOSED at the bumped family tip: the
/// crate's own `create_sphere` (the degenerate pole vertices — not an
/// rcad-core producer; the producer family carries the no-pole form)
/// against the mass integrator, re-probed 2026-12-13 after the family
/// bump (68e168b4 -> b3346039). The upstream SM_ERR 1001 refusal probed
/// 2026-12-12 is gone — the integrator answers the exact analytic values
/// (volume 2304*pi, area 576*pi, centroid at the origin to 1e-15), the
/// card's code side closes upstream (the crates.io report remains the
/// user-facing piece). rcad-core keeps the no-pole producer (the OCCT
/// seam topology + the tighter tolerance control).
#[test]
fn solidcore_pole_sphere_mass_card_status() {
    use solidcore::geom::attribute::{AttributeStore, ObjectKey};
    use solidcore::mass::integrator::properties::{brep_mass_properties, PropertyAttributes};
    let mut k = solidcore::Kernel::default();
    let mut pole = solidcore::primitive::api_primitives::create_sphere(
        &mut k,
        solidcore::math::Point3::new(0.0, 0.0, 0.0),
        12.0,
    )
    .expect("the pole-form create_sphere constructs at the bumped tip");
    let store = AttributeStore::default();
    let attrs = PropertyAttributes {
        store: &store,
        key_of: &|_| ObjectKey(0),
    };
    let mass = brep_mass_properties(
        &k,
        &mut pole,
        1e-9,
        1.0,
        solidcore::math::Point3::ZERO,
        &attrs,
    )
    .expect("the pole-form mass answers at the bumped tip, the 1001 card closed");
    let pi = std::f64::consts::PI;
    assert!(
        (mass.properties.volume - 2304.0 * pi).abs() < 1e-6,
        "the pole sphere's volume is the analytic 2304*pi: {}",
        mass.properties.volume
    );
    assert!(
        (mass.properties.area - 576.0 * pi).abs() < 1e-6,
        "the pole sphere's area is the analytic 576*pi: {}",
        mass.properties.area
    );
    assert!(
        mass.centroid.distance(solidcore::math::Point3::new(0.0, 0.0, 0.0)) < 1e-9,
        "the centroid sits at the origin: {:?}",
        mass.centroid
    );
}

// ---- the per-face draft's solidcore arm (the ops offset::draft
// machinery over the standing clone, the checked record rebuild back).
// The box 10 x 6 x 8 at the origin corner: the crate's face ordinals put
// the +-X walls at 2/3 and the +-Y walls at 4/5; the z-normal faces (0/1)
// refuse — the crate's contract is narrower than the OCCT arm's there,
// the fork recorded. ----

/// Drafting a +-X wall by 5 deg about the z = 0 neutral plane pulls it
/// inward linearly: the planar prism's integral V = 6 * (80 - 32 *
/// tan(5 deg)) exact; both walls of the pair answer the same volume (the
/// opposite-draft symmetry).
#[test]
fn solidcore_draft_answers_the_x_wall_prism() -> Result<(), String> {
    let t = 5.0_f64.to_radians().tan();
    let expected = 6.0 * (80.0 - 32.0 * t);
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    for face in [2usize, 3] {
        let drafted = body
            .solidcore_draft_faces(
                &[face],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                5.0_f64.to_radians(),
            )
            .map_err(|e| format!("face {face}: {e}"))?;
        close(
            &format!("the x-wall {face} draft volume"),
            drafted.volume(),
            expected,
            1e-6,
        )?;
    }
    Ok(())
}

/// The +-Y walls draft to V = 10 * (48 - 32 * tan(5 deg)) exact — the
/// pull-perpendicular pair's own prism (the width the tilt eats runs
/// along y).
#[test]
fn solidcore_draft_answers_the_y_wall_prism() -> Result<(), String> {
    let t = 5.0_f64.to_radians().tan();
    let expected = 10.0 * (48.0 - 32.0 * t);
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    for face in [4usize, 5] {
        let drafted = body
            .solidcore_draft_faces(
                &[face],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                5.0_f64.to_radians(),
            )
            .map_err(|e| format!("face {face}: {e}"))?;
        close(
            &format!("the y-wall {face} draft volume"),
            drafted.volume(),
            expected,
            1e-6,
        )?;
    }
    Ok(())
}

/// The refusals hold: the z-normal faces (0/1) answer the crate's typed
/// Unsupported ("a drafted plane is not parallel to the pull" — the
/// narrower-than-OCCT contract, the fork recorded), and an out-of-range
/// ordinal answers the structured occurrence error.
#[test]
fn solidcore_draft_refuses_structured() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    for face in [0usize, 1] {
        let err = body
            .solidcore_draft_faces(
                &[face],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                5.0_f64.to_radians(),
            )
            .err()
            .ok_or_else(|| "the pull-parallel plane refuses".to_string())?;
        assert!(
            err.to_string().contains("not supported yet"),
            "the typed refusal names itself: {err}"
        );
    }
    let err = body
        .solidcore_draft_faces(
            &[9],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            5.0_f64.to_radians(),
        )
        .err()
        .ok_or_else(|| "the out-of-range ordinal refuses".to_string())?;
    assert!(
        err.to_string().contains("face occurrence 9 does not exist"),
        "the structured occurrence error: {err}"
    );
    Ok(())
}

// ---- the wedge primitive's solidcore arm (the `create_wedge` door):
// the OCCT `BRepPrimAPI_MakeWedge` all-fields convention — the box
// `dx x dy x dz` from the origin, its face at y = dy spanning x in
// `[xmin, xmax]` and z in `[zmin, zmax]`. DRAW truth `wedge s 4 10 10
// 2 2 7 7` -> volume 333.333, 6 faces; the collapsed-span form gives 5.

/// The DRAW truth shape: 4 x 10 x 10 with top spans x [2, 7], z [2, 7]
/// integrates 10/6 * (40 + 9*15 + 25) = 1000/3; six faces.
#[test]
fn solidcore_wedge_answers_the_draw_truth_volume() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_wedge(4.0, 10.0, 10.0, 2.0, 2.0, 7.0, 7.0)
        .map_err(|e| e.to_string())?;
    close("wedge volume", body.volume(), 1000.0 / 3.0, 1e-6)?;
    assert_eq!(body.face_count(), 6, "the general wedge has six faces");
    let [mn, mx] = body.bounding_box().ok_or("wedge bbox")?;
    vec_close("wedge bbox min", mn, DVec3::ZERO, 1e-9)?;
    vec_close("wedge bbox max", mx, DVec3::new(7.0, 10.0, 10.0), 1e-9)?;
    // The collapsed top x-span (x 0..0 over z 0..10) drops the top face:
    // 10/6 * (40 + 4*20) = 200, five faces.
    let ltx0 = rcad_core::Body::solidcore_wedge(4.0, 10.0, 10.0, 0.0, 0.0, 0.0, 10.0)
        .map_err(|e| e.to_string())?;
    close("collapsed-span wedge volume", ltx0.volume(), 200.0, 1e-6)?;
    assert_eq!(ltx0.face_count(), 5, "the collapsed top span drops one face");
    Ok(())
}

/// The structured refusals: non-positive extents, unordered spans and
/// both spans collapsed (an apex) answer `Invalid`.
#[test]
fn solidcore_wedge_refuses_invalid_inputs() -> Result<(), String> {
    for err in [
        rcad_core::Body::solidcore_wedge(-1.0, 10.0, 10.0, 0.0, 0.0, 2.0, 2.0),
        rcad_core::Body::solidcore_wedge(4.0, 10.0, 10.0, 7.0, 2.0, 2.0, 7.0),
        rcad_core::Body::solidcore_wedge(4.0, 10.0, 10.0, 2.0, 2.0, 2.0, 2.0),
    ] {
        let e = err.err().ok_or_else(|| "the invalid wedge must refuse".to_string())?;
        if !matches!(e, GeometryError::Invalid(_)) {
            return Err(format!("expected an Invalid refusal, got {e:?}"));
        }
    }
    Ok(())
}

// ---- the DXF v2 boundary-curve reads (the flat projection's native
// ARC/CIRCLE forms). The crate's face ordinals: the cylinder's rims and
// wall seam; a circle off the XY plane answers the sampled fallback (the
// projection's honest form — a tilted circle projects to an ellipse). ----

/// The cylinder r 5 h 10: the two rims answer native CIRCLEs (the Z-parallel
/// analytic form), the wall's parameter seam a degenerate LINE (the
/// projection drops it); each rim is shared by the wall and its cap (4
/// CIRCLE uses), the seam repeated by the wall loop (2 LINE uses).
#[test]
fn solidcore_boundary_curves_answer_the_cylinder_native_forms() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_cylinder(DVec3::ZERO, 5.0, 10.0)
        .map_err(|e| e.to_string())?;
    let curves = body
        .solidcore_boundary_edge_curves(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(curves.len(), 6, "4 rim uses + 2 seam uses");
    let mut circles = 0usize;
    let mut lines = 0usize;
    for c in &curves {
        match c {
            rcad_core::dxf::BoundaryEdgeCurve::Circle { center, radius } => {
                circles += 1;
                close("the rim radius", *radius, 5.0, 1e-9)?;
                close("the rim center x", center[0], 0.0, 1e-9)?;
                close("the rim center y", center[1], 0.0, 1e-9)?;
            }
            rcad_core::dxf::BoundaryEdgeCurve::Line { p0, p1 } => {
                lines += 1;
                assert!(
                    (p0[0] - p1[0]).abs() < 1e-9 && (p0[1] - p1[1]).abs() < 1e-9,
                    "the seam projects to a point: {p0:?}..{p1:?}"
                );
            }
            other => panic!("the cylinder answers circles and the seam lines, got {other:?}"),
        }
    }
    assert_eq!((circles, lines), (4, 2));
    Ok(())
}

/// The box 10 x 6 x 8: 24 LINE uses (12 edges x 2 adjacent faces), the 8
/// vertical-edge uses projecting to points.
#[test]
fn solidcore_boundary_curves_answer_the_box_lines() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_box(10.0, 6.0, 8.0).map_err(|e| e.to_string())?;
    let curves = body
        .solidcore_boundary_edge_curves(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(curves.len(), 24, "12 edges x 2 adjacent faces");
    let mut degenerate = 0usize;
    for c in &curves {
        let rcad_core::dxf::BoundaryEdgeCurve::Line { p0, p1 } = c else {
            return Err(format!("the box answers lines, got {c:?}"));
        };
        if (p0[0] - p1[0]).abs() < 1e-9 && (p0[1] - p1[1]).abs() < 1e-9 {
            degenerate += 1;
        }
    }
    assert_eq!(degenerate, 8, "4 vertical edges x 2 uses");
    Ok(())
}

/// The tilted arcs answer the sampled fallback: the no-pole fitted
/// sphere's 12 patch-boundary arcs ride the sphere (no XY-parallel plane)
/// — every entry Sampled, each 25 points.
#[test]
fn solidcore_boundary_curves_sample_the_tilted_arcs() -> Result<(), String> {
    let body = rcad_core::Body::solidcore_sphere(DVec3::ZERO, 12.0).map_err(|e| e.to_string())?;
    let curves = body
        .solidcore_boundary_edge_curves(24)
        .map_err(|e| e.to_string())?;
    assert_eq!(curves.len(), 12, "the 4 fitted patches' boundary uses");
    for c in &curves {
        let rcad_core::dxf::BoundaryEdgeCurve::Sampled { points } = c else {
            return Err(format!("a tilted arc answers the sampled fallback, got {c:?}"));
        };
        assert_eq!(points.len(), 25, "24 samples per edge run");
        // The samples are the XY projection of arcs riding the sphere:
        // the projected radius never exceeds the sphere's.
        for p in points {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(r <= 12.0 + 1e-6, "the projected sample rides the sphere: {r}");
        }
    }
    Ok(())
}

/// The rounded-rectangle extrusion: the four quarter arcs answer native
/// ARCs (Z-parallel, trimmed — the DXF ARC angles CCW from +X); the arc
/// radius rides the profile's 2 mm corner.
#[test]
fn solidcore_boundary_curves_answer_the_trimmed_arc() -> Result<(), String> {
    // A 20 x 10 rounded rectangle, corner radius 2, in the XY plane.
    let r = 2.0f64;
    let (hx, hy) = (10.0f64, 5.0f64);
    let mut profile = Vec::new();
    let corners = [
        (hx - r, hy - r, 0.0_f64),
        (-(hx - r), hy - r, 90.0),
        (-(hx - r), -(hy - r), 180.0),
        (hx - r, -(hy - r), 270.0),
    ];
    // The straight runs between the corners, then the arcs (CCW).
    let line_at = |x0: f64, y0: f64, x1: f64, y1: f64| rcad_core::ProfileSegment::Line {
        p0: DVec3::new(x0, y0, 0.0),
        p1: DVec3::new(x1, y1, 0.0),
    };
    profile.push(line_at(hx, -(hy - r), hx, hy - r));
    profile.push(line_at(hx - r, hy, -(hx - r), hy));
    profile.push(line_at(-hx, hy - r, -hx, -(hy - r)));
    profile.push(line_at(-(hx - r), -hy, hx - r, -hy));
    for (cx, cy, a0) in corners {
        let a0 = a0.to_radians();
        let a1 = a0 + std::f64::consts::FRAC_PI_2;
        profile.push(rcad_core::ProfileSegment::Arc {
            p0: DVec3::new(cx + r * a0.cos(), cy + r * a0.sin(), 0.0),
            p1: DVec3::new(cx + r * a1.cos(), cy + r * a1.sin(), 0.0),
            center: DVec3::new(cx, cy, 0.0),
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: r,
            t0: a0,
            t1: a1,
        });
    }
    let body = rcad_core::Body::solidcore_extrude(&profile, DVec3::Z, 6.0).map_err(|e| e.to_string())?;
    let curves = body
        .solidcore_boundary_edge_curves(24)
        .map_err(|e| e.to_string())?;
    let mut arcs = 0usize;
    let mut starts: Vec<f64> = Vec::new();
    for c in &curves {
        if let rcad_core::dxf::BoundaryEdgeCurve::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } = c
        {
            arcs += 1;
            starts.push(*start_deg);
            close("the corner radius", *radius, 2.0, 1e-9)?;
            let sweep = (end_deg - start_deg).rem_euclid(360.0);
            close("the corner sweep", sweep, 90.0, 1e-6)?;
            assert!(
                center[0].abs() <= 10.0 && center[1].abs() <= 5.0,
                "the corner center rides the profile: {center:?}"
            );
        }
    }
    assert_eq!(arcs, 16, "4 corners x 4 edge uses (both caps + both side patches), got {arcs}");
    // The point-reconstructed angles ride the profile's own quarters
    // (CCW from +X): each corner's start exactly on the 90-degree grid,
    // four uses apiece.
    starts.sort_by(f64::total_cmp);
    for (k, want) in [0.0, 90.0, 180.0, 270.0]
        .iter()
        .flat_map(|q| std::iter::repeat(*q).take(4))
        .enumerate()
    {
        close(&format!("the corner use {k} start angle"), starts[k], want, 1e-6)?;
    }
    Ok(())
}

/// The mesh reconstruction door (`mesh_reconstruction::reconstruct`):
/// a welded cube soup (10 mm) answers the closed reconstructed solid at
/// the exact analytic volume, the bbox riding the soup's corners — the
/// crate's own capability (no OCCT-side twin), the STL/3MF import's
/// engine.
#[test]
fn solidcore_mesh_reconstruction_answers_the_cube_analytically() {
    let v = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
    let positions = vec![
        v(-5.0, -5.0, -5.0),
        v(5.0, -5.0, -5.0),
        v(5.0, 5.0, -5.0),
        v(-5.0, 5.0, -5.0),
        v(-5.0, -5.0, 5.0),
        v(5.0, -5.0, 5.0),
        v(5.0, 5.0, 5.0),
        v(-5.0, 5.0, 5.0),
    ];
    let triangles: Vec<[u32; 3]> = vec![
        [0, 2, 1], [0, 3, 2], // bottom
        [4, 5, 6], [4, 6, 7], // top
        [0, 1, 5], [0, 5, 4], // front
        [1, 2, 6], [1, 6, 5], // right
        [2, 3, 7], [2, 7, 6], // back
        [3, 0, 4], [3, 4, 7], // left
    ];
    let body = rcad_core::Body::solidcore_from_mesh(&positions, &triangles, 1e-6)
        .expect("the cube mesh reconstructs");
    close("the reconstructed cube volume", body.volume(), 1000.0, 1e-6)
        .expect("the volume");
    let [mn, mx] = body.bounding_box().expect("bbox");
    for (got, want) in [(mn.x, -5.0), (mn.y, -5.0), (mn.z, -5.0), (mx.x, 5.0), (mx.y, 5.0), (mx.z, 5.0)] {
        close("the bbox corner", got, want, 1e-9).expect("the bbox");
    }
}

/// The surface family's solidcore doors answer analytic values (the arms
/// the document layer's surface features dispatch to):
/// - the four walls of a 10x10x5 open box thickened 2 — the extrude-walls
///   shell's faces point OUT, so the crate's normal-side offset grows the
///   walls out and the corner posts fill: 4*(10*5*2) + 4*(2*2*5) = 480;
/// - a lone face (a box minus five) thickened 2 → the exact 10x10x2 prism;
/// - the shell offset 2 along its normals → four 14x5 walls = 280, and a
///   single-face pick → the congruent plane 50;
/// - a sewn pair (two shells) → eight faces;
/// - the reversed shell keeps its faces and area;
/// - the unstitch takes the four walls apart (four shells);
/// - a ruled strip off a 10-long edge by 2 → the 10x2 patch;
/// - the lone face's edge run 2 out → the 10x12 rectangle;
/// - a sheet's bore rim untrimmed → the cap freed to 10x10, 500 total.
#[test]
fn solidcore_surface_doors_answer_analytic_values() -> Result<(), String> {
    let rect = |p0: DVec3, p1: DVec3| rcad_core::ProfileSegment::Line { p0, p1 };
    let profile = vec![
        rect(DVec3::ZERO, DVec3::new(10.0, 0.0, 0.0)),
        rect(DVec3::new(10.0, 0.0, 0.0), DVec3::new(10.0, 10.0, 0.0)),
        rect(DVec3::new(10.0, 10.0, 0.0), DVec3::new(0.0, 10.0, 0.0)),
        rect(DVec3::new(0.0, 10.0, 0.0), DVec3::ZERO),
    ];
    let shell = rcad_core::Body::solidcore_extrude_walls(&profile, DVec3::Z, 5.0)
        .map_err(|e| e.to_string())?;

    let thick = shell.solidcore_thicken_sheet(2.0).map_err(|e| e.to_string())?;
    close("the thickened shell volume", thick.volume(), 480.0, 1e-6)?;

    let offset_all = shell
        .solidcore_offset_sheet_faces(&[], 2.0)
        .map_err(|e| e.to_string())?;
    close("the whole-shell offset area", offset_all.area(), 280.0, 1e-6)?;
    let offset_one = shell
        .solidcore_offset_sheet_faces(&[0], 2.0)
        .map_err(|e| e.to_string())?;
    close("the one-face offset area", offset_one.area(), 50.0, 1e-6)?;
    assert_eq!(offset_one.face_count(), 1, "the picked face alone");

    let sewn = rcad_core::Body::solidcore_knit_bodies(&[shell.clone(), shell.clone()], 1.0e-6)
        .map_err(|e| e.to_string())?;
    assert_eq!(sewn.face_count(), 8, "both shells' faces");

    let turned = shell.solidcore_reverse_faces().map_err(|e| e.to_string())?;
    close("the reversed shell area", turned.area(), 200.0, 1e-6)?;

    let apart = shell.solidcore_unstitch().map_err(|e| e.to_string())?;
    assert_eq!(apart.face_count(), 4, "the same faces");
    assert_eq!(apart.nb_shells(), 4, "one shell per face");
    close("the unstitch area", apart.area(), 200.0, 1e-6)?;

    let strip = shell
        .solidcore_ruled_strip(0, DVec3::Z, 2.0)
        .map_err(|e| e.to_string())?;
    assert_eq!(strip.face_count(), 1, "one ruled patch");
    close("the ruled strip area", strip.area(), 20.0, 1e-6)?;

    // A lone face: the box minus five of its faces.
    let box_body = rcad_core::Body::solidcore_box(10.0, 10.0, 10.0).map_err(|e| e.to_string())?;
    let lone = box_body
        .solidcore_remove_faces(&[1, 2, 3, 4, 5])
        .map_err(|e| e.to_string())?;
    assert_eq!(lone.face_count(), 1, "the lone face");
    let thick_lone = lone.solidcore_thicken_sheet(2.0).map_err(|e| e.to_string())?;
    close("the lone face thickened volume", thick_lone.volume(), 200.0, 1e-6)?;
    let thick_lone_sym = lone
        .solidcore_thicken_sheet_symmetric(2.0)
        .map_err(|e| e.to_string())?;
    close(
        "the lone face symmetrically thickened volume",
        thick_lone_sym.volume(),
        200.0,
        1e-6,
    )?;
    let [lmn, lmx] = lone.bounding_box().expect("lone bbox");
    let [smn, smx] = thick_lone_sym.bounding_box().expect("sym bbox");
    let (lone_ext, sym_ext) = (lmx - lmn, smx - smn);
    if lone_ext.x < 1e-9 {
        close("symmetric thickness x", sym_ext.x, 2.0, 1e-6)?;
        close("symmetric center x", 0.5 * (smn.x + smx.x), lmn.x, 1e-6)?;
    } else if lone_ext.y < 1e-9 {
        close("symmetric thickness y", sym_ext.y, 2.0, 1e-6)?;
        close("symmetric center y", 0.5 * (smn.y + smx.y), lmn.y, 1e-6)?;
    } else {
        close("symmetric thickness z", sym_ext.z, 2.0, 1e-6)?;
        close("symmetric center z", 0.5 * (smn.z + smx.z), lmn.z, 1e-6)?;
    }
    let grown = lone
        .solidcore_extend_sheet_edges(&[0], 2.0)
        .map_err(|e| e.to_string())?;
    close("the extended lone face area", grown.area(), 120.0, 1e-6)?;

    // A sheet with a hole: the bored box minus the bore wall and a cap.
    let cyl = rcad_core::Body::solidcore_cylinder(
        DVec3::new(5.0, 5.0, -1.0),
        2.0,
        12.0,
    )
    .map_err(|e| e.to_string())?;
    let bored = box_body
        .boolean(&cyl, rcad_core::BoolOp::Cut)
        .map_err(|e| e.to_string())?;
    let sheet_holed = bored
        .solidcore_remove_faces(&[6, 0])
        .map_err(|e| e.to_string())?;
    assert_eq!(sheet_holed.face_count(), 5, "the open sheet");
    let untrimmed = sheet_holed
        .solidcore_untrim_holes(&[])
        .map_err(|e| e.to_string())?;
    close("the untrimmed sheet area", untrimmed.area(), 500.0, 1e-6)?;
    Ok(())
}

/// The sketch-armed surface constructs' solidcore doors (the 6bg
/// neutralization — the C1b-form leak family): the closed 10x10 rectangle
/// filled by `create_planar_faces` (100), and the boundary patch through
/// 4 curves (Coons, 100), 3 curves (the degenerate triangle, 50) and 2
/// curves (the ruled form — same-direction sides 100, the loop's opposite
/// sides 50, the OCCT `init2` pairing on both arms).
#[test]
fn solidcore_patch_and_boundary_doors_answer_analytic_areas() -> Result<(), String> {
    let p = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    let rect: Vec<rcad_core::ProfileSegment> = (0..4)
        .map(|i| rcad_core::ProfileSegment::Line {
            p0: p[i],
            p1: p[(i + 1) % 4],
        })
        .collect();
    let patch = rcad_core::Body::solidcore_patch_profile(&rect).map_err(|e| e.to_string())?;
    assert_eq!(patch.face_count(), 1, "one planar face");
    close("the patch area", patch.area(), 100.0, 1e-6)?;

    let four = rcad_core::Body::solidcore_boundary_patch(&rect).map_err(|e| e.to_string())?;
    close("the four-curve Coons area", four.area(), 100.0, 1e-6)?;
    let tri = vec![
        rcad_core::ProfileSegment::Line { p0: p[0], p1: p[1] },
        rcad_core::ProfileSegment::Line { p0: p[1], p1: DVec3::new(0.0, 10.0, 0.0) },
        rcad_core::ProfileSegment::Line { p0: DVec3::new(0.0, 10.0, 0.0), p1: p[0] },
    ];
    let three = rcad_core::Body::solidcore_boundary_patch(&tri).map_err(|e| e.to_string())?;
    close("the three-curve triangle area", three.area(), 50.0, 1e-6)?;
    let two_same = vec![
        rcad_core::ProfileSegment::Line { p0: p[0], p1: p[1] },
        rcad_core::ProfileSegment::Line {
            p0: DVec3::new(0.0, 10.0, 0.0),
            p1: DVec3::new(10.0, 10.0, 0.0),
        },
    ];
    let same = rcad_core::Body::solidcore_boundary_patch(&two_same).map_err(|e| e.to_string())?;
    close("the two-curve same-direction area", same.area(), 100.0, 1e-6)?;
    let two_loop = vec![rect[0].clone(), rect[2].clone()];
    let loop_pair = rcad_core::Body::solidcore_boundary_patch(&two_loop).map_err(|e| e.to_string())?;
    close("the two-curve loop-pair area", loop_pair.area(), 50.0, 1e-6)?;
    Ok(())
}

/// The reconstruction write-back's solidcore door (the 6bh neutralization):
/// a 10x10 plane (100), the same with a 4x4 hole (84), two planes sharing
/// an edge sewn into one shell (200), and a quarter cylinder band r=5 over
/// 4 high bounded by chords on the surface — projected to the surface the
/// UV loop is the theta 0..90 x z 2..6 rectangle, area 10*pi exact.
#[test]
fn solidcore_reconstruct_shell_answers_analytic_areas() -> Result<(), String> {
    use rcad_core::mesh::{Primitive, ReconstructedFace, ReconstructionModel};
    let rect = vec![
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::new(10.0, 10.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
    ];
    let plane = |loops: Vec<Vec<DVec3>>| ReconstructionModel {
        faces: vec![ReconstructedFace {
            label: 1,
            primitive: Primitive::Plane {
                normal: DVec3::Z,
                d: 0.0,
            },
            loops,
        }],
        ..Default::default()
    };
    let one = rcad_core::Body::solidcore_reconstruct_shell(&plane(vec![rect.clone()]))
        .map_err(|e| e.to_string())?;
    close("the plane shell area", one.area(), 100.0, 1e-6)?;
    let holed = rcad_core::Body::solidcore_reconstruct_shell(&plane(vec![
        rect.clone(),
        vec![
            DVec3::new(3.0, 3.0, 0.0),
            DVec3::new(7.0, 3.0, 0.0),
            DVec3::new(7.0, 7.0, 0.0),
            DVec3::new(3.0, 7.0, 0.0),
        ],
    ]))
    .map_err(|e| e.to_string())?;
    close("the holed plane area", holed.area(), 84.0, 1e-6)?;
    let two = ReconstructionModel {
        faces: vec![
            ReconstructedFace {
                label: 5,
                primitive: Primitive::Plane {
                    normal: DVec3::Z,
                    d: 0.0,
                },
                loops: vec![rect.clone()],
            },
            ReconstructedFace {
                label: 6,
                primitive: Primitive::Plane {
                    normal: DVec3::Y,
                    d: 0.0,
                },
                loops: vec![vec![
                    DVec3::new(0.0, 0.0, 0.0),
                    DVec3::new(10.0, 0.0, 0.0),
                    DVec3::new(10.0, 0.0, 10.0),
                    DVec3::new(0.0, 0.0, 10.0),
                ]],
            },
        ],
        ..Default::default()
    };
    let sewn = rcad_core::Body::solidcore_reconstruct_shell(&two).map_err(|e| e.to_string())?;
    assert_eq!(sewn.face_count(), 2, "two sewn faces");
    close("the two-plane shell area", sewn.area(), 200.0, 1e-6)?;
    let r = 5.0_f64;
    let cyl_loop: Vec<DVec3> = [0.0_f64, 30.0, 60.0, 90.0, 90.0, 60.0, 30.0, 0.0]
        .iter()
        .zip([2.0, 2.0, 2.0, 2.0, 6.0, 6.0, 6.0, 6.0])
        .map(|(deg, z)| {
            DVec3::new(
                r * deg.to_radians().cos(),
                r * deg.to_radians().sin(),
                z,
            )
        })
        .collect();
    let cyl = ReconstructionModel {
        faces: vec![ReconstructedFace {
            label: 3,
            primitive: Primitive::Cylinder {
                axis_point: DVec3::ZERO,
                axis_dir: DVec3::Z,
                radius: r,
            },
            loops: vec![cyl_loop],
        }],
        ..Default::default()
    };
    let sheet = rcad_core::Body::solidcore_reconstruct_shell(&cyl).map_err(|e| e.to_string())?;
    close(
        "the cylinder patch area",
        sheet.area(),
        10.0 * std::f64::consts::PI,
        1e-6,
    )?;
    // The chord-trimmed sphere patch r=10 (lon 100..160, lat +-30): the
    // pole axis square to the patch's centre, seam on the far side, the
    // sewn brep taken by standing clone (the record round-trip's 1.0
    // tolerance limit refuses the chord trim's projection tolerance) —
    // the crate-trimmed area 112.4094.
    let rr = 10.0_f64;
    let sph_pt = |lon_deg: f64, lat_deg: f64| -> DVec3 {
        let lon = lon_deg.to_radians();
        let lat = lat_deg.to_radians();
        DVec3::new(rr * lat.cos() * lon.cos(), rr * lat.cos() * lon.sin(), rr * lat.sin())
    };
    let sph = ReconstructionModel {
        faces: vec![ReconstructedFace {
            label: 4,
            primitive: Primitive::Sphere {
                center: DVec3::ZERO,
                radius: rr,
            },
            loops: vec![vec![
                sph_pt(100.0, -30.0),
                sph_pt(160.0, -30.0),
                sph_pt(160.0, 30.0),
                sph_pt(100.0, 30.0),
            ]],
        }],
        ..Default::default()
    };
    let sphere = rcad_core::Body::solidcore_reconstruct_shell(&sph).map_err(|e| e.to_string())?;
    assert_eq!(sphere.face_count(), 1, "one sphere face");
    close("the sphere patch area", sphere.area(), 112.4094380179936, 1e-6)?;
    Ok(())
}

/// The guided sweep's solidcore door (the auxiliary-spine SweepFeature
/// arm): the crate's controlled rail-law sweep. A constant-distance rail
/// keeps the ratio 1 (the 2x2 prism 4, both as a single seam-guide and
/// as a chained polyline guide); a diverging rail scales by the distance
/// ratio — 4 * int_0^4 (1 + z/2)^2 dz = 52/3 (the OCCT twin's rigid
/// GuidePlan-NoContact form answers 4 on the same geometry: the recorded
/// fork); the feature fixture's slanted guide (2x2 square over 40, rail
/// 3 -> 40 tan 30 deg) integrates 4 * (40 + 40^3 / 81) = 268960/81; a
/// cornered spine is the crate's structured refusal (#13639).
#[test]
fn solidcore_sweep_guided_door_answers_analytic_volumes() -> Result<(), String> {
    let square = |z: f64, half: f64| -> Vec<rcad_core::ProfileSegment> {
        let c = [
            DVec3::new(-half, -half, z),
            DVec3::new(half, -half, z),
            DVec3::new(half, half, z),
            DVec3::new(-half, half, z),
        ];
        (0..4)
            .map(|i| rcad_core::ProfileSegment::Line {
                p0: c[i],
                p1: c[(i + 1) % 4],
            })
            .collect()
    };
    let seg = |p0: DVec3, p1: DVec3| rcad_core::ProfileSegment::Line { p0, p1 };
    let spine = [seg(
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(0.0, 0.0, 4.0),
    )];

    // A: a constant-distance rail (parallel at x=1): the prism 4.
    let constant = rcad_core::Body::solidcore_sweep_guided(
        &square(0.0, 1.0),
        DVec3::Z,
        &spine,
        &[seg(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 4.0))],
    )
    .map_err(|e| e.to_string())?;
    close(
        "the constant-distance guided sweep volume",
        constant.volume(),
        16.0,
        1e-6,
    )?;
    let shell = rcad_core::Body::solidcore_sweep_guided_shell(
        &square(0.0, 1.0),
        DVec3::Z,
        &spine,
        &[seg(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 4.0))],
    )
    .map_err(|e| e.to_string())?;
    assert_eq!(shell.nb_solids(), 0, "the guided shell carries no solids");
    assert_eq!(shell.face_count(), 4, "four lateral walls");
    close(
        "the guided open-shell area",
        shell.area(),
        32.0,
        1e-6,
    )?;

    // A2: the same rail as a chained polyline (the degree-1 B-spline form).
    let chained = rcad_core::Body::solidcore_sweep_guided(
        &square(0.0, 1.0),
        DVec3::Z,
        &spine,
        &[
            seg(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 2.0)),
            seg(DVec3::new(1.0, 0.0, 2.0), DVec3::new(1.0, 0.0, 4.0)),
        ],
    )
    .map_err(|e| e.to_string())?;
    close(
        "the chained-guide sweep volume",
        chained.volume(),
        16.0,
        1e-6,
    )?;

    // B: a diverging rail (x 1 -> 3): the distance ratio scales the section
    // (1 + z/2), 4 * int_0^4 (1 + z/2)^2 dz = 52/3.
    let diverging = rcad_core::Body::solidcore_sweep_guided(
        &square(0.0, 1.0),
        DVec3::Z,
        &spine,
        &[seg(DVec3::new(1.0, 0.0, 0.0), DVec3::new(3.0, 0.0, 4.0))],
    )
    .map_err(|e| e.to_string())?;
    close(
        "the diverging guided sweep volume",
        diverging.volume(),
        4.0 * 52.0 / 3.0,
        1e-6,
    )?;

    // G: the document fixture (a 2x2 square over a 40 path, the guide
    // slanting from x=3 to y=40 tan 30 deg): the squared ratio 1 + z^2/27,
    // 4 * int_0^40 (1 + z^2/27) dz = 4 * (40 + 40^3 / 81).
    let fixture = rcad_core::Body::solidcore_sweep_guided(
        &square(0.0, 1.0),
        DVec3::Z,
        &[seg(DVec3::new(0.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 40.0))],
        &[seg(
            DVec3::new(3.0, 0.0, 0.0),
            DVec3::new(3.0, 40.0 * (30.0_f64.to_radians()).tan(), 40.0),
        )],
    )
    .map_err(|e| e.to_string())?;
    close(
        "the slanted-guide fixture volume",
        fixture.volume(),
        4.0 * (40.0 + 40.0_f64.powi(3) / 81.0),
        1e-6,
    )?;

    // D: a cornered spine refuses with the crate's own corner refusal.
    let cornered = rcad_core::Body::solidcore_sweep_guided(
        &square(0.0, 1.0),
        DVec3::Z,
        &[
            seg(DVec3::new(0.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 2.0)),
            seg(DVec3::new(0.0, 0.0, 2.0), DVec3::new(0.0, 2.0, 4.0)),
        ],
        &[seg(DVec3::new(1.0, 0.0, 0.0), DVec3::new(1.0, 2.0, 4.0))],
    );
    match cornered {
        Err(e) => {
            if !e.to_string().contains("corner") {
                return Err(format!("the cornered-spine refusal text: {e}"));
            }
        }
        Ok(_) => return Err("a cornered spine must refuse".into()),
    }
    Ok(())
}
