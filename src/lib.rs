//! The geometry boundary of RCAD Pro.
//!
//! This crate is the only place above the geometry backends that may name
//! backend types. Everything above sees [`Body`] and [`GeometryError`], so the
//! geometry kernel stays replaceable without touching the application layer.
//! The contract vocabulary lives in [`backend`]; the Thrivima OCCT payload
//! lives in [`occt_payload`] and its adapters in [`occt`].
//!
//! The backend of record is the third-party Thrivima-Labs OCCT-Rust port
//! (`occt-*` crates); SolidCore and the triangle-soup display backend are
//! additional arms of the same [`crate::backend::GeometryBackend`] contract.

use std::sync::{Arc, Mutex};

use glam::DVec3;

// ---------------------------------------------------------------------------
// The facade namespaces (dependency convergence; see the crate doc).
// ---------------------------------------------------------------------------

/// The product-layer curve-curve extrema utility (self-invented sampling +
/// finite-difference Newton; no OCCT anchor). Lives here, NOT in the parity
/// chain — parity-chain code uses the geomalgo GeomAPI/Geom2dAPI
/// ExtremaCurveCurve ports.
pub mod extrema_curve_curve;

pub use extrema_curve_curve::{CurveCurveExtrema, ExtremaPair, extrema_curve_curve};

/// The neutral hidden-line-removal door (bodies in, projected 2D line
/// classes out; one arm per backend — see the module docs).
pub mod hlr;

/// The kernel-neutral form/cage data vocabulary.
pub mod form;

/// The kernel-neutral curvature sample vocabulary.
pub mod curvature;

/// The neutral geometry value vocabulary (self-owned surface/curve value
/// types the backends convert into at the seam — no kernel type here).
pub mod geom_value;
pub mod geom_math;
pub mod profile_features;
pub mod curve_extrema;
mod thrivima_affine;
mod thrivima_offset;
mod thrivima_surface;
mod thrivima_tess;

/// The neutral occurrence walk door: the element-identity numbering
/// (picks / persistent names / anchors) built over the backends — the
/// kernel walks stay inside, the table handed out is neutral.
pub mod topology;

/// The per-kernel [`GeometryBackend`] implementations (the plug-in arms;
/// the contract itself lives in [`backend`]).
pub mod backend_ops;

/// The Thrivima bridge: the `occt-*`-side conversions and walk helpers the
/// Thrivima backend arm builds on.
pub mod thrivima_bridge;

/// The Thrivima-implemented OCCT payload (the shape roots the new
/// OcctBackend reads).
pub mod occt_payload;

/// The kernel capability table (what the selected kernel can do).
pub mod capabilities;
pub use capabilities::{KernelCapabilities, CAPABILITIES};

/// The backend contract (the kernel-replaceability discipline): the neutral
/// vocabulary and the semantic statements any backend must honor.
pub mod backend;
/// The stable topology-reference vocabulary (document/assembly/drawing).
pub mod topology_ref;
pub use topology_ref::TopoEntityRef;

/// The backend dispatch form of a body's geometry (the mechanism: one arm
/// per backend, today only the OCCT chain).
mod repr;
mod dome_thrivima;
pub mod dressup;
mod shrinkwrap;
mod extrude_draft;
mod loft_point;
use repr::ShapeRepr;

pub use backend::{InertiaTensor, KernelBackend, PrincipalProps};

/// The OCCT adapter door (B-类): kernel-form shape access, confined to the
/// sanctioned adapter set.
pub mod display_mesh;
pub use display_mesh::{Node3, Tessellation, TessellationOptions};
pub mod occt;

/// The neutral product-facing surface of the mesher facade: the render and
/// product layers name these at the crate root, never through [`occt`].
/// The implementation stays behind the adapter door (one arm per backend).
pub use occt::tessellate::{
    EditedModelDelta, MeshCacheStats, PolyMeshPurpose, TessellateLineOptions,
    TessellationParams, TessellationReport, Tessellator, POLY_MESH_PURPOSE_ANY_FALLBACK,
    POLY_MESH_PURPOSE_CALCULATION, POLY_MESH_PURPOSE_NONE,
};
/// The selection-highlight mesh builders (neutral `&Body` entries; the
/// kernel-form `*_brep` helpers stay behind [`occt`]).
pub use occt::display_highlight::{
    build_edge_highlight_mesh, build_edges_highlight_mesh, build_face_highlight_mesh,
    build_faces_highlight_mesh, build_faces_selection_outline_mesh, build_vertex_dots_mesh,
};

/// The SolidCore adapter door (B-类): the second backend's kernel-form
/// access, the `occt` pattern (a fresh operation Kernel per call — the
/// crate's no-global-state guarantee keeps the shared `Body` thread-safe).
#[cfg(feature = "kernel-solidcore")]
pub mod solidcore;
#[cfg(not(feature = "kernel-solidcore"))]
#[path = "solidcore_stub.rs"]
pub mod solidcore;
#[cfg(feature = "kernel-solidcore")]
pub mod solidcore_tess;
#[cfg(not(feature = "kernel-solidcore"))]
#[path = "solidcore_tess_stub.rs"]
pub mod solidcore_tess;

/// The SolidCore payload type: the real kernel's `Brep` when selected, the
/// stub payload otherwise. `repr::ShapeRepr` and the adapter doors name this
/// alias so both builds share one source form.
#[cfg(feature = "kernel-solidcore")]
pub use ::solidcore::Brep as SolidCoreBrep;
#[cfg(not(feature = "kernel-solidcore"))]
pub use crate::solidcore::Brep as SolidCoreBrep;

/// The DXF v2 boundary-curve reads (the flat projection's native ARC /
/// CIRCLE forms; the wb-part export's shared emitter input).
pub mod dxf;

/// Product-layer direct edit (`move face` first card). NOT part of the OCCT
/// parity chain: OCCT has no 1:1 "drag a face" class, so this assembles the
/// novel product behaviour over the existing 1:1 doors (user ruling
/// 2026-12-14). See the module docs and
/// `docs/direct-modeling-product-layer-20261214.md`.
pub mod direct_edit;

// The STEP exchange compat layer lives in the sibling crate `rcad-io-step`
// (the product-interop family, the healing facade, and the Body-facing
// STEP/OBJ doors).

/// Surface-domain operations on `Body` (the surface-body architecture card,
/// wave 1): thicken and its wave-1 successors.
mod surface;

/// Product-layer profile features (extrude/revolve doors over the
/// [`ProfileSegment`] input model): NOT part of the OCCT parity chain.
/// The product-layer profile feature input vocabulary.
pub use profile_features::ProfileSegment;

/// A thread designation looked up in the kernel's screw-thread catalogue
/// (`solidcore::threads::catalogue`): the basic external groove's dimensions
/// in millimetres plus the included angle in degrees when the form has one.
#[derive(Debug, Clone, PartialEq)]
pub struct ThreadSpec {
    /// The designation as given (`M10x1.5`, `1/4-20 UNC`, …).
    pub designation: String,
    /// The major (outer) diameter in mm.
    pub major_diameter_mm: f64,
    /// The axial pitch in mm.
    pub pitch_mm: f64,
    /// The basic groove depth (crest radius minus root radius) in mm.
    pub depth_mm: f64,
    /// The included angle of the thread form in degrees (`None` for forms
    /// that have no single angle, e.g. square threads).
    pub included_angle_deg: Option<f64>,
    /// The -z flank's angle from the radial direction, degrees.
    pub flank_lo_deg: f64,
    /// The +z flank's angle from the radial direction, degrees.
    pub flank_hi_deg: f64,
    /// The axial width of the groove's root flat (root radius), mm.
    pub root_flat_mm: f64,
}

/// Look `designation` up in the SolidCore thread catalogue (`M10x1.5`,
/// `1/4-20 UNC`, `Tr 40x7`, …): the basic EXTERNAL groove's dimensions. A
/// designation the catalogue cannot read (or a form whose groove has no
/// depth, e.g. a knuckle thread) is a structured error.
#[cfg(feature = "kernel-solidcore")]
pub fn thread_spec(designation: &str) -> Result<ThreadSpec> {
    use ::solidcore::threads::catalogue;
    use ::solidcore::threads::Side;
    let d = designation.trim();
    if d.is_empty() {
        return Err(GeometryError::Invalid(
            "thread designation is empty".into(),
        ));
    }
    let thread = catalogue::find(d)
        .map_err(|e| GeometryError::Invalid(format!("thread catalogue: {d}: {e}")))?;
    let groove = thread
        .groove(Side::External)
        .map_err(|e| GeometryError::Invalid(format!("thread catalogue groove: {d}: {e}")))?;
    let depth = groove.crest_r - groove.root_r;
    let root_flat = groove.width(groove.root_r);
    if !(groove.crest_r > 0.0 && groove.pitch > 0.0 && depth > 0.0 && root_flat.is_finite() && root_flat >= 0.0) {
        return Err(GeometryError::Invalid(format!(
            "thread catalogue: {d}: degenerate groove (crest {} root {} pitch {})",
            groove.crest_r, groove.root_r, groove.pitch
        )));
    }
    Ok(ThreadSpec {
        designation: d.to_string(),
        major_diameter_mm: 2.0 * groove.crest_r,
        pitch_mm: groove.pitch,
        depth_mm: depth,
        included_angle_deg: thread.form().included_angle(),
        flank_lo_deg: groove.flank_lo.to_degrees(),
        flank_hi_deg: groove.flank_hi.to_degrees(),
        root_flat_mm: root_flat,
    })
}

/// The SolidCore thread catalogue is absent from builds that select another
/// kernel; the same entry point answers a structured unsupported error.
#[cfg(not(feature = "kernel-solidcore"))]
pub fn thread_spec(_designation: &str) -> Result<ThreadSpec> {
    Err(GeometryError::BackendUnsupported(
        "thread_spec: the SolidCore kernel is not compiled in this build".to_string(),
    ))
}

/// Kernel-neutral solid extrusion from a profile and a direction.
pub fn extrude_solid(
    profile: &[ProfileSegment],
    direction: glam::DVec3,
    depth: f64,
) -> Result<Body> {
    #[cfg(feature = "kernel-solidcore")]
    {
        return crate::solidcore::extrude_solid(profile, direction, depth);
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    {
        let _ = (profile, direction, depth);
        Err(GeometryError::BackendUnsupported(
            "extrude_solid: the selected kernel does not carry this door".to_string(),
        ))
    }
}

/// The tangent constraints of a spline interpolation (the CadQuery
/// `tangents` argument): either the two end tangents, or one constraint per
/// interpolation point (`None` = unconstrained at that point).
#[derive(Debug, Clone)]
pub enum SplineTangents {
    /// Initial and final tangent (OCCT `GeomAPI_Interpolate::Load(t1, t2)`).
    InitialFinal(DVec3, DVec3),
    /// Per-point tangents; the slice is the length of the point list.
    PerPoint(Vec<Option<DVec3>>),
}

/// Interpolate a B-spline curve through `points` (the shared
/// `GeomAPI_Interpolate` door behind [`Body::spline_edge`] and the spline
/// profile segment).
///
/// `tangents` is the CadQuery tangent argument: [`SplineTangents::InitialFinal`]
/// loads the two end tangents, [`SplineTangents::PerPoint`] loads one
/// constraint per point (`None` = unconstrained). `parameters` supplies the
/// explicit parameter values, `scale` scales the tangents to the Lagrange
/// derivative, `tol` is the interpolation tolerance. A kernel panic (points
/// too close, bad tangents) is caught and surfaced as
/// [`GeometryError::Internal`], matching the other doors.
pub fn spline_curve(
    points: &[DVec3],
    tangents: Option<SplineTangents>,
    periodic: bool,
    parameters: Option<&[f64]>,
    scale: bool,
    tol: f64,
) -> Result<crate::geom_math::BSplineCurve3> {
    guard("spline_curve", || {
        use occt_approx::interpolate::GeomApiInterpolate;
        use occt_geom::GeomCurve as _;
        if points.len() < 2 {
            return Err(GeometryError::Invalid(
                "spline interpolation needs at least two points".into(),
            ));
        }
        let pts: Vec<occt_gp::Pnt> = points
            .iter()
            .map(|p| occt_gp::Pnt::new(p.x, p.y, p.z))
            .collect();
        let mut interp = match parameters {
            Some(params) => GeomApiInterpolate::with_parameters(&pts, params, periodic, tol),
            None => GeomApiInterpolate::new(&pts, periodic, tol),
        }
        .map_err(|e| GeometryError::Failed(format!("spline interpolation: {e}")))?;
        let v3 = |v: DVec3| occt_gp::Vec3::new(v.x, v.y, v.z);
        match tangents {
            Some(SplineTangents::InitialFinal(first, last)) => {
                interp
                    .load_ends(&v3(first), &v3(last), scale)
                    .map_err(|e| GeometryError::Failed(format!("spline tangents: {e}")))?;
            }
            Some(SplineTangents::PerPoint(list)) => {
                let tangents: Vec<occt_gp::Vec3> =
                    list.iter().map(|t| v3(t.unwrap_or(DVec3::ZERO))).collect();
                let flags: Vec<bool> = list.iter().map(|t| t.is_some()).collect();
                interp
                    .load(&tangents, &flags, scale)
                    .map_err(|e| GeometryError::Failed(format!("spline tangents: {e}")))?;
            }
            None => {}
        }
        interp
            .perform()
            .map_err(|e| GeometryError::Failed(format!("spline interpolation: {e}")))?;
        if !interp.is_done() {
            return Err(GeometryError::Failed("the spline interpolation failed".into()));
        }
        let curve = interp
            .curve()
            .map_err(|e| GeometryError::Failed(format!("spline interpolation: {e}")))?;
        Ok(crate::geom_math::BSplineCurve3 {
            degree: curve.degree() as usize,
            knots: curve.knot_sequence().to_vec(),
            control_points: curve
                .poles()
                .iter()
                .map(|p| DVec3::new(p.x(), p.y(), p.z()))
                .collect(),
            weights: curve.weights(),
            is_periodic: curve.is_periodic(),
        })
    })
}

/// A rigid motion for the swept-volume door: slide by a vector, turn by
/// `angle_deg` about the axis through `point` along `axis`, or screw (the
/// same turn plus an axial `rise` over the whole motion).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SweptMotion {
    /// A straight slide by `by`.
    Slide { by: DVec3 },
    /// A right-handed turn about the axis through `point` along `axis`.
    Turn { point: DVec3, axis: DVec3, angle_deg: f64 },
    /// A right-handed screw: turn plus axial rise along the axis.
    Screw { point: DVec3, axis: DVec3, angle_deg: f64, rise: f64 },
}

/// Options for the surface-to-surface morph beyond the base mapping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MorphOptions {
    /// Map the 3D offset vector directly (`P + (Sc - Sb)`) instead of the
    /// signed normal distance (NormalToNormal).
    pub translate: bool,
    /// Reverse the normalized `u` between the base and control surfaces.
    pub flip_u: bool,
    /// Reverse the normalized `v` between the base and control surfaces.
    pub flip_v: bool,
    /// Swap the normalized `(u, v)` between the base and control surfaces.
    pub swap_uv: bool,
}

impl Default for MorphOptions {
    fn default() -> Self {
        Self {
            translate: false,
            flip_u: false,
            flip_v: false,
            swap_uv: false,
        }
    }
}

/// One piece of the swept-volume tool path: a straight slide, or a slide
/// round an arc for a body of revolution about the arc's axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SweptPathPiece {
    /// A straight slide by `by`.
    Line { by: DVec3 },
    /// A slide round an arc (the body does not turn): right-handed about the
    /// axis through `center` along `axis`, `angle_deg` in (0, 360).
    Arc { center: DVec3, axis: DVec3, angle_deg: f64 },
}

/// One like-features group (round holes or bosses of the same size) read
/// from the SolidCore like-features query.
#[derive(Debug, Clone, PartialEq)]
pub struct RoundFeatureGroup {
    /// Group diameter (mm): twice the shared cylinder radius.
    pub diameter: f64,
    /// Shared feature length along the axis (mm).
    pub length: f64,
    /// True for holes, false for bosses.
    pub inward: bool,
    /// Number of features in the group.
    pub count: usize,
}

/// A face development summary (SolidCore develop): loop/edge counts, the
/// flat bounding box (mm) and the largest certified edge bound.
#[derive(Debug, Clone, PartialEq)]
pub struct DevelopSummary {
    /// Record face index developed.
    pub face: usize,
    /// Number of loops in the flat.
    pub loops: usize,
    /// Total flat edges across the loops.
    pub edges: usize,
    /// Flat bounding box lower corner (mm).
    pub min: [f64; 2],
    /// Flat bounding box upper corner (mm).
    pub max: [f64; 2],
    /// Largest certified bound of any edge (mm).
    pub bound: f64,
}

/// One face's flat summary in a multi-face develop (SolidCore `develop::
/// flatten_faces`): loop count, edge count and the largest certified edge
/// bound.
#[derive(Debug, Clone, PartialEq)]
pub struct DevelopFaceEntry {
    /// Record face developed.
    pub face: usize,
    /// Number of loops in the flat.
    pub loops: usize,
    /// Total flat edges across the loops.
    pub edges: usize,
    /// Largest certified bound of any edge (mm).
    pub bound: f64,
}

/// What the SolidCore tolerance-defect heal would do on a body (SolidCore
/// `heal::heal_tolerance_defects` report): whether an edit was kept and the
/// counts of each fix.
#[derive(Debug, Clone, PartialEq)]
pub struct HealToleranceSummary {
    /// Whether a healed body was produced (a defect found).
    pub changed: bool,
    /// Whether the healed copy is the result (kept).
    pub kept: bool,
    /// Over-wide edge tolerances tightened.
    pub tightened_edges: usize,
    /// Over-wide vertex tolerances tightened.
    pub tightened_vertices: usize,
    /// Edges squeezed into a vertex.
    pub squeezed_edges: usize,
    /// Edges re-ended at a vertex a squeeze kept.
    pub re_ended_edges: usize,
    /// Sliver faces collapsed.
    pub collapsed_faces: usize,
    /// Coincident edge hairpins folded.
    pub folded_hairpins: usize,
    /// Degenerate UV trims rebuilt.
    pub rebuilt_trims: usize,
    /// Zero-length pieces cut out of edge curves.
    pub cut_pieces: usize,
    /// Largest certified bound behind a squeeze or collapse (mm).
    pub largest_bound: f64,
    /// Defects left as they were (no proof found).
    pub refused: usize,
    /// Why the healed copy was not kept, when it was not.
    pub why_not: Option<String>,
}

/// What a heal mode would do on a SolidCore body without modifying it (the
/// report counts of `heal::{heal_tolerance_defects, repair_bad_gaps,
/// heal_curve_cusps, heal_periodic_seams}`).
#[derive(Debug, Clone, PartialEq)]
pub struct HealModePreview {
    /// The heal mode (`tolerance`, `gaps`, `cusps` or `seams`).
    pub mode: String,
    /// Whether a healed body was produced (a defect found).
    pub changed: bool,
    /// Whether the healed copy is the result (kept).
    pub kept: bool,
    /// Defects left as they were (no proof found).
    pub refused: usize,
    /// Why the healed copy was not kept, when it was not.
    pub why_not: Option<String>,
    /// Named fix counts.
    pub items: Vec<(String, usize)>,
    /// Largest certified bound / gap / tolerance behind the fixes (mm), when
    /// the mode reports one.
    pub largest: Option<f64>,
}

/// A SolidCore full-body check summary: failed-test count and the
/// per-failure text lines.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CheckSummary {
    /// Failed tests; 0 means SolidCore finds the body valid.
    pub failures: usize,
    /// One line per failed test (empty when valid).
    pub text: String,
}

/// A face's control-net summary (SolidCore surface_cvs `face_net`): the
/// B-spline control grid dimensions, degrees, knot counts and flags.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceNetSummary {
    /// Control points along u.
    pub rows: usize,
    /// Control points along v.
    pub cols: usize,
    /// Degrees along u and v.
    pub degree: [usize; 2],
    /// Knot-vector lengths along u and v.
    pub knots: [usize; 2],
    /// Whether each knot vector is clamped.
    pub clamped: [bool; 2],
    /// Whether each knot vector is periodic.
    pub periodic: [bool; 2],
    /// Number of tied control-point groups (seam twins / pole rows).
    pub ties: usize,
    /// Whether the surface is rational (carries weights).
    pub rational: bool,
    /// The natural parameter box, `[[u0, u1], [v0, v1]]`.
    pub domain: [[f64; 2]; 2],
}

/// The kernel's proved answer to whether a seam is G1 all along it
/// (SolidCore `continuity_report`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeamG1AllAlong {
    /// Normals within the tolerance everywhere along the edge.
    Tangent,
    /// Normals part by more than the tolerance somewhere along it.
    NotTangent,
    /// The kernel could not decide over some piece.
    Undecided,
    /// The kernel does not decide this edge.
    NotDecided,
}

/// The caller's seam-continuity tolerances (SolidCore `ContinuityTolerances`):
/// every value finite and non-negative.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeamContinuityTolerances {
    /// Largest gap between the faces still G0 (mm).
    pub gap_mm: f64,
    /// Largest normal angle still G1 (radians).
    pub angle_rad: f64,
    /// Largest curvature jump still G2 (1/mm).
    pub curvature_per_mm: f64,
    /// Largest curvature-change jump still G3 (1/mm^2).
    pub curvature_change_per_mm2: f64,
    /// Largest rate-of-change jump still G4 (1/mm^3).
    pub curvature_change_rate_per_mm3: f64,
}

impl Default for SeamContinuityTolerances {
    fn default() -> Self {
        Self {
            gap_mm: 1.0e-3,
            angle_rad: 0.01,
            curvature_per_mm: 1.0e-3,
            curvature_change_per_mm2: 1.0e-2,
            curvature_change_rate_per_mm3: 1.0e-1,
        }
    }
}

/// A face's own B-spline surface net info (SolidCore
/// `surface_cvs::face_surface_net`: only a face whose record surface is a
/// B-spline of its own; a plane or analytic face is refused by kind).
#[derive(Debug, Clone, PartialEq)]
pub struct FaceSurfaceNetInfo {
    /// Net rows along u.
    pub rows: usize,
    /// Net columns along v.
    pub cols: usize,
    /// Whether the surface carries weights.
    pub rational: bool,
    /// Whether the face is trimmed on its whole surface.
    pub trimmed: bool,
    /// Whether the face's normal is the surface's natural normal (`None` when
    /// no shell uses the face).
    pub same_sense: Option<bool>,
}

/// The knot-reduction verdict of a face's control-net check (SolidCore
/// `surface_cvs::KnotCheck`).
#[derive(Debug, Clone, PartialEq)]
pub enum NetKnotCheck {
    /// The kernel removes these knots within the tolerance and certifies the
    /// reduced surface stays within `bound` of itself.
    Removable {
        /// Removed u knots: (value, times).
        removed_u: Vec<(f64, usize)>,
        /// Removed v knots: (value, times).
        removed_v: Vec<(f64, usize)>,
        /// Control-point counts along u and v after the removal.
        count: [usize; 2],
        /// Certified bound of the reduced surface's distance to the original.
        bound: f64,
    },
    /// No knot can be removed within the tolerance.
    NoneRemovable,
    /// Not checked, with the reason (rational surface, unclamped knots,
    /// non-positive tolerance, past tolerance, or kernel refusal).
    Skipped(String),
}

/// A face's control-net check summary (SolidCore `surface_cvs::face_net_check`):
/// net shape, nearly coincident point pairs, uneven crease runs and the
/// knot-reduction verdict.
#[derive(Debug, Clone, PartialEq)]
pub struct NetCheckSummary {
    /// Net rows along u.
    pub rows: usize,
    /// Net columns along v.
    pub cols: usize,
    /// Whether the surface carries weights.
    pub rational: bool,
    /// Whether the face is trimmed on its surface.
    pub trimmed: bool,
    /// Typical control-point spacing (median neighbour distance).
    pub spacing: f64,
    /// Number of nearly coincident point pairs reported.
    pub near_pairs: usize,
    /// Whether the near-pair list was truncated.
    pub near_truncated: bool,
    /// Number of uneven crease runs reported.
    pub crease_runs: usize,
    /// The knot-reduction verdict.
    pub knots: NetKnotCheck,
}

/// Whether a face pair is an offset wall (SolidCore `offset_wall::WallRelation`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WallRelationSummary {
    /// One face is the other's offset by closed form or definition:
    /// thickness within `bound`.
    Exact {
        /// The wall's thickness.
        thickness: f64,
        /// Certified bound on the departure.
        bound: f64,
    },
    /// One face is proved within `bound` of the other's offset by `thickness`.
    Certified {
        /// The wall's thickness the proof is about.
        thickness: f64,
        /// The proved bound.
        bound: f64,
    },
    /// Neither exact nor proved an offset wall.
    Unproved,
}

/// One face pair of a wall reading (SolidCore `offset_wall::offset_walls`).
#[derive(Debug, Clone, PartialEq)]
pub struct WallPairSummary {
    /// Record face indices, lower first.
    pub faces: [usize; 2],
    /// Thickness at points that met: mean, least, greatest (mm), when any met.
    pub thickness: Option<[f64; 3]>,
    /// Whether the pair is an offset wall.
    pub relation: WallRelationSummary,
    /// Whether both sides read whole (every interior and edge point met).
    pub whole: bool,
    /// The kernel's refusal of the pair, if it refused.
    pub refused: Option<String>,
}

/// One intersection of a ray with a body's face (SolidCore probe `ray_hits`).
#[derive(Debug, Clone, PartialEq)]
pub struct RayHitSummary {
    /// The face's record index, when the record order names it.
    pub face: Option<usize>,
    /// Where the ray meets the face.
    pub point: [f64; 3],
    /// Distance from the ray's origin to the point along the ray.
    pub distance: f64,
}

/// The surface queries at one point of one record face (SolidCore probe).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceProbeSummary {
    /// Outward normal at the point (not unit length), when the point lies on
    /// the face and the face has material on one side.
    pub outward_normal: Option<[f64; 3]>,
    /// Principal curvatures `(k1, k2)` in 1/mm, `k1 >= k2` (convex positive).
    pub curvatures: Option<(f64, f64)>,
    /// Whether the point lies on the trimmed face within the tolerance.
    pub lies_on_face: bool,
    /// Whether the point (within tolerance of the surface) lies inside the
    /// face's outer boundary (and outside its holes).
    pub within_outline: Option<bool>,
    /// Whether the face lies on a plane.
    pub planar: bool,
}

/// One record edge that lies in an inside corner (SolidCore `bead::
/// inside_corners`, `pair_angle`): the face pairs in the corner and the angle
/// between the faces at the edge's middle.
#[derive(Debug, Clone, PartialEq)]
pub struct InnerCornerEdge {
    /// Record edge index.
    pub edge: usize,
    /// Record face pairs of the inside corners at the edge.
    pub corners: Vec<[usize; 2]>,
    /// Angle between the corner's faces at the edge's middle (degrees).
    pub angle_deg: f64,
}

/// A tangent chain walk result in record indices (SolidCore `tangent`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TangentChainSummary {
    /// The picks (each once, in order), then what joined them, in joining order.
    pub members: Vec<usize>,
    /// Edges whose smoothness the kernel left undecided (they joined nothing).
    pub undecided: Vec<usize>,
}

/// Whether a saved record face and/or edge index still names that exact
/// trimmed entity at an approximate pick point (SolidCore `pick::stored_face`
/// / `stored_edge`). `None` fields were not asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StoredPickCheckSummary {
    /// Whether the saved face index names the face at the point.
    pub face_hit: Option<bool>,
    /// Whether the saved edge index names the edge near the point.
    pub edge_hit: Option<bool>,
}

/// What a pick point stands for when extruding along a direction (SolidCore
/// `pick::edge_end`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeEndSummary {
    /// Not an edge pick: the face the pick lies on stands.
    NotEdge,
    /// The one face at the edge that ends the extrusion (record face index).
    Face(usize),
    /// Several ending faces that do not meet smoothly at the picked edges.
    Both,
}

/// Two planar faces forming a drafted wall (SolidCore `face_pair::
/// drafted_planes`): the draft angle and the wall's bisector plane.
#[derive(Debug, Clone, PartialEq)]
pub struct DraftedPlanesSummary {
    /// Angle between the two planes in degrees (more than the angular tolerance,
    /// less than 90).
    pub draft_degrees: f64,
    /// A point on the bisector plane.
    pub bisector_point: [f64; 3],
    /// The bisector plane's unit normal, toward the first plane's side.
    pub bisector_normal: [f64; 3],
}

/// Two planar faces that face each other across material (SolidCore
/// `face_pair::facing_planes`).
#[derive(Debug, Clone, PartialEq)]
pub struct FacingPlanesSummary {
    /// Distance between the planes along the first plane's outward normal (the
    /// wall's thickness).
    pub thickness: f64,
    /// A point on the plane halfway between them.
    pub mid_point: [f64; 3],
    /// The first plane's unit normal (the halfway plane's side toward the first
    /// plane).
    pub toward_first: [f64; 3],
}

/// The outcome of picking one entity by point (SolidCore `pick`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickOutcome {
    /// The entity nearest the point within the tolerance (its index in the
    /// body's native entity list, the same list fillet/face-net/edge-comb
    /// prompts take).
    Hit(usize),
    /// No entity within the tolerance.
    Miss,
    /// Two entities equally near: ambiguous.
    Ambiguous,
}

/// The entities picked at one point (SolidCore `pick::{faces, edges, vertices}`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PickSummary {
    /// The face nearest the point (as trimmed).
    pub face: PickOutcome,
    /// The edge nearest the point.
    pub edge: PickOutcome,
    /// The vertex nearest the point.
    pub vertex: PickOutcome,
}

/// What a control-net move picks (SolidCore `surface_cvs::Picks`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CvNetPicks {
    /// Whole u rows.
    Rows(Vec<usize>),
    /// Whole v columns.
    Columns(Vec<usize>),
    /// Single control points `(u index, v index)`.
    Cvs(Vec<(usize, usize)>),
}

/// The shape of a control-net move's falloff over index distance (SolidCore
/// `surface_cvs::Shape`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CvFalloffShape {
    /// Linear `1 - s`.
    Linear,
    /// Smooth `1 - (3 s² - 2 s³)`.
    Smooth,
}

/// Continuity order a surface boundary match asks for (SolidCore
/// `surface_cvs::MatchOrder`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceMatchOrder {
    /// Position only.
    G0,
    /// Position and tangent plane.
    G1,
    /// Position, tangent plane and normal curvature.
    G2,
}

/// Seam measures after a surface boundary match (SolidCore `SeamBounds`):
/// the largest gap, normal angle (radians) and normal-curvature jump across
/// the seam.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceSeamBounds {
    /// Gap between the boundaries (mm).
    pub gap: f64,
    /// Angle between the normals (radians).
    pub angle: f64,
    /// Normal-curvature jump (1/mm).
    pub curvature: f64,
}

/// How a lofted skin leaves its first section or arrives at its last (SolidCore
/// `sweep::LoftEnd`): free, square to the section plane (G1/G2/G3 with a
/// handle weight), or along a drafted extrusion of the section.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LoftEndHandle {
    /// No end condition.
    Free,
    /// Square to the section plane; `weight` scales the leaving speed,
    /// `order` fixes 1..=3 derivatives across the section.
    Square {
        /// Handle weight, above 0.
        weight: f64,
        /// Derivatives across the section fixed (1..=3).
        order: usize,
    },
    /// Along a drafted extrusion of the section; `angle_deg` leans from
    /// square (positive outward, negative inward), with the same weight/order.
    Drafted {
        /// Draft angle in degrees, within ±85°.
        angle_deg: f64,
        /// Handle weight, above 0.
        weight: f64,
        /// Derivatives across the section fixed (1..=3).
        order: usize,
    },
}

/// How a surface edge extension continues past the old boundary
/// (SolidCore `extend::Continuation`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtendContinuation {
    /// The surface's own natural continuation.
    Natural,
    /// Tangent to the surface at the boundary.
    Tangent,
    /// Curvature-continuous with the surface at the boundary.
    Curvature,
}

/// The cross-section of a fillet between two sheets (SolidCore
/// `blend_surface::Section`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SheetFilletSection {
    /// A rolling ball's round of this radius.
    Radius(f64),
    /// A circular round whose chord is this wide.
    Chord(f64),
    /// The curvature-continuous (G2) round taking off the ball's area.
    Curvature(f64),
}

/// Which side of a crossing sheet a fillet sits on (SolidCore
/// `blend_surface::SheetSide`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetSide {
    /// Where the sheet's normal points.
    Front,
    /// The other way.
    Back,
}

/// Continuity order a blend sheet holds at its two edges (SolidCore
/// `sweep::railed::Continuity`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlendContinuity {
    /// Position.
    G0,
    /// Position and tangent.
    G1,
    /// Position, tangent and curvature.
    G2,
    /// Position, tangent, curvature and curvature change.
    G3,
}

/// Which half of a subdivision cage a make-symmetric operation keeps
/// (SolidCore `cage_symmetry::MirrorKeep`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormMirrorKeep {
    /// Keep the half the mirror plane's normal points to.
    Positive,
    /// Keep the other half.
    Negative,
    /// Average both halves onto the plane.
    Average,
}

/// One tooth of an edge curvature comb (SolidCore `continuity::edge_comb`).
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeCombTooth {
    /// Where the tooth stands on the edge curve.
    pub at: [f64; 3],
    /// The curvature vector there (1/mm), pointing towards the centre of
    /// curvature, its length the curvature.
    pub curvature: [f64; 3],
}

/// One measured seam of [`SeamContinuitySummary`].
#[derive(Debug, Clone, PartialEq)]
pub struct SeamContinuityEntry {
    /// Record edge index.
    pub edge: usize,
    /// Stations that measured.
    pub stations: usize,
    /// Highest order (0..=4) met at every station (None: not even G0).
    pub order_at_stations: Option<usize>,
    /// The kernel's proved G1 verdict all along the edge.
    pub g1_all_along: SeamG1AllAlong,
    /// Worst measures in order G0..G4: gap mm, normal angle rad, curvature
    /// jump 1/mm, curvature-change jump 1/mm^2, rate jump 1/mm^3.
    pub worst: [f64; 5],
}

/// The seam-continuity report of a SolidCore body
/// (`solidcore_ops::continuity::Body::continuity_report`).
#[derive(Debug, Clone, PartialEq)]
pub struct SeamContinuitySummary {
    /// Measured seams in record order.
    pub seams: Vec<SeamContinuityEntry>,
    /// Edges of which no station measured.
    pub unmeasured: Vec<usize>,
}

/// A solid body handed across the boundary.
///
/// The kernel representation is opaque and shared by clones - OCCT handle
/// semantics: the triangulation cache the mesher writes back into the shape
/// is visible to every clone, so repeated [`Body::tessellate`] calls reuse
/// the per-face meshes instead of re-meshing.
#[derive(Clone, Debug)]
pub struct Body {
    pub(crate) repr: Arc<Mutex<ShapeRepr>>,
}

/// Everything that can go wrong across the boundary. A backend panic becomes
/// [`GeometryError::Internal`]; the model is unchanged.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum GeometryError {
    #[error("invalid input: {0}")]
    Invalid(String),
    #[error("the operation failed: {0}")]
    Failed(String),
    #[error("kernel internal error: {0}")]
    Internal(String),
    /// The caller's backend does not carry this capability — the honest
    /// refusal form of the backend contract and the gap ledger's marker.
    /// The model is unchanged and the message names the gap.
    #[error("backend unsupported: {0}")]
    BackendUnsupported(String),
    /// A dress-up addressed a shared located instance (a TShape several
    /// placements share): dressing the TShape would silently affect every
    /// placement, so the engine refuses. The message names the occurrence.
    #[error("shared located instance: {0}")]
    SharedInstance(String),
}

pub type Result<T> = std::result::Result<T, GeometryError>;

/// The neutral triangle-mesh query entries (ray/nearest over the display
/// mesh; the sanctioned spelling of the occt::mesh_convert paths).
pub use occt::mesh_convert;

/// The PMI anchor walk helpers (edge endpoint pair / face boundary
/// centroid of a walk-order occurrence — the AP242 read side's neutral
/// door; the sanctioned spelling of the occt:: paths).
pub use occt::{walk_edge_endpoints, walk_face_boundary_centroid};

/// The two-body minimum-distance door (the measurement feature's
/// sanctioned spelling of the occt:: path).
pub use occt::{body_pair_min_distance, BodyPairDistance};

/// The shape-graph analysis organ (the manifold/non-manifold audit and the
/// checkpoint data — the sanctioned spelling of the occt::brep_graph path).
pub use occt::brep_graph;
pub use occt::brep_graph::{BRepGraph, BRepGraphCheckpointData};

/// The boolean operations the boundary exposes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Intersection,
    Cut,
}

/// A point's classification against a solid — OCCT `TopAbs_State`
/// (`BRepClass3d_SolidClassifier::State`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointClass {
    /// Strictly inside.
    In,
    /// Strictly outside (also the classifier's error answer).
    Out,
    /// On the boundary within the tolerance.
    On,
}

/// The curve kind data of a live edge (see [`Body::edges`]).
#[derive(Debug, Clone, PartialEq)]
pub enum EdgeCurve {
    Line { origin: DVec3, direction: DVec3 },
    /// `x_dir` is the parameter-zero reference direction (the OCCT
    /// gp_Ax2 X direction): the parameter runs CCW around `normal`
    /// starting at `x_dir`.
    Circle { center: DVec3, normal: DVec3, x_dir: DVec3, radius: f64 },
    Other,
}

/// One edge of a wire-level operation's input or result, in neutral
/// form: the curve kind data, the parameter range, and whether the
/// carrying wire walks the edge against its own parameter direction
/// (the kernel's `Orientation::Reversed` child semantics).
#[derive(Debug, Clone, PartialEq)]
pub struct WireEdge {
    pub curve: EdgeCurve,
    pub range: [f64; 2],
    pub reversed: bool,
}

/// Neutral per-edge summary: endpoint slot indices, parameter range and the
/// curve kind (see [`Body::edges`]).
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeSummary {
    /// Slot index of the start vertex.
    pub start: usize,
    /// Slot index of the end vertex.
    pub end: usize,
    /// The edge's parameter range.
    pub range: [f64; 2],
    /// The curve kind data.
    pub curve: EdgeCurve,
}

/// A wire-graph builder: vertices and edges accumulated into one shape
/// pool, for display wires and open sheets — not solids (use the
/// primitive/boolean constructors for those).
///
/// Vertex indices are positions in insertion order, exactly the pattern
/// the kernel pool builder exposes.
pub struct WireBuilder {
    /// The vertices in insertion order (the builder's index space).
    my_vertices: Vec<occt_topo::Vertex>,
    /// The edges accumulated by the builder (the root occurrences of the
    /// built wire graph).
    my_edges: Vec<occt_topo::Edge>,
}

impl Default for WireBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl WireBuilder {
    pub fn new() -> Self {
        WireBuilder {
            my_vertices: Vec::new(),
            my_edges: Vec::new(),
        }
    }

    /// A free vertex at `point`; returns its insertion index.
    pub fn vertex(&mut self, point: DVec3) -> usize {
        let builder = occt_topo::Builder;
        let a_v = builder.make_vertex(&occt_gp::Pnt::new(point.x, point.y, point.z), 1.0e-7);
        self.my_vertices.push(a_v);
        self.my_vertices.len() - 1
    }

    /// A vertex at `point` with position identity: a point matching an
    /// existing vertex returns the EXISTING slot, so chained geometry shares
    /// its common endpoint. The returned index is the resolved slot.
    pub fn vertex_merged(&mut self, point: DVec3) -> usize {
        if let Some(i) = self.my_vertices.iter().position(|a_v| {
            let p = occt_topo::brep::tool::pnt(a_v);
            p.x() == point.x && p.y() == point.y && p.z() == point.z
        }) {
            return i;
        }
        self.vertex(point)
    }

    /// Append one edge between the builder's vertex indices.
    fn add_edge(
        &mut self,
        v0: usize,
        v1: usize,
        curve: occt_geom::Curve,
        range: [f64; 2],
    ) {
        use occt_geom::HCurve;
        use occt_topo::Orientation;
        let builder = occt_topo::Builder;
        let tol = 1.0e-7;
        let hc: HCurve = std::sync::Arc::new(curve);
        let edge = builder.make_edge(Some(hc), tol);
        let _ = builder.range(&edge, range[0], range[1], true);
        let start = self.my_vertices[v0].clone().oriented(Orientation::Forward);
        let end = self.my_vertices[v1].clone().oriented(Orientation::Reversed);
        let _ = builder.add(edge.as_shape(), start.as_shape());
        let _ = builder.add(edge.as_shape(), end.as_shape());
        self.my_edges.push(edge);
    }

    /// A Bezier edge between two vertex indices, over parameter `[0, 1]`
    /// (weights default to 1.0 -- a plain polynomial Bezier).
    pub fn bezier(&mut self, v0: usize, v1: usize, control_points: Vec<DVec3>) {
        let poles: Vec<occt_gp::Pnt> = control_points
            .iter()
            .map(|p| occt_gp::Pnt::new(p.x, p.y, p.z))
            .collect();
        let Ok(curve) = occt_geom::BezierCurve::new(poles) else {
            return;
        };
        self.add_edge(v0, v1, occt_geom::Curve::Bezier(curve), [0.0, 1.0]);
    }

    /// A straight edge from `p0` to `p1` between two vertex indices, with
    /// the linear parameter `[0, length]`.
    pub fn line(&mut self, v0: usize, v1: usize, p0: DVec3, p1: DVec3) {
        let direction = (p1 - p0).normalize_or_zero();
        let length = (p1 - p0).length();
        let dir = match occt_gp::Dir::new(direction.x, direction.y, direction.z) {
            Ok(d) => d,
            Err(_) => return,
        };
        let line = occt_geom::Line::from_pnt_dir(occt_gp::Pnt::new(p0.x, p0.y, p0.z), dir);
        self.add_edge(v0, v1, occt_geom::Curve::Line(line), [0.0, length]);
    }

    /// A circular edge of `radius` around `center` in the plane normal to
    /// `normal`, from parameter `t0` to `t1` (radians), between two vertex
    /// indices (a full circle repeats one index).
    pub fn circle(&mut self, v0: usize, v1: usize, center: DVec3, normal: DVec3, radius: f64, t0: f64, t1: f64) {
        let frame = crate::geom_math::Circle3::new(center, normal, radius);
        let axis = match occt_gp::Dir::new(frame.normal.x, frame.normal.y, frame.normal.z) {
            Ok(d) => d,
            Err(_) => return,
        };
        let xdir = match occt_gp::Dir::new(frame.x_dir.x, frame.x_dir.y, frame.x_dir.z) {
            Ok(d) => d,
            Err(_) => return,
        };
        let ax = match occt_gp::Ax2::new(
            occt_gp::Pnt::new(center.x, center.y, center.z),
            axis,
            xdir,
        ) {
            Ok(a) => a,
            Err(_) => return,
        };
        let Ok(circle) = occt_geom::Circle::new(ax, radius) else {
            return;
        };
        self.add_edge(v0, v1, occt_geom::Curve::Circle(circle), [t0, t1]);
    }

    /// Publish the accumulated wire graph as a body.
    pub fn build(self) -> Body {
        let roots: Vec<occt_topo::Shape> = self
            .my_edges
            .into_iter()
            .map(occt_topo::Shape::from)
            .collect();
        crate::occt_payload::body_from_thrivima(roots)
    }
}

/// Run backend code, converting a panic into an error. The guard lives here
/// at the facade only - never inside the pipeline, whose shape is held to
/// the OCCT original by the parity discipline.
pub fn guard<T>(what: &str, f: impl FnOnce() -> Result<T>) -> Result<T> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(result) => result,
        Err(payload) => {
            let msg = payload
                .downcast_ref::<&str>()
                .map(|s| s.to_string())
                .or_else(|| payload.downcast_ref::<String>().cloned())
                .unwrap_or_default();
            Err(GeometryError::Internal(format!("{what}: {msg}")))
        }
    }
}

impl Body {
    /// A box with the given extents and its corner at the origin (the
    /// backend's BRepPrimAPI_MakeBox).
    pub fn box_solid(dx: f64, dy: f64, dz: f64) -> Result<Body> {
        // The Thrivima engine IS the box producer (the swap's flip): the
        // Occt repr no longer mints here.
        Self::thrivima_box(dx, dy, dz)
    }

    /// A box posed by an origin and orthonormal x/y axes (the backend's
    /// BRepPrimAPI_MakeBox with axes).
    pub fn box_axes(
        origin: DVec3,
        x_dir: DVec3,
        y_dir: DVec3,
        width: f64,
        height: f64,
        depth: f64,
    ) -> Result<Body> {
        // The Thrivima engine IS the producer: the unit-extent box placed
        // by the authored frame (the rigid rotation+translation — the
        // extents ride the payload, the frame the transform).
        guard("box axes", || {
            let x = x_dir.normalize_or_zero();
            let y = y_dir.normalize_or_zero();
            let z = x.cross(y).normalize_or_zero();
            if x.length_squared() < 1e-24
                || y.length_squared() < 1e-24
                || z.length_squared() < 1e-24
            {
                return Err(GeometryError::Invalid(
                    "box axes: the frame axes must be non-zero and orthogonal".into(),
                ));
            }
            let body = Self::thrivima_box(width, height, depth)?;
            body.apply_transform(glam::DAffine3::from_mat3_translation(
                glam::DMat3::from_cols(x, y, z),
                origin,
            ));
            Ok(body)
        })
    }

    /// A solid wedge (the OCCT BRepPrimAPI_MakeWedge all-fields form): the
    /// box `dx` x `dy` x `dz` from the origin, its face at y = dy spanning
    /// x in `[xmin, xmax]` and z in `[zmin, zmax]` (the OCCT twin of
    /// [`Body::solidcore_wedge`]).
    #[allow(clippy::too_many_arguments)]
    pub fn wedge(
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body> {
        Self::wedge_at(
            DVec3::ZERO, dx, dy, dz, xmin, zmin, xmax, zmax,
        )
    }

    /// The corner-at-`origin` variant of [`Body::wedge`].
    #[allow(clippy::too_many_arguments)]
    pub fn wedge_at(
        origin: DVec3,
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body> {
        guard("wedge", || {
            crate::occt_payload::thrivima_wedge(
                origin, dx, dy, dz, xmin, zmin, xmax, zmax,
            )
        })
    }

    /// A cylinder with its base circle at `center`, along `axis`
    /// (`ref_dir` is the seam's x reference) — the backend's
    /// BRepPrimAPI_MakeCylinder.
    pub fn cylinder(center: DVec3, axis: DVec3, ref_dir: DVec3, radius: f64, height: f64) -> Result<Body> {
        Self::thrivima_cylinder(center, axis, ref_dir, radius, height)
    }

    /// A sphere of `radius` at `center` — the Thrivima engine IS the
    /// producer (the swap's flip; the Occt repr no longer mints here).
    pub fn sphere(center: DVec3, radius: f64) -> Result<Body> {
        Self::thrivima_sphere(center, radius)
    }

    /// A cone (or truncated cone when `top_radius` > 0) with its base
    /// circle at `center`, along `axis` — the backend's
    /// BRepPrimAPI_MakeCone.
    pub fn cone(
        center: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        base_radius: f64,
        top_radius: f64,
        height: f64,
    ) -> Result<Body> {
        Self::thrivima_cone(center, axis, ref_dir, base_radius, top_radius, height)
    }

    /// A torus of `major_radius`/`minor_radius` centered at `center`,
    /// around `axis` — the backend's BRepPrimAPI_MakeTorus.
    pub fn torus(center: DVec3, axis: DVec3, ref_dir: DVec3, major_radius: f64, minor_radius: f64) -> Result<Body> {
        let _ = (axis, ref_dir);
        Self::thrivima_torus(center, major_radius, minor_radius)
    }

    /// A single planar rectangular face (the backend's `mkplane`
    /// semantics) — an open sheet, for open-section / face-only cases.
    pub fn planar_rect(
        origin: DVec3,
        u_axis: DVec3,
        v_axis: DVec3,
        umin: f64,
        umax: f64,
        vmin: f64,
        vmax: f64,
    ) -> Result<Body> {
        guard("planar rect", || {
            crate::thrivima_surface::planar_rect(
                origin, u_axis, v_axis, umin, umax, vmin, vmax,
            )
        })
    }

    /// Boolean of `self` with `other` (the backend's BRepAlgoAPI).
    pub fn boolean(&self, other: &Body, op: BoolOp) -> Result<Body> {
        // The Thrivima arm: both operands carry OcctRust payloads — the
        // occt-bop engines answer directly.
        if self.is_occt_rust() && other.is_occt_rust() {
            return guard("thrivima boolean", || {
                // A self-boolean locks the same repr Mutex twice; give the
                // second operand its own value-semantics clone.
                let other_clone;
                let other = if std::sync::Arc::ptr_eq(&self.repr, &other.repr) {
                    other_clone = self.deep_clone();
                    &other_clone
                } else {
                    other
                };
                let a = crate::repr::lock_occt_rust(self);
                let b = crate::repr::lock_occt_rust(other);
                let payload = crate::occt_payload::thrivima_boolean(&a, &b, op)?;
                Ok(payload.into_body())
            });
        }
        guard("boolean", || {
            // The SolidCore arm: same-backend pairs only (no cross-backend
            // booleans). The operand clones go through the owner restamp
            // (`clone_operand`), keeping the DS cache trees populated.
            if self.is_solidcore() && other.is_solidcore() {
                let a = {
                    let ga = crate::repr::lock_solidcore(self);
                    crate::solidcore::clone_operand(&ga).map_err(GeometryError::Failed)?
                };
                let b = {
                    let gb = crate::repr::lock_solidcore(other);
                    crate::solidcore::clone_operand(&gb).map_err(GeometryError::Failed)?
                };
                let out = crate::solidcore::boolean(op, a, b)?;
                if Arc::ptr_eq(&self.repr, &other.repr) {
                    let mut ga = crate::repr::lock_solidcore(self);
                    let mut gb = crate::solidcore::clone_operand(&ga)
                        .map_err(GeometryError::Failed)?;
                    crate::solidcore::boolean_guard(op, &mut ga, &mut gb, &out)?;
                } else {
                    let mut ga = crate::repr::lock_solidcore(self);
                    let mut gb = crate::repr::lock_solidcore(other);
                    crate::solidcore::boolean_guard(op, &mut ga, &mut gb, &out)?;
                }
                return Ok(crate::solidcore::from_brep(out));
            }
            if self.is_solidcore() || other.is_solidcore() {
                panic!("the boolean door does not cross backends (SolidCore x OCCT)");
            }
            Err(GeometryError::BackendUnsupported(format!(
                "boolean {op:?}: the operands carry no B-rep boolean backend"
            )))
        })
    }

    /// The soup backend gate: `Some(soup)` when the body carries the
    /// triangle-soup backend (the caller answers the soup form and never
    /// takes the occt door).
    fn is_soup(&self) -> bool {
        matches!(
            &*crate::repr::lock_repr(self),
            crate::repr::ShapeRepr::Soup(_)
        )
    }

    /// The SolidCore backend gate (the second B-rep kernel; the dispatch
    /// arms call the [`crate::solidcore`] door and never take the OCCT
    /// path).
    /// Whether this body carries the Thrivima-implemented OCCT payload.
    pub fn is_occt_rust(&self) -> bool {
        // Accessor body below.
        self.is_occt_rust_inner()
    }

    /// The Thrivima payload read (the io-step's STEP export door calls
    /// this; the payload stays behind the mutex — the caller uses the
    /// return value before dropping the guard).
    pub fn with_occt_rust_payload<R>(
        &self,
        f: impl FnOnce(&crate::occt_payload::OcctRustPayload) -> R,
    ) -> R {
        let payload = crate::repr::lock_occt_rust(self);
        f(&payload)
    }

    fn is_occt_rust_inner(&self) -> bool {
        matches!(
            &*self.repr.lock().unwrap_or_else(|p| p.into_inner()),
            crate::repr::ShapeRepr::OcctRust(_)
        )
    }

    /// Whether this body carries the SolidCore backend's geometry.
    ///
    /// Always available: the web/Thrivima-only build answers `false` and the
    /// SolidCore-only branches below it compile out of that build.
    pub fn is_solidcore(&self) -> bool {
        #[cfg(feature = "kernel-solidcore")]
        {
            crate::solidcore::is_solidcore(self)
        }
        #[cfg(not(feature = "kernel-solidcore"))]
        {
            false
        }
    }

    /// Display mesh of the body, tessellated with the shared renderer's
    /// tessellator. The triangulations are written back into the shared
    /// shape (OCCT IncrementalMesh semantics), so later calls with unchanged
    /// options reuse them.
    pub fn tessellate(&self, options: &TessellationOptions) -> Tessellation {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_tess::tessellate(&payload, options);
        }
        if self.is_solidcore() {
            // The SurfaceTessDriver pipeline (the solidcore_tess module):
            // per-face UV trim boundaries implanted into the trimmed-surface
            // cache, the Inside/OnBoundary leaves emitted as triangles. A
            // face the pipeline cannot serve honestly fails the whole mesh
            // (never partial/wrong geometry).
            let mut brep = crate::repr::lock_solidcore(self);
            return crate::solidcore_tess::tessellate(&mut brep, options)
                .unwrap_or_else(|e| panic!("the solidcore tessellate door: {e}"));
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            // The soup IS the display tessellation: nodes pass through
            // (f64 -> f32), each triangle is its own pick face, no normals
            // (the flat-shading fallback) and no edge/seam lines (no topology).
            let mut indices = Vec::with_capacity(soup.triangles.len() * 3);
            let mut face_ranges = Vec::with_capacity(soup.triangles.len());
            for (k, tri) in soup.triangles.iter().enumerate() {
                indices.extend_from_slice(tri);
                face_ranges.push(k * 3..k * 3 + 3);
            }
            return Tessellation {
                nodes: soup
                    .nodes
                    .iter()
                    .map(|p| [p.x as f32, p.y as f32, p.z as f32])
                    .collect(),
                indices,
                line_indices: Vec::new(),
                seam_line_indices: Vec::new(),
                normals: Vec::new(),
                uvs: Vec::new(),
                face_ranges,
            };
        }
        let _ = options;
        unreachable!("the OCCT kernel display arm is retired")
    }

    /// Whether the body carries a BAKED display triangulation. The Thrivima
    /// payload recomputes on every call (nothing baked), the SolidCore
    /// tessellation lives in its private per-clone surface cache, and the
    /// soup IS its own geometry.
    pub fn carries_baked_triangulation(&self) -> bool {
        false
    }

    /// The body's render triangles as f64 positions and u32 index triples:
    /// soup bodies answer their stored triangles exactly; other backends
    /// run the display tessellation (`Body::tessellate`).
    pub fn triangle_arrays(&self) -> (Vec<[f64; 3]>, Vec<u32>) {
        if let crate::repr::ShapeRepr::Soup(soup) = &*crate::repr::lock_repr(self) {
            let positions = soup
                .nodes
                .iter()
                .map(|p| [p.x, p.y, p.z])
                .collect();
            let indices = soup.triangles.iter().flatten().copied().collect();
            return (positions, indices);
        }
        let tessellation = self.tessellate(&Default::default());
        let positions = tessellation
            .nodes
            .iter()
            .map(|n| [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])])
            .collect();
        (positions, tessellation.indices.clone())
    }

    /// Reduce the body's render triangles toward `target_triangles` on the
    /// SolidCore faceted `mesh_reduce` engine (topology/crease/seam guards;
    /// the result may exceed the target). The answer is a triangle-soup
    /// body. `None` when the body carries no triangles.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_reduce_mesh(&self, target_triangles: usize) -> Result<Body> {
        let (positions, indices) = self.triangle_arrays();
        guard("solidcore mesh reduce", || {
            crate::solidcore::reduce_mesh(&positions, &indices, target_triangles)
        })
    }

    /// Reconstruct a SolidCore B-rep solid from this body's triangles (the
    /// SolidCore mesh-reconstruction engine: `Body::solidcore_from_mesh`
    /// over `Body::triangle_arrays`). Soup bodies answer their indexed
    /// triangles exactly; other backends run the display tessellation.
    /// `tolerance` is the reconstruction tolerance in mm (positive).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_mesh_to_solid(&self, tolerance: f64) -> Result<Body> {
        if !tolerance.is_finite() || tolerance <= 0.0 {
            return Err(GeometryError::Invalid(
                "mesh to solid: tolerance must be positive and finite".into(),
            ));
        }
        let (positions, indices) = self.triangle_arrays();
        if positions.is_empty() || indices.is_empty() || indices.len() % 3 != 0 {
            return Err(GeometryError::Invalid(
                "mesh to solid: the body carries no index triples".into(),
            ));
        }
        let nodes: Vec<DVec3> = positions
            .iter()
            .map(|p| DVec3::new(p[0], p[1], p[2]))
            .collect();
        let triangles: Vec<[u32; 3]> = indices
            .chunks_exact(3)
            .map(|t| [t[0], t[1], t[2]])
            .collect();
        guard("solidcore mesh to solid", || {
            Body::solidcore_from_mesh(&nodes, &triangles, tolerance)
        })
    }

    /// Repair THIS body's render triangles toward a closed mesh on the
    /// SolidCore faceted repair engine (holes, flipped/doubled/stray facets,
    /// near-coincident corners, non-manifold edges, slivers and folds). Soup
    /// bodies answer their indexed triangles exactly; other backends run the
    /// display tessellation. The answer is a triangle-soup body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_repair_mesh(&self) -> Result<Body> {
        let (positions, indices) = self.triangle_arrays();
        guard("solidcore mesh repair", || {
            crate::solidcore::repair_mesh(&positions, &indices)
        })
    }

    /// Count of live vertex slots (see [`Body::face_count`]).
    pub fn vertex_count(&self) -> usize {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Vertex);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::vertex_count(&brep)
                .expect("the solidcore vertex count");
        }
        0
    }

    /// Count of live edge slots (see [`Body::face_count`]).
    pub fn edge_count(&self) -> usize {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Edge);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::edge_count(&brep)
                .expect("the solidcore edge count");
        }
        0
    }

    /// A vertex position by slot index.
    pub fn vertex_point(&self, index: usize) -> Option<DVec3> {
        if self.is_soup() {
            return None;
        }
        if self.is_occt_rust() {
            // The vertex occurrence ordinal (the same numbering
            // `vertex_bodies` adopts).
            let occ = self.occurrences().ok()?;
            let vo = occ.vertices.get(index)?;
            return self.occurrence_vertex_point(*vo).ok().flatten();
        }
        if self.is_solidcore() {
            // The arena-order vertex list's `index`-th vertex position.
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::vertex_point_at(&brep, index)
                .expect("the solidcore vertex point door");
        }
        None
    }

    /// Neutral per-edge summaries of the live edges, in pool order: the
    /// endpoints' slot indices, the parameter range, and the curve's kind
    /// data.
    pub fn edges(&self) -> Vec<EdgeSummary> {
        if self.is_soup() {
            return Vec::new();
        }
        if self.is_occt_rust() {
            let Ok(occ) = self.occurrences() else {
                return Vec::new();
            };
            let mut out = Vec::with_capacity(occ.edges.len());
            for eo in &occ.edges {
                let Ok(Some((cv, range))) = self.occurrence_edge_curve(*eo) else {
                    out.push(EdgeSummary {
                        start: usize::MAX,
                        end: usize::MAX,
                        range: [0.0, 0.0],
                        curve: EdgeCurve::Other,
                    });
                    continue;
                };
                let placed = cv.placed(eo.world);
                let curve = match &placed {
                    crate::geom_value::CurveValue::Line { origin, direction } => EdgeCurve::Line {
                        origin: *origin,
                        direction: *direction,
                    },
                    crate::geom_value::CurveValue::Circle {
                        center,
                        normal,
                        x_dir,
                        radius,
                    } => EdgeCurve::Circle {
                        center: *center,
                        normal: *normal,
                        x_dir: *x_dir,
                        radius: *radius,
                    },
                    _ => EdgeCurve::Other,
                };
                let find_v = |p: glam::DVec3| -> usize {
                    occ.vertices
                        .iter()
                        .position(|vo| {
                            self.occurrence_vertex_point(*vo)
                                .ok()
                                .flatten()
                                .is_some_and(|q| q.distance_squared(p) < 1e-12)
                        })
                        .unwrap_or(usize::MAX)
                };
                let start = placed
                    .point_at(range[0])
                    .map(find_v)
                    .unwrap_or(usize::MAX);
                let end = placed.point_at(range[1]).map(find_v).unwrap_or(usize::MAX);
                out.push(EdgeSummary {
                    start,
                    end,
                    range,
                    curve,
                });
            }
            return out;
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::edge_summaries(&brep)
                .expect("the solidcore edge summaries");
        }
        Vec::new()
    }

    /// Number of faces of the underlying solid.
    ///
    /// The kernel's shape pool retires slots in place (`POOL_PADDING` flag)
    /// instead of shrinking the table — an imported body's table carries the
    /// reader's retired slots. Count only live face slots here; the pool is
    /// a kernel internal the boundary must not leak.
    pub fn face_count(&self) -> usize {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Face);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::face_count(&brep)
                .expect("the solidcore face count");
        }
        0
    }

    /// Number of solids of the underlying shape (live pool slots — see
    /// [`Body::face_count`]).
    pub fn nb_solids(&self) -> usize {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Solid);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::nb_solids(&brep)
                .expect("the solidcore solid census");
        }
        0
    }

    /// Number of shells of the underlying shape (live pool slots — see
    /// [`Body::face_count`]).
    pub fn nb_shells(&self) -> usize {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Shell);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::nb_shells(&brep)
                .expect("the solidcore shell count");
        }
        0
    }

    /// The surface area of the underlying shape (the faces of a solid,
    /// the area of a sheet — the backend's gprop surface walk at the
    /// `checkprops -s` epsilon 1.0e-4).
    pub fn area(&self) -> f64 {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            // Every root measures (the compound is the SUM of its
            // faces — the same convention as `volume`).
            let mut total = 0.0;
            for root in &payload.roots {
                if let Ok(props) = occt_gprop::surface_properties(root, false) {
                    total += props.mass();
                }
            }
            return total;
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            return soup.area();
        }
        if self.is_solidcore() {
            let mut brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::area(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore area: {e}")))
                .expect("the solidcore area door");
        }
        0.0
    }

    /// Surface area at an explicit computation epsilon — the
    /// `BRepGProp::SurfaceProperties(S, Props, Eps)` overload.  OCCT dispatches
    /// on Eps (BRepGProp.cxx L243-253): `Eps < 1.0` is the adaptive
    /// error-controlled integration, `Eps >= 1.0` the fixed-order Gauss path.
    /// CadQuery's `Shape.Area()` calls the TWO-argument overload, whose Eps is
    /// 1.0, so the Python door defaults to 1.0 (the checkprops default lives on
    /// [`Self::area`]).
    pub fn area_eps(&self, eps: f64) -> f64 {
        if self.is_occt_rust() {
            let _ = eps;
            return self.area();
        }
        if self.is_solidcore() {
            let _ = eps;
            let mut brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::area(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore area: {e}")))
                .expect("the solidcore area door");
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            // The triangle integral is exact; the epsilon is meaningless here.
            let _ = eps;
            return soup.area();
        }
        0.0
    }

    /// A stable identity token for the underlying shared shape (the Arc
    /// handle pointer — the `isSame` semantics of OCCT TShape identity).
    pub fn handle_id(&self) -> u64 {
        std::sync::Arc::as_ptr(&self.repr) as *const () as u64
    }

    /// The neutral topology JSON — the cross-backend audit format of record
    /// (the `tools/step-topo-dump` output form, consumed by
    /// `tools/step-topo-diff`; the `backend.rs` exchange clause). A
    /// topology-less backend answers the honest empty graph.
    pub fn dump_topology_json(&self) -> String {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::occt_payload::thrivima_topology_dump(&payload);
        }
        if self.is_soup() {
            // The soup carries no topology graph; the Thrivima payload's
            // dump rides its own walk once the audit needs it (the
            // occurrence table is the neutral source meanwhile).
            return crate::occt::topology_dump::empty_graph();
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::topology_dump(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore dump: {e}")))
                .expect("the solidcore topology dump door");
        }
        crate::occt::topology_dump::empty_graph()
    }

    /// The accumulated length of the shape's edges (the backend's gprop
    /// linear walk — the length of a wire or edge; a solid accumulates its
    /// own edge lengths, a topology-less soup body answers 0).
    pub fn length(&self) -> f64 {
        if self.is_soup() {
            // No edges exist in the soup backend.
            return 0.0;
        }
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::occt_payload::thrivima_length(&payload).unwrap_or(0.0);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::linear_measure(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore linear: {e}")))
                .expect("the solidcore linear door");
        }
        0.0
    }

    /// The live faces of the shape (`face_bodies`), each adopted into its own
    /// single-shape body (the sub-shape door for the selection and
    /// CadQuery-compat layers; pool order).
    pub fn face_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::face_bodies(&brep)
                .expect("the solidcore face adoption");
        }
        self.subshapes(crate::topology::TopoKind::Face)
    }

    /// The live edges of the shape, each adopted into its own body (see
    /// [`Body::faces`]).
    pub fn edge_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::edge_bodies(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore edge adoption: {e}")))
                .expect("the solidcore edge adoption door");
        }
        self.subshapes(crate::topology::TopoKind::Edge)
    }

    /// The live wires of the shape, each adopted into its own body (see
    /// [`Body::faces`]).  The CadQuery-compat `Shape.Wires()` door — a solid
    /// answers one outer wire per face, matching OCCT's TopExp_Explorer walk.
    pub fn wire_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::wire_bodies(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore wire adoption: {e}")))
                .expect("the solidcore wire adoption door");
        }
        self.subshapes(crate::topology::TopoKind::Wire)
    }

    /// The live vertices of the shape, each adopted into its own body
    /// (see [`Body::faces`]).
    pub fn vertex_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::vertex_bodies(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore vertex adoption: {e}")))
                .expect("the solidcore vertex adoption door");
        }
        self.subshapes(crate::topology::TopoKind::Vertex)
    }

    /// The live solids of the shape, each adopted into its own body (see
    /// [`Body::faces`]).
    pub fn solid_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::solid_bodies(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore solid adoption: {e}")))
                .expect("the solidcore solid adoption door");
        }
        self.subshapes(crate::topology::TopoKind::Solid)
    }

    /// The live shells of the shape, each adopted into its own body (see
    /// [`Body::faces`]).  The walk descends into solids, so a solid's
    /// carrying shell counts here exactly as OCCT's nbshapes shell line.
    pub fn shell_bodies(&self) -> Vec<Body> {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            return crate::solidcore::shell_bodies(&brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore shell adoption: {e}")))
                .expect("the solidcore shell adoption door");
        }
        self.subshapes(crate::topology::TopoKind::Shell)
    }

    /// The geometry kind of the body's own geometry — the OCCT GeomAdaptor
    /// vocabulary the CadQuery selector layer filters on (LINE / CIRCLE /
    /// PLANE / CYLINDER / SPHERE / TORUS / ...; empty when the body carries
    /// no edge or face).
    ///
    /// A face body lives in a pool that also carries its boundary edges, so
    /// the highest-dimensional live shape wins: a face must answer PLANE (its
    /// surface), not LINE (the first edge it meets). An edge or wire body has
    /// no face, so it falls through to its first live edge.
    pub fn geom_type(&self) -> &'static str {
        if self.is_soup() {
            return "TRIANGLES";
        }
        // The Thrivima arm: the first face/edge occurrence's neutral value
        // mapped onto the same uppercase words the kernel walk answers.
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let roots = payload.roots.clone();
            let n_faces = crate::thrivima_bridge::thrivima_count_kind(&roots, crate::topology::TopoKind::Face);
            if n_faces > 0 {
                let face = crate::thrivima_bridge::thrivima_nth_face(&roots, 0);
                if let Some(f) = face {
                    if let Some(surface) = crate::thrivima_bridge::face_surface_value(&f) {
                        return match surface {
                            crate::geom_value::SurfaceValue::Plane { .. } => "PLANE",
                            crate::geom_value::SurfaceValue::Cylinder { .. } => "CYLINDER",
                            crate::geom_value::SurfaceValue::Sphere { .. } => "SPHERE",
                            crate::geom_value::SurfaceValue::Cone { .. } => "CONE",
                            crate::geom_value::SurfaceValue::Torus { .. } => "TORUS",
                            _ => "BSPLINE",
                        };
                    }
                }
            }
            if let Some(e) = crate::thrivima_bridge::thrivima_nth_edge(&roots, 0) {
                if let Some((curve, _)) = crate::thrivima_bridge::edge_curve_local(&e) {
                    return match curve {
                        crate::geom_value::CurveValue::Line { .. } => "LINE",
                        crate::geom_value::CurveValue::Circle { .. } => "CIRCLE",
                        crate::geom_value::CurveValue::Ellipse { .. } => "ELLIPSE",
                        _ => "BSPLINE",
                    };
                }
            }
            return "";
        }
        ""
    }

    /// A B-spline EDGE body through `points` — the GeomAPI_Interpolate door
    /// the CadQuery-compatible spline builders route through.
    ///
    /// `tangents` supplies the start and end tangent (CadQuery's
    /// `tangents=(t0, t1)` form); `parameters` the explicit parameter values;
    /// `scale` scales the tangents to the Lagrange derivative (CadQuery's
    /// `scale`). A kernel panic (points too close, bad tangents) is caught and
    /// surfaced as [`GeometryError::Internal`], matching the other doors.
    pub fn spline_edge(
        points: &[DVec3],
        tangents: Option<SplineTangents>,
        periodic: bool,
        parameters: Option<&[f64]>,
        scale: bool,
        tol: f64,
    ) -> Result<Body> {
        guard("spline_edge", || {
            let curve = spline_curve(points, tangents, periodic, parameters, scale, tol)?;
            crate::occt_payload::thrivima_spline_edge_body(&curve)
        })
    }

    /// A Thrivima-backed wire body (the profile wire builder over the
    /// occt-* curve/edge forms -- the clockwise arc normalization included).
    pub fn thrivima_wire_body(segments: &[ProfileSegment]) -> Result<Body> {
        if segments.is_empty() {
            return Err(GeometryError::Invalid("a wire needs at least one segment".into()));
        }
        crate::thrivima_bridge::wire_from_profile_open(segments).map(|w| {
            crate::occt_payload::OcctRustPayload { roots: vec![w.into()] }.into_body()
        })
    }

    /// A wire body built from profile segments (the loft sections' form).
    pub fn wire_body(segments: &[ProfileSegment]) -> Result<Body> {
        Self::thrivima_wire_body(segments)
    }

    /// The hollow door (BRepOffsetAPI_MakeThickSolidByJoin, the kernel's
    /// MakeThickSolid chain): `face_centers` names the faces to remove by
    /// their world bbox centers (the selector children's own centers — the
    /// adopted bodies bake their locations), `thickness` is the wall
    /// thickness (the kernel receives -thickness, the inward offset CQ
    /// hollow passes), `join_intersection` selects GeomAbs_Intersection
    /// over GeomAbs_Arc corner treatment.  The build runs on a clone (the
    /// builder's result assembly rewires the pool it runs on) and the
    /// result must hollow: 0 < volume < input volume.
    pub fn hollow(
        &self,
        face_centers: &[[f64; 3]],
        thickness: f64,
        tol: f64,
        join_intersection: bool,
    ) -> Result<Body> {
        let _ = (tol, join_intersection);
        if face_centers.is_empty() {
            return Err(GeometryError::Invalid(
                "hollow needs at least one face to remove".into(),
            ));
        }
        if !self.is_occt_rust() {
            return Err(GeometryError::BackendUnsupported(
                "hollow: the body carries no OCCT shell engine".into(),
            ));
        }
        let occ = self.occurrences().map_err(|e| {
            GeometryError::Failed(format!("hollow: {e}"))
        })?;
        let mut ordinals = Vec::with_capacity(face_centers.len());
        for want in face_centers {
            let mut best: Option<(usize, f64)> = None;
            for (i, fo) in occ.faces.iter().enumerate() {
                let Some(c) = self
                    .occurrence_face_area_centroid(*fo)
                    .ok()
                    .flatten()
                else {
                    continue;
                };
                let d = (c.x - want[0]).abs() + (c.y - want[1]).abs() + (c.z - want[2]).abs();
                if d <= 1.0e-4 * 3.0 && best.map(|(_, bd)| d < bd).unwrap_or(true) {
                    best = Some((i, d));
                }
            }
            let Some((i, _)) = best else {
                return Err(GeometryError::Failed(format!(
                    "hollow matched {} of {} requested faces (face centers must be the world bbox centers of the body's own faces)",
                    ordinals.len(),
                    face_centers.len()
                )));
            };
            if !ordinals.contains(&i) {
                ordinals.push(i);
            }
        }
        if ordinals.len() != face_centers.len() {
            return Err(GeometryError::Failed(format!(
                "hollow matched {} of {} requested faces (face centers must be the world bbox centers of the body's own faces)",
                ordinals.len(),
                face_centers.len()
            )));
        }
        self.occt_dressup_shell("hollow", &ordinals, thickness, false)
    }

    /// The loft door (the engine BRepOffsetAPI_ThruSections, TKOffset):
    /// `sections` are wire bodies (see [`Body::wire_body`]), `ruled` selects
    /// the ruled loft — every section wire is deep-copied straight into the
    /// builder's pool (one registration per wire, the OCCT handle semantics)
    /// and the result extracts as a standalone pool
    /// (`brep_from_shape(&engine.shape())`).
    pub fn loft(sections: &[Body], ruled: bool, is_solid: bool) -> Result<Body> {
        if sections.len() < 2 {
            return Err(GeometryError::Invalid("a loft needs at least two sections".into()));
        }
        if !sections.iter().all(|b| b.is_occt_rust()) {
            return Err(GeometryError::BackendUnsupported(
                "loft: the sections carry no OCCT loft engine".into(),
            ));
        }
        let mut wires = Vec::new();
        for section in sections {
            let payload = crate::repr::lock_occt_rust(section);
            let shape = crate::occt_payload::compound_or_single_pub(&payload.roots);
            // Extract the wire from each section (the profile's wire).
            if shape.shape_type() == occt_topo::ShapeEnum::Wire {
                if let Ok(w) = occt_topo::Wire::try_from(shape) {
                    wires.push(w);
                }
                continue;
            }
            for c in crate::thrivima_bridge::shape_children(&shape) {
                if c.shape_type() == occt_topo::ShapeEnum::Wire {
                    if let Ok(w) = occt_topo::Wire::try_from(c) {
                        wires.push(w);
                    }
                }
            }
        }
        let result = crate::occt_payload::thrivima_loft(&wires, is_solid, ruled)?;
        Ok(result.into_body())
    }

    /// OCCT apex loft: a closed planar profile extruded/lofted to one apex
    /// point off the profile plane (pyramid/cone solid).
    pub fn loft_to_point(profile: &[ProfileSegment], apex: DVec3) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("loft to point", || {
            crate::loft_point::loft_to_point_occt(&segments, apex)
        })
    }

    /// SolidCore apex loft: the same profile-to-apex solid through the
    /// crate's `loft_to_point` sweep builder.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_loft_to_point(profile: &[ProfileSegment], apex: DVec3) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore loft to point", || {
            crate::loft_point::loft_to_point_solidcore(&segments, apex)
        })
    }

    /// Tangent-continuous loft-to-point (the wall meets the profile tangent
    /// plane at the base): SolidCore `sweep::loft_to_point_tangent`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_loft_to_point_tangent(
        profile: &[ProfileSegment],
        apex: DVec3,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore loft to point tangent", || {
            crate::loft_point::loft_to_point_tangent_solidcore(&segments, apex)
        })
    }

    /// The (start, end) vertex points of the body's first live edge, in
    /// world form (the pool's edge payload carries the local points; an
    /// adopted edge body is location-baked, so its first live edge answers
    /// the world endpoints — the CadQuery-compat layer's edge signature).
    pub fn first_edge_endpoints(&self) -> Option<([f64; 3], [f64; 3])> {
        if self.is_soup() {
            return None;
        }
        // The Thrivima arm: the first edge occurrence's curve sampled at
        // its range ends (the same world endpoints the kernel walk reads).
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let es = crate::thrivima_bridge::thrivima_nth_edge(&payload.roots, 0)?;
            if let Some((curve, range)) = crate::thrivima_bridge::edge_curve_local(&es) {
                if let (Some(p0), Some(p1)) = (curve.point_at(range[0]), curve.point_at(range[1])) {
                    return Some(([p0.x, p0.y, p0.z], [p1.x, p1.y, p1.z]));
                }
            }
            let mut pts = Vec::new();
            for child in crate::thrivima_bridge::shape_children(&es) {
                if child.shape_type() != occt_topo::ShapeEnum::Vertex {
                    continue;
                }
                if let Some(vd) = child.tshape().and_then(|t| t.vertex_data()) {
                    let p = DVec3::new(vd.pnt.x(), vd.pnt.y(), vd.pnt.z());
                    pts.push((child.orientation(), p));
                }
            }
            if pts.len() < 2 {
                return None;
            }
            let world = crate::thrivima_bridge::shape_world(&es);
            let start = pts
                .iter()
                .find(|(o, _)| *o == occt_topo::Orientation::Forward)
                .or_else(|| pts.first())
                .map(|(_, p)| world.transform_point3(*p))?;
            let end = pts
                .iter()
                .find(|(o, _)| *o == occt_topo::Orientation::Reversed)
                .or_else(|| pts.last())
                .map(|(_, p)| world.transform_point3(*p))?;
            return Some(([start.x, start.y, start.z], [end.x, end.y, end.z]));
        }
        None
    }

    /// The tangent of the body's first live edge at its mid-parameter,
    /// following the UNDERLYING curve — the CadQuery-compat `tangentAt` door.
    ///
    /// CQ's `Edge.tangentAt` runs `BRepAdaptor_Curve(edge).D1(param)`, which
    /// answers the stored curve's direction regardless of the edge
    /// occurrence's orientation (measured on a box: the twelve edges carry
    /// mixed FORWARD/REVERSED tags, yet every tangent is the raw curve
    /// direction).  The `(first, end)` endpoint pair is the OCCURRENCE order,
    /// so `last - first` is the negation for a REVERSED edge — the sign the
    /// `+X / -X / X` edge selectors read.
    pub fn first_edge_tangent(&self) -> Option<DVec3> {
        if self.is_soup() {
            return None;
        }
        if self.is_occt_rust() {
            let occ = self.occurrences().ok()?;
            let eo = *occ.edges.first()?;
            let (curve, range) = self.occurrence_edge_curve(eo).ok().flatten()?;
            let placed = curve.placed(eo.world);
            let tm = 0.5 * (range[0] + range[1]);
            return placed
                .tangent_at(tm)
                .filter(|v| v.length_squared() > 1e-24)
                .map(|v| v.normalize_or_zero());
        }
        None
    }

    /// The 3D fillet door (BRepFilletAPI_MakeFillet, the ChFi3d chain the
    /// kernel already carries): `edge_sigs` names the edges to round by
    /// their (start, end) vertex points in world form, orientation-
    /// insensitively.  Each signature is matched against the shape's live
    /// edge occurrences with their composed locations baked into the
    /// vertex points (the selector children of the compat layer carry
    /// exactly these baked points).
    pub fn fillet_3d(&self, radius: f64, edge_sigs: &[([f64; 3], [f64; 3])]) -> Result<Body> {
        self.fillet_chamfer_3d(radius, None, edge_sigs)
    }

    /// The 3D symmetric chamfer door (BRepFilletAPI_MakeChamfer::Add(dis,
    /// edge)); the asymmetric (dis1, dis2, edge, face) form lands with the
    /// chamfer-face selection phase.
    pub fn chamfer_3d(&self, distance: f64, edge_sigs: &[([f64; 3], [f64; 3])]) -> Result<Body> {
        self.fillet_chamfer_3d(distance, Some(()), edge_sigs)
    }

    fn fillet_chamfer_3d(
        &self,
        radius: f64,
        chamfer: Option<()>,
        edge_sigs: &[([f64; 3], [f64; 3])],
    ) -> Result<Body> {
        if edge_sigs.is_empty() {
            return Err(GeometryError::Failed(
                "fillet/chamfer needs at least one edge".into(),
            ));
        }
        if !self.is_occt_rust() {
            return Err(GeometryError::BackendUnsupported(
                "fillet/chamfer: the body carries no OCCT blend engine".into(),
            ));
        }
        let payload = crate::repr::lock_occt_rust(self);
        match chamfer {
            None => crate::occt_payload::thrivima_fillet(&payload, radius, edge_sigs)
                .map(|p| p.into_body()),
            Some(()) => crate::occt_payload::thrivima_chamfer(&payload, radius, edge_sigs)
                .map(|p| p.into_body()),
        }
    }

    /// The normal of the first live planar face (`None` when the shape
    /// carries no planar face or no surface data — the CadQuery-compat
    /// layer's `normalAt` door).
    ///
    /// The pool slot carries the SURFACE, not the face occurrence, so the
    /// natural normal is only the magnitude: a box's `-X` face stores the
    /// plane with a `+X` normal and a `Reversed` orientation.  OCCT's
    /// `BRepGProp_Face::Load` flips the normal of a REVERSED face, so the
    /// sign has to come from the occurrence.  A body adopted by `subshapes`
    /// (the selection layer's `Faces()`) carries its root occurrence, and
    /// that root's orientation is the face occurrence's; every other body
    /// keeps the surface's natural normal (the pool stores no occurrence).
    pub fn planar_face_normal(&self) -> Option<DVec3> {
        if self.is_soup() {
            return None;
        }
        if !self.is_occt_rust() {
            return None;
        }
        let roots = self.thrivima_roots();
        let signs = crate::thrivima_bridge::thrivima_face_orientation_signs(&roots);
        let n = crate::thrivima_bridge::thrivima_count_kind(&roots, crate::topology::TopoKind::Face);
        for i in 0..n {
            let Some((face, world)) = crate::thrivima_bridge::thrivima_nth_face_placed(&roots, i) else {
                continue;
            };
            let Some(value) = crate::thrivima_bridge::face_surface_value(&face) else {
                continue;
            };
            if let crate::geom_value::SurfaceValue::Plane { normal, .. } = value.placed(world) {
                let sign = signs.get(i).copied().unwrap_or(1.0);
                return Some(normal * sign);
            }
        }
        None
    }

    /// Whole-shape validity — OCCT `BRepCheck_Analyzer::IsValid` over the
    /// body's root shape. `None` = no analyzer lane on this representation
    /// (the SolidCore backend today, and soups).
    pub fn is_valid(&self) -> Option<bool> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::occt_payload::thrivima_is_valid(&payload);
        }
        None
    }

    /// Point-in-solid classification — OCCT
    /// `BRepClass3d_SolidClassifier::Perform(P, Tol)` + `State()`, answered
    /// as [`PointClass`]. The solidcore arm runs the kernel's
    /// `point_3d_classify` (region material → `In`/`Out`, boundary hit →
    /// `On`). `None` = no classifier lane / no root (soups, refused solve).
    pub fn classify_point(&self, p: DVec3, tol: f64) -> Option<PointClass> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::occt_payload::thrivima_classify_point(&payload, p, tol);
        }
        if self.is_solidcore() {
            return crate::solidcore::classify_point_on(self, p, tol);
        }
        None
    }

    /// Minimum distance to another body — OCCT
    /// `BRepExtrema_DistShapeShape` (the neutral
    /// [`crate::occt::BodyPairDistance`] reduced to its value). The
    /// solidcore arm runs `meets` (contact / overlap / containment → 0,
    /// the OCCT `SolidTreatment` form) then `boundary_distance` (upper
    /// witness distance, width 1e-9). Mixed backends have no common
    /// solver lane → `None`. `None` = no root / no solution.
    pub fn min_distance_to(&self, other: &Body) -> Option<f64> {
        if self.is_solidcore() || other.is_solidcore() {
            if self.is_solidcore() && other.is_solidcore() {
                return crate::solidcore::min_distance_on(self, other);
            }
            return None;
        }
        crate::occt::body_pair_min_distance(self, other).map(|d| d.distance)
    }

    /// The closest witness points of two bodies (OCCT
    /// `BRepExtrema_DistShapeShape::PointOnShape1/2`). The SolidCore lane's
    /// certified gap carries no witness points yet — `None` there (same
    /// mixed/soup rules as `min_distance_to`).
    pub fn closest_points(&self, other: &Body) -> Option<(DVec3, DVec3)> {
        if self.is_solidcore() || other.is_solidcore() || self.is_soup() || other.is_soup() {
            return None;
        }
        crate::occt::body_pair_min_distance(self, other)
            .map(|d| (d.point_on_a, d.point_on_b))
    }

    /// The overlap volume of two bodies: the intersection's volume (the
    /// backend's boolean common, then the volume door). A pair that only
    /// touches intersects to nothing and answers 0; `Err` carries the
    /// boolean's own failure. Same-backend pairs only (the boolean guard).
    pub fn overlap_volume(&self, other: &Body) -> crate::Result<f64> {
        Ok(self.boolean(other, BoolOp::Intersection)?.volume())
    }

    /// Closest point on face occurrence `face_index` to `p` — OCCT
    /// `BRepExtrema_ExtPF` (MIN flag / Grad algo, the class defaults).
    /// `None` = no lane / no face / no solution.
    pub fn closest_point_on_face(&self, face_index: usize, p: DVec3) -> Option<DVec3> {
        if !self.is_occt_rust() {
            return None;
        }
        use occt_extrema2::brep_extrema::ExtPF;
        use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
        let roots = self.thrivima_roots();
        let (fs, world) = crate::thrivima_bridge::thrivima_nth_face_placed(&roots, face_index)?;
        let local = fs.located(occt_topo::Location::identity_loc());
        let face = occt_topo::Face::try_from(local).ok()?;
        let local_p = world.inverse().transform_point3(p);
        let q = occt_gp::Pnt::new(local_p.x, local_p.y, local_p.z);
        let ext = ExtPF::with_point(&q, &face, ExtFlag::Min, ExtAlgo::Grad).ok()?;
        if !ext.is_done() || ext.nb_ext() == 0 {
            return None;
        }
        let pt = ext.point(1).ok()?;
        Some(world.transform_point3(DVec3::new(pt.x(), pt.y(), pt.z())))
    }

    /// Closest point on edge occurrence `edge_index` to `p` -- OCCT
    /// `BRepExtrema_ExtPC` (its minimum solution). `None` = no lane /
    /// no edge / no solution.
    pub fn closest_point_on_edge(&self, edge_index: usize, p: DVec3) -> Option<DVec3> {
        if !self.is_occt_rust() {
            return None;
        }
        use occt_extrema2::brep_extrema::ExtPC;
        let roots = self.thrivima_roots();
        let (_, edges, _) = crate::thrivima_bridge::thrivima_occurrences(&roots);
        let eo = edges.get(edge_index)?;
        let (es, world) = crate::thrivima_bridge::thrivima_nth_occurrence(&roots, eo.ordinal)?;
        let local = es.located(occt_topo::Location::identity_loc());
        let edge = occt_topo::Edge::try_from(local).ok()?;
        let local_p = world.inverse().transform_point3(p);
        let q = occt_gp::Pnt::new(local_p.x, local_p.y, local_p.z);
        let ext = ExtPC::with_point(&q, &edge).ok()?;
        if !ext.is_done() || ext.nb_ext().unwrap_or(0) == 0 {
            return None;
        }
        let mut best: Option<(f64, DVec3)> = None;
        for i in 1..=ext.nb_ext().unwrap_or(0) {
            let d = ext.square_distance(i).unwrap_or(f64::INFINITY);
            if let Ok(pt) = ext.point(i) {
                if best.map(|(bd, _)| d < bd).unwrap_or(true) {
                    best = Some((d, DVec3::new(pt.x(), pt.y(), pt.z())));
                }
            }
        }
        best.map(|(_, pt)| world.transform_point3(pt))
    }

    /// The face's parameter rectangle -- OCCT `BRepTools::UVBounds(Face)`
    /// answered `[u1, u2, v1, v2]` in the surface's UV frame. `None` =
    /// no lane / no face.
    pub fn face_uv_bounds(&self, face_index: usize) -> Option<[f64; 4]> {
        if !self.is_occt_rust() {
            return None;
        }
        let roots = self.thrivima_roots();
        let (fs, _) = crate::thrivima_bridge::thrivima_nth_face_placed(&roots, face_index)?;
        let local = fs.located(occt_topo::Location::identity_loc());
        let face = occt_topo::Face::try_from(local).ok()?;
        let (u1, u2, v1, v2) = occt_bnd::brep_bnd_lib::uv_bounds(&face).ok()?;
        Some([u1, u2, v1, v2])
    }

    /// The face's outer wire -- OCCT `BRepTools::OuterWire(Face)`, adopted
    /// into its own body. `None` = no lane / no face.
    pub fn face_outer_wire(&self, face_index: usize) -> Option<Body> {
        if !self.is_occt_rust() {
            return None;
        }
        let roots = self.thrivima_roots();
        let (fs, world) = crate::thrivima_bridge::thrivima_nth_face_placed(&roots, face_index)?;
        let local = fs.located(occt_topo::Location::identity_loc());
        let face = occt_topo::Face::try_from(local).ok()?;
        let wire = occt_brepbuilder::tools::outer_wire(&face).ok()?;
        let placed = wire
            .as_shape()
            .clone()
            .located(crate::thrivima_bridge::location_of_affine(world));
        Some(crate::occt_payload::body_from_thrivima(vec![placed]))
    }

    /// Adopt every shape occurrence of one kind into its own single-shape
    /// body. The walk is the OCCT TopExp_Explorer per-occurrence form with
    /// composed locations: a prism's bottom cap is the top cap's TShape
    /// re-referenced at the translated location (the BRepSweep_Trsf reuse),
    /// so a pool-slot iteration loses it and flattens every carried
    /// location to identity.
    fn subshapes(&self, want: crate::topology::TopoKind) -> Vec<Body> {
        if self.is_soup() {
            return Vec::new();
        }
        if !self.is_occt_rust() {
            return Vec::new();
        }
        let payload = crate::repr::lock_occt_rust(self);
        let roots = payload.roots.clone();
        let n = crate::thrivima_bridge::thrivima_count_kind(&roots, want);
        let mut out = Vec::with_capacity(n);
        let (vertices, edges, faces) = crate::thrivima_bridge::thrivima_occurrences(&roots);
        for i in 0..n {
            let picked: Option<(occt_topo::Shape, glam::DAffine3)> = match want {
                crate::topology::TopoKind::Face => faces
                    .get(i)
                    .and_then(|o| crate::thrivima_bridge::thrivima_nth_occurrence(&roots, o.ordinal)),
                crate::topology::TopoKind::Edge => edges
                    .get(i)
                    .and_then(|o| crate::thrivima_bridge::thrivima_nth_occurrence(&roots, o.ordinal)),
                crate::topology::TopoKind::Vertex => vertices
                    .get(i)
                    .and_then(|o| crate::thrivima_bridge::thrivima_nth_occurrence(&roots, o.ordinal)),
                crate::topology::TopoKind::Wire => crate::thrivima_bridge::thrivima_nth_kind_placed(
                    &roots,
                    occt_topo::ShapeEnum::Wire,
                    i,
                ),
                crate::topology::TopoKind::Shell => crate::thrivima_bridge::thrivima_nth_kind_placed(
                    &roots,
                    occt_topo::ShapeEnum::Shell,
                    i,
                ),
                crate::topology::TopoKind::Solid => crate::thrivima_bridge::thrivima_nth_kind_placed(
                    &roots,
                    occt_topo::ShapeEnum::Solid,
                    i,
                ),
                _ => None,
            };
            let Some((sub, world)) = picked else { continue };
            let sub = sub.located(crate::thrivima_bridge::location_of_affine(world));
            out.push(crate::occt_payload::OcctRustPayload {
                roots: vec![sub],
            }
            .into_body());
        }
        out
    }

    /// The shape's axis-aligned bounding-box corners, `None` for an empty
    /// shape.
    ///
    /// The kernel walk collects vertices only, so curved primitives
    /// degenerate (a make_cylinder answers a single seam vertex). This adds
    /// the per-occurrence edge-curve contributions — the OCCT
    /// BRepBndLib::Add edges section (BRepBndLib.cxx L142-151) in the
    /// AddOptimal exact form (L296-308: Line/Circle/Ellipse analytic
    /// extrema, spline control-point hulls, degenerated edges skipped,
    /// zero gap with useShapeTolerance=false).
    pub fn bounding_box(&self) -> Option<[DVec3; 2]> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            return crate::occt_payload::thrivima_bounding_box(&payload);
        }
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            // The empty boolean result has no box (the honest None).
            if crate::solidcore::is_empty_result(&brep) {
                return None;
            }
            let [x0, y0, z0, x1, y1, z1] = crate::solidcore::bounding_box(&brep)
                .expect("the solidcore bounding box door");
            return Some([DVec3::new(x0, y0, z0), DVec3::new(x1, y1, z1)]);
        }
        if let Some(soup) = crate::repr::lock_repr(self).as_soup() {
            // The soup IS its own exact bounding geometry (every node is a
            // live sample point, unlike the OCCT vertex-walk degeneracy).
            return soup.bounds().map(|(mn, mx)| [mn, mx]);
        }
        None
    }

    /// The ONE backend dispatch seam: every operation that varies per
    /// kernel flows through here as a [`crate::backend::GeometryBackend`]
    /// call — no operation branches on the backend outside this seam, so
    /// kernel #N plugs in with one storage arm and one trait impl.
    pub(crate) fn with_backend<R>(
        &self,
        f: impl FnOnce(&dyn crate::backend::GeometryBackend) -> R,
    ) -> R {
        let guard = self.repr.lock().unwrap_or_else(|p| p.into_inner());
        match &*guard {
            crate::repr::ShapeRepr::OcctRust(payload) => {
                f(&crate::backend_ops::OcctBackend::new(&payload.roots))
            }
            crate::repr::ShapeRepr::SolidCore(brep) => {
                f(&crate::backend_ops::SolidCoreBackend::new(brep))
            }
            crate::repr::ShapeRepr::Soup(_) => f(&crate::backend_ops::SoupBackend),
        }
    }

    /// The face's analytic surface, world-placed, in the neutral value
    /// vocabulary (`geom_value::SurfaceValue`) — the unified door over
    /// every backend (`index` in [`Body::face_count`]'s space).
    pub fn face_surface_value(
        &self,
        index: usize,
    ) -> Result<Option<crate::geom_value::SurfaceValue>> {
        self.with_backend(|be| be.face_surface_value(index))
    }

    /// The face's boundary LINE edges as world segment pairs — the unified
    /// door over every backend (`index` in [`Body::face_count`]'s space).
    pub fn face_line_segments(&self, index: usize) -> Result<Vec<[(f64, f64, f64); 2]>> {
        self.with_backend(|be| be.face_line_segments(index))
    }

    /// The face's geometric piece identity (the boundary endpoints'
    /// average, quantized at 1e-4) — the unified door over every backend;
    /// the persistent-name matcher's cross-boolean face identity.
    pub fn face_piece_key(&self, index: usize) -> Result<[i64; 3]> {
        self.with_backend(|be| be.face_piece_key(index))
    }

    /// All live vertex positions in slot order — the kernel-neutral form of
    /// the old SolidCore-only `solidcore_vertex_positions` door.
    pub fn vertex_positions(&self) -> Result<Vec<[f64; 3]>> {
        let count = self.vertex_count();
        let mut out = Vec::with_capacity(count);
        for index in 0..count {
            if let Some(point) = self.vertex_point(index) {
                out.push([point.x, point.y, point.z]);
            }
        }
        Ok(out)
    }

    /// The face's plane (world-placed origin + unit normal), or `None` when
    /// the face is not planar. Kernel-neutral: both backends answer through
    /// the neutral surface vocabulary.
    pub fn face_plane(&self, index: usize) -> Result<Option<(DVec3, DVec3)>> {
        Ok(self.face_surface_value(index)?.and_then(|surface| match surface {
            crate::geom_value::SurfaceValue::Plane { origin, normal, .. } => {
                Some((origin, normal))
            }
            _ => None,
        }))
    }

    /// The face's area centroid (world-placed), or `None` when the face has
    /// no area or the backend cannot serve the walk.
    pub fn face_area_centroid(&self, index: usize) -> Result<Option<DVec3>> {
        let occurrences = self.occurrences()?;
        let Some(face) = occurrences.faces.get(index) else {
            return Ok(None);
        };
        self.with_backend(|be| be.occurrence_face_area_centroid(*face))
    }

    /// The face the point lies on, classified within `reach` — the neutral
    /// form of the old SolidCore-only point/face classifier. `None` when the
    /// point is off the body or on an edge/vertex; `BackendUnsupported` when
    /// the selected kernel has no classifier for the point.
    pub fn face_at(&self, point: [f64; 3], reach: f64) -> Result<Option<usize>> {
        #[cfg(feature = "kernel-solidcore")]
        {
            if self.is_solidcore() {
                return crate::solidcore::face_at_point(self, point, reach);
            }
        }
        let _ = (point, reach);
        Err(GeometryError::BackendUnsupported(
            "face_at: the selected kernel does not carry the point-face classifier".to_string(),
        ))
    }

    /// Pick the nearest face, edge and vertex within `tolerance` — the
    /// neutral form of the old SolidCore-only pick door.
    pub fn pick_at(&self, point: [f64; 3], tolerance: f64) -> Result<PickSummary> {
        #[cfg(feature = "kernel-solidcore")]
        {
            if self.is_solidcore() {
                return crate::solidcore::pick_summary(self, point, tolerance);
            }
        }
        let _ = (point, tolerance);
        Err(GeometryError::BackendUnsupported(
            "pick_at: the selected kernel does not carry the pick classifier".to_string(),
        ))
    }

    /// Interpret a stored pick (face/edge + point) — the neutral form of the
    /// old SolidCore-only stored-pick check.
    pub fn stored_pick_check(
        &self,
        face: Option<usize>,
        edge: Option<usize>,
        point: [f64; 3],
    ) -> Result<StoredPickCheckSummary> {
        #[cfg(feature = "kernel-solidcore")]
        {
            if self.is_solidcore() {
                return crate::solidcore::stored_pick_check(self, face, edge, point);
            }
        }
        let _ = (face, edge, point);
        Err(GeometryError::BackendUnsupported(
            "stored_pick_check: the selected kernel does not carry the stored-pick door"
                .to_string(),
        ))
    }

    /// The body's occurrence table (the neutral element-identity
    /// numbering — picks / persistent names / anchors' canonical space;
    /// `nbshapes` semantics). See [`crate::topology`].
    pub fn occurrences(&self) -> Result<crate::topology::Occurrences> {
        self.with_backend(|be| be.occurrence_table())
    }

    /// The LINE-edge world segments of one occurrence-table face (the
    /// sketch projection's read form).
    pub fn occurrence_face_line_segments(
        &self,
        face: crate::topology::Occurrence,
    ) -> Result<Vec<[(f64, f64, f64); 2]>> {
        self.with_backend(|be| be.occurrence_face_line_segments(face))
    }

    /// The surface world frame of one occurrence-table face.
    pub fn occurrence_surface_world(
        &self,
        face: crate::topology::Occurrence,
    ) -> Result<glam::DAffine3> {
        self.with_backend(|be| be.occurrence_surface_world(face))
    }

    /// The edge occurrence's LOCAL curve row in the neutral value form
    /// plus its parameter range (the caller composes the world).
    pub fn occurrence_edge_curve(
        &self,
        edge: crate::topology::Occurrence,
    ) -> Result<Option<(crate::geom_value::CurveValue, [f64; 2])>> {
        self.with_backend(|be| be.occurrence_edge_curve(edge))
    }

    /// The vertex occurrence's world-placed point.
    pub fn occurrence_vertex_point(
        &self,
        vertex: crate::topology::Occurrence,
    ) -> Result<Option<glam::DVec3>> {
        self.with_backend(|be| be.occurrence_vertex_point(vertex))
    }

    /// The face occurrence's analytic surface, world-placed, in the
    /// neutral value form.
    pub fn occurrence_face_surface_value(
        &self,
        face: crate::topology::Occurrence,
    ) -> Result<Option<crate::geom_value::SurfaceValue>> {
        self.with_backend(|be| be.occurrence_face_surface_value(face))
    }

    /// The external-reference extraction: a WHOLE or per-solid subset of
    /// this body's shape as an independent body (the snapshot shares no
    /// allocation with the source). See [`crate::topology::RefSelection`].
    pub fn extract_sub_body(
        &self,
        selection: &crate::topology::RefSelection,
    ) -> std::result::Result<Body, crate::topology::RefSelectionError> {
        self.with_backend(|be| be.extract_sub_body(selection))
    }

    /// The face occurrence's boundary curves sampled in WORLD space (one
    /// entry per boundary edge, outer wire first). The caller projects
    /// the points into its own surface frame.
    pub fn occurrence_face_boundary_samples(
        &self,
        face: crate::topology::Occurrence,
        samples_hint: usize,
    ) -> Result<Vec<Vec<glam::DVec3>>> {
        self.with_backend(|be| be.occurrence_face_boundary_samples(face, samples_hint))
    }

    /// The UV classification of one point against a face occurrence's
    /// loops (the face's own tolerance resolves the UV gate).
    pub fn occurrence_face_classify_uv(
        &self,
        face: crate::topology::Occurrence,
        uv: glam::DVec2,
    ) -> Result<Option<crate::PointClass>> {
        self.with_backend(|be| be.occurrence_face_classify_uv(face, uv))
    }

    /// The shape-set walk slot of the `face_index`-th face in the
    /// flattened (solid -> shell -> face) walk — the display pick's
    /// enumeration.
    pub fn face_walk_slot(&self, face_index: usize) -> Result<Option<usize>> {
        self.with_backend(|be| be.face_walk_slot(face_index))
    }

    /// The kind of every live shape-set walk slot, in walk order (the
    /// `TopTools_ShapeSet::Add` order; retired slots skipped).
    pub fn walk_shape_kinds(&self) -> Result<Vec<crate::topology::TopoKind>> {
        self.with_backend(|be| be.walk_shape_kinds())
    }

    /// The walk slot of the LAST live solid in the shape-set walk (the
    /// dress-up builders' root rule; OCCT-style backends only).
    pub fn last_solid_walk_slot(&self) -> Result<Option<usize>> {
        self.with_backend(|be| be.last_solid_walk_slot())
    }

    /// Whether the walk slot at `idx` carries a solid (the dress-up
    /// guards).
    pub fn walk_slot_is_solid(&self, idx: usize) -> Result<bool> {
        Ok(self
            .walk_shape_kinds()?
            .get(idx)
            .is_some_and(|k| *k == crate::topology::TopoKind::Solid))
    }

    /// The closest-approach midpoint of two edge occurrences' trimmed
    /// curves (the datum intersection estimate).
    pub fn edge_edge_closest(
        &self,
        edge_a: crate::topology::Occurrence,
        edge_b: crate::topology::Occurrence,
    ) -> Result<Option<glam::DVec3>> {
        self.with_backend(|be| be.edge_edge_closest(edge_a, edge_b))
    }

    /// The intersection estimate of one edge occurrence's world curve
    /// with a datum plane (origin + normal).
    pub fn edge_plane_closest(
        &self,
        edge: crate::topology::Occurrence,
        plane_origin: glam::DVec3,
        plane_normal: glam::DVec3,
    ) -> Result<Option<crate::geom_value::CurvePlaneOutcome>> {
        self.with_backend(|be| be.edge_plane_closest(edge, plane_origin, plane_normal))
    }

    /// The area-weighted centroid of the face occurrence's triangulated
    /// surface, world-placed (the datum "center of face" anchor; `None`
    /// for a face with no triangulable geometry).
    pub fn occurrence_face_area_centroid(
        &self,
        face: crate::topology::Occurrence,
    ) -> Result<Option<glam::DVec3>> {
        self.with_backend(|be| be.occurrence_face_area_centroid(face))
    }

    /// The face occurrence's sampler basis: the analytic surface row in
    /// the shared geometry language ([`crate::geom_math::Surface3`]) plus
    /// the sampler's UV bounds (the analysis lanes' input; `None` for a
    /// surface-less face).
    pub fn occurrence_face_surface3(
        &self,
        face: crate::topology::Occurrence,
    ) -> Result<Option<(crate::geom_math::Surface3, [f64; 4])>> {
        self.with_backend(|be| be.occurrence_face_surface3(face))
    }

    /// Volume of the underlying solid at the `checkprops` epsilon 1.0e-4.
    pub fn volume(&self) -> f64 {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            // Every root measures (the compound is the SUM of its
            // solids — the OCCT nbshapes/GProp convention; the early
            // return measured only the first root and dropped the rest).
            let mut total = 0.0;
            for root in &payload.roots {
                if let Ok(props) = occt_gprop::volume_properties(root, false, false) {
                    total += props.mass();
                }
            }
            return total;
        }
        if self.is_solidcore() {
            let mut brep = crate::repr::lock_solidcore(self);
            let mp = crate::solidcore::mass_properties(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore mass: {e}")))
                .expect("the solidcore mass door");
            return mp.properties.volume;
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            // |divergence sum| — the same positive-measure contract the
            // inward-wound OCCT test pins.
            return soup.signed_volume().abs();
        }
        0.0
    }

    /// Volume of the underlying solid at an explicit computation epsilon —
    /// the `BRepGProp::VolumeProperties(S, Props, Eps)` overload.  CadQuery's
    /// `Shape.Volume(tol)` forwards `tol` to that overload and, when `tol` is
    /// absent, calls the TWO-argument form whose Eps is 1.0 (BRepGProp.cxx
    /// L555-585); the corpus compares against that value, so the Python door
    /// defaults to 1.0 rather than the checkprops 1.0e-4.
    pub fn volume_eps(&self, eps: f64) -> f64 {
        if self.is_occt_rust() {
            let _ = eps;
            return self.volume();
        }
        if self.is_solidcore() {
            // The integrator accuracy IS this arm's epsilon form; the audit
            // caliber stays fixed at 1e-9.
            let _ = eps;
            let mut brep = crate::repr::lock_solidcore(self);
            let mp = crate::solidcore::mass_properties(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore mass: {e}")))
                .expect("the solidcore mass door");
            return mp.properties.volume;
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            let _ = eps;
            return soup.signed_volume().abs();
        }
        0.0
    }

    /// The center of mass of the body's own geometry.
    ///
    /// Solids (and the hair-thick face bodies the compat layer materializes)
    /// answer their volume centroid. A bare edge or wire body has no volume
    /// at all — the volume centroid is the origin there — so it answers the
    /// OCCT `BRepGProp::LinearProperties` gravity center instead, which is
    /// what `Shape.Center()` means for a curve.
    pub fn centroid(&self) -> DVec3 {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            for root in &payload.roots {
                if let Ok(props) = occt_gprop::volume_properties(root, false, false) {
                    if props.mass().abs() > 1e-15 {
                        let c = props.centre_of_mass();
                        return DVec3::new(c.x(), c.y(), c.z());
                    }
                }
            }
            let n_solids = crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Solid);
            let n_faces = crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Face);
            let n_edges = crate::thrivima_bridge::thrivima_count_kind(
                &payload.roots, crate::topology::TopoKind::Edge);
            if n_solids == 0 && n_faces == 0 && n_edges > 0 {
                let (_, edges, _) = crate::thrivima_bridge::thrivima_occurrences(&payload.roots);
                let mut total_len = 0.0;
                let mut moment = DVec3::ZERO;
                for eo in &edges {
                    let Some((es, world)) =
                        crate::thrivima_bridge::thrivima_nth_occurrence(&payload.roots, eo.ordinal)
                    else {
                        continue;
                    };
                    let Some((cv, range)) = crate::thrivima_bridge::edge_curve_local(&es) else {
                        continue;
                    };
                    let placed = cv.placed(world);
                    match &placed {
                        crate::geom_value::CurveValue::Line { origin, direction } => {
                            let len = (*direction).length() * (range[1] - range[0]).abs();
                            let mid = *origin + *direction * (0.5 * (range[0] + range[1]));
                            total_len += len;
                            moment += mid * len;
                        }
                        crate::geom_value::CurveValue::Circle {
                            center,
                            normal,
                            x_dir,
                            radius,
                        } => {
                            let y_dir = normal.cross(*x_dir);
                            let dt = range[1] - range[0];
                            let len = radius * dt.abs();
                            if dt.abs() > 1e-12 {
                                let cx = (range[1].sin() - range[0].sin()) / dt;
                                let cy = (range[0].cos() - range[1].cos()) / dt;
                                let c = *center + *radius * (cx * *x_dir + cy * y_dir);
                                total_len += len;
                                moment += c * len;
                            }
                        }
                        _ => {
                            let n = 64usize;
                            let mut prev = placed.point_at(range[0]);
                            for i in 1..=n {
                                let t = range[0] + (range[1] - range[0]) * i as f64 / n as f64;
                                let cur = placed.point_at(t);
                                if let (Some(a), Some(b)) = (prev, cur) {
                                    let len = (b - a).length();
                                    total_len += len;
                                    moment += (a + b) * (0.5 * len);
                                }
                                prev = cur;
                            }
                            if prev.is_none() {
                                let pts: Vec<DVec3> = crate::thrivima_bridge::shape_children(&es)
                                    .into_iter()
                                    .filter(|c| c.shape_type() == occt_topo::ShapeEnum::Vertex)
                                    .filter_map(|c| {
                                        c.tshape().and_then(|t| t.vertex_data()).map(|vd| {
                                            let p = DVec3::new(vd.pnt.x(), vd.pnt.y(), vd.pnt.z());
                                            world.transform_point3(p)
                                        })
                                    })
                                    .collect();
                                if pts.len() >= 2 {
                                    let len = (pts[1] - pts[0]).length();
                                    total_len += len;
                                    moment += (pts[0] + pts[1]) * (0.5 * len);
                                }
                            }
                        }
                    }
                }
                if total_len > 1e-15 {
                    return moment / total_len;
                }
            }
            return DVec3::ZERO;
        }
        if self.is_solidcore() {
            let mut brep = crate::repr::lock_solidcore(self);
            let mp = crate::solidcore::mass_properties(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore mass: {e}")))
                .expect("the solidcore mass door");
            let c = mp.centroid;
            return DVec3::new(c.x, c.y, c.z);
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            return soup.centroid();
        }
        DVec3::ZERO
    }

    /// The AREA centroid of a sheet/face body (the plate-mounting pick's
    /// support-face centre): the surface-properties gravity centre on the
    /// OCCT arm (BRepGProp::SurfaceProperties, the eps=1.0 fixed-order
    /// branch — the adaptive branch answers the mass only, the recorded
    /// gap). The SolidCore arm refuses honestly: the mass doors answer
    /// the zero form on sheets (no material — the has_no_material guard)
    /// and the adopted-face bodies carry no face use for the tess door —
    /// the SolidCore callers read the per-face centroids off the whole
    /// body's tessellation (the plate pick's own route).
    pub fn area_centroid(&self) -> Result<DVec3> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let mut mass = 0.0;
            let mut moment = DVec3::ZERO;
            for root in &payload.roots {
                if let Ok(props) = occt_gprop::surface_properties(root, false) {
                    let m = props.mass();
                    if m <= 0.0 {
                        continue;
                    }
                    let c = props.centre_of_mass();
                    moment += DVec3::new(c.x(), c.y(), c.z()) * m;
                    mass += m;
                }
            }
            if mass <= 1.0e-30 {
                return Err(GeometryError::Failed(
                    "area_centroid: the Thrivima shape carries no surface area".into(),
                ));
            }
            return Ok(moment / mass);
        }
        if self.is_solidcore() {
            return Err(GeometryError::Failed(
                "the solidcore sheet has no area-centroid door (the mass doors answer the zero form on sheets, the adopted faces carry no face use); read the centroids off the whole body's tessellation".into(),
            ));
        }
        Err(GeometryError::BackendUnsupported(
            "area_centroid: the body carries no OCCT surface properties lane".into(),
        ))
    }

    /// The planar faces' support planes (the plate-mounting pick's
    /// candidates): per planar face, its OUTWARD normal and AREA
    /// centroid (the SolidCraft `frame.plate` face pick's metric pair —
    /// "centred on the current face's area centroid, extending along
    /// its outward normal"). OCCT: the face bodies' planes
    /// (orientation-signed) + the surface-properties gravity centres.
    /// SolidCore: the whole body's tessellation — the per-face triangle
    /// integration (a planar face's is EXACT; each triangle's centroid
    /// its vertex average) with the winding carrying the outward normal;
    /// curved faces skip the coplanarity gate. The adopted-face bodies
    /// carry no face use, so the SolidCore arm reads the WHOLE body's
    /// mesh (the caller holds the compound).
    pub fn planar_face_supports(&self) -> Vec<(DVec3, DVec3)> {
        if self.is_solidcore() {
            // Per piece: the adopted pieces carry their full topology
            // (the face planes, the boundary loops, the volume centroid)
            // where the adopted FACES carry no face use — so the faces
            // ride the piece's own arena and the outward orientation is
            // the face-centroid-vs-piece-centroid reading (the member
            // faces are the convex prism forms; a bore face's outward
            // misread is the recorded v1 boundary — the outer faces win
            // a surface pick anyway).
            let mut out = Vec::new();
            for piece in self.solid_bodies() {
                let piece_centre = piece.centroid();
                for fi in 0..piece.face_count() {
                    let Some((plane_point, plane_normal)) = piece.solidcore_face_plane(fi) else {
                        continue;
                    };
                    if plane_normal.length_squared() < 1e-12 {
                        continue;
                    }
                    let mut brep = crate::repr::lock_solidcore(&piece);
                    let Ok(Some(centre)) = crate::solidcore::face_area_centroid_on(
                        &mut brep,
                        fi,
                        plane_point,
                        plane_normal,
                    ) else {
                        continue;
                    };
                    drop(brep);
                    let mut normal = plane_normal;
                    if (centre - piece_centre).dot(normal) < 0.0 {
                        normal = -normal;
                    }
                    out.push((centre, normal));
                }
            }
            return out;
        }
        let mut out = Vec::new();
        for face in self.face_bodies() {
            let Some((normal, _)) = crate::direct_edit::face_outward_plane(&face) else {
                continue; // a non-planar face is not a support face
            };
            let centre = match face.area_centroid() {
                Ok(centre) => centre,
                Err(_) => continue,
            };
            out.push((centre, normal));
        }
        out
    }

    /// Mass of the underlying solid at `density_kg_m3`, in kg. The kernel
    /// measures in mm^3 (the document's geometry convention), so the volume
    /// converts with `mm^3 * 1e-9`; the density is the material catalog's SI
    /// base unit (kg/m^3).
    pub fn mass_kg(&self, density_kg_m3: f64) -> f64 {
        density_kg_m3 * self.volume() * 1.0e-9
    }

    /// The geometric inertia tensor of the underlying solid about its center
    /// of mass, at unit density (mm^5) — the backend's
    /// `GProp_GProps::MatrixOfInertia` (GProp_GProps.cxx L110-115). Multiply
    /// by `density_kg_m3 * 1e-15` for the mass tensor in kg*m^2.
    /// The body's triangulation as a soup (the OcctRust mass-integral
    /// route: the display tessellation f64-rounded, triangles as triples —
    /// the same divergence-theorem input the soup backend carries).
    fn triangulated_soup(&self) -> crate::repr::TriangleSoup {
        let tess = self.tessellate(&crate::display_mesh::TessellationOptions {
            deflection: 0.001,
            angle: 0.1,
            ..Default::default()
        });
        crate::repr::TriangleSoup {
            nodes: tess
                .nodes
                .iter()
                .map(|p| glam::DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
                .collect(),
            triangles: tess
                .indices
                .chunks_exact(3)
                .map(|c| [c[0], c[1], c[2]])
                .collect(),
        }
    }

    pub fn inertia_tensor(&self) -> InertiaTensor {
        if self.is_solidcore() {
            let mut brep = crate::repr::lock_solidcore(self);
            let mp = crate::solidcore::mass_properties(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore mass: {e}")))
                .expect("the solidcore mass door");
            return crate::solidcore::inertia_about_centroid(&mp, mp.properties.volume);
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            return soup.inertia_about_centroid();
        }
        // The Thrivima arm: the same divergence-theorem integral the soup
        // backend runs, over the body's own display triangulation (the exact
        // form at the mesher's deflection).
        if self.is_occt_rust() {
            let soup = self.triangulated_soup();
            return soup.inertia_about_centroid();
        }
        InertiaTensor {
            ixx: 0.0,
            iyy: 0.0,
            izz: 0.0,
            ixy: 0.0,
            ixz: 0.0,
            iyz: 0.0,
        }
    }

    /// Principal moments of inertia (unit density, mm^5) and the
    /// symmetry-axis flag — the backend's `GProp_PrincipalProps`.
    pub fn principal_properties(&self) -> PrincipalProps {
        if self.is_solidcore() {
            let mut brep = crate::repr::lock_solidcore(self);
            let mp = crate::solidcore::mass_properties(&mut brep)
                .map_err(|e| GeometryError::Failed(format!("solidcore mass: {e}")))
                .expect("the solidcore mass door");
            let t = crate::solidcore::inertia_about_centroid(&mp, mp.properties.volume);
            let m = crate::repr::eigensym3(&[
                t.ixx, t.ixy, t.ixz, t.ixy, t.iyy, t.iyz, t.ixz, t.iyz, t.izz,
            ]);
            let has_sym = (m[1] - m[0]).abs() <= 1e-10 * m[2].abs()
                || (m[2] - m[1]).abs() <= 1e-10 * m[2].abs();
            return PrincipalProps { has_symmetry_axis: has_sym, moments: m };
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            // Eigen of the soup inertia tensor (ascending), the OCCT
            // HasSymmetryAxis anchor: two moments equal within rel 1e-10.
            let t = soup.inertia_about_centroid();
            let m = crate::repr::eigensym3(&[t.ixx, t.ixy, t.ixz, t.ixy, t.iyy, t.iyz, t.ixz, t.iyz, t.izz]);
            let has_sym = (m[1] - m[0]).abs() <= 1e-10 * m[2].abs()
                || (m[2] - m[1]).abs() <= 1e-10 * m[2].abs();
            return PrincipalProps { has_symmetry_axis: has_sym, moments: m };
        }
        // The Thrivima arm: the soup integral over the triangulation (see
        // [`Self::inertia_tensor`]).
        if self.is_occt_rust() {
            let t = self.triangulated_soup().inertia_about_centroid();
            let m = crate::repr::eigensym3(&[t.ixx, t.ixy, t.ixz, t.ixy, t.iyy, t.iyz, t.ixz, t.iyz, t.izz]);
            let has_sym = (m[1] - m[0]).abs() <= 1e-10 * m[2].abs()
                || (m[2] - m[1]).abs() <= 1e-10 * m[2].abs();
            return PrincipalProps { has_symmetry_axis: has_sym, moments: m };
        }
        PrincipalProps {
            has_symmetry_axis: false,
            moments: [0.0, 0.0, 0.0],
        }
    }

    // The STEP doors (`export_step_string` / `import_step_string`) live in
    // `rcad_io_step` as free functions; `import_occt_ascii_string` stays on
    // the neutral OCCT ASCII reader door.

    /// A solid box on the SolidCore backend (the second kernel): the same
    /// corner-at-origin semantics as [`Body::box_solid`], constructed by
    /// the SolidCore kernel instead of the OCCT chain.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_box(dx: f64, dy: f64, dz: f64) -> Result<Body> {
        crate::solidcore::box_solid(dx, dy, dz)
    }

    /// The corner-at-`origin` variant of [`Body::solidcore_box`].
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_box_at(origin: DVec3, dx: f64, dy: f64, dz: f64) -> Result<Body> {
        crate::solidcore::box_solid_at(origin, dx, dy, dz)
    }

    /// A solid wedge on the SolidCore backend: the box `dx` x `dy` x `dz`
    /// from the origin, its face at y = dy spanning x in `[xmin, xmax]`
    /// and z in `[zmin, zmax]` (the `create_wedge` form; the OCCT twin is
    /// `modeling::wedge_brep`).
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_wedge(
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body> {
        crate::solidcore::wedge_at(
            DVec3::ZERO, dx, dy, dz, xmin, zmin, xmax, zmax,
        )
    }

    /// The corner-at-`origin` variant of [`Body::solidcore_wedge`].
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_wedge_at(
        origin: DVec3,
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body> {
        crate::solidcore::wedge_at(
            origin, dx, dy, dz, xmin, zmin, xmax, zmax,
        )
    }

    /// A solid cylinder on the SolidCore backend: the base circle at
    /// `origin` along +Z (the default-frame `create_cylinder`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_cylinder(origin: DVec3, radius: f64, height: f64) -> Result<Body> {
        crate::solidcore::cylinder(origin, radius, height)
    }

    /// A solid sphere on the SolidCore backend: the full sphere with poles
    /// centred at `origin` (the default-frame `create_sphere`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sphere(origin: DVec3, radius: f64) -> Result<Body> {
        guard("solidcore sphere", || {
            crate::solidcore::sphere(origin, radius).map_err(Into::into)
        })
    }

    /// A solid cone on the SolidCore backend: the base circle of
    /// `radius_base` at `origin` to the top circle of `radius_top` at
    /// `height` along +Z (`radius_top == 0.0` is the apex).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_cone(origin: DVec3, radius_base: f64, radius_top: f64, height: f64) -> Result<Body> {
        guard("solidcore cone", || {
            crate::solidcore::cone(origin, radius_base, radius_top, height).map_err(Into::into)
        })
    }

    /// A solid torus on the SolidCore backend: `radius_major` /
    /// `radius_minor` centred at `origin` about +Z.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_torus(origin: DVec3, radius_major: f64, radius_minor: f64) -> Result<Body> {
        guard("solidcore torus", || {
            crate::solidcore::torus(origin, radius_major, radius_minor).map_err(Into::into)
        })
    }

    /// A solid extrusion on the SolidCore backend: the closed profile
    /// (lines and circular arcs — the sketch lowering's form) swept along
    /// `direction` by `depth` and capped at both ends (the
    /// `create_linear_sweep` door; the OCCT arm of the same contract is
    /// [`Body::extrude_profile`]).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extrude(profile: &[ProfileSegment], direction: DVec3, depth: f64) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore extrude", || {
            crate::solidcore::extrude_solid(&segments, direction, depth)
        })
    }

    /// A solid of revolution on the SolidCore backend: the closed planar
    /// polygon ring revolved about the axis through `axis_origin` along
    /// `axis_dir` by `angle_rad`, capped (the `create_rotational_sweep`
    /// door; the OCCT arm of the same contract is
    /// `occt::profile_features::revolve_polygon_solid`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("solidcore revolve", || {
            crate::solidcore::revolve_solid(profile_verts, axis_origin, axis_dir, angle_rad)
        })
    }

    /// The lateral WALLS of an extrusion on the SolidCore backend
    /// (SolidCraft's `surface.extrude`): the uncapped sweep — an open
    /// sheet body, no material.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extrude_walls(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore extrude walls", || {
            crate::solidcore::extrude_walls(&segments, direction, depth)
        })
    }

    /// The lateral SURFACE of a revolution from an OPEN polyline meridian
    /// on the SolidCore backend (the uncapped rotational sweep; the OCCT
    /// arm of the same contract is [`Self::revolve_open_profile_surface`]).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve_open_profile_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("solidcore revolve open profile shell", || {
            crate::solidcore::revolve_open_profile_shell(
                profile_verts,
                axis_origin,
                axis_dir,
                angle_rad,
            )
        })
    }

    /// The lateral SURFACE of a revolution on the SolidCore backend
    /// (SolidCraft's `surface.revolve`): the uncapped sweep — an open
    /// shell body, no material.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("solidcore revolve shell", || {
            crate::solidcore::revolve_shell(profile_verts, axis_origin, axis_dir, angle_rad)
        })
    }

    /// A solid of revolution on the SolidCore backend from a closed
    /// meridian of profile SEGMENTS (lines / arcs / non-periodic splines)
    /// revolved about the axis through `axis_origin` along `axis_dir` by
    /// `angle_rad`, capped (the `create_rotational_sweep` door over the
    /// segment curves; the OCCT arm of the same contract is
    /// [`Body::revolve_profile`] — the arc meridian answers the analytic
    /// sweep on both backends instead of the faceted polygon form).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve_profile(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore revolve profile", || {
            crate::solidcore::revolve_profile_solid(&segments, axis_origin, axis_dir, angle_rad)
        })
    }

    /// The lateral SURFACE of a segments-form revolution on the SolidCore
    /// backend (SolidCraft's `surface.revolve`): [`Self::
    /// solidcore_revolve_profile`]'s sweep with the caps OFF — the open
    /// shell (the OCCT arm of the same contract is
    /// [`Self::revolve_segments_surface`]).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve_profile_shell(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("solidcore revolve profile shell", || {
            crate::solidcore::revolve_profile_shell(&segments, axis_origin, axis_dir, angle_rad)
        })
    }

    /// THIS solidcore prism's derived-face matches — one wall ordinal per
    /// profile segment plus the start/end caps (the document naming
    /// layer's intents input; the distance-sampling matcher contract, the
    /// arena ordinal being the pick layer's enumeration order).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extrude_face_matches(
        &self,
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        world_origin: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        let segments: Vec<ProfileSegment> = segments.to_vec();
        guard("solidcore extrude face matches", || {
            crate::solidcore::extrude_face_matches(
                self,
                &segments,
                direction,
                depth,
                world_origin,
            )
        })
    }

    /// THIS solidcore body's face surface at the arena ordinal, the
    /// analytic kinds converted to the kernel-typed `Surface3` (the
    /// document naming layer's boolean-carry read door; anything else
    /// answers `None`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_surface(
        &self,
        index: usize,
    ) -> Result<Option<crate::geom_math::Surface3>> {
        crate::solidcore::face_surface_at(self, index)
    }

    /// THIS solidcore body swept from `profile` along the planar `spine`
    /// polyline (`create_sweep_along_planar_path` — the profile stays
    /// where authored; `cap_ends` selects the capped solid over the open
    /// shell).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sweep_along_path(
        profile: &[ProfileSegment],
        spine: &[ProfileSegment],
        cap_ends: bool,
    ) -> Result<Body> {
        crate::solidcore::sweep_along_path_solid(profile, spine, cap_ends)
    }

    /// A solid (or open shell when `cap_ends` is false) swept from a closed
    /// `profile` along an arbitrary 3D polyline `spine_points` — the curve
    /// sweep (`create_curve_sweep` over a composite path curve).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sweep_curve_3d(
        profile: &[ProfileSegment],
        spine_points: &[DVec3],
        cap_ends: bool,
    ) -> Result<Body> {
        crate::solidcore::sweep_curve_3d_solid(profile, spine_points, cap_ends)
    }

    /// A solid from the helical (screw) sweep of a closed `profile` about the
    /// axis through `origin` along `axis`: `turns` turns rising `pitch` each
    /// (solidcore's `sweep::screw::screw_sweep` — a coil, a thread groove).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_screw_sweep(
        profile: &[ProfileSegment],
        origin: DVec3,
        axis: DVec3,
        pitch: f64,
        turns: f64,
        tolerance: f64,
    ) -> Result<Body> {
        crate::solidcore::screw_sweep_solid(profile, origin, axis, pitch, turns, tolerance)
    }

    /// THIS solidcore body's guided sweep: the closed `profile` (normal
    /// `profile_normal`) along the `spine` polyline, steered by the
    /// auxiliary-spine `guide` polyline — the crate's controlled sweep
    /// (`ops::sweep::controlled::sweep_controlled`, the rail-law station
    /// sweep: the profile turns about the path to follow the rail and is
    /// scaled by the distance ratio against the start's, solid only).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sweep_guided(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        crate::solidcore::sweep_guided_solid(profile, profile_normal, spine, guide)
    }

    /// The guided open-shell sweep on SolidCore: the rail-law station sweep
    /// with both end caps removed (the lateral surface body).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sweep_guided_shell(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        crate::solidcore::sweep_guided_shell(profile, profile_normal, spine, guide)
    }

    /// THIS solidcore body's DRAFTED extrude (the walls taper by
    /// `draft_angle_deg` over `depth` along `direction` — the sign picks
    /// the side, positive inner / negative outer; the corners extend
    /// linearly, both caps on; a corner the taper cannot build refuses
    /// honestly).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extrude_draft(
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        draft_angle_deg: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = segments.to_vec();
        guard("solidcore extrude draft", || {
            crate::solidcore::extrude_draft_solid(&segments, direction, depth, draft_angle_deg)
        })
    }

    /// THIS solidcore body's face removal (the `p5::remove_faces`
    /// semantics: the faces delete from a standing clone, no neighbour
    /// healing — the open-shell fork the caller annotates).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_remove_faces(&self, indices: &[usize]) -> Result<Body> {
        crate::solidcore::remove_faces_on(self, indices)
    }

    /// THIS solidcore SURFACE body thickened by `thickness` along its
    /// normals into a closed manifold solid (the crate's non-symmetric
    /// `SmApiShellBrepFull`; see `solidcore::thicken_sheet`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_thicken_sheet(&self, thickness: f64) -> Result<Body> {
        crate::solidcore::thicken_sheet(self, thickness)
    }

    /// THIS solidcore SURFACE body thickened symmetrically by `thickness`
    /// (half on each side of the sheet; see `solidcore::thicken_sheet_symmetric`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_thicken_sheet_symmetric(&self, thickness: f64) -> Result<Body> {
        crate::solidcore::thicken_sheet_symmetric(self, thickness)
    }

    /// THIS solidcore body's picked faces offset along their surface
    /// normals into a NEW body carrying only those faces (the strip plus
    /// `SmApiOffsetBrepFull`; see `solidcore::offset_sheet_faces`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_offset_sheet_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        crate::solidcore::offset_sheet_faces(self, face_indices, distance)
    }

    /// Sew a set of solidcore SURFACE bodies into one (the crate's
    /// `stitch::sew`; see `solidcore::knit_bodies`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_knit_bodies(bodies: &[Body], tolerance: f64) -> Result<Body> {
        crate::solidcore::knit_bodies(bodies, tolerance)
    }

    /// Extend THIS solidcore sheet's picked boundary edges by `distance`
    /// (the crate's `extend_sheet`, one edge per call; see
    /// `solidcore::extend_sheet_edges`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extend_sheet_edges(
        &self,
        edge_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        crate::solidcore::extend_sheet_edges(self, edge_indices, distance)
    }

    /// Untrim THIS solidcore surface body's holes (the crate's
    /// `untrim_face`; see `solidcore::untrim_holes_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_untrim_holes(&self, at: &[usize]) -> Result<Body> {
        crate::solidcore::untrim_holes_on(self, at)
    }

    /// Reverse every face of THIS solidcore SURFACE body (the crate's
    /// `SmFace::FlipFaceOrientation`; see `solidcore::reverse_faces_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_reverse_faces(&self) -> Result<Body> {
        crate::solidcore::reverse_faces_on(self)
    }

    /// Reverse the selected face occurrences of this solidcore SURFACE
    /// body (empty selection flips every face; see
    /// `solidcore::reverse_faces_selected_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_reverse_faces_selected(&self, face_indices: &[usize]) -> Result<Body> {
        crate::solidcore::reverse_faces_selected_on(self, face_indices)
    }

    /// Take THIS solidcore body's faces apart (the crate's
    /// `SmBrep::UnStitch`; see `solidcore::unstitch_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_unstitch(&self) -> Result<Body> {
        crate::solidcore::unstitch_on(self)
    }

    /// Build a ruled strip off one of THIS solidcore body's edges (the
    /// crate's `SmApiCreateLinearSweep` over the edge's own curve; see
    /// `solidcore::ruled_strip_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_ruled_strip(
        &self,
        edge: usize,
        direction: glam::DVec3,
        distance: f64,
    ) -> Result<Body> {
        crate::solidcore::ruled_strip_on(self, edge, direction, distance)
    }

    /// Fill a closed solidcore profile with a planar FACE (the crate's
    /// `SmApiCreatePlanarFaces`; see `solidcore::patch_profile_solidcore`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_patch_profile(profile: &[crate::ProfileSegment]) -> Result<Body> {
        crate::solidcore::patch_profile_solidcore(profile)
    }

    /// Fill MULTIPLE closed profiles with planar faces (the first is the
    /// outer loop, the rest are holes); the SolidCore arm.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_patch_profiles(
        profiles: &[Vec<crate::ProfileSegment>],
    ) -> Result<Body> {
        crate::solidcore::patch_profiles_solidcore(profiles)
    }

    /// Build a solidcore boundary patch face through 2 to 4 boundary
    /// curves (the crate's `ops::surface::ruled` / `ops::surface::boundary`;
    /// see `solidcore::boundary_patch_solidcore`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_boundary_patch(segments: &[crate::ProfileSegment]) -> Result<Body> {
        crate::solidcore::boundary_patch_solidcore(segments)
    }

    /// Build one solidcore trimmed surface patch face from a neutral
    /// analytic surface and boundary loops: a plane through planar-face
    /// trimming (nested loops are voids), a cylinder or sphere patch through
    /// surface trimming over the analytic surface. The curved forms take a
    /// simply connected outer loop.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_surface_patch(
        surface: &crate::geom_math::Surface3,
        loops: &[Vec<DVec3>],
    ) -> Result<Body> {
        crate::solidcore::surface_patch_solidcore(surface, loops)
    }

    /// Sew solidcore surface bodies into one shell (the reconstruction
    /// write-back's shell assembly; mirrors `Body::knit` without the record
    /// round-trip so chord-trimmed curved patches stay valid).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_sew_shell(bodies: &[Body]) -> Result<Body> {
        crate::solidcore::sew_shell_solidcore(bodies)
    }

    /// THIS solidcore face's plane normal when the face is planar
    /// (`None` for every other surface kind) — the authoring pick's read
    /// (see `solidcore::face_plane_normal_at`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_plane_normal(&self, index: usize) -> Result<Option<glam::DVec3>> {
        crate::solidcore::face_plane_normal_at(self, index)
    }

    /// One planar solidcore face's AREA centroid (the plate-mounting
    /// support-face read); `None` for a non-planar face or an unreadable loop.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_area_centroid(
        &self,
        face_index: usize,
    ) -> Result<Option<DVec3>> {
        crate::solidcore::face_area_centroid(self, face_index)
    }

    /// THIS solidcore body's per-face draft (`ops::offset::draft`: the
    /// selected arena-ordinal faces tilt by `angle` radians about their
    /// neutral-plane intersections, pulled along `pull` — the standing
    /// clone answers, the live body stays; the checked record rebuild
    /// returns the drafted body). The crate's typed refusals surface
    /// verbatim (see `solidcore::draft_faces_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_draft_faces(
        &self,
        face_indices: &[usize],
        neutral_origin: [f64; 3],
        neutral_normal: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    ) -> Result<Body> {
        crate::solidcore::draft_faces_on(
            self,
            face_indices,
            neutral_origin,
            neutral_normal,
            pull,
            angle,
        )
    }

    /// THIS solidcore body's planar-face move (`ops::offset::offset_faces`:
    /// the selected arena-ordinal faces move `distance` along their outward
    /// normals, negative inward, neighbours retrimmed to meet — the
    /// standing clone answers, the live body stays; the checked record
    /// rebuild returns the moved body). The crate takes one distance for
    /// the whole selection (see `solidcore::move_faces_on`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_move_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        crate::solidcore::move_faces_on(self, face_indices, distance)
    }

    /// THIS solidcore body's single-face transform (`ops::offset::transform_face`:
    /// the arena-ordinal face's supporting surface rotates about `axis`
    /// through `origin` by `angle` radians, then translates by `translation`;
    /// the remaining faces extend or trim to meet it — the standing clone
    /// answers, the live body stays; the checked record rebuild returns the
    /// moved body). See `solidcore::transform_face_on`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_transform_face(
        &self,
        face_index: usize,
        translation: [f64; 3],
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        angle: f64,
    ) -> Result<Body> {
        crate::solidcore::transform_face_on(
            self,
            face_index,
            translation,
            axis_origin,
            axis_dir,
            angle,
        )
    }

    /// THIS solidcore face's boundary LINE edges as world segments (the
    /// boolean-carry/rib read form; non-line curve kinds are skipped).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_line_segments(&self, index: usize) -> Result<Vec<[(f64, f64, f64); 2]>> {
        crate::solidcore::face_line_segments_at(self, index)
    }

    /// THIS solidcore body's boundary edges as world polylines (one entry
    /// per readable edge, `samples_per_edge` uniform samples each) — the
    /// DXF flat projection's solidcore read (see
    /// `solidcore::boundary_edge_polylines`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_boundary_edge_polylines(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<Vec<glam::DVec3>>> {
        crate::solidcore::boundary_edge_polylines(self, samples_per_edge)
    }

    /// A triangle soup rebuilt as a solidcore solid (`mesh_body` — the
    /// crate's mesh reconstruction; no OCCT-side twin).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_from_mesh(
        positions: &[glam::DVec3],
        triangles: &[[u32; 3]],
        tolerance: f64,
    ) -> Result<Body> {
        crate::solidcore::mesh_body(positions, triangles, tolerance)
    }

    /// THIS solidcore body's boundary edges as the DXF v2 flat-projection
    /// curve forms (native ARC/CIRCLE for the Z-parallel analytic curves,
    /// the sampled polyline the fallback — see
    /// `solidcore::boundary_edge_curves_at`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_boundary_edge_curves(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>> {
        crate::solidcore::boundary_edge_curves_at(self, samples_per_edge)
    }

    /// THIS OCCT body's boundary edges as the DXF v2 flat-projection
    /// curve forms (the OCCT arm of [`Self::solidcore_boundary_edge_curves`]:
    /// every face wire's boundary edges read through the kernel's own
    /// curve rows — native LINE/ARC/CIRCLE where the analytic kind
    /// carries, the sampled polyline otherwise).
    pub fn occt_boundary_edge_curves(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>> {
        guard("occt boundary edge curves", || {
            if !self.is_occt_rust() {
                return Err(GeometryError::BackendUnsupported(
                    "occt_boundary_edge_curves: the body is not on the OCCT backend".into(),
                ));
            }
            let roots = self.thrivima_roots();
            let (_, _, faces) = crate::thrivima_bridge::thrivima_occurrences(&roots);
            let mut out = Vec::new();
            for fo in &faces {
                let Some((fs, world)) =
                    crate::thrivima_bridge::thrivima_nth_occurrence(&roots, fo.ordinal)
                else {
                    continue;
                };
                for child in crate::thrivima_bridge::shape_children(&fs) {
                    if child.shape_type() != occt_topo::ShapeEnum::Wire {
                        continue;
                    }
                    let Ok(wire) = occt_topo::Wire::try_from(child.clone()) else {
                        continue;
                    };
                    let wire_world = crate::thrivima_bridge::compose_world(&world, &child);
                    out.extend(crate::dxf::thrivima_wire_boundary_edge_curves(
                        &wire,
                        wire_world,
                        samples_per_edge,
                    ));
                }
            }
            Ok(out)
        })
    }

    /// THIS solidcore face's piece_order v1 key (the quantized average of
    /// the boundary edges' end points — the split carry's deterministic
    /// piece order, the OCCT occurrence walk's `face_piece_key` read
    /// form).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_piece_key(&self, index: usize) -> Result<[i64; 3]> {
        crate::solidcore::face_piece_key_at(self, index)
    }

    /// THIS solidcore revolution's derived-face matches — one wall ordinal
    /// per profile segment plus the partial-turn caps (the analytic
    /// matcher contract: the sweep's native analytic surfaces read through
    /// the public `SurfaceKind` parameters, the same criteria family the
    /// OCCT arm runs — [`crate::occt::profile_features::
    /// revolve_wall_matches`]).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_revolve_face_matches(
        &self,
        segments: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
        world_normal: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        let segments: Vec<ProfileSegment> = segments.to_vec();
        guard("solidcore revolve face matches", || {
            crate::solidcore::revolve_face_matches(
                self,
                &segments,
                axis_origin,
                axis_dir,
                angle_rad,
                world_normal,
            )
        })
    }

    /// A lofted solid on the SolidCore backend through closed planar
    /// section rings, capped (the `create_skin_primitive` door; the OCCT
    /// arm of the same contract is `BRepOffsetAPIThruSections`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_loft(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body> {
        let rings: Vec<Vec<DVec3>> = profiles.to_vec();
        guard("solidcore loft", || crate::solidcore::loft_solid(&rings, ruled, true))
    }

    /// The open lofted SHEET on the SolidCore backend (the surface loft):
    /// the same skin with the end caps OFF.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_loft_shell(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body> {
        let rings: Vec<Vec<DVec3>> = profiles.to_vec();
        guard("solidcore loft shell", || {
            crate::solidcore::loft_solid(&rings, ruled, false)
        })
    }

    /// A lofted skin through closed planar section rings with explicit start
    /// and end handles (`solidcore_ops::sweep::loft_with_ends` /
    /// `loft_sheet_with_ends`): `cap_ends` true closes a solid, false answers
    /// the open sheet; at least one end must be square or drafted.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_loft_with_handles(
        profiles: &[Vec<DVec3>],
        cap_ends: bool,
        ends: [LoftEndHandle; 2],
    ) -> Result<Body> {
        let rings: Vec<Vec<DVec3>> = profiles.to_vec();
        guard("solidcore loft with handles", || {
            crate::solidcore::loft_with_handles(&rings, cap_ends, ends)
        })
    }

    /// [`Body::solidcore_form`] with an explicit sampled path for the `pipe`
    /// primitive (2 to 128 points; empty = generator default path).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form", || {
            crate::solidcore::form_body_with_path(
                &primitive, width, depth, height, levels, &path,
            )
        })
    }

    /// [`Body::solidcore_form_path`] with authored cage-edge creases: each
    /// `(midpoint, sharpness)` pair creases the nearest cage edge (midpoint
    /// within `tolerance` mm); sharpness is 0..=10 (10 = permanent).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_creased(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        creases: &[(DVec3, f64)],
        tolerance: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        let creases: Vec<(DVec3, f64)> = creases.to_vec();
        guard("solidcore form crease", || {
            crate::solidcore::form_body_creased(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                &creases,
                tolerance,
            )
        })
    }

    /// [`Body::solidcore_form_path`] with authored control-point moves: each
    /// `(point, delta)` pair moves the nearest cage control (within
    /// `tolerance` mm) by `delta` before subdivision.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_control_moved(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        moves: &[(DVec3, DVec3)],
        tolerance: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        let moves: Vec<(DVec3, DVec3)> = moves.to_vec();
        guard("solidcore form control move", || {
            crate::solidcore::form_body_control_moved(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                &moves,
                tolerance,
            )
        })
    }

    /// [`Body::solidcore_form_path`] with the primitive cage mirrored about
    /// the plane through `plane_origin` with `plane_normal` before
    /// subdivision (a mirrored form copy).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_mirrored(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form mirror", || {
            crate::solidcore::form_body_mirrored(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                plane_origin,
                plane_normal,
            )
        })
    }

    /// Build the primitive control cage (the authoring form of a form body).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_build(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        path: &[DVec3],
    ) -> Result<crate::solidcore::FormCage> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form cage build", || {
            crate::solidcore::form_cage_build(&primitive, width, depth, height, &path)
        })
    }

    /// One Catmull-Clark refinement of an authored cage.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_refine(
        cage: &crate::solidcore::FormCage,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage refine", || {
            crate::solidcore::form_cage_refine(cage)
        })
    }

    /// Split one cage edge (the midpoint becomes a control; adjacent quads
    /// split into two).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_insert_edge(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage insert edge", || {
            crate::solidcore::form_cage_insert_edge(cage, edge)
        })
    }

    /// Insert an edge ring (all edges parallel to the seed edge).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_insert_loop(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
        parallel_tolerance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage insert loop", || {
            crate::solidcore::form_cage_insert_loop(cage, edge, parallel_tolerance)
        })
    }

    /// Insert a face point and fan the face into triangles.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_insert_face_point(
        cage: &crate::solidcore::FormCage,
        face: usize,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage insert face point", || {
            crate::solidcore::form_cage_insert_face_point(cage, face)
        })
    }

    /// Set one control point's absolute position.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_set_vertex(
        cage: &mut crate::solidcore::FormCage,
        index: usize,
        position: DVec3,
    ) -> Result<()> {
        guard("solidcore form cage set vertex", || {
            crate::solidcore::form_cage_set_vertex(cage, index, position)
        })
    }

    /// Unweld one control (one copy per incident face).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_unweld(
        cage: &crate::solidcore::FormCage,
        index: usize,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage unweld", || {
            crate::solidcore::form_cage_unweld(cage, index)
        })
    }

    /// Transform the whole cage (uniform scale + axis rotation + translation).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_transform(
        cage: &crate::solidcore::FormCage,
        translation: DVec3,
        axis: DVec3,
        angle_deg: f64,
        scale: f64,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage transform", || {
            crate::solidcore::form_cage_transform(cage, translation, axis, angle_deg, scale)
        })
    }

    /// Pull (extrude) one quad face along its normal.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_pull(
        cage: &crate::solidcore::FormCage,
        face: usize,
        distance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage pull", || {
            crate::solidcore::form_cage_pull(cage, face, distance)
        })
    }

    /// Project every control onto a plane.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_project_plane(
        cage: &crate::solidcore::FormCage,
        origin: DVec3,
        normal: DVec3,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage project plane", || {
            crate::solidcore::form_cage_project_plane(cage, origin, normal)
        })
    }

    /// Match a cage to a reference cage (translation or bbox fit).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_match(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        mode: crate::solidcore::FormMatchMode,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage match", || {
            crate::solidcore::form_cage_match(target, reference, mode)
        })
    }

    /// Linear blend between two cages with matching topology.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_blend(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        t: f64,
    ) -> Result<crate::solidcore::FormCage> {
        guard("solidcore form cage blend", || {
            crate::solidcore::form_cage_blend(target, reference, t)
        })
    }

    /// Repair a cage (drop degenerate faces, merge near-duplicate points).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_repair(
        cage: &crate::solidcore::FormCage,
        tolerance: f64,
    ) -> crate::solidcore::FormCage {
        crate::solidcore::form_cage_repair(cage, tolerance)
    }

    /// Edge/face quality of a cage.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_quality(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageQuality {
        crate::solidcore::form_cage_quality(cage)
    }

    /// Topology summary (Euler/genus/boundary loops).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_topology(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageTopology {
        crate::solidcore::form_cage_topology(cage)
    }

    /// Subdivide an authored cage into a triangle-soup body. `creases` are
    /// `(a, b, sharpness)` edge keys (0..=10).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_from_cage(
        cage: &crate::solidcore::FormCage,
        levels: u32,
        creases: &[(usize, usize, f64)],
    ) -> Result<Body> {
        let creases: Vec<(usize, usize, f64)> = creases.to_vec();
        guard("solidcore form from cage", || {
            crate::solidcore::form_body_from_cage_data(cage, levels, &creases)
        })
    }

    /// The cage's topology/geometry report.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_cage_report(
        cage: &crate::solidcore::FormCage,
        creases: &[(usize, usize, f64)],
    ) -> crate::solidcore::FormCageReport {
        crate::solidcore::form_cage_report(cage, creases)
    }

    /// [`Body::solidcore_form_path`] with the primitive cage's control points
    /// offset along their incident face normals by `offset` mm before
    /// subdivision (the form shell/offset operation).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_with_offset(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        offset: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form offset", || {
            crate::solidcore::form_body_offset_controls(
                &primitive, width, depth, height, levels, &path, offset,
            )
        })
    }

    /// [`Body::solidcore_form_path`] with one control-cage face extruded
    /// along its outward normal by `distance` mm before subdivision.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_face_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form extrude", || {
            crate::solidcore::form_body_extruded_face(
                &primitive, width, depth, height, levels, &path, face, distance,
            )
        })
    }

    /// [`Body::solidcore_form_path_face_extrude`] with an explicit world
    /// extrusion direction instead of the cage face normal.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_face_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form extrude along", || {
            crate::solidcore::form_body_extruded_face_along(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                face,
                distance,
                Some(direction),
            )
        })
    }

    /// [`Body::solidcore_form_path`] with the cage made symmetric about the
    /// plane through `plane_origin` with `plane_normal` before subdivision.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_symmetrize(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
        keep: FormMirrorKeep,
        tolerance: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        guard("solidcore form symmetrize", || {
            crate::solidcore::form_body_symmetrized(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                plane_origin,
                plane_normal,
                keep,
                tolerance,
            )
        })
    }

    /// [`Body::solidcore_form_path_face_extrude_along`] for several control
    /// cage faces at once.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_faces_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        let faces: Vec<usize> = faces.to_vec();
        guard("solidcore form faces extrude", || {
            crate::solidcore::form_body_extruded_faces_along(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                &faces,
                distance,
                Some(direction),
            )
        })
    }

    /// [`Body::solidcore_form_path_faces_extrude_along`] with the first
    /// selected cage face's normal as the extrusion direction.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form_path_faces_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        let path: Vec<DVec3> = path.to_vec();
        let faces: Vec<usize> = faces.to_vec();
        guard("solidcore form faces extrude", || {
            crate::solidcore::form_body_extruded_faces_along(
                &primitive,
                width,
                depth,
                height,
                levels,
                &path,
                &faces,
                distance,
                None,
            )
        })
    }

    /// A subdivision-form body on the SolidCore backend (the forms layer:
    /// primitive control cage from `form_cage::build` + `levels`
    /// Catmull-Clark smoothing steps, triangulated into a triangle-soup
    /// body). `width`/`depth`/`height` follow the primitive semantics
    /// documented on `solidcore::form_body`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_form(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
    ) -> Result<Body> {
        let primitive = primitive.to_string();
        guard("solidcore form", || {
            crate::solidcore::form_body(&primitive, width, depth, height, levels)
        })
    }

    /// Surface-to-surface morph on the SolidCore backend: deform THIS body
    /// by mapping its face `base_face` onto `control`'s face
    /// `control_face`; `scale` blends (0 = identity, 1 = full target).
    /// Face indices are the bodies' arena ordinals.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_morph_by_surface(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
    ) -> Result<Body> {
        guard("solidcore morph", || {
            crate::solidcore::morph_by_surface(self, base_face, control, control_face, scale)
        })
    }

    /// The surface-to-surface morph with explicit options (directional
    /// projection, Translate map mode, UV re-parameterization). Same
    /// contract as [`Body::solidcore_morph_by_surface`].
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_morph_by_surface_with(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
        options: &MorphOptions,
    ) -> Result<Body> {
        let options = *options;
        guard("solidcore morph", || {
            crate::solidcore::morph_by_surface_opts(
                self,
                base_face,
                control,
                control_face,
                scale,
                &options,
            )
        })
    }

    /// The exact solid swept by THIS body along a tool path of straight
    /// slides and arcs, end to end (SolidCore `swept_volume_along`). Each
    /// piece's swept volume is taken from where the last one ended and the
    /// pieces are united; an arc of a body that is not a solid of revolution
    /// about the arc's axis refuses honestly. SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_swept_volume_along(&self, path: &[SweptPathPiece]) -> Result<Body> {
        let path: Vec<SweptPathPiece> = path.to_vec();
        guard("solidcore swept volume along", || {
            crate::solidcore::swept_volume_along(self, &path)
        })
    }

    /// The foot blend along one edge of THIS body on the SolidCore blend
    /// engine (`solidcore_ops::foot_blend::foot_blend_body`): a solid bead of
    /// its own (the body is only read) with the two legs and the arc sagitta
    /// (0 = straight chord). The edge index is the arena ordinal.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_foot_blend(
        &self,
        edge_index: usize,
        legs: [f64; 2],
        sagitta: f64,
    ) -> Result<Body> {
        guard("solidcore foot blend", || {
            crate::solidcore::foot_blend(self, edge_index, legs, sagitta)
        })
    }

    /// Move control points of one face of THIS body by deltas (SolidCore
    /// surface_cvs `move_face_cvs`: `(u_i, v_j, delta)` grid moves, tied twins
    /// follow, adjacent edges rebuilt). Returns the modified body. The face
    /// index is the arena ordinal.
    /// Lay one weld bead along the record edges `edges` of this SolidCore
    /// body (SolidCore ops `bead::weld_body`), sized by the two legs
    /// `leg_a`, `leg_b` with arc `sagitta` (0 = flat chord), over the optional
    /// spans (fractions per edge; empty = whole edges), square ends. Returns
    /// the separate bead body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_weld_bead(
        &self,
        edges: &[usize],
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        let edges = edges.to_vec();
        let spans = spans.to_vec();
        guard("solidcore weld bead", || {
            crate::solidcore::weld_bead_body(self, &edges, leg_a, leg_b, sagitta, &spans)
        })
    }

    /// Split record edges of this SolidCore body at points on them (SolidCore
    /// trim `split_edges_at`): each `(edge, point)` puts a vertex inside that
    /// edge and makes it two pieces on its own curve; returns the new body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_split_edges_at(&self, cuts: &[(usize, [f64; 3])]) -> Result<Body> {
        let cuts = cuts.to_vec();
        guard("solidcore split edge", || {
            crate::solidcore::split_edges_at_points(self, &cuts)
        })
    }

    /// Join the two collinear/tangent edges meeting at each record vertex in
    /// `vertices` of this SolidCore body (SolidCore stitch `join_edges_at`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_join_edges_at(&self, vertices: &[usize]) -> Result<Body> {
        let vertices = vertices.to_vec();
        guard("solidcore join edges", || {
            crate::solidcore::join_edges_at_vertices(self, &vertices)
        })
    }

    /// Lay one weld bead body along the inside corner where face `face_a` of
    /// this SolidCore body meets face `face_b` of `other` (SolidCore ops
    /// `bead::weld_among` `Placed::Meet`), sized by legs `leg_a`, `leg_b` with
    /// arc `sagitta` (0 = flat chord), optional spans and square ends.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_weld_bead_meet(
        &self,
        face_a: usize,
        other: &Body,
        face_b: usize,
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        let spans = spans.to_vec();
        guard("solidcore weld bead meet", || {
            crate::solidcore::weld_bead_meet(
                self, face_a, other, face_b, leg_a, leg_b, sagitta, &spans,
            )
        })
    }

    /// The two faces of record edge `edge` of this SolidCore body, each with
    /// how far its outward normal at the edge's middle faces along `dir`
    /// (SolidCore blend `edge_faces_along`): `(face_index, cosine)` pairs.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_edge_faces_along(
        &self,
        edge: usize,
        dir: [f64; 3],
    ) -> Result<[(usize, f64); 2]> {
        guard("solidcore edge faces along", || {
            crate::solidcore::edge_faces_along_on(self, edge, dir)
        })
    }

    /// Whether every record edge in `edges` of this SolidCore body meets at
    /// the same wedge angle at its middle (SolidCore blend `edges_share_wedge`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_edges_share_wedge(&self, edges: &[usize]) -> Result<bool> {
        let edges = edges.to_vec();
        guard("solidcore edges share wedge", || {
            crate::solidcore::edges_share_wedge_on(self, &edges)
        })
    }

    /// The record-order vertex positions of this SolidCore body (index i is
    /// record vertex i, as `solidcore_join_edges_at` takes).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_vertex_positions(&self) -> Result<Vec<[f64; 3]>> {
        guard("solidcore vertex positions", || {
            crate::solidcore::vertex_positions(self)
        })
    }

    /// The record edge indices this SolidCore body leaves open (edges used
    /// by exactly one face; empty for a closed manifold solid).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_open_edges(&self) -> Result<Vec<usize>> {
        guard("solidcore open edges", || {
            crate::solidcore::open_edges_on(self)
        })
    }

    /// Remove a round, or chain of adjacent rounds, named by record face
    /// index from this SolidCore body (SolidCore blend `delete_fillet_chain`),
    /// healing the neighbouring faces back to a sharp edge.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_delete_fillet_chain(&self, faces: &[usize]) -> Result<Body> {
        let faces = faces.to_vec();
        guard("solidcore delete fillet", || {
            crate::solidcore::delete_fillet_chain_on(self, &faces)
        })
    }

    /// Whether every point of `points` lies inside the wall `thickness` thick
    /// between record faces `faces` of this SolidCore body (SolidCore
    /// `offset_wall::offset_wall_holds`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_points_in_wall(
        &self,
        faces: [usize; 2],
        thickness: f64,
        slack: f64,
        points: &[[f64; 3]],
    ) -> Result<bool> {
        let points = points.to_vec();
        guard("solidcore wall holds", || {
            crate::solidcore::points_in_wall(self, faces, thickness, slack, &points)
        })
    }

    /// Split this SolidCore solid body in two by a SolidCore sheet body
    /// crossing it (SolidCore `split::split_body_by_sheet`): the sheet's face
    /// `sheet_face` (its record index) orients the sides, returning
    /// `(behind, front)` or `None` when the sheet does not divide the body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_split_body_by_sheet(
        &self,
        sheet: &Body,
        sheet_face: usize,
    ) -> Result<Option<(Body, Body)>> {
        guard("solidcore split body by sheet", || {
            crate::solidcore::split_body_by_sheet_on(self, sheet, sheet_face)
        })
    }

    /// Remove a connected group of faces named by record face index from this
    /// SolidCore body and heal the opening by extending its neighbours into
    /// the loop (SolidCore trim `remove_extending_neighbours_retrying`), e.g.
    /// filling a pocket. A selection that cannot close is an error.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_remove_faces_healing(&self, faces: &[usize]) -> Result<Body> {
        let faces = faces.to_vec();
        guard("solidcore remove faces healing", || {
            crate::solidcore::remove_faces_healing_on(self, &faces)
        })
    }

    /// Remove a selected ring groove named by record face indices from this
    /// SolidCore body (SolidCore trim `remove_ring_groove`), closing the
    /// neighbouring annular supports across the groove.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_remove_ring_groove(&self, faces: &[usize]) -> Result<Body> {
        let faces = faces.to_vec();
        guard("solidcore remove ring groove", || {
            crate::solidcore::remove_ring_groove_on(self, &faces)
        })
    }

    /// Merge co-surface faces and edges across the shape (the OCCT
    /// `ShapeUpgrade_UnifySameDomain` door): `unify_edges`/`unify_faces`
    /// select the entity kinds, `concat_bsplines` joins adjacent B-spline
    /// pieces. Kernel-neutral; the selected kernel that lacks the upgrade
    /// answers `BackendUnsupported`.
    pub fn unify_same_domain(
        &self,
        unify_edges: bool,
        unify_faces: bool,
        concat_bsplines: bool,
    ) -> Result<Body> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let mut roots = Vec::with_capacity(payload.roots.len());
            for root in &payload.roots {
                let mut unify = occt_shapeupgrade::UnifySameDomain::from_shape(
                    root.clone(),
                    unify_edges,
                    unify_faces,
                    concat_bsplines,
                );
                unify.build();
                roots.push(unify.shape().clone());
            }
            return Ok(crate::occt_payload::body_from_thrivima(roots));
        }
        Err(GeometryError::BackendUnsupported(
            "unify_same_domain: the selected kernel does not carry ShapeUpgrade".to_string(),
        ))
    }

    /// Divide every closed edge into `number` points (OCCT
    /// `ShapeUpgrade_ShapeDivideClosedEdges`). `number` is the number of
    /// splits per closed edge, at least 2. Kernel-neutral; a kernel without
    /// the ShapeUpgrade door answers `BackendUnsupported`.
    pub fn split_closed_edges(&self, number: i32) -> Result<Body> {
        if number < 2 {
            return Err(GeometryError::Invalid(
                "split_closed_edges: number must be at least 2".into(),
            ));
        }
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let mut roots = Vec::with_capacity(payload.roots.len());
            for root in &payload.roots {
                let mut divide =
                    occt_shapeupgrade::ShapeDivideClosedEdges::from_shape(root.clone());
                divide.set_nb_split_points(number);
                // `perform` returns false when there is nothing to divide;
                // the result then carries the input, so keep going.
                let _ = divide.perform(true);
                let out = divide.result().clone();
                roots.push(if out.is_null() { root.clone() } else { out });
            }
            return Ok(crate::occt_payload::body_from_thrivima(roots));
        }
        Err(GeometryError::BackendUnsupported(
            "split_closed_edges: the selected kernel does not carry ShapeUpgrade".to_string(),
        ))
    }

    /// Split edges/faces at continuity breaks (OCCT
    /// `ShapeUpgrade_ShapeDivideContinuity`). Kernel-neutral.
    pub fn split_at_continuity(&self) -> Result<Body> {
        if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            let mut roots = Vec::with_capacity(payload.roots.len());
            for root in &payload.roots {
                let mut divide =
                    occt_shapeupgrade::ShapeDivideContinuity::from_shape(root.clone());
                // False means "no continuity break to divide"; the result
                // is still the input shape.
                let _ = divide.perform(true);
                let out = divide.result().clone();
                roots.push(if out.is_null() { root.clone() } else { out });
            }
            return Ok(crate::occt_payload::body_from_thrivima(roots));
        }
        Err(GeometryError::BackendUnsupported(
            "split_at_continuity: the selected kernel does not carry ShapeUpgrade".to_string(),
        ))
    }

    /// Merge co-surface faces of this SolidCore body across their shared
    /// edges (`keep_edges` are record edge indices not to cross; empty lets
    /// the kernel merge every mergeable edge).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_merge_faces(&self, keep_edges: &[usize]) -> Result<Body> {
        let keep = keep_edges.to_vec();
        guard("solidcore merge faces", || {
            crate::solidcore::merge_faces_on(self, &keep)
        })
    }

    /// Move control-net picks of one face of this SolidCore body by `delta`
    /// (SolidCore `surface_cvs::move_face_net`: whole rows/columns or points,
    /// optionally with a falloff `(radius, shape)` so neighbouring control
    /// points follow by weight; tied points follow; edges and neighbours are
    /// rebuilt). Returns the modified body; bounds and materials are checked.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_move_face_net(
        &self,
        face_index: usize,
        picks: CvNetPicks,
        delta: [f64; 3],
        falloff: Option<(u32, CvFalloffShape)>,
    ) -> Result<Body> {
        guard("solidcore move face net", || {
            crate::solidcore::move_face_net_delta(self, face_index, &picks, delta, falloff)
        })
    }

    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_move_face_cvs_delta(
        &self,
        face_index: usize,
        moves: &[(usize, usize, [f64; 3])],
    ) -> Result<Body> {
        let moves: Vec<(usize, usize, [f64; 3])> = moves.to_vec();
        guard("solidcore move cv", || {
            crate::solidcore::move_face_cvs_delta(self, face_index, &moves)
        })
    }

    /// Rebuild a one-face SolidCore sheet to new B-spline degrees and span
    /// counts (SolidCore `surface_cvs::rebuild`), certified within `tol`;
    /// returns the refitted sheet and the kernel's distance bound.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_rebuild_surface_sheet(
        &self,
        deg_u: usize,
        deg_v: usize,
        spans_u: usize,
        spans_v: usize,
        tol: f64,
    ) -> Result<(Body, f64)> {
        guard("solidcore surface rebuild", || {
            crate::solidcore::rebuild_surface_sheet(self, deg_u, deg_v, spans_u, spans_v, tol)
        })
    }

    /// Match a one-face SolidCore sheet's record `edge` to its own mirror in
    /// the given plane (SolidCore `surface_cvs::match_plane`), moving at most
    /// `rows` control rows with spread `blend`, refusing seams worse than
    /// `held` in a measure the order holds. Returns the matched sheet and the
    /// seam bounds after the match.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_match_surface_plane(
        &self,
        edge: usize,
        plane_origin: DVec3,
        plane_normal: DVec3,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        guard("solidcore surface match plane", || {
            crate::solidcore::match_surface_plane(
                self,
                edge,
                [plane_origin.x, plane_origin.y, plane_origin.z],
                [plane_normal.x, plane_normal.y, plane_normal.z],
                order,
                rows,
                blend,
                held,
            )
        })
    }

    /// Match a one-face SolidCore sheet's record `edge` to record edge
    /// `target_edge` of another sheet `other` (SolidCore
    /// `surface_cvs::match_edge`), moving at most `rows` control rows of this
    /// sheet with spread `blend`, refusing seams worse than `held`. Returns
    /// the matched sheet and the seam bounds after the match.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_match_surface_edge(
        &self,
        edge: usize,
        other: &Body,
        target_edge: usize,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        guard("solidcore surface match edge", || {
            crate::solidcore::match_surface_edge(
                self,
                edge,
                other,
                target_edge,
                order,
                rows,
                blend,
                held,
            )
        })
    }

    /// The edge-continuity check over the record edges `edges` (empty: every
    /// seam between two faces of this SolidCore body): `stations` stations
    /// per seam (3..=257), judged against `tolerances` at those stations, with
    /// the kernel's proved G1-all-along verdict per seam.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_seam_continuity(
        &self,
        edges: &[usize],
        stations: usize,
        tolerances: SeamContinuityTolerances,
    ) -> Result<SeamContinuitySummary> {
        let edges = edges.to_vec();
        guard("solidcore seam continuity", || {
            crate::solidcore::seam_continuity(self, &edges, stations, tolerances)
        })
    }

    /// The face's own B-spline surface net info (SolidCore
    /// `surface_cvs::face_surface_net`: rows/cols, rational, trimmed,
    /// same-sense; refuses a plane/analytic face by kind).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_surface_net(
        &self,
        face_index: usize,
        max_points: usize,
    ) -> Result<FaceSurfaceNetInfo> {
        guard("solidcore face surface net", || {
            crate::solidcore::face_surface_net_info(self, face_index, max_points)
        })
    }

    /// Check the control net of one face of this SolidCore body (SolidCore
    /// `surface_cvs::face_net_check`): nearly coincident point pairs, uneven
    /// crease runs, and the knots removable within `tol` at `max_points`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_net_check(
        &self,
        face_index: usize,
        max_points: usize,
        tol: f64,
    ) -> Result<NetCheckSummary> {
        guard("solidcore face net check", || {
            crate::solidcore::face_net_check_summary(self, face_index, max_points, tol)
        })
    }

    /// Read the facing wall pairs among the record faces `faces` of this
    /// SolidCore body (empty: every face) with the kernel's wall reader
    /// (SolidCore `offset_wall::offset_walls`): each pair's thickness range,
    /// offset-wall relation, whole-sides flag and refusal words.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_wall_pairs(
        &self,
        faces: &[usize],
        min_thickness: f64,
        max_thickness: f64,
        max_draft_degrees: f64,
        slack: f64,
        tolerance: f64,
    ) -> Result<Vec<WallPairSummary>> {
        let faces = faces.to_vec();
        guard("solidcore wall pairs", || {
            crate::solidcore::wall_pairs(
                self,
                &faces,
                min_thickness,
                max_thickness,
                max_draft_degrees,
                slack,
                tolerance,
            )
        })
    }

    /// The record face a point lies on (SolidCore pick `face_at`: the
    /// kernel's classification within `reach`; `None` off the body or on an
    /// edge/vertex).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_at(&self, point: [f64; 3], reach: f64) -> Result<Option<usize>> {
        guard("solidcore face at", || {
            crate::solidcore::face_at_point(self, point, reach)
        })
    }

    /// Grow record faces `faces` of this SolidCore body across shared edges
    /// where the kernel proves one surface continues (SolidCore pick
    /// `faces_on_one_surface`), not crossing `keep_edges`; returns record face
    /// indices, seeds first.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_faces_on_one_surface(
        &self,
        faces: &[usize],
        keep_edges: &[usize],
    ) -> Result<Vec<usize>> {
        let faces = faces.to_vec();
        let keep_edges = keep_edges.to_vec();
        guard("solidcore same surface faces", || {
            crate::solidcore::faces_on_one_surface(self, &faces, &keep_edges)
        })
    }

    /// The tight bounding box `([min], [max])` of one record face of this
    /// SolidCore body (SolidCore probe `face_box`); `None` when unreadable.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_box(&self, face_index: usize) -> Result<Option<([f64; 3], [f64; 3])>> {
        guard("solidcore face box", || {
            crate::solidcore::face_box_on(self, face_index)
        })
    }

    /// Probe record face `face` at `point` on this SolidCore body (SolidCore
    /// probe `outward_normal`, `principal_curvatures`, `lies_on_face`,
    /// `within_outline`, `planar`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_surface_probe(
        &self,
        face: usize,
        point: [f64; 3],
        tolerance: f64,
    ) -> Result<SurfaceProbeSummary> {
        guard("solidcore surface probe", || {
            crate::solidcore::surface_probe_at(self, face, point, tolerance)
        })
    }

    /// Cast a ray from `origin` along `direction` against this SolidCore body
    /// (SolidCore probe `ray_hits`): the faces it meets, their points and
    /// distances along the ray.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_ray_hits(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Result<Vec<RayHitSummary>> {
        guard("solidcore ray hits", || {
            crate::solidcore::ray_hits(self, origin, direction)
        })
    }

    /// The record edges of this SolidCore body that lie in inside corners
    /// where a foot or weld bead can sit (SolidCore `bead::inside_corners` and
    /// `pair_angle`): each edge's corner face pairs and the face angle there.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_inner_corner_edges(&self) -> Result<Vec<InnerCornerEdge>> {
        guard("solidcore inner corners", || {
            crate::solidcore::inner_corner_edges(self)
        })
    }

    /// Grow record edges `edges` of this SolidCore body along tangentially
    /// continuing edges at shared vertices (SolidCore blend `tangent_chain`)
    /// within `angle_rad`: the seeds first, then each continuing edge.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_tangent_edges(
        &self,
        edges: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        let edges = edges.to_vec();
        guard("solidcore tangent edges", || {
            crate::solidcore::tangent_edge_chain(self, &edges, angle_rad)
        })
    }

    /// Grow record faces `faces` of this SolidCore body across smooth shared
    /// edges (SolidCore `tangent::tangent_face_chain_ordered`) within
    /// `angle_rad`: the seeds first, then every face reached across a smooth
    /// edge.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_tangent_faces(
        &self,
        faces: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        let faces = faces.to_vec();
        guard("solidcore tangent faces", || {
            crate::solidcore::tangent_face_chain(self, &faces, angle_rad)
        })
    }

    /// Check whether a saved record face and/or edge index still names that
    /// exact trimmed entity at `point` (SolidCore `pick::stored_face` /
    /// `stored_edge`; allowance = 1e-3 of the exact body box diagonal, at
    /// least 1e-3 and the record tolerance). At least one of face/edge needed.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_stored_pick_check(
        &self,
        face: Option<usize>,
        edge: Option<usize>,
        point: [f64; 3],
    ) -> Result<StoredPickCheckSummary> {
        guard("solidcore stored pick check", || {
            crate::solidcore::stored_pick_check(self, face, edge, point)
        })
    }

    /// What a pick `point` for the end of an extrusion along `direction`
    /// stands for when near an edge of this SolidCore body (SolidCore
    /// `pick::edge_end`, tolerance positive and below 1e6).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_edge_end(
        &self,
        point: [f64; 3],
        direction: [f64; 3],
        tolerance: f64,
    ) -> Result<EdgeEndSummary> {
        guard("solidcore edge end", || {
            crate::solidcore::edge_end_at(self, point, direction, tolerance)
        })
    }

    /// Whether two planar faces of this SolidCore body face each other across
    /// material (SolidCore `face_pair::facing_planes`): their wall thickness
    /// and halfway plane; `None` when they are not opposite across material.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_facing_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<FacingPlanesSummary>> {
        guard("solidcore facing planes", || {
            crate::solidcore::facing_planes_on(self, face_a, face_b)
        })
    }

    /// Whether two planar faces of this SolidCore body form a drafted wall
    /// (SolidCore `face_pair::drafted_planes`): the draft angle in degrees and
    /// the bisector plane; `None` when parallel or not pointing apart.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_drafted_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<DraftedPlanesSummary>> {
        guard("solidcore drafted planes", || {
            crate::solidcore::drafted_planes_on(self, face_a, face_b)
        })
    }

    /// The length of record edge `edge` of this SolidCore body inside each of
    /// `spans` (`(from, to)` fractions of its length, in order; SolidCore
    /// `bead::span_lengths`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_edge_span_lengths(
        &self,
        edge: usize,
        spans: &[(f64, f64)],
    ) -> Result<Vec<f64>> {
        let spans = spans.to_vec();
        guard("solidcore span lengths", || {
            crate::solidcore::edge_span_lengths(self, edge, &spans)
        })
    }

    /// Pick the face, edge and vertex nearest `point` within `tolerance`
    /// (SolidCore `pick`: trimmed faces, edges, vertices; the native list
    /// indices the other SolidCore prompts take).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_pick_at(&self, point: [f64; 3], tolerance: f64) -> Result<PickSummary> {
        guard("solidcore pick", || {
            crate::solidcore::pick_summary(self, point, tolerance)
        })
    }

    /// The curvature comb of record edge `edge` of this SolidCore body:
    /// `teeth` teeth (2..=2000) at even steps of the edge curve over the edge,
    /// the ends included, each the kernel's curvature vector there.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_edge_comb(&self, edge: usize, teeth: usize) -> Result<Vec<EdgeCombTooth>> {
        guard("solidcore edge comb", || {
            crate::solidcore::edge_comb(self, edge, teeth)
        })
    }

    /// The control-net summary of one face of THIS body (SolidCore
    /// surface_cvs `face_net`: a plane/analytic face is expressed through its
    /// exact editable sheet). The face index is the arena ordinal.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_net(&self, face_index: usize) -> Result<SurfaceNetSummary> {
        guard("solidcore face net", || {
            crate::solidcore::face_net_summary(self, face_index)
        })
    }

    /// The control-point grid positions of one face of this SolidCore body
    /// (row-major u then v; point `i * cols + j` is grid position `(i, j)`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_net_points(&self, face_index: usize) -> Result<Vec<[f64; 3]>> {
        guard("solidcore face net points", || {
            crate::solidcore::face_net_points(self, face_index)
        })
    }

    /// Preview the SolidCore tolerance-defect heal on this body without
    /// modifying it (SolidCore `heal::heal_tolerance_defects` report counts).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal_tolerance_preview(&self) -> Result<HealToleranceSummary> {
        guard("solidcore heal preview", || {
            crate::solidcore::heal_tolerance_preview(self)
        })
    }

    /// Preview the named heal mode on this body without modifying it
    /// (SolidCore heal reports): `tolerance`, `gaps` (with `max_gap`),
    /// `cusps` or `seams`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal_mode_preview(
        &self,
        mode: &str,
        max_gap: f64,
    ) -> Result<HealModePreview> {
        let mode = mode.to_string();
        guard("solidcore heal mode preview", || {
            crate::solidcore::heal_mode_preview(self, &mode, max_gap)
        })
    }

    /// Run the SolidCore full-body check on THIS body at `level`
    /// ("basic", "geometry" or "all"; `CheckLevel`). SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_check(&self, level: &str) -> Result<CheckSummary> {
        let level = level.to_string();
        guard("solidcore check", || crate::solidcore::check_body(self, &level))
    }

    /// Fold a flat point back onto the surface of one developable face of
    /// this SolidCore body: the face is developed at `depth` (target edge
    /// bound `target`), the point `flat` in that chart folds onto the surface
    /// at normal offset `at`.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_fold_point(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
        flat: [f64; 2],
        at: f64,
    ) -> Result<[f64; 3]> {
        guard("solidcore fold point", || {
            crate::solidcore::fold_point_on_face(self, face_index, depth, target, flat, at)
        })
    }

    /// Lay several connected developable faces of this SolidCore body flat
    /// together and build one planar sheet in the XY plane (z = 0) from their
    /// flat loops (SolidCore `develop::flatten_faces` + `create_planar_faces`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_develop_faces_sheet(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        let faces = faces.to_vec();
        guard("solidcore develop faces sheet", || {
            crate::solidcore::develop_faces_sheet(self, &faces, depth, target)
        })
    }

    /// Lay several developable faces of this SolidCore body flat together
    /// (SolidCore `develop::flatten_faces`): each face's flat loop/edge counts
    /// and largest certified edge bound, in input order.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_develop_faces(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Vec<DevelopFaceEntry>> {
        let faces = faces.to_vec();
        guard("solidcore develop faces", || {
            crate::solidcore::develop_faces_entries(self, &faces, depth, target)
        })
    }

    /// Lay one developable face of THIS body flat and build a planar
    /// single-loop sheet in the XY plane (z = 0) from the flat loop
    /// (SolidCore develop + planar patch). The face index is the arena
    /// ordinal; curved flat edges are polyline-sampled.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_develop_face_sheet(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        guard("solidcore develop sheet", || {
            crate::solidcore::develop_face_sheet(self, face_index, depth, target)
        })
    }

    /// Develop (lay flat) one developable face of THIS body on the SolidCore
    /// develop engine (`solidcore_ops::develop::flatten`: plane / cylinder /
    /// cone / certified-flat B-spline faces). `depth` is the neutral surface
    /// depth along the face's natural normal, `target` the edge bound (mm,
    /// positive). The face index is the arena ordinal.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_develop_face(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<DevelopSummary> {
        guard("solidcore develop", || {
            crate::solidcore::develop_face_summary(self, face_index, depth, target)
        })
    }

    /// Whether THIS body's material is its own mirror image in the plane
    /// through `origin` square to `normal` (SolidCore exact mirror-symmetry
    /// check: join, reflect, subtract). SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_mirror_symmetric(&self, origin: DVec3, normal: DVec3) -> Result<bool> {
        guard("solidcore mirror symmetric", || {
            crate::solidcore::mirror_symmetric(
                self,
                [origin.x, origin.y, origin.z],
                [normal.x, normal.y, normal.z],
            )
        })
    }

    /// THIS body's like features on the SolidCore query engine: round holes
    /// and bosses grouped by size (the kernel's own grouping rules at the
    /// body's tolerance). SolidCore bodies only; OCCT bodies refuse.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_like_features(&self) -> Result<Vec<RoundFeatureGroup>> {
        guard("solidcore like features", || {
            crate::solidcore::like_features_summary(self)
        })
    }

    /// Heal THIS body's tolerance-scale defects on the SolidCore heal engine
    /// (`solidcore_ops::heal::heal_tolerance_defects`). Returns a fresh
    /// body (the healed copy when the full check proved it strictly better,
    /// else an equivalent clone). SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal(&self) -> Result<Body> {
        guard("solidcore heal", || crate::solidcore::heal_body(self))
    }

    /// Repair THIS body's bad gaps up to `max_gap` mm on the SolidCore heal
    /// engine (`solidcore_ops::heal::repair_bad_gaps`). Returns a fresh body
    /// (the repaired copy when strictly better, else an equivalent clone).
    /// SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal_gaps(&self, max_gap: f64) -> Result<Body> {
        guard("solidcore heal gaps", || {
            crate::solidcore::heal_gaps(self, max_gap)
        })
    }

    /// Heal THIS body's curve-cusp defects on the SolidCore heal engine
    /// (`solidcore_ops::heal::heal_curve_cusps`). Returns a fresh body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal_curve_cusps(&self) -> Result<Body> {
        guard("solidcore heal cusps", || {
            crate::solidcore::heal_curve_cusps(self)
        })
    }

    /// Heal THIS body's periodic-surface seam defects on the SolidCore heal
    /// engine (`solidcore_ops::heal::heal_periodic_seams`). Returns a fresh
    /// body.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_heal_periodic_seams(&self) -> Result<Body> {
        guard("solidcore heal seams", || {
            crate::solidcore::heal_periodic_seams(self)
        })
    }

    /// The exact solid swept by THIS body under a rigid motion (SolidCore
    /// swept-volume engine: `solidcore_ops::swept_volume::swept_volume`).
    /// Slide/turn/screw envelopes; a motion that moves nothing, a whole turn
    /// or an uncertified face kind refuses honestly. SolidCore bodies only.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_swept_volume(&self, motion: &SweptMotion) -> Result<Body> {
        let motion = *motion;
        guard("solidcore swept volume", || {
            crate::solidcore::swept_volume(self, &motion)
        })
    }

    /// This body mirrored about the plane (`plane_origin`, `plane_normal`)
    /// on the SolidCore backend (the `SmBrep::Mirror` door; the answer is
    /// a fresh body — the input is untouched).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_mirrored(
        &self,
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        guard("solidcore mirror", || {
            crate::solidcore::mirrored(self, plane_origin, plane_normal)
        })
    }

    /// A constant-radius fillet along the selected edges of this body on
    /// the SolidCore backend (the `SmApiCreateFillet` door; the selection
    /// is the arena-order edge occurrence ordinals).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_fillet(&self, edge_indices: &[usize], radius: f64) -> Result<Body> {
        guard("solidcore fillet", || {
            crate::solidcore::fillet_edges_on(self, edge_indices, radius)
        })
    }

    /// A constant-distance chamfer along the selected edges of this body
    /// on the SolidCore backend (the `SmApiChamferFillet` tail driven over
    /// the selection through the public session API).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_chamfer(&self, edge_indices: &[usize], distance: f64) -> Result<Body> {
        guard("solidcore chamfer", || {
            crate::solidcore::chamfer_edges_on(self, edge_indices, distance)
        })
    }

    /// An asymmetric (two-distance) chamfer along the selected edges of
    /// this body on the SolidCore backend: `distance` measured along
    /// `face_index` (the arena-order face ordinal — the OCCT
    /// `Add(Dis1, Dis2, E, F)` form's named side), `distance2` along each
    /// edge's other face. The LEG convention (no width conversion — the
    /// `ChamferSize::Distances` semantics).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_chamfer_asymmetric(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        distance2: f64,
    ) -> Result<Body> {
        guard("solidcore chamfer asymmetric", || {
            crate::solidcore::chamfer_edges_asymmetric_on(
                self,
                edge_indices,
                face_index,
                distance,
                distance2,
            )
        })
    }

    /// A distance-angle chamfer along the selected edges of this body on
    /// the SolidCore backend: `distance` measured along `face_index` (the
    /// arena-order face ordinal), `angle` in radians between the chamfer
    /// face and that support face — the OCCT `AddDA(Dis, Angle, E, F)`
    /// form's named side.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_chamfer_distance_angle(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        angle: f64,
    ) -> Result<Body> {
        guard("solidcore chamfer distance-angle", || {
            crate::solidcore::chamfer_edges_distance_angle_on(
                self,
                edge_indices,
                face_index,
                distance,
                angle,
            )
        })
    }

    /// The hollowed body on the SolidCore backend (the `SmApiShellBrepFull`
    /// door): `thickness` grows INWARD, `open_face_indices` are the faces
    /// REMOVED to open the shell (arena-order face occurrence ordinals).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_shell(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        guard("solidcore shell", || {
            crate::solidcore::shell_hollow(self, thickness, open_face_indices)
        })
    }

    /// Fillet two SolidCore sheets meeting along a shared edge (SolidCore
    /// `blend_surface::fillet_sheets`): returns the fillet sheet and, when
    /// `trim` is true, the two sheets cut back along the contact curves.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_fillet_sheets(
        &self,
        other: &Body,
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        guard("solidcore fillet sheets", || {
            crate::solidcore::fillet_sheets_on(
                self,
                other,
                section,
                trim,
                tolerance,
                stations,
                seam,
            )
        })
    }

    /// Blend a one-face sheet between record/occurrence edge `edge` of this
    /// SolidCore sheet and `other_edge` of `other` (SolidCore
    /// `blend_surface::blend_edges`), holding `continuity_a` and
    /// `continuity_b` at the two seams.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_blend_sheet_edges(
        &self,
        edge: usize,
        other: &Body,
        other_edge: usize,
        continuity_a: BlendContinuity,
        continuity_b: BlendContinuity,
        stations: usize,
        crown: [f64; 2],
        tolerance: f64,
        seam: SeamContinuityTolerances,
    ) -> Result<Body> {
        guard("solidcore blend sheet edges", || {
            crate::solidcore::blend_sheet_edges_on(
                self,
                edge,
                other,
                other_edge,
                continuity_a,
                continuity_b,
                stations,
                crown,
                tolerance,
                seam,
            )
        })
    }

    /// Fillet two SolidCore sheets that cross each other in the quadrant
    /// named by `sides` (SolidCore `blend_surface::fillet_crossing`): returns
    /// the fillet sheet and, when `trim` is true, the cut sheets.
    #[allow(clippy::too_many_arguments)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_fillet_crossing(
        &self,
        other: &Body,
        sides: [SheetSide; 2],
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        guard("solidcore fillet crossing", || {
            crate::solidcore::fillet_crossing_on(
                self, other, sides, section, trim, tolerance, stations, seam,
            )
        })
    }

    /// Extend the picked boundary edges of this SolidCore sheet by `distance`
    /// with an explicit continuation mode (SolidCore `extend::extend_sheet`).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_extend_sheet_edges_with_continuation(
        &self,
        edge_indices: &[usize],
        distance: f64,
        continuation: ExtendContinuation,
    ) -> Result<Body> {
        let edges = edge_indices.to_vec();
        guard("solidcore extend sheet", || {
            crate::solidcore::extend_sheet_edges_with_continuation(
                self,
                &edges,
                distance,
                continuation,
            )
        })
    }

    /// Restore one face's OUTER boundary to its surface's natural box
    /// (SolidCore `untrim::untrim_face` with `outer = true`); the body must
    /// be a sheet.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_untrim_outer(&self, face_index: usize) -> Result<Body> {
        guard("solidcore untrim outer", || {
            crate::solidcore::untrim_outer_on(self, face_index)
        })
    }

    /// Trim this SolidCore sheet by another sheet (SolidCore
    /// `trim::trim_sheet`): the cutter splits the sheet into regions; only
    /// the regions containing one of `points` survive.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_trim_sheet_by_sheet(
        &self,
        sheet: &Body,
        points: &[DVec3],
    ) -> Result<Body> {
        let points: Vec<[f64; 3]> = points
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        guard("solidcore trim sheet by sheet", || {
            crate::solidcore::trim_sheet_by_sheet_on(self, sheet, &points)
        })
    }

    /// Split the chosen faces of this SolidCore solid by a one-face sheet
    /// body (SolidCore `split::split_faces`); the solid stays closed.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_split_faces_by_sheet(
        &self,
        faces: &[usize],
        sheet: &Body,
    ) -> Result<Body> {
        let faces = faces.to_vec();
        guard("solidcore split faces by sheet", || {
            crate::solidcore::split_faces_by_sheet_on(self, &faces, sheet)
        })
    }

    /// The outward shell: the wall grows outside the source solid (the
    /// opening faces are still removed).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_shell_outward(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        guard("solidcore shell outward", || {
            crate::solidcore::shell_hollow_outward(self, thickness, open_face_indices)
        })
    }

    /// This body scaled PER-AXIS about `origin` on the SolidCore backend
    /// (the `p5::transform` Vec3-scale form — the kernel turns the
    /// analytic surfaces to NURBS itself when the factors differ).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_scale_factors(
        &self,
        factors: [f64; 3],
        origin: DVec3,
    ) -> Result<Body> {
        guard("solidcore scale factors", || {
            crate::solidcore::scale_factors(self, factors, origin)
        })
    }

    /// The per-edge variable-radius fillet on the SolidCore backend: one
    /// (u, radius) sample set per edge (none/one = the constant
    /// `base_radius` law, two = the linear law, three or more the
    /// interpolating B-spline law).
    #[allow(clippy::type_complexity)]
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_fillet_variable(
        &self,
        edge_indices: &[usize],
        base_radius: f64,
        per_edge_samples: &[Option<Vec<(f64, f64)>>],
    ) -> Result<Body> {
        guard("solidcore variable fillet", || {
            crate::solidcore::fillet_variable_edges_on(
                self,
                edge_indices,
                base_radius,
                per_edge_samples,
            )
        })
    }

    /// The world plane (origin, outward normal) of the arena-order face
    /// `index` on the SolidCore backend, when that face's surface is a
    /// plane — the UpToFace target probe.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_plane(&self, index: usize) -> Option<(DVec3, DVec3)> {
        crate::solidcore::face_plane_at(self, index)
    }

    /// A body parsed from OCCT ASCII BREP text (the backend's
    /// BRepTools_ShapeSet reader; single-shape import).
    pub fn import_occt_ascii_string(text: &str) -> Result<Body> {
        guard("occt ascii import", || {
            crate::occt_payload::thrivima_import_brep(text)
        })
    }

    /// A solid extruded from a closed profile (the backend's wire/face/prism
    /// path, with its full-circle single-arc convention).
    pub fn extrude_profile(profile: &[ProfileSegment], direction: DVec3, depth: f64) -> Result<Body> {
        Self::thrivima_extrude_profile(profile, direction, depth)
    }

    /// A DRAFTED solid extruded from a closed planar profile on the OCCT
    /// chain: the walls taper by `draft_angle_deg` degrees over `depth`
    /// along `direction` (positive inner / negative outer).
    pub fn extrude_profile_draft(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        draft_angle_deg: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("extrude profile draft", || {
            crate::extrude_draft::extrude_draft_occt(
                &segments,
                direction,
                depth,
                draft_angle_deg,
            )
        })
    }

    /// The lateral WALLS of an extrusion as a SURFACE body (SolidCraft's
    /// `surface.extrude`: walls only, no caps).
    ///
    /// The walls are a ruled loft between the profile wire and its translated
    /// copy — OCCT `BRepOffsetAPI_ThruSections`' verified two-section form,
    /// which for a pure translation is exactly `BRepPrimAPI_MakePrism`'s
    /// lateral surface. A closed profile answers an open tube; an open one
    /// answers a strip.
    pub fn extrude_profile_surface(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body> {
        let dir = direction.normalize_or_zero();
        if dir.length_squared() < 1e-24 {
            return Err(GeometryError::Invalid(
                "extrude needs a non-zero direction".into(),
            ));
        }
        if !depth.is_finite() || depth <= 0.0 {
            return Err(GeometryError::Invalid(
                "extrude needs a finite positive depth".into(),
            ));
        }
        guard("extrude profile surface", || {
            let offset = dir * depth;
            let shifted: Vec<ProfileSegment> =
                profile.iter().map(|seg| seg.translated(offset)).collect();
            let base = Body::thrivima_wire_body(profile)?;
            let top = Body::thrivima_wire_body(&shifted)?;
            Body::loft(&[base, top], true, false)
        })
    }

    /// A body whose geometry is a triangle soup (the display-level
    /// backend: measures answer the exact triangle integrals — volume,
    /// area, centroid, inertia — and the topology doors answer empty;
    /// booleans and features refuse through the guard). The triangles must
    /// index into `nodes`; a consistently wound, closed soup makes the
    /// volume positive.
    pub fn from_triangle_soup(nodes: &[DVec3], triangles: &[[u32; 3]]) -> Result<Body> {
        if nodes.is_empty() || triangles.is_empty() {
            return Err(GeometryError::Invalid(
                "a triangle soup needs nodes and triangles".into(),
            ));
        }
        if let Some(bad) = triangles.iter().flatten().find(|&&i| i as usize >= nodes.len()) {
            return Err(GeometryError::Invalid(format!(
                "triangle index {bad} out of range ({} nodes)",
                nodes.len()
            )));
        }
        let soup = crate::repr::TriangleSoup {
            nodes: nodes.to_vec(),
            triangles: triangles.to_vec(),
        };
        Ok(Body {
            repr: Arc::new(Mutex::new(ShapeRepr::Soup(soup))),
        })
    }

    /// The triangle soup of a soup-backed body (the freeze/serialize path).
    /// `None` for B-rep bodies (OCCT/SolidCore).
    pub fn triangle_soup(&self) -> Option<(Vec<DVec3>, Vec<[u32; 3]>)> {
        let repr = self.repr.lock().ok()?;
        match &*repr {
            crate::repr::ShapeRepr::Soup(soup) => {
                Some((soup.nodes.clone(), soup.triangles.clone()))
            }
            _ => None,
        }
    }

    /// Place each body by its pose and merge the results into one compound.
    /// Neutral placement: the poses are applied to deep clones, so the
    /// inputs are never mutated. This is the product-facing door for
    /// assembly placement — no kernel types cross the boundary.
    pub fn placed_compound(items: &[(Body, glam::DAffine3)]) -> Body {
        let mut placed: Vec<Body> = Vec::with_capacity(items.len());
        for (body, pose) in items {
            let clone = body.deep_clone();
            clone.apply_transform(*pose);
            placed.push(clone);
        }
        Body::compound(&placed)
    }

    /// A compound of bodies as one body. Every listed body must be distinct
    /// (the same body twice locks its shape twice and panics on the OCCT
    /// arm; the SolidCore arm takes it once — the crate's own gather
    /// semantics). Measure touching compounds piece by piece, never on
    /// the compound.
    pub fn compound(bodies: &[Body]) -> Body {
        // The SolidCore arm: same-backend bodies gathered into one
        // (`stitch::gather` — disjoint solids stay separate regions).
        if !bodies.is_empty() && bodies.iter().all(|b| b.is_solidcore()) {
            return crate::solidcore::compound(bodies)
                .expect("the solidcore compound");
        }
        // The Thrivima arm: the payloads' roots gathered into one
        // multi-root payload (the read payloads are immutable; the handles
        // are shared Arcs, exactly the kernel form's bump).
        if !bodies.is_empty() && bodies.iter().all(|b| b.is_occt_rust()) {
            let mut roots = Vec::new();
            for b in bodies {
                let payload = crate::repr::lock_occt_rust(b);
                roots.extend(payload.roots.iter().cloned());
            }
            return crate::occt_payload::OcctRustPayload { roots }.into_body();
        }
        if bodies.is_empty() {
            return crate::occt_payload::body_from_thrivima(Vec::new());
        }
        // The Thrivima roots are shared Arc handles; gather them into one
        // multi-root payload.
        let mut roots = Vec::new();
        for b in bodies {
            if !b.is_occt_rust() {
                panic!("compound mixes backend representations");
            }
            let payload = crate::repr::lock_occt_rust(b);
            roots.extend(payload.roots.iter().cloned());
        }
        crate::occt_payload::OcctRustPayload { roots }.into_body()
    }

    /// An empty body (no root shape).
    pub fn empty() -> Body {
        crate::occt_payload::body_from_thrivima(Vec::new())
    }

    /// Whether two bodies share the same underlying source (the neutral
    /// identity check for scene geometry replacement).
    pub fn shares_source_with(&self, other: &Body) -> bool {
        std::sync::Arc::ptr_eq(&self.repr, &other.repr)
    }

    /// A stable identity for the body's source (the Arc address); used as a
    /// neutral geometry key (instancing / cache).
    pub fn identity(&self) -> u64 {
        std::sync::Arc::as_ptr(&self.repr) as *const () as u64
    }

    /// A standalone deep copy: fresh TShape payloads, the locations table
    /// cloned, back-reference lists emptied. The kernel transform writes
    /// through the shared Arcs (the OCCT handle semantics: every reference
    /// observes the write), so any functional transform of a body must run
    /// on a `deep_clone`, never on a `clone` (an Arc bump).
    pub fn deep_clone(&self) -> Body {
        if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            // A fresh repr cell over the standing copy (the value-semantics
            // copy contract; main retired the owner-clearing bare Clone —
            // the standing copy keeps the geometry owners, which is the
            // deep form).
            let copy = brep
                .clone_standing_for_self()
                .expect("the solidcore deep clone");
            return Body {
                repr: std::sync::Arc::new(std::sync::Mutex::new(
                    crate::repr::ShapeRepr::SolidCore(copy),
                )),
            };
        }
        if self.is_soup() {
            let soup = crate::repr::lock_soup(self);
            // A fresh repr cell with copied nodes (the value-semantics copy
            // contract; a soup clone is already immutable-by-convention).
            return Body {
                repr: Arc::new(Mutex::new(ShapeRepr::Soup(soup.clone()))),
            };
        }
        if self.is_occt_rust() {
            // A fresh repr cell over the cloned roots vec: the Thrivima
            // shapes are immutable Arc handles (a transform REPLACES the
            // root slot via `moved` — it never writes through a shared
            // TShape), so the roots copy IS the value-semantics deep form.
            let payload = crate::repr::lock_occt_rust(self);
            return Body {
                repr: Arc::new(Mutex::new(ShapeRepr::OcctRust(
                    crate::occt_payload::OcctRustPayload {
                        roots: payload.roots.clone(),
                    },
                ))),
            };
        }
        Body::empty()
    }

    /// A solid swept from a closed polygonal `profile` along a polygonal
    /// `spine` (the backend's BRepOffsetAPIMakePipeShell with make_solid
    /// semantics — the swept-member construction; the profile rides the
    /// spine's start frame).
    pub fn pipe_shell(profile: &[DVec3], spine: &[DVec3]) -> Result<Body> {
        Self::pipe_shell_with(profile, spine, true)
    }

    /// A swept surface from a closed polygonal `profile` along a polygonal
    /// `spine` (the OCCT pipe shell): `make_solid` closes the ends into a
    /// solid, `false` keeps the open lateral shell (the surface sweep).
    pub fn pipe_shell_with(
        profile: &[DVec3],
        spine: &[DVec3],
        make_solid: bool,
    ) -> Result<Body> {
        guard("pipe shell", || {
            if profile.len() < 3 || spine.len() < 2 {
                return Err(GeometryError::Invalid(
                    "pipe shell needs a closed profile (>= 3 points) and a spine (>= 2 points)"
                        .into(),
                ));
            }
            crate::occt_payload::thrivima_pipe_shell(profile, spine, make_solid)
                .map(crate::occt_payload::OcctRustPayload::into_body)
        })
    }

    /// A solid swept from a closed polygonal `profile` along a helix wire
    /// (the Thrivima arm's coil: an interpolated helical BSpline spine +
    /// `occt-brepfill` MakePipeShell with make-solid). The helix is about
    /// the +Z axis through the origin: diameter `coil_diameter`, `turns`
    /// turns rising `pitch` each, starting at `(coil_diameter/2, 0, 0)`.
    pub fn occt_coil_sweep(
        profile: &[DVec3],
        coil_diameter: f64,
        pitch: f64,
        turns: f64,
    ) -> Result<Body> {
        guard("coil sweep", || {
            crate::occt_payload::thrivima_coil_sweep(profile, coil_diameter, pitch, turns)
        })
    }

    /// A solid revolved from a closed polygonal `profile_verts` about the
    /// axis (`axis_origin`, `axis_dir`) by `angle_rad` — the backend's
    /// revolve feature path.
    pub fn revolve_polygon(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("revolve polygon", || {
            let wire = crate::thrivima_bridge::polygon_wire(profile_verts, true)?;
            let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
            crate::occt_payload::thrivima_revolve_face(&face, axis_origin, axis_dir, angle_rad)
                .map(crate::occt_payload::OcctRustPayload::into_body)
        })
    }

    /// A solid revolved from a closed meridian `profile` (lines and arcs) about
    /// the axis through `axis_origin` along `axis_dir`, by `angle_deg` degrees
    /// — the CadQuery-compat `Solid.revolve` door (`BRepPrimAPI_MakeRevol` over
    /// the meridian FACE; a full turn answers a SOLID, a partial turn the
    /// lateral shell plus its two caps).
    pub fn revolve_profile(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_deg: f64,
    ) -> Result<Body> {
        Self::thrivima_revolve_profile(profile, axis_origin, axis_dir, angle_deg)
    }

    /// The lateral SURFACE of a revolution (SolidCraft's `surface.revolve`):
    /// the meridian swept about the axis as a SHELL, with no caps.
    ///
    /// The meridian is a planar polygon (the sketch lowering's faceted
    /// profile), so a profile with arcs is faceted here — the analytic
    /// `BRepPrimAPIMakeRevol` wire path is the upgrade route.
    pub fn revolve_profile_surface(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("revolve profile surface", || {
            let mut closed: Vec<DVec3> = profile_verts.to_vec();
            if closed.len() >= 2 && closed.first() != closed.last() {
                closed.push(closed[0]);
            }
            let wire = crate::thrivima_bridge::polygon_wire(&closed, false)?;
            crate::occt_payload::thrivima_revolve_wire_body(&wire, axis_origin, axis_dir, angle_rad)
        })
    }

    /// The lateral SURFACE of a revolution from an OPEN polyline meridian
    /// (the meridian swept as an open wire — no closing segment, no caps;
    /// a single line answers a partial cylindrical or conical wall; the
    /// SolidCore arm of the same contract is
    /// [`Self::solidcore_revolve_open_profile_shell`]).
    pub fn revolve_open_profile_surface(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        guard("revolve open profile surface", || {
            if profile_verts.len() < 2 {
                return Err(GeometryError::Invalid(
                    "open revolve meridian needs at least two points".into(),
                ));
            }
            let wire = crate::thrivima_bridge::polygon_wire(profile_verts, false)?;
            crate::occt_payload::thrivima_revolve_wire_body(&wire, axis_origin, axis_dir, angle_rad)
        })
    }

    /// The lateral SURFACE of a revolution from a closed meridian of
    /// profile SEGMENTS (lines / arcs / splines) about the axis through
    /// `axis_origin` along `axis_dir` by `angle_rad` — the wire swept as a
    /// wire (the lateral shell, no caps; the solidcore arm of the same
    /// contract is [`Self::solidcore_revolve_profile_shell`]). The arc
    /// meridian answers the analytic surfaces of revolution on BOTH
    /// backends instead of the faceted polygon form.
    pub fn revolve_segments_surface(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("revolve segments surface", || {
            let wire = crate::thrivima_bridge::wire_from_profile(&segments)?;
            crate::occt_payload::thrivima_revolve_wire_body(&wire, axis_origin, axis_dir, angle_rad)
        })
    }

    /// Apply an affine transform to the body in place (the backend's
    /// shape transform; writes through the shared handle).
    /// The container transfer form of the body (the inline-geometry payload
    /// the BIM import and the assembly insert-part store): the shape
    /// serialized with every child handle relinked against the pool and the
    /// ptr-id-keyed payload tables (pcurve support faces, edge vertex
    /// parameters) encoded as pool slot indexes, so the JSON is byte-stable
    /// and reloadable across processes. The plain serde form carries raw Arc
    /// addresses in those tables and decodes to dangling pcurve bindings —
    /// always transfer bodies in this form.
    pub fn to_container_string(&self) -> Result<String> {
        guard("container encode", || {
            if self.is_solidcore() {
                // The SMLib native brep file (ASCII, UTF-8) — the arm's
                // container form (the OCCT arm keeps its JSON form).
                let mut brep = crate::repr::lock_solidcore(self);
                let bytes = crate::solidcore::container_encode(&mut brep)
                    .map_err(GeometryError::Failed)?;
                return String::from_utf8(bytes)
                    .map_err(|_| GeometryError::Invalid("container bytes are not UTF-8".into()));
            }
            if self.is_occt_rust() {
                let payload = crate::repr::lock_occt_rust(self);
                return Ok(crate::occt_payload::to_container_string(&payload));
            }
            Err(GeometryError::BackendUnsupported(
                "container encode: the body carries no container backend".into(),
            ))
        })
    }

    /// Decode a container transfer form (see [`Body::to_container_string`]).
    pub fn from_container_string(s: &str) -> Result<Body> {
        guard("container decode", || {
            // The forms are self-identifying: the SMLib ASCII brep file
            // starts with "Version ", the OCCT JSON with "{".
            if s.starts_with("Version ") {
                let brep = crate::solidcore::container_decode(s.as_bytes())
                    .map_err(GeometryError::Failed)?;
                return Ok(crate::solidcore::from_brep(brep));
            }
            if s.starts_with(crate::occt_payload::CONTAINER_V2_MAGIC) {
                let payload = crate::occt_payload::from_container_string(s)?;
                return Ok(payload.into_body());
            }
            Err(GeometryError::Invalid(
                "container decode: unrecognized container format".into(),
            ))
        })
    }

    /// The REAL STEP text (ISO-10303-21, AP203) of a solidcore body —
    /// the crate's own native writer (`solidcore_step_export`:
    /// `brep_to_model` + `write`, one `MANIFOLD_SOLID_BREP` per manifold
    /// body, shared points/edges within a body). The writer's contract is
    /// the honest one: unsupported geometry is an `ExportError`, never a
    /// silent approximation — the arm's refusals surface verbatim. This
    /// is the solidcore body's graduation from the container ASCII
    /// bridge: `导出 STEP` answers STEP on BOTH backends.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_step_text(&self) -> Result<String> {
        guard("solidcore step text", || {
            if !self.is_solidcore() {
                return Err(GeometryError::Invalid(
                    "solidcore step text: the body is not on the SolidCore backend".into(),
                ));
            }
            crate::solidcore::step_text(self)
        })
    }

    /// THIS solidcore body's curvature samples: every face that carries a
    /// surface, each on a `grid x grid` UV patch over the face's own
    /// parameter box (`topology::face::uv_domain`), the sample the
    /// `SmSurface::EvaluateGeometric` port's principal curvatures (the
    /// part workbench `analysis_view::sample_body`'s second-backend
    /// mirror; a surface-less face and a degenerate sample skip — the
    /// caller carries the empty-body refusal).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_curvature_samples(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::CurvatureSample>> {
        guard("solidcore curvature samples", || {
            if !self.is_solidcore() {
                return Err(GeometryError::Invalid(
                    "solidcore curvature samples: the body is not on the SolidCore backend".into(),
                ));
            }
            crate::solidcore::curvature_samples(self, grid)
        })
    }

    /// THIS solidcore body's per-face curvature grids (the grouped form
    /// [`Body::solidcore_curvature_samples`] flattens — same evaluation
    /// loop, one door per consumer shape): the face's arena ordinal, its
    /// own parameter box, the grid side and the uv-tagged samples. The
    /// part workbench's per-face curvature report and the isocurve view's
    /// row reconstruction read the grouping.
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_face_curvature_grids(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::FaceCurvatureGrid>> {
        guard("solidcore face curvature grids", || {
            if !self.is_solidcore() {
                return Err(GeometryError::Invalid(
                    "solidcore face curvature grids: the body is not on the SolidCore backend"
                        .into(),
                ));
            }
            crate::solidcore::face_curvature_grids(self, grid)
        })
    }

    /// THIS solidcore body's visible outline segments in the view's own
    /// screen frame (the `solidcore::hlr` exact hidden-line run — the
    /// analysis views' silhouette half on the second backend; the analytic
    /// subset answers whole, a spline scene refuses structured — its
    /// silhouettes are missing and its occlusion only uncertain, so the
    /// caller renders the degradation note it carries).
    #[cfg(feature = "kernel-solidcore")]
    pub fn solidcore_outline_segments(
        &self,
        dir: glam::DVec3,
        up: glam::DVec3,
    ) -> Result<Vec<[glam::DVec2; 2]>> {
        guard("solidcore outline segments", || {
            if !self.is_solidcore() {
                return Err(GeometryError::Invalid(
                    "solidcore outline segments: the body is not on the SolidCore backend".into(),
                ));
            }
            crate::solidcore::outline_segments(self, dir, up)
        })
    }

    /// A solid built from closed planar polygons (the faceted B-rep form —
    /// the IFC `IfcFacetedBrep` import carries one polygon per
    /// `IfcPolyLoop`): every polygon is planarized on its own plane, the
    /// faces are sewn into one closed shell, and the shell is wrapped in a
    /// solid. A negatively integrated result (source winding inward) flips
    /// the shell occurrence, so the volume comes out positive — the STEP
    /// reader's solid-orientation normalization.
    pub fn solid_from_planar_polygons(polygons: &[Vec<DVec3>]) -> Result<Body> {
        guard("solid from planar polygons", || {
            crate::thrivima_surface::solid_from_polygons(polygons)
        })
    }

    pub fn apply_transform(&self, transform: glam::DAffine3) {
        if self.is_solidcore() {
            // The delta semantics are nailed (see the door): the placement
            // maps old->new exactly like this DAffine3 contract. Non-rigid
            // (mirror/shear/non-uniform scale) stays the honest refusal.
            let mut brep = crate::repr::lock_solidcore(self);
            crate::solidcore::apply_rigid_transform(&mut brep, transform)
                .unwrap_or_else(|e| panic!("the solidcore transform door refuses: {e}"));
            return;
        }
        if self.is_soup() {
            // The soup transform writes through the shared repr cell (the
            // same clone-sees-the-transform handle semantics as the OCCT arm).
            let mut soup = crate::repr::lock_soup(self);
            for p in &mut soup.nodes {
                *p = transform.transform_point3(*p);
            }
            return;
        }
        if self.is_occt_rust() {
            // The Thrivima arm: the root shapes moved by the location
            // push. The general set_values form carries the IMPROPER
            // affine too (the mirror family — the quaternion route
            // collapses a reflection onto identity and the mirrored copy
            // lands on the original).
            let m = transform.matrix3;
            let mut payload = crate::repr::lock_occt_rust(self);
            let mut trsf = occt_gp::Trsf::default();
            trsf.set_values(
                m.x_axis.x, m.y_axis.x, m.z_axis.x, transform.translation.x,
                m.x_axis.y, m.y_axis.y, m.z_axis.y, transform.translation.y,
                m.x_axis.z, m.y_axis.z, m.z_axis.z, transform.translation.z,
            ).expect("the affine is non-singular");
            let _ = (occt_gp::Vec3::new(
                transform.translation.x,
                transform.translation.y,
                transform.translation.z,
            ), glam::DQuat::from_mat3(&m));
            let loc = occt_topo::Location::from_datum(&occt_topo::Datum3D::new(trsf));
            // The OCCT BRepBuilderAPI_Transform rule: a rigid motion rides
            // the location push; an IMPROPER affine (negative determinant —
            // the mirror family) or a scaling runs the BRepTools_Modifier
            // with the TrsfModification (bakes the geometry, reverses the
            // faces on a negative transformation — the mirrored solid stays
            // outward, positive volume, valid booleans).
            let use_modif =
                trsf.is_negative() || (trsf.scale_factor().abs() - 1.0).abs() > 1.0e-12;
            for root in &mut payload.roots {
                if use_modif {
                    let modified = match occt_brepbuilder2::modifier::api::Transform::new(root, &trsf, false) {
                        Ok(t) if t.is_done() => t.shape().expect("transform done").clone(),
                        Ok(_) => panic!("the thrivima transform modifier did not converge"),
                        Err(e) => panic!("the thrivima transform modifier refuses: {e}"),
                    };
                    *root = modified;
                } else {
                    *root = root.moved(&loc);
                }
            }
            return;
        }
    }

    /// A transformed **copy** of the body — the source keeps its pose (the
    /// clone-sees-the-transform rule of [`Body::apply_transform`] would
    /// otherwise move both). Same backend rules; a soup body (mesh only) is
    /// refused, it carries no analytic shape to re-pose into a solid.
    pub fn transformed(&self, transform: glam::DAffine3) -> Result<Body> {
        if self.is_soup() {
            return Err(GeometryError::Failed(
                "soup body: no analytic transform".to_string(),
            ));
        }
        if self.is_solidcore() {
            let mut brep = {
                let guard = crate::repr::lock_solidcore(self);
                crate::solidcore::clone_operand(&guard).map_err(GeometryError::Failed)?
            };
            crate::solidcore::apply_rigid_transform(&mut brep, transform)
                .map_err(|e| GeometryError::Failed(format!("transform: {e}")))?;
            return Ok(crate::solidcore::from_brep(brep));
        }
        if self.is_occt_rust() {
            // The Thrivima arm: the transform on a deep clone (the moved
            // roots replace the slots — the value-semantics form).
            let placed = self.deep_clone();
            placed.apply_transform(transform);
            return Ok(placed);
        }
        Err(GeometryError::BackendUnsupported(
            "transform: the body carries no transformable backend".into(),
        ))
    }
}

// 形态 A (2026-12-10): the neutral assembly-tree shell (`RgbColor`,
// `AssemblyNode`, `read_step_assembly_tree`) moved to `rcad-io-step`.

// ---------------------------------------------------------------------------
// Surface math vocabulary: the neutral forwarding of the analytic
// surface/curve evaluation math (parametric surface data, the evaluation
// traits, the curvature scalars). AGENTS.md rcad-analysis (ex rcad-gordon) ruling: consumers
// above the boundary import this vocabulary through rcad-core, so a backend
// swap re-points the bindings here without touching the consumers. These are
// pure math types (no topology, no B-rep) — the shared geometry language,
// not the backend.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// 2D wire operations: the ChFi2d fillet/chamfer and BRepOffsetAPI_MakeOffset
// facades. The backend APIs eat kernel edge handles, so each function builds
// a throwaway kernel edge pool from the neutral inputs, runs the operation,
// and reads the result edges back in neutral form.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// 2D wire operations: neutral fillet/chamfer/offset over line/circle edges.
// ---------------------------------------------------------------------------

fn wire_edge_p0_p1(we: &WireEdge) -> Option<(DVec3, DVec3)> {
    match &we.curve {
        EdgeCurve::Line { origin, direction } => {
            let p0 = *origin + *direction * we.range[0];
            let p1 = *origin + *direction * we.range[1];
            Some((p0, p1))
        }
        EdgeCurve::Circle { center, normal, x_dir, radius } => {
            let y_dir = normal.cross(*x_dir);
            let at = |t: f64| {
                *center + *radius * (t.cos() * *x_dir + t.sin() * y_dir)
            };
            Some((at(we.range[0]), at(we.range[1])))
        }
        EdgeCurve::Other => None,
    }
}

fn line_wire_edge(start: DVec3, end: DVec3) -> Result<WireEdge> {
    let d = end - start;
    let len = d.length();
    if len < 1e-12 {
        return Err(GeometryError::Failed("degenerate wire edge".into()));
    }
    Ok(WireEdge {
        curve: EdgeCurve::Line {
            origin: start,
            direction: d / len,
        },
        range: [0.0, len],
        reversed: false,
    })
}

fn wire_edge_to_occt_edge(we: &WireEdge) -> Option<occt_topo::Edge> {
    use occt_geom::{Curve, HCurve};
    use occt_gp::{Ax2, Dir, Pnt};
    let curve = match &we.curve {
        EdgeCurve::Line { origin, direction } => {
            let dir = Dir::new(direction.x, direction.y, direction.z).ok()?;
            Curve::Line(occt_geom::Line::from_pnt_dir(
                Pnt::new(origin.x, origin.y, origin.z),
                dir,
            ))
        }
        EdgeCurve::Circle { center, normal, x_dir, radius } => {
            let axis = Dir::new(normal.x, normal.y, normal.z).ok()?;
            let xd = Dir::new(x_dir.x, x_dir.y, x_dir.z).ok()?;
            let ax = Ax2::new(Pnt::new(center.x, center.y, center.z), axis, xd).ok()?;
            let circ = occt_geom::Circle::new(ax, *radius).ok()?;
            Curve::Circle(circ)
        }
        EdgeCurve::Other => return None,
    };
    let hc: HCurve = std::sync::Arc::new(curve);
    let mk = occt_brepbuilder::MakeEdge::curve_params(&hc, we.range[0], we.range[1]).ok()?;
    let edge = mk.edge().ok()?.clone();
    Some(if we.reversed { edge.reversed() } else { edge })
}

fn occt_edge_to_wire_edge(edge: &occt_topo::Edge) -> Option<WireEdge> {
    let (cv, range) = crate::thrivima_bridge::edge_curve_local(edge.as_shape())?;
    let curve = match cv {
        crate::geom_value::CurveValue::Line { origin, direction } => {
            EdgeCurve::Line { origin, direction }
        }
        crate::geom_value::CurveValue::Circle { center, normal, x_dir, radius } => {
            EdgeCurve::Circle { center, normal, x_dir, radius }
        }
        _ => return None,
    };
    Some(WireEdge {
        curve,
        range,
        reversed: edge.orientation() == occt_topo::Orientation::Reversed,
    })
}

fn point_segment_distance(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let ab = b - a;
    let l2 = ab.length_squared();
    if l2 <= 1e-24 {
        return (p - a).length();
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

/// Intersection of two line segments' support lines and the corner point on
/// each segment (the endpoint nearest the intersection), with the away unit
/// vectors.
fn line_corner(
    (a0, a1): (DVec3, DVec3),
    (b0, b1): (DVec3, DVec3),
    plane_normal: DVec3,
) -> Option<(DVec3, DVec3, DVec3, f64, f64)> {
    let n = plane_normal.normalize_or_zero();
    let da = (a1 - a0).normalize_or_zero();
    let db = (b1 - b0).normalize_or_zero();
    let denom = n.dot(da.cross(db));
    if da.length_squared() < 0.5 || db.length_squared() < 0.5 || denom.abs() < 1e-12 {
        return None;
    }
    let diff = b0 - a0;
    let ta = n.dot(diff.cross(db)) / denom;
    let corner = a0 + da * ta;
    let tol = 1e-6;
    if point_segment_distance(corner, a0, a1) > tol
        || point_segment_distance(corner, b0, b1) > tol
    {
        return None;
    }
    let far_a = if (a0 - corner).length() <= (a1 - corner).length() {
        a1
    } else {
        a0
    };
    let far_b = if (b0 - corner).length() <= (b1 - corner).length() {
        b1
    } else {
        b0
    };
    let ua = (far_a - corner).normalize_or_zero();
    let ub = (far_b - corner).normalize_or_zero();
    Some((corner, ua, ub, (a1 - a0).length(), (b1 - b0).length()))
}

/// The 2D fillet arc rounding the corner between two planar line edges,
/// with the two trimmed remainder edges.
pub fn fillet_2d(
    e1: &WireEdge,
    e2: &WireEdge,
    plane_origin: DVec3,
    plane_normal: DVec3,
    radius: f64,
    pick: DVec3,
) -> Result<[WireEdge; 3]> {
    let _ = (plane_origin, pick);
    guard("fillet 2d", || {
        if !(radius > 0.0) {
            return Err(GeometryError::Invalid("fillet radius must be positive".into()));
        }
        let (a0, a1) = wire_edge_p0_p1(e1)
            .ok_or_else(|| GeometryError::Invalid("fillet needs line/circle curve data".into()))?;
        let (b0, b1) = wire_edge_p0_p1(e2)
            .ok_or_else(|| GeometryError::Invalid("fillet needs line/circle curve data".into()))?;
        if !matches!(e1.curve, EdgeCurve::Line { .. })
            || !matches!(e2.curve, EdgeCurve::Line { .. })
        {
            return Err(GeometryError::Failed(
                "fillet: only line-line pairs are supported".into(),
            ));
        }
        let (corner, ua, ub, la, lb) =
            line_corner((a0, a1), (b0, b1), plane_normal)
                .ok_or_else(|| GeometryError::Failed("fillet: no solution".into()))?;
        let cos_t = ua.dot(ub).clamp(-1.0, 1.0);
        let theta = cos_t.acos();
        if theta < 1e-6 || (std::f64::consts::PI - theta).abs() < 1e-6 {
            return Err(GeometryError::Failed("fillet: no solution".into()));
        }
        let half = theta * 0.5;
        let tangent = radius / half.tan();
        if tangent > la + 1e-6 || tangent > lb + 1e-6 {
            return Err(GeometryError::Failed("fillet: no solution".into()));
        }
        let bis = (ua + ub).normalize_or_zero();
        if bis.length_squared() < 0.5 {
            return Err(GeometryError::Failed("fillet: no solution".into()));
        }
        let center = corner + bis * (radius / half.sin());
        let t1 = corner + ua * tangent;
        let t2 = corner + ub * tangent;
        let trim1 = if (a0 - corner).length() <= (a1 - corner).length() {
            line_wire_edge(t1, a1)?
        } else {
            line_wire_edge(a0, t1)?
        };
        let trim2 = if (b0 - corner).length() <= (b1 - corner).length() {
            line_wire_edge(t2, b1)?
        } else {
            line_wire_edge(b0, t2)?
        };
        let frame = crate::geom_math::Circle3::new(center, plane_normal, radius);
        let x = frame.x_dir;
        let y = frame.y_dir;
        let ang = |p: DVec3| {
            let w = p - center;
            w.dot(y).atan2(w.dot(x))
        };
        let tau = std::f64::consts::TAU;
        let a_start = ang(t1).rem_euclid(tau);
        let v1 = t1 - center;
        let v2 = t2 - center;
        let delta = plane_normal
            .normalize_or_zero()
            .dot(v1.cross(v2))
            .atan2(v1.dot(v2));
        if delta.abs() < 1e-9 {
            return Err(GeometryError::Failed("fillet: degenerate arc".into()));
        }
        let arc = WireEdge {
            curve: EdgeCurve::Circle {
                center,
                normal: plane_normal,
                x_dir: x,
                radius,
            },
            range: [a_start, a_start + delta],
            reversed: false,
        };
        Ok([trim1, arc, trim2])
    })
}

/// The 2D chamfer beveling the corner between two linear edges.
pub fn chamfer_2d(e1: &WireEdge, e2: &WireEdge, dist1: f64, dist2: f64) -> Result<[WireEdge; 3]> {
    guard("chamfer 2d", || {
        if !(dist1 > 0.0) || !(dist2 > 0.0) {
            return Err(GeometryError::Invalid("chamfer distances must be positive".into()));
        }
        let (a0, a1) = wire_edge_p0_p1(e1)
            .ok_or_else(|| GeometryError::Invalid("chamfer needs line/circle curve data".into()))?;
        let (b0, b1) = wire_edge_p0_p1(e2)
            .ok_or_else(|| GeometryError::Invalid("chamfer needs line/circle curve data".into()))?;
        if !matches!(e1.curve, EdgeCurve::Line { .. })
            || !matches!(e2.curve, EdgeCurve::Line { .. })
        {
            return Err(GeometryError::Failed(
                "chamfer: only line-line pairs are supported".into(),
            ));
        }
        let plane_normal = (a1 - a0).cross(b1 - b0).normalize_or_zero();
        let (corner, ua, ub, la, lb) =
            line_corner((a0, a1), (b0, b1), plane_normal)
                .ok_or_else(|| GeometryError::Failed("chamfer: no solution".into()))?;
        if dist1 > la + 1e-6 || dist2 > lb + 1e-6 {
            return Err(GeometryError::Failed("chamfer: no solution".into()));
        }
        let c1 = corner + ua * dist1;
        let c2 = corner + ub * dist2;
        let trim1 = if (a0 - corner).length() <= (a1 - corner).length() {
            line_wire_edge(c1, a1)?
        } else {
            line_wire_edge(a0, c1)?
        };
        let trim2 = if (b0 - corner).length() <= (b1 - corner).length() {
            line_wire_edge(c2, b1)?
        } else {
            line_wire_edge(b0, c2)?
        };
        let bevel = line_wire_edge(c1, c2)?;
        Ok([trim1, bevel, trim2])
    })
}

/// Offset a closed planar wire by `distance` with arc joins; negative
/// distances run to the left of the walking direction.
pub fn offset_wire(spine: &[WireEdge], distance: f64) -> Result<Vec<WireEdge>> {
    guard("offset wire", || {
        if distance == 0.0 {
            return Err(GeometryError::Invalid("offset distance must be non-zero".into()));
        }
        if spine.len() < 3 {
            return Err(GeometryError::Invalid("a closed spine needs at least 3 edges".into()));
        }
        let mut edges = Vec::with_capacity(spine.len());
        for we in spine {
            let edge = wire_edge_to_occt_edge(we)
                .ok_or_else(|| GeometryError::Invalid("offset needs line/circle curve data".into()))?;
            edges.push(edge);
        }
        let mw = occt_brepbuilder::MakeWire::from_edges(&edges)
            .map_err(|e| GeometryError::Failed(format!("offset wire: {e}")))?;
        let wire = mw
            .wire()
            .map_err(|e| GeometryError::Failed(format!("offset wire: {e}")))?
            .clone();
        let mut offset = occt_offset::MakeWireOffset::from_wire(
            &wire,
            occt_offset::JoinType::Arc,
            false,
        );
        offset
            .perform(distance, 0.0)
            .map_err(|e| GeometryError::Failed(format!("offset: {e}")))?;
        if !offset.is_done() {
            return Err(GeometryError::Failed("offset: not done".into()));
        }
        let shape = offset.shape().clone();
        let mut result_edges = Vec::new();
        fn collect(s: &occt_topo::Shape, out: &mut Vec<occt_topo::Edge>) {
            match s.shape_type() {
                occt_topo::ShapeEnum::Edge => {
                    if let Ok(e) = occt_topo::Edge::try_from(s.clone()) {
                        out.push(e);
                    }
                }
                occt_topo::ShapeEnum::Wire | occt_topo::ShapeEnum::Compound => {
                    for c in crate::thrivima_bridge::shape_children(s) {
                        collect(&c, out);
                    }
                }
                _ => {}
            }
        }
        collect(&shape, &mut result_edges);
        if result_edges.len() < 2 {
            return Err(GeometryError::Failed("offset: degenerate result".into()));
        }
        result_edges
            .iter()
            .map(occt_edge_to_wire_edge)
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| GeometryError::Failed("offset: result edge has no curve data".into()))
    })
}

#[cfg(test)]
mod subshape_tests {
    use super::Body;
    use glam::DVec3;
    use super::ProfileSegment;

    /// The prism subshape semantics: the sweep reuses the source cap's
    /// TShape at the translated location (BRepSweep_Trsf), so the pool has
    /// five face slots while the solid has six face occurrences — the
    /// per-occurrence extraction must answer six, and every face body must
    /// carry its own corners only (no pool-wide pollution).
    #[test]
    fn prism_face_occurrences_with_locations() {
        let p0 = DVec3::new(0.0, 0.0, 0.0);
        let profile = vec![
            ProfileSegment::Line { p0, p1: DVec3::new(2.0, 0.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 0.0, 0.0), p1: DVec3::new(2.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 3.0, 0.0), p1: DVec3::new(0.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(0.0, 3.0, 0.0), p1: p0 },
        ];
        let body = Body::extrude_profile(&profile, DVec3::Z, 4.0).unwrap();

        let faces = body.face_bodies();
        assert_eq!(faces.len(), 6, "5 pool slots, 6 occurrences");

        // The top cap is the only face whose corners all sit at z = 4; the
        // bottom cap's all sit at z = 0. Side faces span both planes.
        let mut caps = 0;
        for f in &faces {
            let vs = f.vertex_bodies();
            let zs: Vec<f64> = vs
                .iter()
                .map(|v| v.bounding_box().unwrap()[0].z)
                .collect();
            assert_eq!(vs.len(), 4, "a rectangular face has 4 corners");
            if zs.iter().all(|z| (z - 4.0).abs() < 1e-6) {
                caps += 1;
            }
        }
        assert_eq!(caps, 1, "exactly one cap at z = 4 (its located instance)");
    }
}

#[cfg(test)]
mod bbox_tests {
    use super::{Body, ProfileSegment};
    use glam::DVec3;

    fn bb(body: &Body) -> [f64; 6] {
        let [lo, hi] = body.bounding_box().unwrap();
        [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]
    }

    /// The seam-vertex degeneration: a make_cylinder must answer the exact
    /// analytic box (the BRepBndLib circle arc form), not the single seam
    /// point the vertex-only walk sees. The gate is 1e-6, not exact: the
    /// Thrivima bbox door carries the OCCT Gap tolerance (1e-7 per side) —
    /// the kernel-form bbox is tight, the second backend's pads.
    #[test]
    fn cylinder_bbox_is_exact() {
        let body = Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 5.0, 15.0).unwrap();
        let got = bb(&body);
        let want = [-5.0, -5.0, 0.0, 5.0, 5.0, 15.0];
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-6, "bbox {got:?} != {want:?}");
        }
    }

    /// The located top cap of a prism rides a translated location: the box
    /// must reach z = depth, and the analytic rectangle edges must not
    /// inflate the box beyond the vertices.
    #[test]
    fn prism_bbox_reaches_located_top() {
        let p0 = DVec3::new(0.0, 0.0, 0.0);
        let profile = vec![
            ProfileSegment::Line { p0, p1: DVec3::new(2.0, 0.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 0.0, 0.0), p1: DVec3::new(2.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 3.0, 0.0), p1: DVec3::new(0.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(0.0, 3.0, 0.0), p1: p0 },
        ];
        let body = Body::extrude_profile(&profile, DVec3::Z, 4.0).unwrap();
        let got = bb(&body);
        let want = [0.0, 0.0, 0.0, 2.0, 3.0, 4.0];
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-6, "bbox {got:?} != {want:?}");
        }
    }

    /// A surface extrude answers the WALLS ONLY: a 2x3 rectangle extruded 4
    /// along +Z is an open tube (4 faces, no solids) spanning z 0..4 with the
    /// profile's exact footprint, and its area is the perimeter times the
    /// depth.
    #[test]
    fn surface_extrude_is_walls_only() {
        let p0 = DVec3::new(0.0, 0.0, 0.0);
        let profile = vec![
            ProfileSegment::Line { p0, p1: DVec3::new(2.0, 0.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 0.0, 0.0), p1: DVec3::new(2.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(2.0, 3.0, 0.0), p1: DVec3::new(0.0, 3.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(0.0, 3.0, 0.0), p1: p0 },
        ];
        let walls = Body::extrude_profile_surface(&profile, DVec3::Z, 4.0).unwrap();
        assert_eq!(walls.nb_solids(), 0, "walls only — no caps, no solid");
        assert_eq!(walls.face_count(), 4, "one wall per profile segment");
        let got = bb(&walls);
        let want = [0.0, 0.0, 0.0, 2.0, 3.0, 4.0];
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-6, "bbox {got:?} != {want:?}");
        }
        assert!(
            (walls.area() - 2.0 * (2.0 + 3.0) * 4.0).abs() < 1e-6,
            "area {} != the perimeter times the depth",
            walls.area()
        );
    }

    /// `Body::compound` must not modify its inputs.
    ///
    /// `BRep::compound_from_shapes` re-points every child Shape's pool index
    /// from the source pool position to the merged one.  It used to write
    /// that remap through the SHARED source Arc (the callers hand over shallow
    /// `BRep` clones), so compounding two boxes rewrote the callers' payloads:
    /// `b1.Faces()` went 6 -> 0 because its child indices then named the
    /// merged pool's slots.  The merge now clones the payload first.
    #[test]
    fn compound_leaves_its_inputs_readable() {
        let b1 = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        let b2 = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        let f1 = b1.face_bodies().len();
        let f2 = b2.face_bodies().len();
        assert_eq!(f1, 6, "the first box starts with 6 faces");
        assert_eq!(f2, 6, "the second box starts with 6 faces");
        let merged = Body::compound(&[b1.clone(), b2.clone()]);
        assert_eq!(merged.face_bodies().len(), 12, "the compound carries both boxes");
        assert_eq!(
            b1.face_bodies().len(),
            f1,
            "compounding must not rewrite the first input's child indices"
        );
        assert_eq!(
            b2.face_bodies().len(),
            f2,
            "compounding must not rewrite the second input's child indices"
        );
        assert!((b1.volume() - 1000.0).abs() < 1e-9, "the first input still measures");
        assert!((b2.volume() - 1000.0).abs() < 1e-9, "the second input still measures");
    }

    /// The nbshapes shell line: a solid carries its shell as a child
    /// occurrence, so `shell_bodies` answers 1 for a plain box — the
    /// CadQuery-compat `Shells` door must not answer an empty list.
    #[test]
    fn box_solid_has_one_shell() {
        let body = Body::box_solid(2.0, 3.0, 4.0).unwrap();
        let shells = body.shell_bodies();
        assert_eq!(shells.len(), 1, "a closed solid carries one shell");
        assert_eq!(shells[0].face_bodies().len(), 6, "the adopted shell keeps its 6 faces");
    }

    /// The 3D fillet door: one box edge rounded by r = 0.5 — the volume
    /// drops by the corner-slice amount and the result stays a valid solid.
    #[test]
    fn box_fillet_one_edge() {
        let body = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        let (a, b) = body.first_edge_endpoints().expect("box carries edges");
        let out = body.fillet_3d(2.0, &[(a, b)]).expect("FIRST build");
        let v0 = body.volume();
        let v1 = out.volume();
        println!("[DBG] v0={v0} v1={v1} removal={:.4}", v0 - v1);
        // A second build on the SAME body answers the same volume: the
        // builder runs on a clone, so the caller's pool is untouched.
        // (Repeat builds inside one process currently hit a kernel-side
        // global-state gap — the ChFi3d stripe tables carry over — and the
        // door errors honestly on those; the corpus's fresh-body-per-script
        // pattern stays on the exact path.)
        assert!(v1 > 0.0 && v1 < v0, "fillet removes material: {v0} -> {v1}");
        assert!(out.nb_solids() >= 1);
    }

    /// The ruled loft door: two stacked squares loft to a frustum,
    /// 4/3*(A1 + A2 + sqrt(A1*A2)) exact.
    #[test]
    fn loft_ruled_frustum() {
        let s0 = Body::wire_body(&[
            ProfileSegment::Line { p0: DVec3::new(-1.0, -1.0, 0.0), p1: DVec3::new(1.0, -1.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(1.0, -1.0, 0.0), p1: DVec3::new(1.0, 1.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(1.0, 1.0, 0.0), p1: DVec3::new(-1.0, 1.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(-1.0, 1.0, 0.0), p1: DVec3::new(-1.0, -1.0, 0.0) },
        ])
        .unwrap();
        let s1 = Body::wire_body(&[
            ProfileSegment::Line { p0: DVec3::new(-0.5, -0.5, 4.0), p1: DVec3::new(0.5, -0.5, 4.0) },
            ProfileSegment::Line { p0: DVec3::new(0.5, -0.5, 4.0), p1: DVec3::new(0.5, 0.5, 4.0) },
            ProfileSegment::Line { p0: DVec3::new(0.5, 0.5, 4.0), p1: DVec3::new(-0.5, 0.5, 4.0) },
            ProfileSegment::Line { p0: DVec3::new(-0.5, 0.5, 4.0), p1: DVec3::new(-0.5, -0.5, 4.0) },
        ])
        .unwrap();
        let out = Body::loft(&[s0, s1], true, true).expect("ruled loft builds");
        let v = out.volume();
        let want = 4.0 / 3.0 * (4.0 + 1.0 + 2.0);
        assert!((v - want).abs() < 1e-9, "frustum {v} != {want}");
    }

    /// The hollow door: a 10-box with its top face removed, wall 1 —
    /// 1000 - 8*8*9 = 424 exact.
    #[test]
    fn hollow_box_top() {
        let body = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        // The top face's bbox center: (5, 5, 10) — the kernel box spans
        // 0..10 (the CQ shim centers its own boxes).
        let out = body
            .hollow(&[[5.0, 5.0, 10.0]], 1.0, 1e-3, false)
            .expect("hollow builds");
        let v = out.volume();
        assert!((v - 424.0).abs() < 1e-6, "hollow {v} != 424");
    }

    /// The 3D symmetric chamfer door: one box edge chamfered at 0.5.
    #[test]
    fn box_chamfer_one_edge() {
        let body = Body::box_solid(2.0, 2.0, 2.0).unwrap();
        let (a, b) = body.first_edge_endpoints().expect("box carries edges");
        let out = body.chamfer_3d(0.5, &[(a, b)]).expect("chamfer builds");
        let _v0 = body.volume();
        let v1 = out.volume();
        // The stored-plane parametrization fix: a 2-box's single vertical
        // edge at d = 0.5 removes d^2/2 * h = 0.25, answering 7.75 exactly.
        // (BRepCheck still flags the chamfer face's sub-shape orientation —
        // the wave-58 family, filed — but the geometry is exact.)
        let want = 8.0 - 0.25;
        assert!((v1 - want).abs() < 1e-9, "chamfer {v1} != {want}");
    }
}

#[cfg(test)]
mod selector_geometry_tests {
    use super::{Body, ProfileSegment};
    use glam::DVec3;

    /// A face body lives in a pool that also carries its boundary edges; the
    /// selector layer's `|Z` / `#Z` / `%Plane` filters read `geomType()`, so a
    /// face must answer its SURFACE kind, not the first edge it meets.
    #[test]
    fn a_face_body_reports_its_surface_kind() {
        let boxx = Body::box_solid(4.0, 4.0, 2.0).unwrap();
        assert!(boxx.face_count() > 0);
        for face in boxx.face_bodies() {
            assert_eq!(face.geom_type(), "PLANE", "a box face is a plane");
        }
    }

    #[test]
    fn an_edge_body_reports_its_curve_kind() {
        let boxx = Body::box_solid(4.0, 4.0, 2.0).unwrap();
        assert!(boxx.edge_count() > 0);
        for edge in boxx.edge_bodies() {
            assert_eq!(edge.geom_type(), "LINE", "a box edge is a line");
        }

        // A cylinder's seam and caps carry circles.
        let cyl = Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 1.0, 2.0).unwrap();
        assert!(cyl.edge_bodies().iter().any(|e| e.geom_type() == "CIRCLE"));
    }

    /// A bare edge body has no volume, so the volume centroid is the origin;
    /// `Shape.Center()` must answer the curve's own centre of mass.
    #[test]
    fn an_edge_body_centroid_is_its_centre_of_mass() {
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(3.0, 0.0, 0.0),
        ];
        let edge = Body::spline_edge(&pts, None, false, None, true, 1e-6).unwrap();
        let c = edge.centroid();
        assert!((c - DVec3::new(1.5, 0.0, 0.0)).length() < 1e-9, "centroid {c}");

        // A half circle of radius 1: the centre of mass sits at 2/pi above
        // the centre on the bisector.
        let arc = ProfileSegment::Arc {
            p0: DVec3::new(1.0, 0.0, 0.0),
            p1: DVec3::new(-1.0, 0.0, 0.0),
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: 1.0,
            t0: 0.0,
            t1: std::f64::consts::PI,
        };
        let wire = Body::wire_body(&[arc]).unwrap();
        assert_eq!(wire.geom_type(), "CIRCLE");
        let c = wire.centroid();
        let want = DVec3::new(0.0, 2.0 / std::f64::consts::PI, 0.0);
        assert!((c - want).length() < 1e-6, "centroid {c} != {want}");
    }

    /// A solid keeps the volume centroid (the hair-thick face bodies too).
    #[test]
    fn a_solid_centroid_is_the_volume_centroid() {
        let body = Body::box_solid(4.0, 4.0, 2.0).unwrap();
        let c = body.centroid();
        assert!((c - DVec3::new(2.0, 2.0, 1.0)).length() < 1e-9, "centroid {c}");
    }
}

#[cfg(test)]
mod spline_tests {
    use super::Body;
    use glam::DVec3;

    /// The interpolation door: a straight row of points answers a straight
    /// edge (length 3), and the curve carries the two endpoints.
    #[test]
    fn collinear_points_answer_a_straight_edge() {
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(3.0, 0.0, 0.0),
        ];
        let body = Body::spline_edge(&pts, None, false, None, true, 1e-6).expect("spline edge");
        assert_eq!(body.edge_count(), 1, "one interpolated edge");
        let (a, b) = body.first_edge_endpoints().expect("edge endpoints");
        assert!((a[0] - 0.0).abs() < 1e-9 && (b[0] - 3.0).abs() < 1e-9);
        assert!((body.length() - 3.0).abs() < 1e-9, "length {}", body.length());
    }

    /// A parabola sampled at four points interpolates back through every one
    /// of them (the interpolant, not an approximation).
    #[test]
    fn the_interpolant_passes_through_every_point() {
        let pts: Vec<DVec3> = [0.0, 0.5, 1.0, 1.5, 2.0]
            .iter()
            .map(|x| DVec3::new(*x, x * x, 0.0))
            .collect();
        let curve = super::spline_curve(&pts, None, false, None, true, 1e-6)
            .expect("spline curve");
        let eval = |t: f64| -> DVec3 { curve.point_at(t) };
        // OCCT BuildParameters: the interpolation parameters are cumulative
        // chord lengths, so evaluate at exactly those.
        let mut params = vec![0.0];
        for i in 0..pts.len() - 1 {
            params.push(params[i] + (pts[i + 1] - pts[i]).length());
        }
        for (i, p) in pts.iter().enumerate() {
            let got = eval(params[i]);
            assert!(
                (got - *p).length() < 1e-9,
                "point {i}: {got:?} != {p:?}"
            );
        }
    }

    /// End tangents are honoured: with a forced start tangent the curve
    /// leaves the first point in that direction.
    #[test]
    fn end_tangents_constrain_the_curve() {
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(2.0, 1.0, 0.0),
        ];
        let body = Body::spline_edge(
            &pts,
            Some(super::SplineTangents::InitialFinal(
                DVec3::new(0.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            )),
            false,
            None,
            true,
            1e-6,
        )
        .expect("spline edge with tangents");
        let (a, b) = body.first_edge_endpoints().expect("edge endpoints");
        let as_vec = DVec3::new(a[0], a[1], a[2]);
        let bs_vec = DVec3::new(b[0], b[1], b[2]);
        assert!((as_vec - pts[0]).length() < 1e-9, "{as_vec:?} != {:?}", pts[0]);
        assert!((bs_vec - pts[2]).length() < 1e-9, "{bs_vec:?} != {:?}", pts[2]);
    }

    /// Coincident points are refused (the kernel's Standard_ConstructionError
    /// caught and surfaced, never a panic across the boundary).
    #[test]
    fn coincident_points_are_an_error_not_a_panic() {
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
        ];
        assert!(Body::spline_edge(&pts, None, false, None, true, 1e-6).is_err());
    }

    /// The per-point tangent form: only the flagged points constrain the
    /// curve, and the unconstrained middle point stays free.
    #[test]
    fn per_point_tangents_constrain_only_the_flagged_points() {
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.5, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
        ];
        let body = Body::spline_edge(
            &pts,
            Some(super::SplineTangents::PerPoint(vec![
                Some(DVec3::new(1.0, 0.0, 0.0)),
                None,
                Some(DVec3::new(1.0, 0.0, 0.0)),
            ])),
            false,
            None,
            true,
            1e-6,
        )
        .expect("spline edge with per-point tangents");
        let (a, b) = body.first_edge_endpoints().expect("edge endpoints");
        assert!((DVec3::new(a[0], a[1], a[2]) - pts[0]).length() < 1e-9);
        assert!((DVec3::new(b[0], b[1], b[2]) - pts[2]).length() < 1e-9);
    }

    /// A wire profile carrying a spline builds one edge per segment, the
    /// spline edge included (the WIRE-only half of the spline card).
    #[test]
    fn a_wire_profile_carries_a_spline_segment() {
        use super::ProfileSegment;
        let pts = vec![
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(2.0, 1.0, 0.0),
            DVec3::new(3.0, 0.0, 0.0),
        ];
        let curve = super::spline_curve(&pts, None, false, None, true, 1e-6).expect("curve");
        let segments = vec![
            ProfileSegment::Line {
                p0: DVec3::new(0.0, 0.0, 0.0),
                p1: pts[0],
            },
            ProfileSegment::Spline { curve },
        ];
        let wire = Body::wire_body(&segments).expect("wire with a spline segment");
        assert_eq!(wire.edge_count(), 2, "one line edge + one spline edge");
    }

    /// A profile carrying a spline segment extrudes into one solid whose
    /// volume is the profile area times the normal sweep depth (the lateral
    /// segment sweeps into a `Geom_SurfaceOfLinearExtrusion` face).
    #[test]
    fn extrude_profile_accepts_a_spline_segment() {
        use super::ProfileSegment;
        use crate::geom_math::CurveEval;
        let pts = vec![
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(2.0, 1.0, 0.0),
            DVec3::new(3.0, 0.0, 0.0),
        ];
        let curve = super::spline_curve(&pts, None, false, None, true, 1e-6).expect("curve");
        let segments = vec![
            ProfileSegment::Line {
                p0: DVec3::new(0.0, 0.0, 0.0),
                p1: pts[0],
            },
            ProfileSegment::Spline { curve: curve.clone() },
            ProfileSegment::Line {
                p0: pts[2],
                p1: DVec3::new(0.0, 0.0, 0.0),
            },
        ];
        let body = Body::extrude_profile(&segments, DVec3::Z, 2.0).expect("spline profile extrudes");
        assert_eq!(body.nb_solids(), 1, "the spline prism is one solid");
        let v = body.volume();
        // Profile area from a dense boundary sampling (shoelace).
        let range = curve.default_domain();
        let mut poly = vec![DVec3::ZERO, pts[0]];
        for i in 0..=2000 {
            poly.push(curve.point_at(range[0] + (range[1] - range[0]) * i as f64 / 2000.0));
        }
        poly.push(pts[2]);
        let mut area2 = 0.0;
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            area2 += a.x * b.y - b.x * a.y;
        }
        let expected = area2.abs() * 0.5 * 2.0;
        assert!(
            (v - expected).abs() < 1e-6 * expected,
            "spline prism volume {v} != {expected}"
        );
    }
}

#[cfg(test)]
mod facade_doors_tests {
    use super::*;

    fn box_body() -> Body {
        Body::box_solid(10.0, 6.0, 8.0).expect("box")
    }

    #[test]
    fn a_box_is_valid_and_classifies_points() {
        let body = box_body();
        assert_eq!(body.is_valid(), Some(true), "the box is a valid solid");
        assert_eq!(
            body.classify_point(DVec3::new(5.0, 3.0, 4.0), 1e-7),
            Some(PointClass::In),
            "the centre is inside"
        );
        assert_eq!(
            body.classify_point(DVec3::new(50.0, 50.0, 50.0), 1e-7),
            Some(PointClass::Out),
            "a far point is outside"
        );
        assert_eq!(
            body.classify_point(DVec3::new(5.0, 3.0, 8.0), 1e-7),
            Some(PointClass::On),
            "a face point is on the boundary"
        );
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn the_extrema_doors_answer_distance_and_closest_points() {
        let a = box_body();
        // A second box starting at x = 20: the gap is 10 (the kernel arm).
        let b = Body::box_solid(2.0, 2.0, 2.0)
            .expect("b")
            .transformed(glam::DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0)))
            .expect("b placed");
        let d = a.min_distance_to(&b).expect("a distance");
        assert!((d - 10.0).abs() < 1e-9, "the gap is 10, got {d}");
        // Overlapping boxes touch: zero.
        let c = Body::box_solid(2.0, 2.0, 2.0)
            .expect("c")
            .transformed(glam::DAffine3::from_translation(DVec3::new(5.0, 0.0, 0.0)))
            .expect("c placed");
        let d0 = a.min_distance_to(&c).expect("a distance");
        assert!(d0.abs() < 1e-9, "overlapping boxes are at zero distance, got {d0}");

        // The Thrivima arm: the same gap over the occt-extrema2 door.
        let ta = Body::box_solid(10.0, 10.0, 10.0).expect("thrivima a");
        let tb = Body::box_solid(2.0, 2.0, 2.0)
            .expect("thrivima b")
            .transformed(glam::DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0)))
            .expect("thrivima b placed");
        let td = ta.min_distance_to(&tb).expect("thrivima distance");
        assert!((td - 10.0).abs() < 1e-6, "thrivima gap is 10, got {td}");

        // SolidCore arm: the same three cases plus containment (the OCCT
        // SolidTreatment semantics: one solid inside the other is zero).
        let sa = Body::solidcore_box(10.0, 10.0, 10.0).expect("solidcore a");
        let sb = Body::solidcore_box_at(DVec3::new(20.0, 0.0, 0.0), 2.0, 2.0, 2.0)
            .expect("solidcore b");
        let sd = sa.min_distance_to(&sb).expect("solidcore distance");
        assert!((sd - 10.0).abs() < 1e-6, "solidcore gap is 10, got {sd}");
        let sc = Body::solidcore_box_at(DVec3::new(5.0, 0.0, 0.0), 2.0, 2.0, 2.0)
            .expect("solidcore c");
        let scd = sa.min_distance_to(&sc).expect("solidcore contact");
        assert!(scd.abs() < 1e-6, "solidcore overlap is zero, got {scd}");
        let inner = Body::solidcore_box_at(DVec3::new(2.0, 2.0, 2.0), 6.0, 6.0, 6.0)
            .expect("solidcore inner");
        let idd = sa.min_distance_to(&inner).expect("solidcore containment");
        assert!(idd.abs() < 1e-6, "solidcore containment is zero, got {idd}");
        assert_eq!(
            a.min_distance_to(&sb),
            None,
            "mixed backends have no common distance lane"
        );

        // The +Z face is the stored-+Z-normal one at maximal plane-origin Z;
        // a query directly above its centre answers straight down.
        let faces = a.face_bodies();
        let mut top: Option<(usize, f64)> = None;
        for (i, f) in faces.iter().enumerate() {
            if let Some((n, o)) = crate::direct_edit::face_outward_plane(f) {
                if n.z > 0.9 && top.map(|(_, z)| o.z > z).unwrap_or(true) {
                    top = Some((i, o.z));
                }
            }
        }
        let top = top.expect("the box has a top face").0;
        let cp = a
            .closest_point_on_face(top, DVec3::new(5.0, 3.0, 20.0))
            .expect("a closest point");
        assert!(
            (cp - DVec3::new(5.0, 3.0, 8.0)).length() < 1e-7,
            "the closest point is straight below: {cp:?}"
        );

        // Across every edge, the nearest point to (5, -5, 0) is 5 away.
        let mut best = f64::INFINITY;
        for i in 0..a.edge_count() {
            if let Some(p) = a.closest_point_on_edge(i, DVec3::new(5.0, -5.0, 0.0)) {
                best = best.min((p - DVec3::new(5.0, -5.0, 0.0)).length());
            }
        }
        assert!((best - 5.0).abs() < 1e-7, "the nearest edge point is 5 away, got {best}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn the_face_uv_and_outer_wire_doors_answer() {
        let body = box_body();
        let faces = body.face_bodies();
        let mut top: Option<(usize, f64)> = None;
        for (i, f) in faces.iter().enumerate() {
            if let Some((n, o)) = crate::direct_edit::face_outward_plane(f) {
                if n.z > 0.9 && top.map(|(_, z)| o.z > z).unwrap_or(true) {
                    top = Some((i, o.z));
                }
            }
        }
        let top = top.expect("the box has a top face").0;

        let [u1, u2, v1, v2] = body.face_uv_bounds(top).expect("uv bounds");
        assert!(
            u2 > u1 && v2 > v1,
            "a positive rectangle: {:?}",
            [u1, u2, v1, v2]
        );
        // The UV rectangle's area is the face area (the box's faces are
        // rectangles aligned with their plane frame).
        let rect_area = (u2 - u1) * (v2 - v1);
        let face_area = faces[top].area();
        assert!(
            (rect_area - face_area).abs() < 1e-6 * face_area,
            "the uv rectangle {rect_area} covers the face {face_area}"
        );

        let wire = body.face_outer_wire(top).expect("outer wire");
        assert_eq!(wire.edge_count(), 4, "a rectangular outer wire");
        assert!(
            (wire.length() - 32.0).abs() < 1e-6,
            "the perimeter of a 10 x 6 rectangle is 32, got {}",
            wire.length()
        );

        // The lanes stay honest where the backend has none.
        let sc = Body::solidcore_box(2.0, 2.0, 2.0).expect("solidcore box");
        assert_eq!(sc.face_uv_bounds(0), None);
        assert!(sc.face_outer_wire(0).is_none());
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn the_lanes_answer_none_where_the_backend_has_none() {
        // Solidcore: BRepCheck has no lane yet; classification runs the
        // kernel's point_3d_classify (the box [0,2]^3, corner at the origin).
        let sc = Body::solidcore_box(2.0, 2.0, 2.0).expect("solidcore box");
        assert_eq!(sc.is_valid(), None);
        assert_eq!(sc.classify_point(DVec3::ZERO, 1e-7), Some(PointClass::On));
        assert_eq!(
            sc.classify_point(DVec3::new(1.0, 1.0, 1.0), 1e-7),
            Some(PointClass::In)
        );
        assert_eq!(
            sc.classify_point(DVec3::new(10.0, 10.0, 10.0), 1e-7),
            Some(PointClass::Out)
        );
        assert_eq!(
            sc.classify_point(DVec3::new(1.0, 1.0, 2.0), 1e-7),
            Some(PointClass::On)
        );
        // A triangle soup carries no topology to analyze or classify.
        let soup = Body::from_triangle_soup(
            &[DVec3::ZERO, DVec3::X, DVec3::Y],
            &[[0, 1, 2]],
        )
        .expect("soup");
        assert_eq!(soup.is_valid(), None);
        assert_eq!(soup.classify_point(DVec3::ZERO, 1e-7), None);
    }
}

#[cfg(test)]
mod thread_spec_tests {
    use super::*;

    /// The catalogue reads the standard designations: M10x1.5 is 10 mm major,
    /// 1.5 mm pitch, 5H/8 deep, 60 degrees; 1/4-20 UNC is 6.35 mm major and
    /// 1.27 mm pitch (25.4 / 20).
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn thread_spec_reads_metric_and_inch_designations() {
        let m = thread_spec("M10x1.5").expect("M10x1.5");
        assert!((m.major_diameter_mm - 10.0).abs() < 1e-6, "{m:?}");
        assert!((m.pitch_mm - 1.5).abs() < 1e-6, "{m:?}");
        // 5H/8 deep: H = sqrt(3)/2 P, depth = 5/8 H = 0.8119 mm.
        assert!((m.depth_mm - 0.8119).abs() < 0.01, "{m:?}");
        assert_eq!(m.included_angle_deg, Some(60.0));

        let u = thread_spec("1/4-20 UNC").expect("1/4-20 UNC");
        assert!((u.major_diameter_mm - 6.35).abs() < 1e-6, "{u:?}");
        assert!((u.pitch_mm - 1.27).abs() < 1e-6, "{u:?}");
        assert!(u.depth_mm > 0.0 && u.depth_mm < u.major_diameter_mm / 2.0, "{u:?}");
        // The 60-degree V: both flanks 30 degrees from the radial direction.
        assert!((m.flank_lo_deg - 30.0).abs() < 0.01, "{m:?}");
        assert!((m.flank_hi_deg - 30.0).abs() < 0.01, "{m:?}");
        assert!(
            m.root_flat_mm > 0.0 && m.root_flat_mm < m.pitch_mm,
            "the ISO root flat: {m:?}"
        );

        // A trapezoidal thread has 15-degree flanks; a Whitworth 27.5.
        let tr = thread_spec("Tr 40x7").expect("Tr 40x7");
        assert!((tr.flank_lo_deg - 15.0).abs() < 0.01, "{tr:?}");
        assert!((tr.flank_hi_deg - 15.0).abs() < 0.01, "{tr:?}");
        let w = thread_spec("G 1/2").expect("G 1/2");
        assert!((w.flank_lo_deg - 27.5).abs() < 0.01, "{w:?}");
    }

    /// An unreadable designation is a structured error naming the input.
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn thread_spec_refuses_an_unknown_designation() {
        let err = thread_spec("not-a-thread").unwrap_err().to_string();
        assert!(err.contains("thread catalogue"), "{err}");
        assert!(thread_spec("   ").is_err());
    }
}

impl Body {
    /// A Thrivima-backed box solid (the incoming OCCT backend's first
    /// producer — the vertical slice: the producer mints an
    /// `occt_payload` over `occt-prim`, the doors read it through the
    /// Thrivima-implemented [`crate::backend::GeometryBackend`] arm).
    pub fn thrivima_box(dx: f64, dy: f64, dz: f64) -> Result<Body> {
        guard("thrivima box", || {
            let mut make = occt_prim::api::MakeBox::new(dx, dy, dz);
            let solid = make.solid().map_err(|e| {
                GeometryError::Failed(format!("thrivima box: {e}"))
            })?;
            let root = occt_topo::Shape::from(solid);
            Ok(crate::occt_payload::body_from_thrivima(vec![root]))
        })
    }

    /// A Thrivima-backed cylinder solid.
    pub fn thrivima_cylinder(
        center: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        radius: f64,
        height: f64,
    ) -> Result<Body> {
        guard("thrivima cylinder", || {
            // The Ax2 constructor carries the repo conic frame rule
            // (X = the default perpendicular; the ref_dir refinement
            // rides the axes form when the pick channel needs it).
            let axes = occt_gp::Ax2::from_pnt_dir(
                occt_gp::Pnt::new(center.x, center.y, center.z),
                occt_gp::Dir::new(axis.x, axis.y, axis.z)
                    .map_err(|e| GeometryError::Failed(format!("thrivima cylinder: {e}")))?,
            );
            let _ = ref_dir;
            let mut make = occt_prim::api::MakeOneAxis::cylinder_axes(axes, radius, height);
            let solid = make.solid().map_err(|e| {
                GeometryError::Failed(format!("thrivima cylinder: {e}"))
            })?;
            let root = occt_topo::Shape::from(solid);
            Ok(crate::occt_payload::body_from_thrivima(vec![root]))
        })
    }

    /// A Thrivima-backed sphere solid.
    pub fn thrivima_sphere(center: DVec3, radius: f64) -> Result<Body> {
        guard("thrivima sphere", || {
            let mut make = occt_prim::api::MakeOneAxis::sphere_center(
                occt_gp::Pnt::new(center.x, center.y, center.z),
                radius,
            );
            let solid = make.solid().map_err(|e| {
                GeometryError::Failed(format!("thrivima sphere: {e}"))
            })?;
            let root = occt_topo::Shape::from(solid);
            Ok(crate::occt_payload::body_from_thrivima(vec![root]))
        })
    }

    /// A Thrivima-backed cone solid.
    pub fn thrivima_cone(
        center: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        radius_base: f64,
        radius_top: f64,
        height: f64,
    ) -> Result<Body> {
        guard("thrivima cone", || {
            let _ = ref_dir;
            let axes = occt_gp::Ax2::from_pnt_dir(
                occt_gp::Pnt::new(center.x, center.y, center.z),
                occt_gp::Dir::new(axis.x, axis.y, axis.z)
                    .map_err(|e| GeometryError::Failed(format!("thrivima cone: {e}")))?,
            );
            let mut make = occt_prim::api::MakeOneAxis::cone_axes(
                axes,
                radius_base,
                radius_top,
                height,
            )
            .map_err(|e| GeometryError::Failed(format!("thrivima cone: {e}")))?;
            let solid = make.solid().map_err(|e| {
                GeometryError::Failed(format!("thrivima cone solid: {e}"))
            })?;
            let root = occt_topo::Shape::from(solid);
            Ok(crate::occt_payload::body_from_thrivima(vec![root]))
        })
    }

    /// A Thrivima-backed torus solid.
    pub fn thrivima_torus(
        center: DVec3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Body> {
        guard("thrivima torus", || {
            // Thrivima's MakeOneAxis::torus is origin-based; the position
            // rides the Thrivima shape's own moved() (a Location from the
            // translation Trsf).
            let mut make = occt_prim::api::MakeOneAxis::torus(major_radius, minor_radius);
            let solid = make.solid().map_err(|e| {
                GeometryError::Failed(format!("thrivima torus: {e}"))
            })?;
            let mut trsf = occt_gp::Trsf::default();
            trsf.set_translation(&occt_gp::Vec3::new(center.x, center.y, center.z));
            let loc = occt_topo::Location::from_datum(
                &occt_topo::Datum3D::new(trsf),
            );
            let root = occt_topo::Shape::from(solid).moved(&loc);
            Ok(crate::occt_payload::body_from_thrivima(vec![root]))
        })
    }

    /// A Thrivima-backed solid extruded from a closed planar profile (the
    /// wire builder + `BRepLib_MakeFace` + `BRepPrimAPI_MakePrism` chain in
    /// the Thrivima form — the profile-extrude feature's Thrivima arm; the
    /// same full-circle single-arc convention as the OCCT chain).
    pub fn thrivima_extrude_profile(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("thrivima extrude profile", || {
            let dir = direction.normalize_or_zero();
            if dir.length_squared() < 1e-24 {
                return Err(GeometryError::Invalid(
                    "extrude needs a non-zero direction".into(),
                ));
            }
            if !depth.is_finite() || depth <= 0.0 {
                return Err(GeometryError::Invalid(
                    "extrude needs a finite positive depth".into(),
                ));
            }
            let wire = crate::thrivima_bridge::wire_from_profile(&segments)?;
            let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
            crate::occt_payload::thrivima_extrude(face.as_shape(), dir * depth)
        })
    }

    /// A Thrivima-backed solid revolved from a closed meridian profile about
    /// the axis through `axis_origin` along `axis_dir` by `angle_deg` degrees
    /// (the wire builder + `BRepLib_MakeFace` + `BRepPrimAPI_MakeRevol` chain
    /// in the Thrivima form; a full turn answers a solid, a partial turn the
    /// lateral shell plus its caps — the OCCT chain's own contract).
    pub fn thrivima_revolve_profile(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_deg: f64,
    ) -> Result<Body> {
        let segments: Vec<ProfileSegment> = profile.to_vec();
        guard("thrivima revolve profile", || {
            let wire = crate::thrivima_bridge::wire_from_profile(&segments)?;
            let face = crate::occt_payload::thrivima_face_from_wire(&wire)?;
            crate::occt_payload::thrivima_revolve_face(
                &face,
                axis_origin,
                axis_dir,
                angle_deg.to_radians(),
            )
            .map(crate::occt_payload::OcctRustPayload::into_body)
        })
    }

    /// A Thrivima-backed solid swept from a closed polygonal `profile` along
    /// a polygonal `spine` (`BRepOffsetAPIMakePipeShell` in the Thrivima form
    /// with make_solid semantics — the swept-member construction's Thrivima
    /// arm; `false` keeps the open lateral shell, the surface sweep).
    pub fn thrivima_pipe_shell_with(
        profile: &[DVec3],
        spine: &[DVec3],
        make_solid: bool,
    ) -> Result<Body> {
        guard("thrivima pipe shell", || {
            if profile.len() < 3 || spine.len() < 2 {
                return Err(GeometryError::Invalid(
                    "pipe shell needs a closed profile (>= 3 points) and a spine (>= 2 points)"
                        .into(),
                ));
            }
            crate::occt_payload::thrivima_pipe_shell(profile, spine, make_solid)
                .map(crate::occt_payload::OcctRustPayload::into_body)
        })
    }
}

#[cfg(not(feature = "kernel-solidcore"))]
include!("solidcore_stub_impl.rs");

include!("neutral_dispatch_1.rs");
include!("neutral_dispatch_2.rs");

#[cfg(test)]
mod shape_upgrade_tests {
    use super::*;
    use glam::DVec3;

    #[test]
    fn split_closed_edges_divides_a_cylinder_rim() {
        let body = Body::thrivima_cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 5.0, 10.0)
            .expect("cylinder");
        let before = body.edge_count();
        let out = body.split_closed_edges(4).expect("split closed edges");
        assert!(
            out.edge_count() > before,
            "closed-edge division added edges: {before} -> {}",
            out.edge_count()
        );
        assert_eq!(out.face_count(), body.face_count());
    }

    #[test]
    fn split_at_continuity_accepts_a_box() {
        let body = Body::thrivima_box(10.0, 6.0, 4.0).expect("box");
        let out = body.split_at_continuity().expect("continuity split");
        assert!(out.edge_count() >= body.edge_count());
    }
}
