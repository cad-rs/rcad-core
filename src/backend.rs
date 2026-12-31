//! The backend contract: what any geometry kernel must honor for the
//! application layer above [`Body`](crate::Body) to be kernel-agnostic.
//!
//! Today the backends are the Thrivima OCCT port (`occt-*` crates), the
//! SolidCore SMLib port, and the triangle-soup display backend. This module
//! records the contract those abstractions commit to, so a new kernel can be
//! judged against it without re-deriving the semantics.
//!
//! # Layers
//!
//! - **Neutral vocabulary** (this module plus the neutral types already on
//!   the facade): `DVec3`, [`EdgeCurve`](crate::EdgeCurve),
//!   [`WireEdge`](crate::WireEdge), [`EdgeSummary`](crate::EdgeSummary),
//!   [`ProfileSegment`](crate::ProfileSegment), the `geom_math`
//!   curve/surface math types, and the metric structs below. Everything
//!   above the facade must be expressible in these.
//! - **The operation surface**: the methods on
//!   [`Body`](crate::Body) (primitives, booleans, queries, features,
//!   exchange). Signatures carry no kernel types.
//! - **The backend door**: kernel-form access is confined to the
//!   [`occt`](crate::occt) module (the B-类 adapter). A second backend adds
//!   its own door and a `Body` storage arm; the statements below are what
//!   it must honor.
//!
//! # Semantic contract
//!
//! 1. **Identity and sharing.** `Body::clone` bumps a shared handle: all
//!    clones observe backend-side caches written through the shape (the
//!    OCCT handle semantics; today the mesher's triangulation cache).
//!    `Body::deep_clone` is the value-semantics copy: functional
//!    transforms must run on a deep clone, never on a clone.
//! 2. **Units and tolerance.** Geometry is in millimeters; volumes are
//!    mm^3, inertias mm^5 at unit density. Kernel tolerance constants
//!    (OCCT `Precision` today) never cross the boundary: the `_eps` query
//!    variants carry the caller's tolerance explicitly, and a backend's
//!    internal confusion/parameter tolerances are backend-owned.
//! 3. **Orientation.** Wire walks expose
//!    [`WireEdge::reversed`](crate::WireEdge) instead of a backend
//!    orientation enum; face orientation is queried through
//!    `Body::planar_face_normal`. A backend's orientation conventions
//!    (forward/reversed/internal) must be expressible in these forms.
//! 4. **Errors.** Backend panics are caught once at the facade
//!    ([`guard`](crate::guard)) and surface as
//!    [`GeometryError::Internal`](crate::GeometryError::Internal); the
//!    model is unchanged. A C-ABI kernel maps its error codes into the
//!    same enum at the door.
//! 5. **Exchange.** STEP round-trips are backend-owned operations on
//!    `Body` (`export_step_string` / `import_step_string`). The neutral
//!    topology dump used by the parity tooling (the ref-JSON form) is the
//!    audit format of record for cross-backend comparison.
//!
//! # Neutral metric types
//!
//! [`InertiaTensor`] and [`PrincipalProps`] are contract-owned plain data
//! (not re-exports): a backend computes them, the facade defines their
//! shape. Field names and units follow the OCCT anchors they mirror today.

/// The geometric inertia tensor of a solid about its center of mass, at
/// unit density (mm^5) — the neutral form of the backend's
/// `GProp_GProps::MatrixOfInertia` (GProp_GProps.cxx L110-115). Multiply
/// by `density_kg_m3 * 1e-15` for the mass tensor in kg*m^2.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InertiaTensor {
    /// OCCT: ixx — the XX product of inertia.
    pub ixx: f64,
    /// OCCT: iyy — the YY product of inertia.
    pub iyy: f64,
    /// OCCT: izz — the ZZ product of inertia.
    pub izz: f64,
    /// OCCT: ixy — the XY product of inertia.
    pub ixy: f64,
    /// OCCT: ixz — the XZ product of inertia.
    pub ixz: f64,
    /// OCCT: iyz — the YZ product of inertia.
    pub iyz: f64,
}

/// Principal moments of inertia (unit density, mm^5, sorted ascending) and
/// the symmetry-axis flag — the neutral form of the backend's
/// `GProp_PrincipalProps` (`HasSymmetryAxis` answers true when two
/// principal moments are equal within the relative tolerance 1.e-10,
/// GProp_PrincipalProps.cxx L54-60).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrincipalProps {
    /// The solid has an axis (or a center) of symmetry.
    pub has_symmetry_axis: bool,
    /// The three principal moments, sorted ascending.
    pub moments: [f64; 3],
}

/// The geometry kernel a document (or one producer call) runs on: the
/// OCCT-aligned translation chain or the SolidCore SMLib port.
///
/// The setting is per-document (the evaluators read it through the
/// execution context; bodies carry it implicitly in their
/// [`crate::repr::ShapeRepr`] form), so one process can hold documents on
/// both backends — no global switch, and the same-backend boolean/measure
/// contract stays per-pair checkable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KernelBackend {
    /// The SolidCore kernel (crates.io `solidcore`, the SMLib Rust port):
    /// safe Rust, deterministic, one `Kernel` per operation.
    #[cfg_attr(feature = "kernel-solidcore", default)]
    SolidCore,
    /// The OCCT backend over the Thrivima port (the `occt-*` crates):
    /// bodies carry the [`crate::repr::ShapeRepr::OcctRust`] payload; the
    /// producers mint through the `thrivima_*` doors and the `occt-*`
    /// engines answer the reads. The default backend.
    #[cfg_attr(not(feature = "kernel-solidcore"), default)]
    OcctRust,
}

// ---------------------------------------------------------------------------
// The backend operation contract: the plug-in seam for N kernels.
//
// Every geometry read the boundary offers is a trait method here; a kernel
// plugs in by implementing [`GeometryBackend`] over its own representation
// (one impl per kernel, below). [`Body::with_backend`] is the ONE dispatch
// seam — adding kernel #N means one storage arm in [`crate::repr::ShapeRepr`]
// and one impl here; the vocabulary ([`crate::geom_value`]) and every caller
// stay untouched. No operation may branch on the backend outside this seam.
// ---------------------------------------------------------------------------

/// The per-kernel operation contract. Methods answer in the neutral
/// vocabulary (`crate::geom_value`); the index spaces are the body's own
/// per-backend occurrence orderings (`Body::face_count` is the face space).
pub trait GeometryBackend {
    /// The face's analytic surface, world-placed, in the neutral value
    /// form; `None` for a non-analytic (or non-carried) surface.
    fn face_surface_value(
        &self,
        index: usize,
    ) -> crate::Result<Option<crate::geom_value::SurfaceValue>>;

    /// The face's boundary LINE edges as world segment pairs.
    fn face_line_segments(&self, index: usize) -> crate::Result<Vec<[(f64, f64, f64); 2]>>;

    /// The face's geometric piece identity: the boundary edge endpoints'
    /// average, quantized at 1e-4 (`[i64; 3]`; `[i64::MAX; 3]` for a face
    /// without readable boundary edges) — the persistent-name matcher's
    /// cross-boolean face identity, backend-agnostic by construction.
    fn face_piece_key(&self, index: usize) -> crate::Result<[i64; 3]>;

    /// The body's occurrence table (the neutral element-identity
    /// numbering — `crate::topology::Occurrences`). A backend without the
    /// occurrence semantics refuses structured.
    fn occurrence_table(&self) -> crate::Result<crate::topology::Occurrences>;

    /// The LINE-edge world segments of one occurrence-table face (the
    /// sketch projection's read form; `crate::topology::Occurrence`).
    fn occurrence_face_line_segments(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Vec<[(f64, f64, f64); 2]>>;

    /// The surface world frame of one occurrence-table face.
    fn occurrence_surface_world(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<glam::DAffine3>;

    /// The edge occurrence's LOCAL curve row in the neutral value form
    /// plus its parameter range (the caller composes the world — the
    /// pick/anchor reads evaluate and place themselves). `None` for a
    /// degenerated edge without a curve row.
    fn occurrence_edge_curve(
        &self,
        edge: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_value::CurveValue, [f64; 2])>>;

    /// The vertex occurrence's world-placed point.
    fn occurrence_vertex_point(
        &self,
        vertex: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>>;

    /// The face occurrence's analytic surface, world-placed, in the
    /// neutral value form; `None` for a non-analytic (or absent) surface.
    fn occurrence_face_surface_value(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Option<crate::geom_value::SurfaceValue>>;

    /// The face occurrence's boundary curves sampled in WORLD space (one
    /// entry per boundary edge, outer wire first — see
    /// `crate::topology`). Refuses on backends without the OCCT-style
    /// shape graph.
    fn occurrence_face_boundary_samples(
        &self,
        face: crate::topology::Occurrence,
        samples_hint: usize,
    ) -> crate::Result<Vec<Vec<glam::DVec3>>>;

    /// The UV classification of one point against a face occurrence's
    /// loops (the face's own tolerance resolves the UV gate — the
    /// classifier is the backend's job). `None` for a non-classifiable
    /// face.
    fn occurrence_face_classify_uv(
        &self,
        face: crate::topology::Occurrence,
        uv: glam::DVec2,
    ) -> crate::Result<Option<crate::PointClass>>;

    /// The external-reference extraction: a WHOLE or per-solid subset of
    /// this body's shape as an independent body (the snapshot shares no
    /// allocation with the source). Refuses on backends without the
    /// OCCT-style shape graph.
    fn extract_sub_body(
        &self,
        selection: &crate::topology::RefSelection,
    ) -> std::result::Result<crate::Body, crate::topology::RefSelectionError>;

    /// The shape-set walk slot of the `face_index`-th face in the
    /// flattened (solid -> shell -> face) walk — the display pick's
    /// enumeration. `None` past the face count.
    fn face_walk_slot(&self, face_index: usize) -> crate::Result<Option<usize>>;

    /// The closest-approach midpoint of two edge occurrences' trimmed
    /// curves (the datum intersection estimate); `None` when either slot
    /// is not an evaluatable edge.
    fn edge_edge_closest(
        &self,
        edge_a: crate::topology::Occurrence,
        edge_b: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>>;

    /// The intersection estimate of one edge occurrence's world curve
    /// with a datum plane (origin + normal); `None` for the parallel /
    /// no-convergence forms (the caller's structured refusals).
    fn edge_plane_closest(
        &self,
        edge: crate::topology::Occurrence,
        plane_origin: glam::DVec3,
        plane_normal: glam::DVec3,
    ) -> crate::Result<Option<crate::geom_value::CurvePlaneOutcome>>;

    /// The face occurrence's sampler basis: the analytic surface row in
    /// the shared geometry language ([`rcad_core::geom_math::Surface3`],
    /// the trimmed basis unwrapped) plus the sampler's UV bounds. The
    /// local frame is the sampler's own convention (the caller samples
    /// points/tangents/curvatures through the surface's evaluation
    /// forms). `None` for a surface-less face.
    fn occurrence_face_surface3(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Option<(crate::geom_math::Surface3, [f64; 4])>>;

    /// The area-weighted centroid of the face occurrence's triangulated
    /// surface in WORLD space (the datum "center of face" anchor — the
    /// kernel's face-triangle gprop walk's neutral form). `None` for a
    /// face with no triangulable geometry.
    fn occurrence_face_area_centroid(
        &self,
        face: crate::topology::Occurrence,
    ) -> crate::Result<Option<glam::DVec3>>;



    /// The kind of every live shape-set walk slot, in walk order.
    fn walk_shape_kinds(&self) -> crate::Result<Vec<crate::topology::TopoKind>>;

    /// The walk slot of the LAST live solid (the dress-up root rule).
    fn last_solid_walk_slot(&self) -> crate::Result<Option<usize>>;
}

