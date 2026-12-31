//! The SolidCore API surface for builds that select another kernel.
//!
//! Only the neutral data types and the few entry points the rest of the
//! workspace names compile here; the engine itself lives behind the
//! `kernel-solidcore` feature. Every operation that would need the engine
//! answers `unimplemented!` — `Body::is_solidcore()` is `false` in these
//! builds, so the SolidCore-only branches never call them.

use crate::Body;
pub use crate::curvature::{CurvatureSample, FaceCurvatureGrid, FaceCurvatureSample};
pub use crate::form::{FormCage, FormCageQuality, FormCageReport, FormCageTopology, FormMatchMode};

/// The kernel payload type. It exists only so [`crate::repr::ShapeRepr`]
/// keeps one source form; no SolidCore body is ever constructed.
#[derive(Debug)]
pub struct Brep;

impl Brep {
    /// The value-semantics standing copy the deep-clone door asks for.
    pub fn clone_standing_for_self(&self) -> Result<Brep, String> {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }
}

/// The density-weighted measures the mass doors read.
#[derive(Debug, Clone, Copy)]
pub struct PreciseProperties {
    pub area: f64,
    pub volume: f64,
    pub mass: f64,
    pub moments: [glam::DVec3; 8],
}

/// The mass-property record the `Body` mass/inertia doors consume.
#[derive(Debug, Clone, Copy)]
pub struct MassProperties {
    pub properties: PreciseProperties,
    pub centroid: glam::DVec3,
    pub inertia: glam::DVec3,
    pub products: glam::DVec3,
}

/// A build without the SolidCore engine carries no SolidCore bodies.
pub fn is_solidcore(_body: &Body) -> bool {
    false
}

/// The empty SolidCore body: never reachable when the engine is absent.
pub fn empty_body() -> Body {
    unimplemented!("the SolidCore kernel is not compiled in this build")
}

/// The SolidCore extrusion door: never reachable when the engine is absent.
pub fn extrude_solid(
    _profile: &[crate::ProfileSegment],
    _direction: glam::DVec3,
    _depth: f64,
) -> Result<Body, crate::GeometryError> {
    unimplemented!("the SolidCore kernel is not compiled in this build")
}
    // The free-function doors the non-SolidCore modules still name.
pub(crate) fn apply_rigid_transform(
    b: &mut Brep,
    transform: glam::DAffine3,
) -> Result<(), String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn area(b: &mut Brep) -> crate::Result<f64>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn boolean(
    op: crate::BoolOp,
    a: Brep,
    b: Brep,
) -> Result<Brep, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn boolean_guard(
    op: crate::BoolOp,
    orig_a: &mut Brep,
    orig_b: &mut Brep,
    out: &Brep,
) -> Result<(), crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn bounding_box(b: &Brep) -> crate::Result<[f64; 6]>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn classify_point_on(body: &Body, p: glam::DVec3, tol: f64) -> Option<crate::PointClass>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn clone_operand(b: &Brep) -> Result<Brep, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn compound(bodies: &[Body]) -> Result<Body, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn container_decode(data: &[u8]) -> Result<Brep, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn container_encode(b: &mut Brep) -> Result<Vec<u8>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn edge_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn edge_count(b: &Brep) -> crate::Result<usize>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn edge_summaries(b: &Brep) -> crate::Result<Vec<crate::EdgeSummary>>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn face_area_centroid_on(
    b: &mut Brep,
    face_index: usize,
    plane_point: glam::DVec3,
    plane_normal: glam::DVec3,
) -> crate::Result<Option<glam::DVec3>>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn face_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn face_count(b: &Brep) -> crate::Result<usize>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn face_line_segments_on(
    brep: &Brep,
    index: usize,
) -> Result<Vec<[(f64, f64, f64); 2]>, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn face_piece_key_on(
    brep: &Brep,
    index: usize,
) -> Result<[i64; 3], crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn face_plane_at(
    body: &Body,
    index: usize,
) -> Option<(glam::DVec3, glam::DVec3)>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn face_surface3(
    brep: &Brep,
    index: usize,
) -> Result<Option<crate::geom_math::Surface3>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub fn from_brep(brep: Brep) -> Body
    {
        let _ = brep;
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn imprint_segments_on_face_on(
    body: &Body,
    face_index: usize,
    segments: &[crate::ProfileSegment],
    tolerance: f64,
) -> Result<Body, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn inertia_about_centroid(mp: &MassProperties, volume: f64) -> crate::InertiaTensor
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn is_empty_result(b: &Brep) -> bool
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn linear_measure(b: &Brep) -> crate::Result<f64>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn loft_triangle_to_apex_on(
    points: [glam::DVec3; 3],
    apex: glam::DVec3,
) -> Result<Body, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn mass_properties(b: &mut Brep) -> crate::Result<MassProperties>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn min_distance_on(a: &Body, b: &Body) -> Option<f64>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn move_faces_on(
    body: &Body,
    face_indices: &[usize],
    distance: f64,
) -> Result<Body, crate::GeometryError>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn nb_shells(b: &Brep) -> crate::Result<usize>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn nb_solids(b: &Brep) -> crate::Result<usize>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn offset_solid_on_with_round(
    body: &Body,
    distance: f64,
    round: bool,
) -> Result<Body, crate::GeometryError>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn shell_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn solid_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn split_body_by_plane_on(
    body: &Body,
    origin: glam::DVec3,
    normal: glam::DVec3,
) -> Result<Option<(Body, Body)>, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn split_faces_by_plane_on(
    body: &Body,
    face_indices: &[usize],
    origin: glam::DVec3,
    normal: glam::DVec3,
) -> Result<Option<Body>, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn split_sheet_on(
    body: &Body,
    cutter: &Body,
) -> Result<Vec<Body>, crate::GeometryError>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub(crate) fn topology_dump(b: &Brep) -> crate::Result<String>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn transform_face_on(
    body: &Body,
    face_index: usize,
    translation: [f64; 3],
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    angle: f64,
) -> Result<Body, crate::GeometryError>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn vertex_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }

pub(crate) fn vertex_count(b: &Brep) -> crate::Result<usize>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn vertex_point_at(
    b: &Brep,
    index: usize,
) -> crate::Result<Option<glam::DVec3>>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub(crate) fn wire_bodies(b: &Brep) -> Result<Vec<Body>, String>
    {
        Err("the SolidCore kernel is not compiled in this build".to_string())
    }
