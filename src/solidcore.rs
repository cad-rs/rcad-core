//! The SolidCore adapter door — the second backend's kernel-form access
//! (the [`crate::occt`] pattern, B-类 per the boundary rules).
//!
//! SolidCore is the SMLib Rust port (crates.io `solidcore`, Apache-2.0):
//! safe Rust, deterministic, no panics on bad input, no global state, "one
//! `Kernel` per thread". That last guarantee decides the Kernel management
//! here: **a fresh `Kernel::default()` per operation** — the `Body` is an
//! `Arc<Mutex<..>>` shared across threads, so no `Kernel` is ever stored.
//! The empty `AttributeStore` form of `PropertyAttributes` is the crate's
//! own test-anchored pattern (density-only mass, no per-entity overrides).
//!
//! Application code goes through the `Body` operations; this module is the
//! door the dispatch half (`Body::is_solidcore` arms in lib.rs) calls.

use crate::backend::InertiaTensor;
use crate::Body;
use solidcore::mass::integrator::properties as properties;
use solidcore::mass::integrator::properties::{
    brep_area, brep_mass_properties, MassProperties, PropertyAttributes,
};
use solidcore::primitive as sc_primitive;
use solidcore::math::Point3;
use solidcore::topology::brep::p1;
use solidcore::topology::edge as sc_edge;
use solidcore::{boolean as sc_boolean, query as sc_query};
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::Kernel;

/// A fresh operation Kernel (the crate's determinism guarantee makes every
/// op independent; nothing persists between calls).
///
/// The plain default since the main-branch pivot (2026-12-12): the
/// property-integrator fix (split spans at surface knots, WR-494/#1435)
/// and the sweep-path fixes (`revolve_analytic_profile_faces` + the torus
/// set — "the kernel SolidCraft runs", issue-1672) are all DEFAULT
/// behaviour on main — the 1.0.1 opt-in flags are retired upstream, the
/// crate's own issue-1672 test runs `Kernel::default()`. The one remaining
/// sweep-relevant opt-in (`linear_sweep_arc_is_cylinder`, WR-565) rides
/// the extrude door, which turns it on for its arc profiles (the OCCT
/// prism answers cylinders there).
pub(crate) fn kernel() -> Kernel {
    Kernel::default()
}

/// Publish a SolidCore B-rep as a body — the producer door (the
/// [`crate::occt::from_brep`] form for the second backend).
pub fn from_brep(brep: solidcore::Brep) -> Body {
    Body {
        repr: std::sync::Arc::new(std::sync::Mutex::new(
            crate::repr::ShapeRepr::SolidCore(brep),
        )),
    }
}

/// The empty brep body (the arena default form) — the no-geometry
/// pass-through arm's second-backend answer.
pub fn empty_body() -> Body {
    from_brep(solidcore::Brep::new())
}

/// The dispatch predicate (the `is_soup` form).
pub fn is_solidcore(body: &Body) -> bool {
    matches!(
        &*crate::repr::lock_repr(body),
        crate::repr::ShapeRepr::SolidCore(_)
    )
}

/// The honest empty-result predicate (the 2026-12-11d probe facts): the
/// empty boolean result (the identical cut) answers `brep_material_census`
/// (0, 0) — no material region, no shells, no vertices — while
/// `get_faces`/`get_edges` refuse with the upstream SM_ERR (the empty
/// list head) and the mass door refuses "not a manifold solid". An empty
/// result is not a broken solid: the metric doors answer the honest zeros
/// (the same form the OCCT identical cut takes — its gprop walk answers
/// ~0) and the topology doors answer the empty graph. A census failure
/// (a genuinely broken brep) is NOT empty — the doors keep surfacing it.
pub(crate) fn is_empty_result(b: &solidcore::Brep) -> bool {
    let no_material = sc_query::api_queries::brep_material_census(b)
        .map(|(solids, _)| solids == 0)
        .unwrap_or(false);
    if !no_material {
        return false;
    }
    // A non-solid body (an adopted face/wire) carries geometry; the
    // EMPTY result is the one with no edges and no vertices either (its
    // face/edge list queries refuse with the upstream SM_ERR — the
    // `unwrap_or(true)` reads that as empty).
    let no_edges = sc_query::api_queries::get_edges(b)
        .map(|e| e.is_empty())
        .unwrap_or(true);
    let no_verts = p1::vertices(b, None)
        .map(|v| v.is_empty())
        .unwrap_or(true);
    no_edges && no_verts
}

/// The no-material predicate (broader than [`is_empty_result`]): the
/// empty boolean result AND any legitimately non-solid body (an adopted
/// face/wire) — both enclose no material, so the mass doors answer the
/// honest zero form.
pub(crate) fn has_no_material(b: &solidcore::Brep) -> bool {
    sc_query::api_queries::brep_material_census(b)
        .map(|(solids, _)| solids == 0)
        .unwrap_or(false)
}

/// The zero mass form of the empty result.
fn zero_mass_properties() -> MassProperties {
    use solidcore::mass::integrator::properties::PreciseProperties;
    MassProperties {
        properties: PreciseProperties {
            area: 0.0,
            volume: 0.0,
            mass: 0.0,
            moments: [0.0; 8].map(|_| solidcore::math::Vec3::ZERO),
        },
        centroid: Point3::ZERO,
        inertia: solidcore::math::Vec3::ZERO,
        products: solidcore::math::Vec3::ZERO,
    }
}

/// The mass properties of a SolidCore body at unit density, measured about
/// the world origin (`brep_mass_properties` shifts from the bbox midpoint
/// internally). The 1e-9 accuracy is the audit caliber — the crate's own
/// tests hold exact answers at 1e-6 on the same shapes. The empty
/// attribute store is the density-only form (the crate-test pattern). The
/// empty boolean result answers the zero form (see [`is_empty_result`]).
pub(crate) fn mass_properties(b: &mut solidcore::Brep) -> solidcore::Result<MassProperties> {
    if has_no_material(b) {
        return Ok(zero_mass_properties());
    }
    let store = AttributeStore::default();
    let attrs = PropertyAttributes {
        store: &store,
        key_of: &|_| ObjectKey(0),
    };
    brep_mass_properties(&kernel(), b, 1e-9, 1.0, Point3::ZERO, &attrs)
}

/// The surface area (`brep_area`) at the audit accuracy; the empty result
/// answers 0.
pub(crate) fn area(b: &mut solidcore::Brep) -> solidcore::Result<f64> {
    if is_empty_result(b) {
        return Ok(0.0);
    }
    brep_area(&kernel(), b, 1e-9)
}

/// The body's real STEP text through the crate's own native writer
/// (`solidcore_step_export::brep_to_model` + `write`): the brep mapped to
/// the neutral step Model (analytic kinds verbatim — Plane/Sphere/Torus/
/// Cone/Revolution/Extrusion, BSpline surfaces, Line/Ellipse/BSpline
/// curves), then the ISO-10303-21 AP203 text. Unsupported geometry is the
/// writer's own `ExportError` — surfaced verbatim, never approximated.
pub(crate) fn step_text(body: &Body) -> Result<String, crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    let model = solidcore_step_export::brep_to_model(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore step export: {e}")))?;
    solidcore_step_export::write(&model)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore step write: {e}")))
}

/// The neutral inertia tensor about the centroid (the parallel-axis shift
/// from the world-origin measure; the same form the OCCT gprop path takes).
pub(crate) fn inertia_about_centroid(mp: &MassProperties, volume: f64) -> InertiaTensor {
    let c = mp.centroid;
    let v = volume;
    // I_origin = I_centroid + V * (off-diagonal outer product of c).
    let ixx = mp.inertia.x - v * (c.y * c.y + c.z * c.z);
    let iyy = mp.inertia.y - v * (c.x * c.x + c.z * c.z);
    let izz = mp.inertia.z - v * (c.x * c.x + c.y * c.y);
    let ixy = mp.products.z - v * c.x * c.y;
    let ixz = mp.products.y - v * c.x * c.z;
    let iyz = mp.products.x - v * c.y * c.z;
    InertiaTensor {
        ixx,
        iyy,
        izz,
        ixy,
        ixz,
        iyz,
    }
}



/// The per-kind topology counts, one door each (the lib.rs count-family
/// dispatch sites; the `p1`/`api_queries` enumerations stay behind here).
pub(crate) fn vertex_count(b: &solidcore::Brep) -> solidcore::Result<usize> {
    Ok(p1::vertices(b, None)?.len())
}

pub(crate) fn edge_count(b: &solidcore::Brep) -> solidcore::Result<usize> {
    Ok(edges_or_empty(b)?.len())
}

pub(crate) fn face_count(b: &solidcore::Brep) -> solidcore::Result<usize> {
    Ok(faces_or_empty(b)?.len())
}

pub(crate) fn nb_solids(b: &solidcore::Brep) -> solidcore::Result<usize> {
    Ok(sc_query::api_queries::brep_material_census(b)?.0)
}

pub(crate) fn nb_shells(b: &solidcore::Brep) -> solidcore::Result<usize> {
    Ok(p1::shells(&mut kernel(), b, None)?.len())
}

/// The tight bounding box extents, as the six world coordinates; the
/// caller answers `None` for the empty result (the predicate is public for
/// that dispatch).
/// The tight bounding box extents, as the six world coordinates (the
/// empty result refuses here; the lib.rs dispatch answers `None` through
/// the [`is_empty_result`] predicate — an empty body has no box).
pub(crate) fn bounding_box(b: &solidcore::Brep) -> solidcore::Result<[f64; 6]> {
    let ext = sc_query::api_queries::brep_bounding_box(&kernel(), b, true)?;
    Ok([
        ext.min_at(0), ext.min_at(1), ext.min_at(2),
        ext.max_at(0), ext.max_at(1), ext.max_at(2),
    ])
}

/// Point-in-solid classification — the solidcore arm of
/// [`Body::classify_point`]. Runs the kernel's `BrepQuery::point_3d_classify`
/// on a standing-operand clone at the caller's tolerance with boundary
/// intersections, mapping a material region to `In`, a void region to `Out`
/// and a face/edge/vertex hit to `On` (the OCCT `SolidClassifier` state set).
/// `None` for a non-finite point/tolerance, a negative tolerance, an empty
/// body or an unclassified/refused solve.
pub(crate) fn classify_point_on(body: &Body, p: glam::DVec3, tol: f64) -> Option<crate::PointClass> {
    if !p.is_finite() || !tol.is_finite() || tol < 0.0 {
        return None;
    }
    let mut brep = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).ok()?
    };
    let k = kernel();
    let query = solidcore::query::brep::BrepQuery::of_brep(&brep);
    let pc = query
        .point_3d_classify(&k, &mut brep, Point3::new(p.x, p.y, p.z), tol, true)
        .ok()?;
    use solidcore::error::EntityRef;
    use solidcore::intersect::point_class::PointClassType;
    Some(match pc.point_class() {
        PointClassType::Vertex | PointClassType::Edge | PointClassType::Face => {
            crate::PointClass::On
        }
        PointClassType::Region => match pc.object() {
            Some(EntityRef::Region(region)) => {
                let material = brep
                    .region(region)
                    .map(|rg| rg.is_void() == 0)
                    .unwrap_or(false);
                if material {
                    crate::PointClass::In
                } else {
                    crate::PointClass::Out
                }
            }
            _ => crate::PointClass::Out,
        },
        _ => return None,
    })
}

/// The minimum distance between two solidcore bodies — the solidcore arm
/// of [`Body::min_distance_to`]. Mirrors OCCT
/// `BRepExtrema_DistShapeShape` (including its `SolidTreatment`): two solid
/// bodies answer zero when their boundaries touch or cross AND when one
/// encloses the other (`meets` decides sharing material / boundary contact
/// with the kernel's bracket); otherwise the boundary gap bracket's witness
/// distance (`boundary_distance` upper, width 1e-9). `None` for an empty
/// body, a non-finite witness, or a refused solve — an honest no-solution,
/// never a panicking bridge.
pub(crate) fn min_distance_on(a: &Body, b: &Body) -> Option<f64> {
    let (brep_a, solids_a) = {
        let brep = crate::repr::lock_solidcore(a);
        let clone = clone_operand(&brep).ok()?;
        let solids = nb_solids(&clone).unwrap_or(0);
        (clone, solids)
    };
    let (brep_b, solids_b) = {
        let brep = crate::repr::lock_solidcore(b);
        let clone = clone_operand(&brep).ok()?;
        let solids = nb_solids(&clone).unwrap_or(0);
        (clone, solids)
    };
    let ops_a = solidcore_ops::body::Body::from_kernel(brep_a);
    let ops_b = solidcore_ops::body::Body::from_kernel(brep_b);
    if solids_a > 0 && solids_b > 0 {
        if let Ok(true) = ops_a.meets(&ops_b, 1e-7) {
            return Some(0.0);
        }
    }
    let gap = ops_a.boundary_distance(&ops_b, 1e-9).ok()?;
    gap.upper.is_finite().then_some(gap.upper)
}

/// The edge list with the honest empty form: `get_edges` refuses with the
/// upstream SM_ERR on an empty list head (the §0 probe facts). A brep
/// whose material census is live but carries no edges (the empty cut, the
/// adopted vertex-only body) answers the empty list; a census failure (a
/// genuinely broken brep) still surfaces its error.
fn edges_or_empty(b: &solidcore::Brep) -> solidcore::Result<Vec<solidcore::EdgeId>> {
    match sc_query::api_queries::get_edges(b) {
        Ok(edges) => Ok(edges),
        Err(e) if has_no_material(b) => {
            let _ = e;
            Ok(Vec::new())
        }
        Err(e) => Err(e),
    }
}

/// The face list with the same honest empty form (see [`edges_or_empty`]).
fn faces_or_empty(b: &solidcore::Brep) -> solidcore::Result<Vec<solidcore::FaceId>> {
    match sc_query::api_queries::get_faces(b) {
        Ok(faces) => Ok(faces),
        Err(e) if has_no_material(b) => {
            let _ = e;
            Ok(Vec::new())
        }
        Err(e) => Err(e),
    }
}

/// The accumulated linear measure (the gprop-linear analog: the per-edge
/// `edge_properties` lengths summed over the edge walk); an edge-less
/// body (the empty result, the adopted vertex-only body) answers 0.
pub(crate) fn linear_measure(b: &solidcore::Brep) -> solidcore::Result<f64> {
    let k = kernel();
    let mut total = 0.0;
    for e in edges_or_empty(b)? {
        total += properties::edge_properties(
            &k,
            b,
            e,
            1e-9,
            Point3::ZERO,
            0.0,
        )?
        .length;
    }
    Ok(total)
}

/// One sampled curvature point on a solidcore body's face (the part
/// workbench `analysis_view::Sample`'s second-backend mirror): position,
/// surface natural normal and the curvatures at it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurvatureSample {
    /// The 3D position on the surface.
    pub point: glam::DVec3,
    /// The surface's natural unit normal (`Su x Sv` — no face-use flip,
    /// exactly the OCCT arm's `basis.normal_at` convention).
    pub normal: glam::DVec3,
    /// Gaussian curvature at the point.
    pub gaussian: f64,
    /// Mean curvature at the point.
    pub mean: f64,
    /// Maximum principal curvature at the point.
    pub k1: f64,
    /// Minimum principal curvature at the point.
    pub k2: f64,
}

/// One grid sample with its own UV coordinates (the grouped grid's form —
/// the coordinates ride along so the callers can rebuild the grid's rows:
/// the isocurve view's iso polylines group the samples by them, the
/// per-face curvature report folds them without any alignment).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceCurvatureSample {
    /// The sample's `(u, v)` in the face's own parameters.
    pub uv: [f64; 2],
    /// The 3D position on the surface.
    pub point: glam::DVec3,
    /// The surface's natural unit normal (`Su x Sv` — no face-use flip).
    pub normal: glam::DVec3,
    /// Gaussian curvature at the point.
    pub gaussian: f64,
    /// Mean curvature at the point.
    pub mean: f64,
    /// Maximum principal curvature at the point.
    pub k1: f64,
    /// Minimum principal curvature at the point.
    pub k2: f64,
}

/// One face's curvature grid (the grouped form [`curvature_samples`]
/// flattens — one evaluation loop, both doors): the face's arena ordinal,
/// its own parameter box, the grid side the face was sampled with and the
/// samples that answered. A degenerate sample (a pole, an apex) is absent
/// from the list — its absence is how the callers see the skip (the flat
/// gate's skip semantics, byte-stable under the grouping).
#[derive(Debug, Clone, PartialEq)]
pub struct FaceCurvatureGrid {
    /// The face's arena ordinal (the `get_faces` enumeration position —
    /// the pick layer's occurrence order).
    pub face: usize,
    /// The face's own parameter box `(u0, u1, v0, v1)` (`GetUVDomain`).
    pub domain: [f64; 4],
    /// The grid side the face was sampled with (`grid.max(2)`).
    pub n: usize,
    /// The samples that answered, u-major (the `i` loop outer).
    pub samples: Vec<FaceCurvatureSample>,
}

/// Sample every face that carries a surface on a `grid x grid` UV patch
/// (the second backend's `analysis_view::sample_body`): the face's
/// parameter box (`topology::face::uv_domain` — `GetUVDomain`, the
/// BRepAdaptor box's read form: a plane in axis lengths, a full wall in
/// arc length, the fitted sphere patches in `[0, 1]`) walked on the
/// inclusive linear grid, each sample the `SmSurface::EvaluateGeometric`
/// port (`Surface::evaluate_geometric`: Gaussian/mean/principal
/// curvatures off the fundamental forms). A face without a surface is
/// skipped; a degenerate sample (a pole, an apex — `EvaluateGeometric`
/// refuses with its singular-point status there) is skipped too, the
/// measure-zero set the grid's remaining samples cover. An edge-less or
/// surface-less body answers the empty list; the caller carries the
/// user-facing refusal (the empty result is not a broken solid).
///
/// The probe record (2026-12-13, the 6aa checklist answers): the record
/// `FaceSurface` form has no brep-face door (its one constructor feeds
/// the STEP import's record-body conversion) and needs none — the
/// evaluation doors hang off the kernel `Surface`
/// (`topology::face::surface`) directly; the section direction
/// (`evaluate_normal_section`) projects onto the tangent plane through
/// the principal curvature vectors, so a direction parallel to the
/// normal answers the silent `(ZERO, 0.0)` degenerate arm — the
/// principal curvatures off `evaluate_geometric` need no direction at
/// all.
pub fn curvature_samples(
    body: &Body,
    grid: usize,
) -> Result<Vec<CurvatureSample>, crate::GeometryError> {
    Ok(face_curvature_grids(body, grid)?
        .into_iter()
        .flat_map(|g| g.samples.into_iter())
        .map(
            |s| CurvatureSample {
                point: s.point,
                normal: s.normal,
                gaussian: s.gaussian,
                mean: s.mean,
                k1: s.k1,
                k2: s.k2,
            },
        )
        .collect())
}

/// The grouped form of [`curvature_samples`] (the same evaluation loop,
/// one door per consumer shape): per face — the arena ordinal, the
/// parameter box, the grid side and the uv-tagged samples. The part
/// workbench's per-face curvature report folds each face's min/max off
/// the grouping; the isocurve view rebuilds the iso polylines from the
/// uv coordinates (both computed with this gate's exact grid arithmetic,
/// so a rebuilt `sample_param` value matches a sample's `uv` bit-exactly).
pub fn face_curvature_grids(
    body: &Body,
    grid: usize,
) -> Result<Vec<FaceCurvatureGrid>, crate::GeometryError> {
    use solidcore::nurbs::knots::Side;
    use solidcore::topology::face as face_p2;

    let n = grid.max(2);
    let brep = crate::repr::lock_solidcore(body);
    let k = kernel();
    let faces = faces_or_empty(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("curvature samples: {e}")))?;
    let mut out = Vec::new();
    for (ordinal, fid) in faces.into_iter().enumerate() {
        // `GetSurface`: the face's surface, skipped when absent
        let Some(surface) = face_p2::surface(&brep, fid)
            .map_err(|e| crate::GeometryError::Failed(format!("curvature samples: {e}")))?
        else {
            continue;
        };
        // `GetUVDomain`: the face's parameter box in the surface's own
        // parameters (finite for every constructed face; the inclusive
        // linear grid mirrors `analysis_view::sample_param`'s form, the
        // degenerate-direction collapse included)
        let dom = face_p2::uv_domain(&brep, fid)
            .map_err(|e| crate::GeometryError::Failed(format!("curvature samples: {e}")))?;
        let (u0, u1) = (dom.min().x, dom.max().x);
        let (v0, v1) = (dom.min().y, dom.max().y);
        let mut grid_face = FaceCurvatureGrid {
            face: ordinal,
            domain: [u0, u1, v0, v1],
            n,
            samples: Vec::new(),
        };
        for i in 0..n {
            let u = if (u1 - u0).abs() < 1e-12 {
                u0
            } else {
                u0 + (u1 - u0) * i as f64 / (n - 1) as f64
            };
            for j in 0..n {
                let v = if (v1 - v0).abs() < 1e-12 {
                    v0
                } else {
                    v0 + (v1 - v0) * j as f64 / (n - 1) as f64
                };
                let uv = solidcore::math::Point2::new(u, v);
                let Ok(geo) = surface.evaluate_geometric(&k, uv, Side::Left, Side::Left) else {
                    continue;
                };
                let Ok(point) = surface.evaluate_point(&k, uv) else {
                    continue;
                };
                let Ok(normal) = surface.evaluate_normal(&k, uv, Side::Left, Side::Left) else {
                    continue;
                };
                let unit = normal.unitize().unwrap_or(normal);
                grid_face.samples.push(FaceCurvatureSample {
                    uv: [u, v],
                    point: glam::DVec3::new(point.x, point.y, point.z),
                    normal: glam::DVec3::new(unit.x, unit.y, unit.z),
                    gaussian: geo.gaussian_curvature,
                    mean: geo.normal_curvature,
                    k1: geo.principle_curvature1,
                    k2: geo.principle_curvature2,
                });
            }
        }
        out.push(grid_face);
    }
    Ok(out)
}

/// The body's visible outline in the view's own screen frame: the
/// `solidcore-ops` exact orthographic hidden-line run (`hlr::View::new`
/// — screen x = `normalize(dir x up)`, screen y = `x x dir`), its
/// visible uncovered pieces unfolded to 2D segments in screen
/// millimetres, world-aligned (the run recentres on the scene internally
/// and shifts back — the crate's "shifted back at the end" contract).
/// For the orthogonal unit frames every analysis view answers, this is
/// the OCCT projector frame with x negated — the convention
/// `analysis_view::outline_in_frame` already converts from (its
/// hlr_project_dir doc: x_dir = `-(up x dir)`).
///
/// The feeding chain is the ops sanctioned path: a standing clone of the
/// kernel brep (`clone_standing_for_self` — the read side keeps the
/// original untouched) wrapped in `ops::body::Body::from_kernel`, its
/// record read (`Body::to_record` — the solidcore-convert round trip
/// with its check), then `ops::hlr::prepare` + `hidden_lines`.
///
/// Faces outside the analytic subset refuse structured: the crate draws
/// the rest but their silhouettes are missing AND anything they could
/// hide is only reported uncertain (the crate hlr.rs module doc) — a
/// drawing that presents partial visibility as truth is a silent
/// semantic swap, so the bridge refuses and the caller renders the
/// degradation note it carries. The fitted-analytic recognition (the
/// module doc: spline patches recognised to 1e-9 relative and trimmed in
/// their own chart) covers the no-pole fitted sphere, so the analytic
/// family answers whole.
pub fn outline_segments(
    body: &Body,
    dir: glam::DVec3,
    up: glam::DVec3,
) -> Result<Vec<[glam::DVec2; 2]>, crate::GeometryError> {
    use solidcore_ops::hlr as sc_hlr;
    // A standing clone: the record read may edit the copy (the
    // record-side surface turns), never the live body.
    let clone = {
        let brep = crate::repr::lock_solidcore(body);
        brep
            .clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("outline: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(clone);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("outline: record: {e}")))?;
    let opts = sc_hlr::Options {
        freeform: false,
        ..Default::default()
    };
    let prepared = sc_hlr::prepare(&record, &opts)
        .map_err(|e| crate::GeometryError::Failed(format!("outline: prepare: {e}")))?;
    let view = sc_hlr::View::new(
        solidcore_record::Vec3 {
            x: dir.x,
            y: dir.y,
            z: dir.z,
        },
        solidcore_record::Vec3 {
            x: up.x,
            y: up.y,
            z: up.z,
        },
    )
    .map_err(|e| crate::GeometryError::Invalid(format!("outline: view: {e}")))?;
    let drawing = sc_hlr::hidden_lines(
        &[prepared],
        &[sc_hlr::Placement {
            body: 0,
            rotation: [
                solidcore_record::Vec3 { x: 1.0, y: 0.0, z: 0.0 },
                solidcore_record::Vec3 { x: 0.0, y: 1.0, z: 0.0 },
                solidcore_record::Vec3 { x: 0.0, y: 0.0, z: 1.0 },
            ],
            translation: solidcore_record::Vec3 { x: 0.0, y: 0.0, z: 0.0 },
        }],
        &view,
        &opts,
        &|| false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("outline: hidden lines: {e}")))?;
    if !drawing.unsupported.is_empty() {
        let first = &drawing.unsupported[0];
        return Err(crate::GeometryError::Failed(format!(
            "outline: {} face(s) outside the analytic subset (first: face {}, {})",
            drawing.unsupported.len(),
            first.face,
            first.reason,
        )));
    }
    let mut out = Vec::new();
    for line in &drawing.lines {
        for piece in &line.pieces {
            // The visible, uncovered pieces are the drawing's truth: a
            // covered piece is drawn by another piece (a duplicate), an
            // uncertain piece is explicitly not decided (never guessed).
            if piece.visibility != sc_hlr::Visibility::Visible || piece.covered {
                continue;
            }
            flatten_seg2(&piece.geometry, &mut out);
        }
    }
    Ok(out)
}

/// One `Seg2` as 2D segments: the line exact, an arc flattened at 48
/// samples per full circle (the OCCT arm's `CURVE_SAMPLES` convention,
/// rcad-drawing hlr_view.rs L28), a cubic at 16 (uniform-parameter
/// Bézier sampling), a conic at 24 (the rational quadratic evaluated on
/// its parameter), a higher Bézier at 16 (the freeform-edge forms the
/// analytic scene never answers).
fn flatten_seg2(
    geometry: &[solidcore_record::profile::Seg2],
    out: &mut Vec<[glam::DVec2; 2]>,
) {
    use solidcore_record::profile::Seg2;
    for seg in geometry {
        match seg {
            Seg2::Line { a, b } => {
                out.push([glam::DVec2::new(a.x, a.y), glam::DVec2::new(b.x, b.y)]);
            }
            Seg2::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let n = (((sweep.abs() / std::f64::consts::TAU) * 48.0).ceil() as usize).max(1);
                let mut prev = glam::DVec2::new(
                    center.x + radius * start.cos(),
                    center.y + radius * start.sin(),
                );
                for k in 1..=n {
                    let t = start + sweep * (k as f64) / (n as f64);
                    let p =
                        glam::DVec2::new(center.x + radius * t.cos(), center.y + radius * t.sin());
                    out.push([prev, p]);
                    prev = p;
                }
            }
            Seg2::Cubic { p0, p1, p2, p3 } => {
                flatten_bezier(&[p0.x, p1.x, p2.x, p3.x], &[p0.y, p1.y, p2.y, p3.y], 4, out);
            }
            Seg2::Conic { a, apex, b, w } => {
                // The rational quadratic at uniform parameters (the exact
                // conic's sampled chords).
                const CONIC_SAMPLES: usize = 24;
                let point = |t: f64| {
                    let mt = 1.0 - t;
                    let (b0, b1, b2) = (mt * mt, 2.0 * mt * t * w, t * t);
                    let denom = b0 + b1 + b2;
                    glam::DVec2::new(
                        (b0 * a.x + b1 * apex.x + b2 * b.x) / denom,
                        (b0 * a.y + b1 * apex.y + b2 * b.y) / denom,
                    )
                };
                let mut prev = point(0.0);
                for k in 1..=CONIC_SAMPLES {
                    let p = point(k as f64 / CONIC_SAMPLES as f64);
                    out.push([prev, p]);
                    prev = p;
                }
            }
            Seg2::Bezier { n, p } => {
                let degree = *n as usize;
                let (xs, ys): (Vec<f64>, Vec<f64>) = (
                    p.iter().take(degree + 1).map(|q| q.x).collect(),
                    p.iter().take(degree + 1).map(|q| q.y).collect(),
                );
                flatten_bezier(&xs, &ys, degree + 1, out);
            }
        }
    }
}

/// One Bézier of `count` control points as uniform-parameter chords.
fn flatten_bezier(
    xs: &[f64],
    ys: &[f64],
    count: usize,
    out: &mut Vec<[glam::DVec2; 2]>,
) {
    const BEZIER_SAMPLES: usize = 16;
    let bernstein = |t: f64, i: usize| -> f64 {
        let mt = 1.0 - t;
        let binom = |n: usize, k: usize| -> f64 {
            (0..k).fold(1.0f64, |acc, j| acc * (n - j) as f64 / (j + 1) as f64)
        };
        binom(count - 1, i) * mt.powi((count - 1 - i) as i32) * t.powi(i as i32)
    };
    let at = |t: f64| {
        let mut p = glam::DVec2::ZERO;
        for (i, (&x, &y)) in xs.iter().zip(ys.iter()).enumerate().take(count) {
            let b = bernstein(t, i);
            p += glam::DVec2::new(b * x, b * y);
        }
        p
    };
    let mut prev = at(0.0);
    for k in 1..=BEZIER_SAMPLES {
        let p = at(k as f64 / BEZIER_SAMPLES as f64);
        out.push([prev, p]);
        prev = p;
    }
}

/// The box producer (the `create_box` semantics: the corner at the origin
/// and the three positive extents — the `box_solid` anchor on this arm).
pub fn box_solid(dx: f64, dy: f64, dz: f64) -> Result<Body, crate::GeometryError> {
    if !(dx > 0.0 && dy > 0.0 && dz > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "box extents must be positive".into(),
        ));
    }
    box_solid_at(glam::DVec3::ZERO, dx, dy, dz)
}

/// The corner-at-`origin` box producer (the `create_box` origin form).
pub fn box_solid_at(origin: glam::DVec3, dx: f64, dy: f64, dz: f64) -> Result<Body, crate::GeometryError> {
    if !(dx > 0.0 && dy > 0.0 && dz > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "box extents must be positive".into(),
        ));
    }
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_box(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        dx,
        dy,
        dz,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore box: {e}")))?;
    Ok(from_brep(brep))
}

/// The corner-at-`origin` wedge producer (the `create_wedge` semantics:
/// the box `dims` = (dx, dy, dz) from `origin`, its face at y = dy spanning
/// x in `[xmin, xmax]` and z in `[zmin, zmax]` - the same convention as the
/// OCCT `BRepPrimAPI_MakeWedge` all-fields form).
pub fn wedge_at(
    origin: glam::DVec3,
    dx: f64,
    dy: f64,
    dz: f64,
    xmin: f64,
    zmin: f64,
    xmax: f64,
    zmax: f64,
) -> Result<Body, crate::GeometryError> {
    if !(dx.is_finite()
        && dy.is_finite()
        && dz.is_finite()
        && xmin.is_finite()
        && zmin.is_finite()
        && xmax.is_finite()
        && zmax.is_finite()
        && dx > 0.0
        && dy > 0.0
        && dz > 0.0)
    {
        return Err(crate::GeometryError::Invalid(
            "wedge extents must be positive and finite".into(),
        ));
    }
    if xmin > xmax || zmin > zmax {
        return Err(crate::GeometryError::Invalid(
            "wedge top spans must be ordered".into(),
        ));
    }
    if xmin == xmax && zmin == zmax {
        return Err(crate::GeometryError::Invalid(
            "wedge top spans cannot both collapse (an apex, not a wedge)".into(),
        ));
    }
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_wedge(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        [dx, dy, dz],
        [xmin, xmax],
        [zmin, zmax],
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore wedge: {e}")))?;
    Ok(from_brep(brep))
}

/// The cylinder producer (the `create_cylinder` semantics: the base
/// circle at `origin` along +Z — the default frame the OCCT
/// `MakeCylinder::new` mirrors).
pub fn cylinder(origin: glam::DVec3, radius: f64, height: f64) -> Result<Body, crate::GeometryError> {
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_cylinder(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        radius,
        height,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore cylinder: {e}")))?;
    Ok(from_brep(brep))
}

/// The solid sphere producer (`create_sphere_no_pole`: the full sphere as
/// fitted patches WITHOUT degenerate pole vertices, centred at `origin`).
///
/// The pole form (`create_sphere`) refused with upstream status 1001
/// (`SolidError::sm_err`) from the mass integrator when probed 2026-12-12
/// (its degenerate pole vertices broke the ODE spans); at the family tip
/// 2026-12-13 (b3346039) the integrator answers the exact analytic values
/// (the `solidcore_pole_sphere_mass_card_status` pin holds the closure).
/// The producer family carries the no-pole form regardless: it matches
/// the OCCT `BRepPrimAPI_MakeSphere` seam topology (no pole vertices) and
/// keeps the tolerance control.  The default `SM_ZONE_TOL_3D` construction
/// leaves a ~1e-7 relative mass deviation on the fitted patches;
/// `create_sphere_no_pole_with_tolerance` is the tighter form when a
/// consumer needs it.
pub fn sphere(origin: glam::DVec3, radius: f64) -> Result<Body, crate::GeometryError> {
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_sphere_no_pole(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        radius,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore sphere: {e}")))?;
    Ok(from_brep(brep))
}

/// The solid cone producer (`create_cone`: the base circle of
/// `radius_base` at `origin` to the top circle of `radius_top` at
/// `height` along +Z; `radius_top == 0.0` is the apex — the OCCT
/// `MakeCone` default form).
pub fn cone(
    origin: glam::DVec3,
    radius_base: f64,
    radius_top: f64,
    height: f64,
) -> Result<Body, crate::GeometryError> {
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_cone(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        radius_base,
        radius_top,
        height,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore cone: {e}")))?;
    Ok(from_brep(brep))
}

/// The solid torus producer (`create_torus`: `radius_major` /
/// `radius_minor` centred at `origin` about +Z).
pub fn torus(
    origin: glam::DVec3,
    radius_major: f64,
    radius_minor: f64,
) -> Result<Body, crate::GeometryError> {
    let mut k = kernel();
    let brep = sc_primitive::api_primitives::create_torus(
        &mut k,
        Point3::new(origin.x, origin.y, origin.z),
        radius_major,
        radius_minor,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore torus: {e}")))?;
    Ok(from_brep(brep))
}

// ---------------------------------------------------------------------------
// The sweep producers (the C2 batch): the profile lowering —
// [`crate::ProfileSegment`] lines/arcs, a polygon ring — into the solidcore
// `Curve`s the high-level SM_API sweeps consume, then the sweep. No PolyBrep
// manual ring assembly is needed: the sweep engine builds the profile faces
// itself (`planar_faces` / the wire form with
// `sheet_sweep_joins_profile_wires` default-on), the same way the crate's
// own sweep tests pass bare curve slices.
// ---------------------------------------------------------------------------

/// One solidcore `Curve` per profile segment, in the segment order the
/// sweep consumes (`seg[i]` ends where `seg[i+1]` starts).
///
/// Lines become `Line::create_line_segment`; arcs become canonical circles
/// over the segment's own plane frame. The arc normalization mirrors the
/// OCCT door's (`extrude_profile_solid`): a clockwise-authored arc
/// (`t1 < t0`) is mirrored (`normal` and `y_dir` flip, parameters negate)
/// into an increasing range tracing the same points, and every arc's
/// parameter origin shifts to its start point (`x_dir` = the direction
/// from the centre to `p0`) — the sweep's lateral faces and seam read the
/// parameterization, so the shifted form keeps the seam at the profile
/// start exactly like the OCCT prism's. A LEFT-handed segment frame
/// (`normal · (x_dir × y_dir) < 0` with an increasing range) cannot arise
/// from the sketch lowering (sketch frames are right-handed) and refuses.
/// A `Spline` segment translates 1:1 through `BSplineCurve::from_data`
/// (poles/knots/degree verbatim; the all-1 weights answer the
/// non-rational marker) — a PERIODIC spline refuses, `from_data` being
/// the clamped form.
fn profile_curves(k: &Kernel, profile: &[crate::ProfileSegment]) -> Result<Vec<solidcore::curve::curve::Curve>, crate::GeometryError> {
    use solidcore::curve::line::Line;
    let mut out = Vec::with_capacity(profile.len());
    for seg in profile {
        match seg {
            crate::ProfileSegment::Line { p0, p1 } => {
                let line = Line::create_line_segment(
                    3,
                    Point3::new(p0.x, p0.y, p0.z),
                    Point3::new(p1.x, p1.y, p1.z),
                    None,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("solidcore profile line: {e}")))?;
                out.push(solidcore::curve::curve::Curve::from(line));
            }
            crate::ProfileSegment::Arc {
                center,
                normal,
                x_dir,
                y_dir,
                radius,
                t0,
                t1,
                ..
            } => {
                // The OCCT door's two normalization maps, verbatim algebra:
                // a clockwise arc mirrors into an increasing range (the
                // frame's y flips with the normal so point'(t') traces the
                // same points in the same order), then the parameter origin
                // rotates to the start point (the seam contract).
                let (normal, y_dir, t0, t1) = if *t1 < *t0 {
                    (-*normal, -*y_dir, -*t0, -*t1)
                } else {
                    (*normal, *y_dir, *t0, *t1)
                };
                let x = x_dir.normalize_or_zero();
                let y = y_dir.normalize_or_zero();
                let (t0, t1, x, y) = if t1 > t0 {
                    let (s0, c0) = t0.sin_cos();
                    (
                        0.0,
                        t1 - t0,
                        (c0 * x + s0 * y).normalize_or_zero(),
                        (-s0 * x + c0 * y).normalize_or_zero(),
                    )
                } else {
                    return Err(crate::GeometryError::Invalid(
                        "solidcore profile arc: degenerate sweep (zero angle)".into(),
                    ));
                };
                // Handedness: the sketch lowering is right-handed; the
                // mirror above preserves the same-point trace either way.
                // A left-handed increasing frame has no same-point
                // increasing canonical form — refuse.
                if normal.dot(x.cross(y)) < 0.0 {
                    return Err(crate::GeometryError::Invalid(
                        "solidcore profile arc: left-handed frame refuses".into(),
                    ));
                }
                // The canonical circle spans the placement's X and Y axes
                // (create_canonical_circle reads origin()/x_axis()/y_axis();
                // the issue-1672 anchor passes the arc's angle-0 direction
                // as X and its quarter-turn direction as Y) — NOT (z, x):
                // the probe evidence is a normal-as-X frame putting the arc
                // in a scrambled plane whose ends match no neighbour (the
                // plane finder then refuses or builds unenclosed caps).
                let frame = solidcore::geom::axis2_placement::Axis2Placement::new(
                    Point3::new(center.x, center.y, center.z),
                    solidcore::math::Vec3::new(x.x, x.y, x.z),
                    solidcore::math::Vec3::new(y.x, y.y, y.z),
                );
                // The canonical circle's interval is DEGREES over the
                // placement frame (create_canonical_circle: [0, 360] by
                // default; the issue-1672 anchor passes 0..180).
                let interval = solidcore::geom::extent1d::Extent1d::from_min_max(
                    0.0,
                    (t1 - t0).to_degrees(),
                );
                let circle = solidcore::curve::ellipse::Ellipse::create_canonical_circle(
                    k,
                    &frame,
                    *radius,
                    Some(&interval),
                    None,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("solidcore profile arc: {e}")))?;
                out.push(solidcore::curve::curve::Curve::from(circle));
            }
            crate::ProfileSegment::Spline { curve } => {
                // The OCCT door carries the spline verbatim (`Curve3::BSpline`
                // over the default domain); the solidcore form is the same
                // poles/knots data (`from_data` = `SmBSplineCurve(lDim, n, m,
                // p, Pw, U)`). All-1 weights answer the non-rational marker
                // (`CPoint::from_point`, w = NOW) exactly like the crate's own
                // marker semantics; a rational curve rides the homogeneous
                // `weighted` form (w*P, w). A PERIODIC spline refuses:
                // `from_data` + the knot fixup produce the clamped form, and
                // silently clamping a periodic pole wrap is a semantic change.
                if curve.is_periodic {
                    return Err(crate::GeometryError::Invalid(
                        "solidcore profile: a periodic spline is not on the solidcore backend yet \
                         (from_data is the clamped form)"
                            .into(),
                    ));
                }
                if curve.control_points.len() < 2
                    || curve.knots.len() != curve.control_points.len() + curve.degree + 1
                {
                    return Err(crate::GeometryError::Invalid(
                        "solidcore profile spline: poles/knots/degree do not form a clamped curve"
                            .into(),
                    ));
                }
                let rational = curve
                    .weights
                    .iter()
                    .any(|&w| (w - 1.0).abs() > 1e-12);
                let pw: Vec<solidcore::nurbs::math::CPoint> = curve
                    .control_points
                    .iter()
                    .zip(&curve.weights)
                    .map(|(p, &w)| {
                        let v = solidcore::math::Vec3::new(p.x, p.y, p.z);
                        if rational {
                            solidcore::nurbs::math::CPoint::weighted(v, w)
                        } else {
                            solidcore::nurbs::math::CPoint::from_point(v)
                        }
                    })
                    .collect();
                let bs = solidcore::nurbs::b_spline_curve::BSplineCurve::from_data(
                    3,
                    curve.control_points.len() - 1,
                    curve.knots.len() - 1,
                    curve.degree,
                    &pw,
                    &curve.knots,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("solidcore profile spline: {e}")))?;
                out.push(solidcore::curve::curve::Curve::from(bs));
            }
        }
    }
    Ok(out)
}

/// The solid extrude producer (`sweep::api_brep::create_linear_sweep` —
/// upstream `SmApiCreateLinearSweep`, the one-repetition capped
/// `create_repeated_linear_sweep`): the closed profile swept along
/// `direction` by `depth`, capped at both ends.
///
/// The arc-profile opt-in `linear_sweep_arc_is_cylinder` (WR-565, #1477)
/// is ON: an arc swept square to its plane becomes a real cylinder — the
/// OCCT prism answers cylindrical lateral faces for arcs, and without the
/// fix the kernel keeps a surface of extrusion. The kernel normalizes the
/// direction and requires a positive depth, same as the OCCT door.
pub fn extrude_solid(
    profile: &[crate::ProfileSegment],
    direction: glam::DVec3,
    depth: f64,
) -> Result<Body, crate::GeometryError> {
    let dir = direction.normalize_or_zero();
    if dir.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "extrude needs a non-zero direction".into(),
        ));
    }
    if !depth.is_finite() || depth <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "extrude needs a finite positive depth".into(),
        ));
    }
    let mut k = kernel();
    k.fixes.linear_sweep_arc_is_cylinder = true;
    let curves = profile_curves(&k, profile)?;
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_linear_sweep(
        &mut k,
        &refs,
        solidcore::math::Vec3::new(dir.x, dir.y, dir.z),
        depth,
        true,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore extrude: {e}")))?;
    Ok(from_brep(brep))
}

/// The DRAFTED solid extrude (`sweep::api_brep::create_taper_extrude_along`
/// — upstream `SmApiCreateTaperExtrude`): the closed planar profile
/// extruded to `depth` along `direction` with the walls tapering by
/// `draft_angle_deg` degrees (the sign picks the side: positive inner,
/// negative outer — the crate's own contract). Corners extend linearly,
/// both caps on. A corner the taper cannot build refuses honestly (the
/// crate's refusal form, surfaced as the structured error).
pub fn extrude_draft_solid(
    profile: &[crate::ProfileSegment],
    direction: glam::DVec3,
    depth: f64,
    draft_angle_deg: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::sweep::api_brep::{create_taper_extrude_along, OffsetCornerType, TaperExtrude};
    let dir = direction.normalize_or_zero();
    if dir.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "extrude draft: a non-zero direction".into(),
        ));
    }
    if !draft_angle_deg.is_finite() || draft_angle_deg.abs() < 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "extrude draft: a non-zero draft angle".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let slices: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(|c| Some(c)).collect();
    let tapered = create_taper_extrude_along(
        &mut k,
        &slices,
        solidcore::math::Vec3::new(dir.x, dir.y, dir.z),
        depth,
        draft_angle_deg,
        3,
        OffsetCornerType::LinearExtension,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("extrude draft: {e}")))?;
    match tapered {
        TaperExtrude::Solid(brep) => Ok(from_brep(brep)),
        TaperExtrude::Refused(reason) => Err(crate::GeometryError::Failed(format!(
            "extrude draft: the taper refused this corner: {reason:?}"
        ))),
    }
}

/// The solid revolve producer (`sweep::api_brep::create_rotational_sweep`
/// — upstream `SmApiCreateRotationalSweep`, the capped
/// `create_partial_rotational_sweep` whose full turn dispatches to the
/// per-curve analytic rule): the closed planar polygon ring revolved about
/// the axis through `axis_origin` along `axis_dir` by `angle_rad`,
/// capped at both ends. A whole turn yields the solid of revolution (the
/// torus fixes and `revolve_analytic_profile_faces` are default behaviour
/// on main — the issue-1672 anchor's `Kernel::default()`), a partial turn
/// the sector solid with its two planar caps. The axis-through-profile
/// authoring error (upstream 1025) surfaces as the honest refusal.
pub fn revolve_solid(
    profile_verts: &[glam::DVec3],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::curve::line::Line;
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a non-zero axis".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad > std::f64::consts::TAU + 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs an angle in (0, 2*PI]".into(),
        ));
    }
    if profile_verts.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "revolve profile needs >= 3 vertices".into(),
        ));
    }
    // OCCT BRepLib_MakePolygon::Add: a trailing point that matches the
    // FIRST closes through the first vertex — strip it before the ring
    // lowering (the same strip `revolve_polygon_solid` does).
    let mut ring: Vec<glam::DVec3> = profile_verts.to_vec();
    if ring.len() >= 2 && ring.last().expect("non-empty").distance(ring[0]) <= 1e-9 {
        ring.pop();
    }
    if ring.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "revolve profile needs >= 3 distinct vertices".into(),
        ));
    }
    let mut k = kernel();
    let mut curves = Vec::with_capacity(ring.len());
    for i in 0..ring.len() {
        let j = (i + 1) % ring.len();
        let (p, q) = (
            ring[i],
            ring[j],
        );
        let line = Line::create_line_segment(
            3,
            Point3::new(p.x, p.y, p.z),
            Point3::new(q.x, q.y, q.z),
            None,
        )
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore profile line: {e}")))?;
        curves.push(solidcore::curve::curve::Curve::from(line));
    }
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_rotational_sweep(
        &mut k,
        &refs,
        Point3::new(axis_origin.x, axis_origin.y, axis_origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        angle_rad.to_degrees(),
        true,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore revolve: {e}")))?;
    Ok(from_brep(brep))
}

/// The segments-form revolve producer (`create_rotational_sweep` over the
/// [`crate::ProfileSegment`] curves — the solidcore counterpart of the OCCT
/// `revolve_profile_solid` door): the closed meridian (lines / arcs /
/// non-periodic splines) revolved about the axis through `axis_origin` along
/// `axis_dir` by `angle_rad`, capped. The arc normalizations and the spline
/// translation live in [`profile_curves`] (shared with the extrude doors);
/// the full turn rides the same entry (the kernel dispatches the closed
/// form internally — the C2 anchor). A single segment is accepted when it
/// is the closed circle meridian (the OCCT door's `Workplane.circle()`
/// contract); a multi-segment chain must close endpoint-to-endpoint.
pub fn revolve_profile_solid(
    profile: &[crate::ProfileSegment],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
) -> Result<Body, crate::GeometryError> {
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a non-zero axis".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad > std::f64::consts::TAU + 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs an angle in (0, 2*PI]".into(),
        ));
    }
    if profile.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "revolve meridian needs at least one segment".into(),
        ));
    }
    if profile.len() == 1 {
        let closed_circle = matches!(&profile[0], crate::ProfileSegment::Arc { p0, p1, .. }
            if p0.distance(*p1) <= 1e-9);
        if !closed_circle {
            return Err(crate::GeometryError::Invalid(
                "a single revolve segment must be the closed circle arc".into(),
            ));
        }
    } else {
        for i in 0..profile.len() {
            let j = (i + 1) % profile.len();
            if profile[i].p1().distance(profile[j].p0()) > 1e-9 {
                return Err(crate::GeometryError::Invalid(
                    "revolve meridian segments must chain (seg[i].p1 == seg[i+1].p0)".into(),
                ));
            }
        }
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_rotational_sweep(
        &mut k,
        &refs,
        Point3::new(axis_origin.x, axis_origin.y, axis_origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        angle_rad.to_degrees(),
        true,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore revolve: {e}")))?;
    Ok(from_brep(brep))
}

/// The closed polygon ring lowered to solidcore line curves (the shared
/// section form of [`revolve_shell`]/[`loft_solid`]; the trailing
/// first-point repeat is stripped — OCCT `BRepLib_MakePolygon::Add`'s
/// closure convention).
fn polygon_curves(
    profile_verts: &[glam::DVec3],
) -> Result<Vec<solidcore::curve::curve::Curve>, crate::GeometryError> {
    use solidcore::curve::line::Line;
    if profile_verts.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "profile needs >= 3 vertices".into(),
        ));
    }
    let mut ring: Vec<glam::DVec3> = profile_verts.to_vec();
    if ring.len() >= 2 && ring.last().expect("non-empty").distance(ring[0]) <= 1e-9 {
        ring.pop();
    }
    if ring.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "profile needs >= 3 distinct vertices".into(),
        ));
    }
    let mut curves = Vec::with_capacity(ring.len());
    for i in 0..ring.len() {
        let j = (i + 1) % ring.len();
        let (p, q) = (ring[i], ring[j]);
        let line = Line::create_line_segment(
            3,
            Point3::new(p.x, p.y, p.z),
            Point3::new(q.x, q.y, q.z),
            None,
        )
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore profile line: {e}")))?;
        curves.push(solidcore::curve::curve::Curve::from(line));
    }
    Ok(curves)
}

/// The lateral WALLS of an extrusion as a SURFACE body (SolidCraft's
/// `surface.extrude`): [`extrude_solid`]'s sweep with the caps OFF — the
/// open sheet the uncapped `create_repeated_linear_sweep` answers.
pub fn extrude_walls(
    profile: &[crate::ProfileSegment],
    direction: glam::DVec3,
    depth: f64,
) -> Result<Body, crate::GeometryError> {
    let dir = direction.normalize_or_zero();
    if dir.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "extrude needs a non-zero direction".into(),
        ));
    }
    if !depth.is_finite() || depth <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "extrude needs a finite positive depth".into(),
        ));
    }
    let mut k = kernel();
    k.fixes.linear_sweep_arc_is_cylinder = true;
    let curves = profile_curves(&k, profile)?;
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_linear_sweep(
        &mut k,
        &refs,
        solidcore::math::Vec3::new(dir.x, dir.y, dir.z),
        depth,
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore extrude walls: {e}")))?;
    Ok(from_brep(brep))
}

/// The lateral SURFACE of a revolution as a SHELL body (SolidCraft's
/// `surface.revolve`): [`revolve_solid`]'s sweep with the caps OFF.
pub fn revolve_shell(
    profile_verts: &[glam::DVec3],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
) -> Result<Body, crate::GeometryError> {
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a non-zero axis".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad > std::f64::consts::TAU + 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs an angle in (0, 2*PI]".into(),
        ));
    }
    let curves = polygon_curves(profile_verts)?;
    let mut k = kernel();
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_rotational_sweep(
        &mut k,
        &refs,
        Point3::new(axis_origin.x, axis_origin.y, axis_origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        angle_rad.to_degrees(),
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore revolve shell: {e}")))?;
    Ok(from_brep(brep))
}

/// The lateral WALLS of a segments-form revolution (SolidCraft's
/// `surface.revolve`): [`revolve_profile_solid`]'s sweep with the caps
/// OFF — the open shell the uncapped `create_rotational_sweep` answers
/// over the [`crate::ProfileSegment`] curves. The arc normalizations and
/// the spline translation live in [`profile_curves`]; the chaining
/// contract mirrors the solid segments door.
pub fn revolve_profile_shell(
    profile: &[crate::ProfileSegment],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
) -> Result<Body, crate::GeometryError> {
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a non-zero axis".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad > std::f64::consts::TAU + 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs an angle in (0, 2*PI]".into(),
        ));
    }
    if profile.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "revolve meridian needs at least one segment".into(),
        ));
    }
    if profile.len() == 1 {
        let closed_circle = matches!(&profile[0], crate::ProfileSegment::Arc { p0, p1, .. }
            if p0.distance(*p1) <= 1e-9);
        if !closed_circle {
            return Err(crate::GeometryError::Invalid(
                "a single revolve segment must be the closed circle arc".into(),
            ));
        }
    } else {
        for i in 0..profile.len() {
            let j = (i + 1) % profile.len();
            if profile[i].p1().distance(profile[j].p0()) > 1e-9 {
                return Err(crate::GeometryError::Invalid(
                    "revolve meridian segments must chain (seg[i].p1 == seg[i+1].p0)".into(),
                ));
            }
        }
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_rotational_sweep(
        &mut k,
        &refs,
        Point3::new(axis_origin.x, axis_origin.y, axis_origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        angle_rad.to_degrees(),
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore revolve shell: {e}")))?;
    Ok(from_brep(brep))
}

/// Lateral SURFACE of a revolution from an OPEN polyline meridian (the
/// solidcore arm of [`crate::Body::revolve_open_profile_surface`]): the
/// n-1 line segments swept about the axis by `angle_rad` with the caps
/// off, answering an open sheet (a partial cylinder/cone wall when the
/// meridian is one straight line).
pub fn revolve_open_profile_shell(
    profile_verts: &[glam::DVec3],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
) -> Result<Body, crate::GeometryError> {
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a non-zero axis".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad > std::f64::consts::TAU + 1e-9 {
        return Err(crate::GeometryError::Invalid(
            "revolve needs an angle in (0, 2*PI]".into(),
        ));
    }
    if profile_verts.len() < 2 {
        return Err(crate::GeometryError::Invalid(
            "open revolve meridian needs at least two points".into(),
        ));
    }
    let mut segments = Vec::with_capacity(profile_verts.len() - 1);
    for pair in profile_verts.windows(2) {
        let (p0, p1) = (pair[0], pair[1]);
        if !p0.is_finite() || !p1.is_finite() {
            return Err(crate::GeometryError::Invalid(
                "open revolve meridian points must be finite".into(),
            ));
        }
        if p1.distance(p0) <= 1e-12 {
            return Err(crate::GeometryError::Invalid(
                "open revolve meridian has a zero-length segment".into(),
            ));
        }
        segments.push(crate::ProfileSegment::Line { p0, p1 });
    }
    let mut k = kernel();
    let curves = profile_curves(&k, &segments)?;
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        curves.iter().map(Some).collect();
    let brep = solidcore::sweep::api_brep::create_rotational_sweep(
        &mut k,
        &refs,
        Point3::new(axis_origin.x, axis_origin.y, axis_origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        angle_rad.to_degrees(),
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore open revolve shell: {e}")))?;
    Ok(from_brep(brep))
}

/// The lofted body through closed planar section rings
/// (`sweep::api_surfaces::create_skin_primitive` — upstream
/// `SmApiCreateSkinPrimitive`, the ThruSections analog): degree 1 when
/// `ruled` (the linear loft) else 3 (the smooth cubic loft); `cap_ends`
/// closes the solid — OFF answers the open lofted sheet (the surface
/// loft).
pub fn loft_solid(
    profiles: &[Vec<glam::DVec3>],
    ruled: bool,
    cap_ends: bool,
) -> Result<Body, crate::GeometryError> {
    if profiles.len() < 2 {
        return Err(crate::GeometryError::Invalid(
            "loft needs at least two sections".into(),
        ));
    }
    let mut k = kernel();
    let mut curves_in_each_profile = Vec::with_capacity(profiles.len());
    let mut all_curves = Vec::new();
    for ring in profiles {
        let section = polygon_curves(ring)?;
        curves_in_each_profile.push(section.len());
        all_curves.extend(section);
    }
    let refs: Vec<Option<&solidcore::curve::curve::Curve>> =
        all_curves.iter().map(Some).collect();
    let skin = solidcore::sweep::api_surfaces::create_skin_primitive(
        &mut k,
        &curves_in_each_profile,
        &refs,
        if ruled { 1 } else { 3 },
        cap_ends,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore loft: {e}")))?;
    Ok(from_brep(skin.brep))
}

/// A lofted skin through closed planar polygon rings with explicit start and
/// end handles (`solidcore_ops::sweep::loft_with_ends` /
/// `loft_sheet_with_ends`). SolidCore bodies only.
pub fn loft_with_handles(
    profiles: &[Vec<glam::DVec3>],
    cap_ends: bool,
    ends: [crate::LoftEndHandle; 2],
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::sweep::{
        loft_sheet_with_ends, loft_with_ends, Curve as SweepCurve, LoftEnd,
    };
    if profiles.len() < 2 {
        return Err(crate::GeometryError::Invalid(
            "loft handles: needs at least two sections".into(),
        ));
    }
    let mut sections: Vec<Vec<SweepCurve>> = Vec::with_capacity(profiles.len());
    for ring in profiles {
        let mut pts = ring.clone();
        if pts.len() >= 2
            && pts
                .first()
                .expect("non-empty")
                .distance(*pts.last().expect("non-empty"))
                <= 1e-9
        {
            pts.pop();
        }
        if pts.len() < 3 {
            return Err(crate::GeometryError::Invalid(
                "loft handles: each section needs at least three distinct vertices".into(),
            ));
        }
        let mut curves = Vec::with_capacity(pts.len());
        for i in 0..pts.len() {
            let p = pts[i];
            let q = pts[(i + 1) % pts.len()];
            curves.push(SweepCurve::Line {
                start: [p.x, p.y, p.z],
                end: [q.x, q.y, q.z],
            });
        }
        sections.push(curves);
    }
    let map_end = |end: crate::LoftEndHandle| -> Result<LoftEnd, crate::GeometryError> {
        match end {
            crate::LoftEndHandle::Free => Ok(LoftEnd::Free),
            crate::LoftEndHandle::Square { weight, order } => {
                Ok(LoftEnd::Square { weight, order })
            }
            crate::LoftEndHandle::Drafted {
                angle_deg,
                weight,
                order,
            } => {
                if !angle_deg.is_finite() || !weight.is_finite() {
                    return Err(crate::GeometryError::Invalid(
                        "loft handles: angles and weights must be finite".into(),
                    ));
                }
                Ok(LoftEnd::Drafted {
                    angle: angle_deg.to_radians(),
                    weight,
                    order,
                })
            }
        }
    };
    let ops_ends = [map_end(ends[0])?, map_end(ends[1])?];
    let ops_body = if cap_ends {
        loft_with_ends(&sections, true, ops_ends)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore loft handles: {e}")))?
    } else {
        loft_sheet_with_ends(&sections, ops_ends)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore loft handles: {e}")))?
            .0
    };
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore loft handles: record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore loft handles: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The mirror of a body about the plane (`plane_origin`, `plane_normal`)
/// (`topology::brep::mirror::mirror` — upstream `SmBrep::Mirror`: every
/// point/curve/surface reflected about the placement's XY plane, the
/// inside-out correction and UV trim rebuild included). The input body is
/// cloned (the standing copy keeps the owners); the reflection is the
/// crate's own, not an affine through the rigid-only transform door.
pub fn mirrored(
    body: &Body,
    plane_origin: glam::DVec3,
    plane_normal: glam::DVec3,
) -> Result<Body, crate::GeometryError> {
    let n = plane_normal.normalize_or_zero();
    if n.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "mirror needs a non-zero plane normal".into(),
        ));
    }
    // The mirror plane is the placement's XY plane: an in-plane x (the
    // world axis least aligned with the normal) and y = n x x make z = n.
    let axis_pick = [
        glam::DVec3::X,
        glam::DVec3::Y,
        glam::DVec3::Z,
    ]
    .into_iter()
    .min_by(|a, b| {
        a.dot(n)
            .abs()
            .total_cmp(&b.dot(n).abs())
    })
    .expect("three axes");
    let x = (axis_pick - axis_pick.dot(n) * n).normalize_or_zero();
    let y = n.cross(x);
    let source = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let mut out = source;
    let mut k = kernel();
    let plane = solidcore::geom::axis2_placement::Axis2Placement::new(
        Point3::new(plane_origin.x, plane_origin.y, plane_origin.z),
        solidcore::math::Vec3::new(x.x, x.y, x.z),
        solidcore::math::Vec3::new(y.x, y.y, y.z),
    );
    solidcore::topology::brep::mirror::mirror(&mut k, &mut out, &plane)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore mirror: {e}")))?;
    Ok(from_brep(out))
}

/// The arena-order edge/face id at `index` (the solidcore occurrence
/// ordinal contract: the enumeration order of `get_edges`/`get_faces` —
/// the same order the count and summary doors answer).
fn edge_id_at(b: &solidcore::Brep, index: usize) -> Result<solidcore::EdgeId, String> {
    let ids = sc_query::api_queries::get_edges(b).map_err(|e| e.to_string())?;
    ids.get(index).copied().ok_or_else(|| {
        format!(
            "edge occurrence {index} does not exist (the body carries {} edges)",
            ids.len()
        )
    })
}

fn face_id_at(b: &solidcore::Brep, index: usize) -> Result<solidcore::FaceId, String> {
    let ids = sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())?;
    ids.get(index).copied().ok_or_else(|| {
        format!(
            "face occurrence {index} does not exist (the body carries {} faces)",
            ids.len()
        )
    })
}

/// The constant-radius fillet along the selected edges of `body`'s brep
/// (`blend::fillet_executive::api::fillet_edges` — upstream
/// `SmApiCreateFillet`, in place on a standing copy of the body; the
/// selection is the arena-order occurrence ordinals).
pub fn fillet_edges_on(
    body: &Body,
    edge_indices: &[usize],
    radius: f64,
) -> Result<Body, crate::GeometryError> {
    if edge_indices.is_empty() {
        return Err(crate::GeometryError::Invalid("fillet: no edges".into()));
    }
    if !radius.is_finite() || radius <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "fillet: radius must be positive".into(),
        ));
    }
    let mut out = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ids: Vec<solidcore::EdgeId> = edge_indices
        .iter()
        .map(|&i| edge_id_at(&out, i))
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(crate::GeometryError::Invalid)?;
    let mut k = kernel();
    // The upstream-default cross-section/continuity/thumbweight the
    // crate's own blend tests drive (circular cross-section, tangent
    // continuity, thumbweight 1.0).
    solidcore::blend::fillet_executive::api::fillet_edges(
        &mut k, &mut out, &ids, radius, 1, 1, 1.0,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore fillet: {e}")))?;
    Ok(from_brep(out))
}

/// The constant-distance chamfer along the selected edges of `body`'s
/// brep: the `SmApiChamferFillet` tail (`fillet_all_edges` with the
/// ConstantDistance solver and the Linear surface generator, every corner
/// a bevel) driven over the SELECTION through the public session API —
/// the upstream wrapper hardcodes the all-edge walk, the product feature
/// carries an edge selection.
pub fn chamfer_edges_on(
    body: &Body,
    edge_indices: &[usize],
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::blend::fillet_executive::session::FilletSession;
    if edge_indices.is_empty() {
        return Err(crate::GeometryError::Invalid("chamfer: no edges".into()));
    }
    if !distance.is_finite() || distance <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "chamfer: distance must be positive".into(),
        ));
    }
    let mut out = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ids: Vec<solidcore::EdgeId> = edge_indices
        .iter()
        .map(|&i| edge_id_at(&out, i))
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(crate::GeometryError::Invalid)?;
    // The distance convention conversion, probed 2026-12-12: the product
    // (and the OCCT MakeChamfer arm) authors the 45-degree chamfer by its
    // LEG d; the crate's ConstantDistance solver sets each face back
    // d/sqrt(2) — its value measures the chamfer FACE's width (the probe:
    // value 2.0 on a box edge sets back sqrt(2) per face). Multiplying by
    // sqrt(2) keeps the authored semantics fixed across backends.
    let setback = distance * std::f64::consts::SQRT_2;
    let mut k = kernel();
    let mut session = FilletSession::new(&mut k, &mut out)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    let tol = session.target().tolerance();
    let generator = session
        .add_surface_generator(solidcore::blend::fillet_solver::FilletSurfaceGenerator::Linear)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    session.set_self_intersection_handler(Some(
        solidcore::blend::fillet_solver::p1::MakeSurfaceBlendSih::new(1.0),
    ));
    session.set_do_global_merge(true);
    let ang_tol = 30.0 * std::f64::consts::PI / 180.0;
    let tan_tol = 2.0 * std::f64::consts::PI / 180.0;
    for eid in &ids {
        // Not a blendable edge (no blend edge use) — upstream skips it.
        let Some(edgeuse) = session
            .blend_edgeuse(&k, *eid)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?
        else {
            continue;
        };
        let solver = session
            .new_constant_distance_solver(&k, edgeuse, setback, tol, ang_tol, tan_tol)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
        session
            .set_solver_generator(solver, generator)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
        session
            .load_solver(&k, solver)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    }
    session
        .create_corners(&mut k, None)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    for corner in session
        .fillet_corners()
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?
    {
        session
            .set_corner_bevel(corner, true)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    }
    session
        .do_filleting(&mut k, None)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    drop(session);
    Ok(from_brep(out))
}

/// Shared SolidCore chamfer runner for one size per edge and one named
/// support face per edge (`prepare_chamfers_along`).
fn chamfer_edges_along_with_size_on(
    body: &Body,
    edge_indices: &[usize],
    face_index: usize,
    size: solidcore::surface::procedural_blend::chamfer::ChamferSize,
) -> Result<Body, crate::GeometryError> {
    use solidcore::blend::fillet_executive::session::FilletSession;
    if edge_indices.is_empty() {
        return Err(crate::GeometryError::Invalid("chamfer: no edges".into()));
    }
    let mut out = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ids: Vec<solidcore::EdgeId> = edge_indices
        .iter()
        .map(|&i| edge_id_at(&out, i))
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(crate::GeometryError::Invalid)?;
    let face = face_id_at(&out, face_index).map_err(crate::GeometryError::Invalid)?;
    // One size per edge, the first size along the SAME named face — the
    // document feature's single side_face authoring.
    let sizes = vec![size; ids.len()];
    let along = vec![face; ids.len()];
    let mut k = kernel();
    let mut session = FilletSession::new(&mut k, &mut out)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    session
        .prepare_chamfers_along(&k, &ids, &sizes, &along)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    session
        .create_corners(&mut k, None)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    for corner in session
        .fillet_corners()
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?
    {
        session
            .set_corner_bevel(corner, true)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    }
    session
        .do_filleting(&mut k, None)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore chamfer: {e}")))?;
    drop(session);
    Ok(from_brep(out))
}

/// The asymmetric (two-distance) chamfer along the selected edges of
/// `body`'s brep — the OCCT `MakeChamfer::Add(Dis1, Dis2, E, F)` form's
/// counterpart: `distance` (Dis1) is measured along `face_index` (F, the
/// arena-order face occurrence ordinal), `distance2` (Dis2) along each
/// edge's other face. The session door is
/// `prepare_chamfers_along` (`SmFilletExecutive`'s chamfers-by-sizes
/// preparation, not-upstream #2486), whose first size rides the face the
/// caller names ("a size along support 2 is kept as it was asked when it
/// is two distances"). The sizes are `ChamferSize::Distances([d1, d2])`
/// — the LEG convention ("the setbacks from the edge along supports 1
/// and 2"), the same semantics the OCCT form authors: NO width
/// conversion here (the symmetric C2.5 door's sqrt(2) rides
/// `Chord`/`ConstantDistance`, whose value measures the chamfer face's
/// width — a different convention, probed there). A face that is not one
/// of an edge's two faces is refused by the session
/// (`ChamferFaceNotOfEdge`), the OCCT arm's authoring contract too.
pub fn chamfer_edges_asymmetric_on(
    body: &Body,
    edge_indices: &[usize],
    face_index: usize,
    distance: f64,
    distance2: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::surface::procedural_blend::chamfer::ChamferSize;
    for (name, v) in [("distance", distance), ("distance2", distance2)] {
        if !v.is_finite() || v <= 0.0 {
            return Err(crate::GeometryError::Invalid(format!(
                "chamfer: {name} must be positive"
            )));
        }
    }
    chamfer_edges_along_with_size_on(
        body,
        edge_indices,
        face_index,
        ChamferSize::Distances([distance, distance2]),
    )
}

/// The distance-angle chamfer along the selected edges of `body`'s brep —
/// the OCCT `MakeChamfer::AddDA(Dis, Angle, E, F)` counterpart:
/// `distance` is measured along `face_index` (the arena-order face
/// occurrence ordinal), `angle` (radians) is the chamfer face's angle to
/// that face. The session door is the same `prepare_chamfers_along` with
/// `ChamferSize::DistanceAngle`, whose first size rides the named support
/// face (the module's `d_2 = d sin(theta) / sin(alpha + theta)` contract;
/// an angle past the wedge's room is refused by the kernel).
pub fn chamfer_edges_distance_angle_on(
    body: &Body,
    edge_indices: &[usize],
    face_index: usize,
    distance: f64,
    angle: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::surface::procedural_blend::chamfer::ChamferSize;
    if !distance.is_finite() || distance <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "chamfer: distance must be positive".into(),
        ));
    }
    if !angle.is_finite() || angle <= 0.0 || angle >= std::f64::consts::PI {
        return Err(crate::GeometryError::Invalid(
            "chamfer: angle must be in (0, pi) radians".into(),
        ));
    }
    chamfer_edges_along_with_size_on(
        body,
        edge_indices,
        face_index,
        ChamferSize::DistanceAngle { distance, angle },
    )
}

/// The hollowed body (`offset::thin_features::shell_brep` — upstream
/// `SmApiShellBrepFull` with the thin-feature second way): `thickness`
/// grows INWARD (the product convention; the crate's inset sign is the
/// negative distance), `open_face_indices` are the faces REMOVED to open
/// the shell (the arena-order ordinals).
pub fn shell_hollow(
    body: &Body,
    thickness: f64,
    open_face_indices: &[usize],
) -> Result<Body, crate::GeometryError> {
    shell_hollow_signed(body, thickness, open_face_indices, false)
}

/// The outward shell: the wall grows OUTSIDE the source solid (the opening
/// faces are still removed).
pub fn shell_hollow_outward(
    body: &Body,
    thickness: f64,
    open_face_indices: &[usize],
) -> Result<Body, crate::GeometryError> {
    shell_hollow_signed(body, thickness, open_face_indices, true)
}

fn shell_hollow_signed(
    body: &Body,
    thickness: f64,
    open_face_indices: &[usize],
    outward: bool,
) -> Result<Body, crate::GeometryError> {
    use solidcore::offset::offset_executive::p2::{OffsetOptions, ShellOptions};
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "shell: thickness must be positive".into(),
        ));
    }
    if open_face_indices.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "shell: no opening faces (a hollow needs at least one removed face)".into(),
        ));
    }
    let source = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let mut k = kernel();
    let open: Vec<solidcore::FaceId> = open_face_indices
        .iter()
        .map(|&i| face_id_at(&source, i))
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(crate::GeometryError::Invalid)?;
    let options = ShellOptions {
        offset: OffsetOptions {
            // Inset: negative distance; outward: positive (the crate's sign
            // convention).
            distance: if outward { thickness } else { -thickness },
            extend_convex_edges: true,
            merge_results: true,
        },
        create_offset_solid: true,
        merge_sheet_side_walls: false,
    };
    let out = solidcore::offset::thin_features::shell_brep(&mut k, &source, options, &open)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore shell: {e}")))?;
    Ok(from_brep(out))
}

/// The overlap witness for the cut guard: the tool's face-internal
/// points (plus its bbox centre) classified against the target through
/// the public `BrepQuery::of_brep` point classifier. A point inside a
/// non-void region, or on any boundary object, proves the tool overlaps
/// the target.
///
/// **The originals, not clones**: the probe evidence (2026-12-11e) —
/// the classifier goes blind on cloned arenas exactly like the boolean
/// DS and the transform filter (a cloned box classifies its own interior
/// as the void region; an original classifies fine under ANY kernel) —
/// so the guard runs on the repr-cell originals, which rcad-core holds
/// while the op itself consumes by-value clones.
fn tool_overlaps_target(
    target: &mut solidcore::Brep,
    tool: &mut solidcore::Brep,
) -> bool {
    use solidcore::error::EntityRef;
    use solidcore::query::brep::BrepQuery;
    let k = kernel();
    let query = BrepQuery::of_brep(target);
    // The probes are face-internal points (safely interior), so a small
    // fixed zone tolerance serves the classification.
    let tol = 1e-7;
    let probe = |query: &BrepQuery<'static>,
                 target: &mut solidcore::Brep,
                 p: Point3|
     -> bool {
        match query.point_3d_classify(&k, target, p, tol, false) {
            Ok(pc) => match pc.object() {
                Some(EntityRef::Region(r)) => target
                    .region(r)
                    .map(|rg| rg.is_void() == 0)
                    .unwrap_or(false),
                // On a face/edge/vertex: contact, so the tool overlaps.
                Some(_) => true,
                None => false,
            },
            Err(_) => false,
        }
    };
    if let Ok(faces) = sc_query::api_queries::get_faces(tool) {
        for f in faces {
            // The internal-point query mutates the tool (lazy UV trims) —
            // the original carries them.
            if let Ok(p) = sc_query::api_queries::face_internal_point(&k, tool, f) {
                if probe(&query, target, p) {
                    return true;
                }
            }
        }
    }
    if let Ok(ext) = sc_query::api_queries::brep_bounding_box(&k, tool, true) {
        let mid = Point3::new(
            (ext.min_at(0) + ext.max_at(0)) * 0.5,
            (ext.min_at(1) + ext.max_at(1)) * 0.5,
            (ext.min_at(2) + ext.max_at(2)) * 0.5,
        );
        return probe(&query, target, mid);
    }
    false
}

/// The boolean operand clone: a private copy that stands for the original
/// (`clone_standing_for_self`).
///
/// The 1.0.1 form of this door restamped the clone's cleared curve/surface
/// owner fields by hand (the contained-cut card's root cause: the DS's
/// cache-tree owner filter drops geometry whose owner field misses the
/// B-rep's identity keys). Upstream main retired the bare `Clone` — every
/// copy is one of the named forms, and the standing copy KEEPS its
/// owners, so the DS's trees build and the nested triple serves without
/// the manual restamp (the crate's own boolean tests pass standing
/// copies as operands).
pub(crate) fn clone_operand(b: &solidcore::Brep) -> Result<solidcore::Brep, String> {
    b.clone_standing_for_self()
        .map_err(|e| format!("solidcore operand clone: {e}"))
}

/// The boolean guard for the containment degradation card (the
/// 2026-12-11d/e probe facts): a cloned-operand pair where the tool nests
/// inside the target made the merge DS see NO contact at all — all three
/// operators answering the DISJOINT form. The 2026-12-12 probe traced the
/// root cause to the clone's cleared geometry-owner fields (the DS's
/// cache-tree owner filter drops them all) and the fix landed as the
/// operand restamp ([`clone_operand`]) — the nested family serves
/// exactly since, and this guard stays as the honest defense-in-depth:
/// the disjoint-form signature per op on the result plus a positive
/// overlap classification on the ORIGINALS through the point classifier
/// ([`tool_overlaps_target`]) = the degradation, refused honestly; a
/// disjoint pair (every probe outside the material) answers the same
/// volumes legitimately and serves.
pub(crate) fn boolean_guard(
    op: crate::BoolOp,
    orig_a: &mut solidcore::Brep,
    orig_b: &mut solidcore::Brep,
    out: &solidcore::Brep,
) -> Result<(), crate::GeometryError> {
    const REL: f64 = 1e-9;
    let volume_of = |b: &solidcore::Brep| -> Result<f64, crate::GeometryError> {
        let mut scratch = clone_operand(b)
            .map_err(crate::GeometryError::Failed)?;
        Ok(mass_properties(&mut scratch)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore mass: {e}")))?
            .properties
            .volume)
    };
    let va = volume_of(orig_a)?;
    let vb = volume_of(orig_b)?;
    let vr = volume_of(out)?;
    let scale = (va + vb).abs().max(1.0);
    let disjoint_form = match op {
        crate::BoolOp::Union => vr >= va + vb - REL * scale,
        crate::BoolOp::Intersection => vr <= REL * scale,
        crate::BoolOp::Cut => vr >= va - REL * scale,
    };
    if disjoint_form && tool_overlaps_target(orig_a, orig_b) {
        return Err(crate::GeometryError::Internal(format!(
            "the solidcore {op:?} answered the disjoint form for an \
             overlapping pair (the contained-cut card): the merge DS sees \
             no contact on cloned arenas"
        )));
    }
    Ok(())
}

/// The boolean operations (by-value Brep arguments: the two bodies are
/// cloned out of their repr cells; SolidCore's own DS consumes the
/// copies). The cut's honest-refusal guard runs separately on the
/// originals — see [`boolean_guard`].
pub(crate) fn boolean(
    op: crate::BoolOp,
    a: solidcore::Brep,
    b: solidcore::Brep,
) -> Result<solidcore::Brep, crate::GeometryError> {
    let mut k = kernel();
    match op {
        crate::BoolOp::Union => {
            sc_boolean::api_brep::boolean_union(&mut k, a, b)
        }
        crate::BoolOp::Intersection => {
            sc_boolean::api_brep::boolean_intersection(&mut k, a, b)
        }
        crate::BoolOp::Cut => sc_boolean::api_brep::boolean_difference(&mut k, a, b),
    }
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore boolean: {e}")))
}

/// The per-edge summaries (the arena-order analog of the pool-walk
/// `EdgeSummary` door): the vertex arena indices, the parameter range,
/// and the curve kind data (Line / Circle / Other).
pub(crate) fn edge_summaries(b: &solidcore::Brep) -> solidcore::Result<Vec<crate::EdgeSummary>> {
    use solidcore::curve::curve::p2::CurveKind;
    let verts = p1::vertices(b, None)?;
    let slot = |v: Option<solidcore::VertexId>| -> usize {
        v.and_then(|v| verts.iter().position(|x| *x == v))
            .unwrap_or(usize::MAX)
    };
    let mut out = Vec::new();
    for e in edges_or_empty(b)? {
        let vs = sc_edge::vertices(b, e, None)?;
        let mut it = vs.into_iter().flatten();
        let (v1, v2) = (it.next(), it.last());
        let range = sc_edge::interval(b, e)
            .map(|i| [i.min(), i.max()])
            .unwrap_or([0.0, 0.0]);
        let curve = match sc_edge::curve(b, e)? {
            Some(c) => match c.kind() {
                CurveKind::Line(l) => {
                    let canon = l.canonical_unit();
                    crate::EdgeCurve::Line {
                        origin: glam::DVec3::new(canon.point.x, canon.point.y, canon.point.z),
                        direction: glam::DVec3::new(canon.vector.x, canon.vector.y, canon.vector.z),
                    }
                }
                CurveKind::Ellipse(el) if el.is_circle() => {
                    let canon = el.canonical();
                    crate::EdgeCurve::Circle {
                        center: glam::DVec3::new(
                            canon.position.origin().x,
                            canon.position.origin().y,
                            canon.position.origin().z,
                        ),
                        normal: glam::DVec3::new(
                            canon.position.z_axis().x,
                            canon.position.z_axis().y,
                            canon.position.z_axis().z,
                        ),
                        x_dir: glam::DVec3::new(
                            canon.position.x_axis().x,
                            canon.position.x_axis().y,
                            canon.position.x_axis().z,
                        ),
                        radius: canon.radius_x,
                    }
                }
                _ => crate::EdgeCurve::Other,
            },
            None => crate::EdgeCurve::Other,
        };
        out.push(crate::EdgeSummary {
            start: slot(v1),
            end: slot(v2),
            range,
            curve,
        });
    }
    Ok(out)
}

/// The indexed vertex read: the arena-order vertex list's `index`-th
/// vertex position (the solidcore form of the walk-index door).
pub(crate) fn vertex_point_at(
    b: &solidcore::Brep,
    index: usize,
) -> solidcore::Result<Option<glam::DVec3>> {
    let vs = p1::vertices(b, None)?;
    Ok(vs
        .get(index)
        .and_then(|v| b.vertex(*v).ok())
        .map(|v| glam::DVec3::new(v.point.x, v.point.y, v.point.z)))
}

/// The face adoption bodies: each face stripped into its own single-face
/// B-rep (clone + `remove_faces` of the rest; the editing flag enabled —
/// the removal refuses on a disabled arena). The result is a non-solid
/// body: no material (the mass doors answer the honest zero form), the
/// face's area/bbox/counts/dump serve normally.
pub(crate) fn face_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    let faces = sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity(faces.len());
    for keep in &faces {
        // The shared strip build (the solid/shell adoption's form): the
        // owner restamp makes the adopted body boolean-capable too.
        out.push(strip_to_faces(b, std::slice::from_ref(keep))?);
    }
    Ok(out)
}

/// The edge-level adoption build: the loop's/edge's source records
/// rebuilt on a fresh arena (shell vertices of the infinite region, then
/// wire edges bound to the cloned curves). The direct notification-env
/// route: both constructors (`p9::make_shell_vertex`,
/// `p3::make_wire_edge`) consume exactly the `edge::NotifyEnv`
/// `p3::with_kernel_callbacks` lends a caller without notification state
/// of its own — no NotificationStores assembly (the 12-11d survey's
/// blocking record is refuted by the 12-12 probe: the build runs end to
/// end on the plain env, box 12 edges / 6 wires × 4, cylinder closed
/// rims and the seam double-walk included).
///
/// Each edge is adopted **as made** (`start = vertices[0]`, `Same`
/// orientation): the loop's traversal direction has no carrier on an
/// edge-level brep, and a reversed entry would trip the constructor's
/// tolerance refresh (it checks `start` against `curve(interval.min())`,
/// the opposite corner for a backward walk). A shared source vertex maps
/// to one built vertex (the adopted wire connects); the caller dedupes
/// the periodic-face seam (walked twice, once per direction) like the
/// OCCT arm's IndexedMap walk.
fn adopt_edges_from(
    src: &solidcore::Brep,
    items: &[solidcore::EdgeId],
) -> Result<solidcore::Brep, String> {
    use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use solidcore::topology::brep::p3;
    use solidcore::topology::brep::p9;
    // The source records: the vertex pair, the point table (shared source
    // vertices map to one built vertex), the curve clone and the interval.
    let mut points = std::collections::BTreeMap::new();
    let mut records = Vec::with_capacity(items.len());
    for eid in items {
        let rec = src.edge(*eid).map_err(|e| e.to_string())?;
        let curve = rec
            .curve
            .clone()
            .ok_or_else(|| format!("adopt edge {eid:?}: no 3d curve"))?;
        for v in rec.vertices {
            if !points.contains_key(&v) {
                let p = src.vertex(v).map_err(|e| e.to_string())?.point;
                points.insert(v, p);
            }
        }
        records.push((rec.vertices, curve, rec.interval));
    }
    let mut k = kernel();
    let mut out = solidcore::Brep::new_with_infinite_region().map_err(|e| e.to_string())?;
    p3::with_kernel_callbacks(&mut k, &mut out, |k, out, env| {
        let mut vmap: std::collections::BTreeMap<
            solidcore::VertexId,
            solidcore::VertexId,
        > = std::collections::BTreeMap::new();
        for (verts, curve, interval) in &records {
            let mut ends = [None; 2];
            for (i, v) in verts.iter().enumerate() {
                ends[i] = Some(match vmap.get(v) {
                    Some(&nv) => nv,
                    None => {
                        let (_, nv) = p9::make_shell_vertex(out, None, points[v], env)?;
                        vmap.insert(*v, nv);
                        nv
                    }
                });
            }
            p3::make_wire_edge(
                k,
                out,
                env,
                None,
                ends[0].expect("two ends"),
                ends[1].expect("two ends"),
                curve.clone(),
                interval,
                OrientType::Same,
            )?;
        }
        Ok(())
    })
    .map_err(|e| e.to_string())?;
    Ok(out)
}

/// The adopted edge bodies: each edge rebuilt into its own edge-only
/// B-rep (see [`adopt_edges_from`]). A non-solid body: the mass doors
/// answer the honest zero form (`has_no_material`), the length/bbox/
/// counts/dump doors serve off the carried curve.
pub(crate) fn edge_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    let eids = sc_query::api_queries::get_edges(b).map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity(eids.len());
    for eid in &eids {
        out.push(from_brep(adopt_edges_from(b, std::slice::from_ref(eid))?));
    }
    Ok(out)
}

/// The adopted wire bodies: one per face — the face's outer loop (the
/// first loop, upstream's outer-first order) with its edges deduped in
/// first-seen order (the OCCT arm's sub-shape walk dedupes by TShape
/// identity, so a periodic face's seam walked twice answers once).
pub(crate) fn wire_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    let fids = sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity(fids.len());
    for f in &fids {
        let face = b.face(*f).map_err(|e| e.to_string())?;
        let Some(&outer) = face.loops.first() else {
            continue; // a loopless face carries no wire
        };
        let walk = b.loop_(outer).map_err(|e| e.to_string())?.edges.clone();
        let mut seen = std::collections::BTreeSet::new();
        let items: Vec<solidcore::EdgeId> = walk
            .iter()
            .filter(|le| seen.insert(le.edge))
            .map(|le| le.edge)
            .collect();
        if items.is_empty() {
            continue;
        }
        out.push(from_brep(adopt_edges_from(b, &items)?));
    }
    Ok(out)
}

/// The adopted vertex bodies: each vertex rebuilt into its own
/// vertex-only B-rep (one shell vertex of the infinite region — the
/// direct notification-env route again). A vertex-only body carries a
/// live point but no material: the mass doors answer the honest zero
/// form, the edge/face doors answer the honest empty list, the linear
/// measure answers 0.
pub(crate) fn vertex_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    use solidcore::topology::brep::p3;
    use solidcore::topology::brep::p9;
    let vids = p1::vertices(b, None).map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity(vids.len());
    for v in &vids {
        let p = b.vertex(*v).map_err(|e| e.to_string())?.point;
        let mut k = kernel();
        let mut one = solidcore::Brep::new_with_infinite_region().map_err(|e| e.to_string())?;
        p3::with_kernel_callbacks(&mut k, &mut one, |_, one, env| {
            p9::make_shell_vertex(one, None, p, env)?;
            Ok(())
        })
        .map_err(|e| e.to_string())?;
        out.push(from_brep(one));
    }
    Ok(out)
}

/// The faces of a shell, through its faceuses (the dump Phase 2 walk).
fn shell_faces(
    b: &solidcore::Brep,
    hid: solidcore::ShellId,
) -> Result<Vec<solidcore::FaceId>, String> {
    let mut out = Vec::new();
    for fu in b
        .shell(hid)
        .map_err(|e| e.to_string())?
        .get_faceuses()
        .map_err(|e| e.to_string())?
    {
        if let Some(fid) = b.faceuse(fu).map_err(|e| e.to_string())?.face {
            out.push(fid);
        }
    }
    Ok(out)
}

/// The strip build shared by the solid and shell adoptions: clone the
/// brep and remove every face outside `keep` (the editing flag enabled —
/// the removal refuses on a disabled arena), then restamp the survivors'
/// geometry owners from the source (the arena removal leaves empty slots
/// — surviving ids are stable, so the per-id copy is exact) and re-sync
/// the face-surface tolerance pairs. The restamped strip is
/// boolean-capable: a later `boolean()` on the adopted body re-clone-stamps
/// real owner values instead of the cleared None (the contained-cut
/// degradation would otherwise return for booleans on adopted bodies).
fn strip_to_faces(b: &solidcore::Brep, keep: &[solidcore::FaceId]) -> Result<Body, String> {
    let mut k = kernel();
    // The standing copy keeps the geometry owners (main's clone family
    // retired the owner-clearing bare Clone the 1.0.1 strip restamped by
    // hand), so the strip is boolean-capable as made.
    let mut one = b
        .clone_standing_for_self()
        .map_err(|e| format!("strip: {e}"))?;
    one.set_editing_enabled(true);
    let all = sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())?;
    let rest: Vec<solidcore::FaceId> = all
        .iter()
        .filter(|f| !keep.contains(f))
        .copied()
        .collect();
    if !rest.is_empty() {
        solidcore::topology::brep::p5::remove_faces(&mut k, &mut one, true, &rest)
            .map_err(|e| format!("strip: {e}"))?;
    }
    Ok(from_brep(one))
}

/// The adopted solid bodies: one per material region (the census
/// semantics — a non-void region is one solid, matching the OCCT arm's
/// `subshapes(Solid)`): the strip keeps the region's own shells' faces.
/// The void/infinite regions and their mirror shells are not adopted.
pub(crate) fn solid_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    let mut out = Vec::new();
    for r in p1::regions(b, None).map_err(|e| e.to_string())? {
        if b.region(r).map_err(|e| e.to_string())?.is_void() != 0 {
            continue;
        }
        let mut faces = Vec::new();
        for hid in &b.region(r).map_err(|e| e.to_string())?.shells {
            faces.extend(shell_faces(b, *hid)?);
        }
        if faces.is_empty() {
            continue;
        }
        out.push(strip_to_faces(b, &faces)?);
    }
    Ok(out)
}

/// The adopted shell bodies: one per shell of a material region (the
/// OCCT `subshapes(Shell)` alignment — the 2026-12-12 ruling: the
/// adoption doors answer the OCCT contract, the census doors carry the
/// structural honesty). The void-side mirror shells are not adopted; a
/// solid-with-cavity answers its two material shells exactly like the
/// OCCT form. The per-arm divergence, documented in the pin: an adopted
/// shell body's census wraps the region (the strip cannot reach the
/// region record), so its `nb_solids` answers 1 where the OCCT Shell
/// body answers 0.
pub(crate) fn shell_bodies(b: &solidcore::Brep) -> Result<Vec<Body>, String> {
    let mut out = Vec::new();
    for r in p1::regions(b, None).map_err(|e| e.to_string())? {
        if b.region(r).map_err(|e| e.to_string())?.is_void() != 0 {
            continue;
        }
        for hid in &b.region(r).map_err(|e| e.to_string())?.shells {
            let faces = shell_faces(b, *hid)?;
            if faces.is_empty() {
                continue;
            }
            out.push(strip_to_faces(b, &faces)?);
        }
    }
    Ok(out)
}

/// The encode/decode object identity: every topology entity under its own
/// upstream type code, the key packing `(type_code << 32) | arena index`
/// (distinct type codes keep the keys disjoint). The decode reader on main
/// validates EVERY topology object's identity against its object's type
/// code (`p10::check_identities` — `GetEdge`/`GetFace` resolve an owner by
/// its type code first), so the 1.0.1 catch-all arm (16000) is retired:
/// Region/Shell/Faceuse/Loopuse/Loop/Edgeuse/Vertexuse carry their own
/// codes like the four the encode stamps.
fn identity_key_of(e: solidcore::error::EntityRef) -> solidcore::geom::object::ObjectRef {
    use solidcore::error::EntityRef;
    use solidcore::geom::attribute::ObjectKey;
    let (type_code, i) = match e {
        EntityRef::Brep(x) => (16011, x.index()),
        EntityRef::Region(x) => (16012, x.index()),
        EntityRef::Shell(x) => (16013, x.index()),
        EntityRef::Faceuse(x) => (16022, x.index()),
        EntityRef::Face(x) => (16002, x.index()),
        EntityRef::Loopuse(x) => (16004, x.index()),
        EntityRef::Loop(x) => (16003, x.index()),
        EntityRef::Edgeuse(x) => (16005, x.index()),
        EntityRef::Edge(x) => (16016, x.index()),
        EntityRef::Vertexuse(x) => (16006, x.index()),
        EntityRef::Vertex(x) => (16021, x.index()),
    };
    solidcore::geom::object::ObjectRef {
        type_code,
        key: ObjectKey(((type_code as u64) << 32) | u64::from(i)),
    }
}

/// The container transfer form (the backend-neutral exchange door): the
/// SMLib native brep file (ASCII) through `write_brep_to_file` /
/// `read_brep_from_file`. The writer's surface/curve tables walk the
/// owner-filtered `surface_owners`/`curve_owners` — the same provenance
/// mechanism as the transform door — so the encode restamps the geometry
/// owners to the encode identity first: the probe evidence is an
/// unrestamped box writing `0 Surfaces In Brep`, which the reader then
/// refuses with "surface index".
pub(crate) fn container_encode(b: &mut solidcore::Brep) -> Result<Vec<u8>, String> {
    fn key_of(e: solidcore::error::EntityRef) -> solidcore::geom::object::ObjectRef {
        identity_key_of(e)
    }
    for e in sc_query::api_queries::get_edges(b).map_err(|e| e.to_string())? {
        if let Some(c) = b.edge_mut(e).map_err(|e| e.to_string())?.curve.as_mut() {
            c.set_owner(Some(key_of(solidcore::error::EntityRef::Edge(e))), None);
        }
    }
    for f in sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())? {
        if let Some(sfc) = b.face_mut(f).map_err(|e| e.to_string())?.surface.as_mut() {
            sfc.set_owner(Some(key_of(solidcore::error::EntityRef::Face(f))));
        }
    }
    let curve_key = |e: solidcore::EdgeId| key_of(solidcore::error::EntityRef::Edge(e)).key;
    let uv_curve_key = |_e: solidcore::topology::EdgeuseId| {
        solidcore::geom::attribute::ObjectKey(0)
    };
    let surface_key = |f: solidcore::FaceId| key_of(solidcore::error::EntityRef::Face(f)).key;
    let records = solidcore::topology::topology::NotifyRecords::new();
    let env = solidcore::topology::brep_data_write::FromBrepEnv {
        attributes: b.attribute_store(),
        key_of: &key_of,
        records: &records,
        curve_key: &curve_key,
        uv_curve_key: &uv_curve_key,
        surface_key: &surface_key,
    };
    let k = kernel();
    solidcore::topology::api_files::write_brep_to_file(&k, Some(b), &env, true)
        .map_err(|e| format!("solidcore container encode: {e}"))
}

/// The container decode: the ASCII brep file back to a B-rep (`read_brep_from_file`).
pub(crate) fn container_decode(data: &[u8]) -> Result<solidcore::Brep, String> {
    fn key_of(e: solidcore::error::EntityRef) -> solidcore::geom::object::ObjectRef {
        identity_key_of(e)
    }
    let mut k = kernel();
    let mut store = solidcore::geom::attribute::AttributeStore::new();
    let mut records = solidcore::topology::topology::NotifyRecords::new();
    let mut env = solidcore::topology::brep::p10::TopologyEnv {
        all_attributes: &[],
        attributes: &mut store,
        key_of: &key_of,
        records: &mut records,
        next_key: 1 << 50,
    };
    solidcore::topology::api_files::read_brep_from_file(
        &mut k, Some(data.to_vec()), true, true, &mut env,
    )
    .map_err(|e| format!("solidcore container decode: {e}"))
}

/// The transform door (`p5::transform`), rigid-or-uniform-scale form.
///
/// The placement semantics are NAILED (the probe evidence, 2026-12-11):
/// `point' = placement.transform_point(point) = origin + u*X + v*Y + w*Z` —
/// the same old->new delta map the `Body::apply_transform` DAffine3 contract
/// carries (translate(2, 0, 0) on a box10 moved the bbox to [2, 12]; a
/// following rotZ90 composed as M2*M1*p). The affine's rotation columns and
/// translation map straight into the placement; a uniform scale rides the
/// scale argument (applied BEFORE the placement, so the decomposition
/// L = s*R, p' = R*(s*p) + t is exact). A mirror, shear or non-uniform
/// scale is the honest refusal: `Axis2Placement` is right-handed
/// orthonormal by construction, and a wrong write is worse than no write
/// (the tranche-1 lesson).
pub(crate) fn apply_rigid_transform(
    b: &mut solidcore::Brep,
    transform: glam::DAffine3,
) -> Result<(), String> {
    let l = transform.matrix3;
    let det = l.determinant();
    if !det.is_finite() || det.abs() < 1e-12 {
        return Err("singular affine".into());
    }
    let s = det.abs().cbrt();
    let r = l * (1.0 / s);
    let (x, y, z) = (r.x_axis, r.y_axis, r.z_axis);
    let unit = |v: glam::DVec3| (v.length() - 1.0).abs() < 1e-9;
    let ortho = |a: glam::DVec3, b: glam::DVec3| a.dot(b).abs() < 1e-9;
    if !(unit(x)
        && unit(y)
        && unit(z)
        && ortho(x, y)
        && ortho(x, z)
        && ortho(y, z)
        && (r.determinant() - 1.0).abs() < 1e-9)
    {
        return Err(
            "non-rigid affine (mirror / shear / non-uniform scale) refuses".into(),
        );
    }
    let placement = solidcore::geom::axis2_placement::Axis2Placement::new(
        solidcore::math::Point3::new(
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        ),
        solidcore::math::Vec3::new(x.x, x.y, x.z),
        solidcore::math::Vec3::new(y.x, y.y, y.z),
    );
    let scale = if (s - 1.0).abs() > 1e-9 {
        Some(solidcore::math::Vec3::new(s, s, s))
    } else {
        None
    };
    let mut k = kernel();
    // Re-issue the geometry owners into the edit kernel's identity domain.
    //
    // The port's Transform walks only the curves/surfaces whose stored
    // owner key equals the edit kernel's issued identity (the p5
    // `curve_owners`/`surface_owners` filter over `transform_owner_key`:
    // "foreign and unowned geometry keep the native filter") — and a
    // cloned arena carries NO owners at all. The probe evidence
    // (2026-12-11): a cloned box10 moved by dy=5 answered vertices
    // [5,15] with curves still [0,10] — a stretched, WRONG write; a
    // never-cloned primitive passed only because its creation keys
    // collided numerically with the fresh edit kernel's serial 1. A fresh
    // kernel issues serial 1 to the first brep it edits (the
    // `brep_serial` counter), so re-stamping every curve/surface owner
    // with `topology_ref(1, entity)` — the exact key the edit computes —
    // makes the filter pass for EVERY body: clone, boolean result or
    // primitive alike. (The SM_NO_CHANGE_OWNER hint from `set_owner` is
    // dropped: the door runs notification-less by design, the same
    // plain_edit form the transform itself takes.)
    for e in sc_query::api_queries::get_edges(b).map_err(|e| e.to_string())? {
        if let Some(c) = b.edge_mut(e).map_err(|e| e.to_string())?.curve.as_mut() {
            c.set_owner(
                Some(solidcore::topology::brep::p3::topology_ref(
                    1,
                    solidcore::error::EntityRef::Edge(e),
                )),
                None,
            );
        }
    }
    for f in sc_query::api_queries::get_faces(b).map_err(|e| e.to_string())? {
        if let Some(sfc) = b.face_mut(f).map_err(|e| e.to_string())?.surface.as_mut() {
            sfc.set_owner(Some(solidcore::topology::brep::p3::topology_ref(
                1,
                solidcore::error::EntityRef::Face(f),
            )));
        }
    }
    solidcore::topology::brep::p5::transform(&mut k, b, &placement, scale, false)
        .map_err(|e| format!("p5::transform: {e}"))
}

// ---------------------------------------------------------------------------
// The neutral topology dump: the SolidCore walk over the shared schema
// (the records + emitter live in `occt::topology_dump`; this side builds
// the same records from solidcore's own arena).
// ---------------------------------------------------------------------------

/// The OCCT-audit curve name for a SolidCore curve record (`CurveKind`).
fn curve_kind_name(c: &solidcore::curve::curve::Curve) -> &'static str {
    use solidcore::curve::curve::p2::CurveKind;
    match c.kind() {
        CurveKind::Conic(conic) => match conic.conic_type() {
            solidcore::curve::conic::ConicType::Line => "Geom_Line",
            solidcore::curve::conic::ConicType::Ellipse => "Geom_Ellipse",
            solidcore::curve::conic::ConicType::Hyperbola => "Geom_Hyperbola",
            solidcore::curve::conic::ConicType::Parabola => "Geom_Parabola",
            solidcore::curve::conic::ConicType::Unknown => "SmConic",
        },
        CurveKind::Line(_) => "Geom_Line",
        CurveKind::Ellipse(_) => "Geom_Ellipse",
        CurveKind::Hyperbola(_) => "Geom_Hyperbola",
        CurveKind::Parabola(_) => "Geom_Parabola",
        CurveKind::BSpline(_) => "Geom_BSplineCurve",
        CurveKind::Offset(_) => "Geom_OffsetCurve",
        CurveKind::Composite(_) => "Geom_CompositeCurve",
        CurveKind::Projected(_) => "SmProjectedCurve",
        CurveKind::Iso(_) => "SmIsoCurve",
        CurveKind::Hermite(_) => "SmHermiteCurve",
        CurveKind::CrvOnSurf(_) => "SmCrvOnSurf",
        CurveKind::CrvInVolume(_) => "SmCrvInVolume",
        CurveKind::TangentField(_) => "SmTangentField",
    }
}

/// The OCCT-audit surface name for a SolidCore surface record (`SurfaceKind`).
fn surface_kind_name(s: &solidcore::surface::surface::Surface) -> &'static str {
    use solidcore::surface::surface::p2::SurfaceKind;
    match s.kind() {
        SurfaceKind::Plane(_) => "PLANE",
        SurfaceKind::Cone(_) => "CONICAL_SURFACE",
        SurfaceKind::BSpline(_) => "B_SPLINE_SURFACE_WITH_KNOTS",
        SurfaceKind::SurfOfRevolution(_) => "SURFACE_OF_REVOLUTION",
        SurfaceKind::CurveBounded(_) => "CURVE_BOUNDED_SURFACE",
        _ => "SM_SURFACE",
    }
}

/// The SolidCore walk building the shared records (the `build_graph`
/// caliber: faces -> edges -> vertices from the boundary loops — the
/// `BoundaryLoops` edge list keeps the wire occurrence multiplicity, the
/// seam edge of a periodic face enters twice), then the solids/shells
/// hierarchy, then the close-out dedup.
pub(crate) fn topology_dump(b: &solidcore::Brep) -> solidcore::Result<String> {
    use crate::occt::topology_dump::{emit_json, EdgeRec, FaceRec, ShellRec, VertRec};
    use solidcore::query::api_queries as q;
    use solidcore::topology::{edge as sc_edge, face as sc_face, vertex as sc_vertex};

    // The empty boolean result answers the honest empty graph (the walk
    // would refuse on the SM_ERR face/edge list heads).
    if is_empty_result(b) {
        return Ok(crate::occt::topology_dump::empty_graph());
    }

    let mut face_map: std::collections::HashMap<solidcore::FaceId, usize> = Default::default();
    let mut edge_map: std::collections::HashMap<solidcore::EdgeId, usize> = Default::default();
    let mut vert_map: std::collections::HashMap<solidcore::VertexId, usize> = Default::default();

    let mut faces: Vec<FaceRec> = Vec::new();
    let mut edges: Vec<EdgeRec> = Vec::new();
    let mut verts: Vec<VertRec> = Vec::new();
    let mut shells: Vec<ShellRec> = Vec::new();
    let mut solids: Vec<Vec<usize>> = Vec::new();

    // -- Phase 1: faces -> edges -> vertices --
    for fid in q::get_faces(b)? {
        let rec = match face_map.get(&fid) {
            Some(&i) => i,
            None => {
                let i = faces.len();
                face_map.insert(fid, i);
                let surface_type = sc_face::p2::surface(b, fid)?
                    .map(surface_kind_name)
                    .unwrap_or("UNKNOWN_SURFACE");
                faces.push(FaceRec {
                    surface_type,
                    shell_id: -1,
                    edge_ids: Vec::new(),
                    vert_ids: Vec::new(),
                });
                i
            }
        };
        // The boundary loops keep the wire occurrence multiplicity.
        let loops = q::face_get_boundary_loops(b, fid)?;
        let mut vert_set_face: std::collections::HashSet<usize> = Default::default();
        for eid in &loops.edges {
            let rec_e = match edge_map.get(eid) {
                Some(&i) => i,
                None => {
                    let i = edges.len();
                    edge_map.insert(*eid, i);
                    let (curve, range, periodic, period) = match sc_edge::curve(b, *eid)? {
                        Some(c) => {
                            let interval = sc_edge::interval(b, *eid)?;
                            let periodic = matches!(
                                c.kind(),
                                solidcore::curve::curve::p2::CurveKind::Conic(conic)
                                    if conic.conic_type()
                                        == solidcore::curve::conic::ConicType::Ellipse
                            );
                            let period = if periodic { std::f64::consts::TAU } else { 0.0 };
                            let range = [
                                interval.mid() - interval.length() * 0.5,
                                interval.mid() + interval.length() * 0.5,
                            ];
                            (curve_kind_name(c), range, periodic, period)
                        }
                        None => ("NONE", [0.0, 0.0], false, 0.0),
                    };
                    edges.push(EdgeRec {
                        v_start: -1,
                        v_end: -1,
                        curve,
                        range,
                        vparams: [None, None],
                        periodic,
                        period,
                        midpoint: None,
                        length: None,
                        dihedral_deg: None,
                        class: "unknown",
                        face_ids: Vec::new(),
                    });
                    i
                }
            };
            faces[rec].edge_ids.push(rec_e);
            edges[rec_e].face_ids.push(fid_rec(fid, &face_map));
            // The edge endpoints (first/last live vertex use).
            if edges[rec_e].v_start < 0 {
                let vs = sc_edge::vertices(b, *eid, None)?;
                let mut ids = vs.into_iter().flatten();
                if let (Some(v1), Some(v2)) = (ids.next(), ids.last()) {
                    for v in [v1, v2] {
                        if !vert_map.contains_key(&v) {
                            let i = verts.len();
                            vert_map.insert(v, i);
                            let p = sc_vertex::point(b, v)?;
                            verts.push(VertRec {
                                point: [p.x, p.y, p.z],
                                face_ids: Vec::new(),
                                edge_ids: Vec::new(),
                            });
                        }
                    }
                    let i1 = vert_map[&v1];
                    let i2 = vert_map[&v2];
                    edges[rec_e].v_start = i1 as isize;
                    edges[rec_e].v_end = i2 as isize;
                }
            }
            let (vs, ve) = (edges[rec_e].v_start, edges[rec_e].v_end);
            for vid in [vs, ve] {
                if vid < 0 || !vert_set_face.insert(vid as usize) {
                    continue;
                }
                faces[rec].vert_ids.push(vid as usize);
            }
            for vid in [vs, ve] {
                if vid < 0 {
                    continue;
                }
                let vid = vid as usize;
                verts[vid].face_ids.push(rec);
                verts[vid].edge_ids.push(rec_e);
            }
        }
    }
    // face_map is keyed by FaceId; the closure above needs a plain lookup.
    fn fid_rec(fid: solidcore::FaceId, map: &std::collections::HashMap<solidcore::FaceId, usize>) -> usize {
        map[&fid]
    }

    // -- Phase 2: shells; solids over the regions --
    // The faceuse->face resolution (the probe-verified SMLib structure,
    // 2026-12-11): every boundary is modeled TWICE — the material region's
    // shell carries one face use of each face and the void/infinite
    // region's shell mirrors the same faces from the other side (box10 = 2
    // regions x 1 shell over the same 6 faces; a cavity solid's material
    // region carries outer + cavity shells, the OCCT solid-with-hole form).
    // The shell census stays p1::shells (every shell, void side included —
    // the pinned two-shell-per-boundary finding); the FACE grouping follows
    // the material side only (the shell a face bounds through its solid —
    // the OCCT meaning of face-in-shell), and each solid is a non-void
    // region owning its own shells (the brep_material_census semantics).
    let mut k = kernel();
    let shell_ids = p1::shells(&mut k, b, None)?;
    let shell_index: std::collections::HashMap<solidcore::ShellId, usize> = shell_ids
        .iter()
        .copied()
        .enumerate()
        .map(|(i, h)| (h, i))
        .collect();
    let mut solid_regions: Vec<solidcore::topology::RegionId> = Vec::new();
    let mut region_solid: std::collections::HashMap<solidcore::topology::RegionId, usize> =
        Default::default();
    for r in p1::regions(b, None)? {
        if b.region(r)?.is_void() == 0 {
            region_solid.insert(r, solid_regions.len());
            solid_regions.push(r);
            solids.push(Vec::new());
        }
    }
    for (i, hid) in shell_ids.iter().enumerate() {
        let shell = b.shell(*hid)?;
        let closed = shell.is_closed(b, *hid).unwrap_or(false);
        // The owning region decides the solid parenthood: a non-void
        // region's shell joins that solid; the void/infinite-side mirror
        // shells stay unparented (solid_id -1).
        let solid = shell.region.and_then(|r| region_solid.get(&r).copied());
        let mut rec = ShellRec {
            closed,
            solid_id: solid.map_or(-1, |s| s as isize),
            face_ids: Vec::new(),
        };
        for fu in shell.get_faceuses()? {
            let Some(fid) = b.faceuse(fu)?.face else {
                continue;
            };
            let Some(&fi) = face_map.get(&fid) else {
                continue;
            };
            rec.face_ids.push(fi);
            // The material-side use claims the face's shell; the void-side
            // mirror lists the face without claiming it.
            if solid.is_some() && faces[fi].shell_id < 0 {
                faces[fi].shell_id = i as isize;
            }
        }
        shells.push(rec);
    }
    // The solids' shell lists are their regions' own, in the region order.
    for (sid, r) in solid_regions.iter().enumerate() {
        for h in &b.region(*r)?.shells {
            if let Some(&i) = shell_index.get(h) {
                solids[sid].push(i);
            }
        }
    }

    // -- The close-out dedup --
    for v in &mut verts {
        v.face_ids.sort_unstable();
        v.face_ids.dedup();
        v.edge_ids.sort_unstable();
        v.edge_ids.dedup();
    }
    for e in &mut edges {
        e.face_ids.sort_unstable();
        e.face_ids.dedup();
    }

    Ok(emit_json("", &faces, &edges, &verts, &shells, &solids))
}

/// The per-axis (possibly non-uniform) scale about `origin`
/// (`p5::transform`'s Vec3 scale form): the kernel turns the analytic
/// surfaces to NURBS itself when the factors differ per axis, so the
/// product semantics match the OCCT GTransform arm (pole walk) without
/// the rigid-only transform door's refusal. The composition lands in the
/// door's placement+scale form: p' = S*(p - origin) + origin.
pub fn scale_factors(
    body: &Body,
    factors: [f64; 3],
    origin: glam::DVec3,
) -> Result<Body, crate::GeometryError> {
    for (i, s) in factors.iter().enumerate() {
        if !s.is_finite() || *s <= 0.0 {
            let axis = ['x', 'y', 'z'][i];
            return Err(crate::GeometryError::Invalid(format!(
                "scale: factor {axis} must be positive, got {s}"
            )));
        }
    }
    let mut out = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let scaled_origin = glam::DVec3::new(
        origin.x - factors[0] * origin.x,
        origin.y - factors[1] * origin.y,
        origin.z - factors[2] * origin.z,
    );
    let placement = solidcore::geom::axis2_placement::Axis2Placement::new(
        Point3::new(scaled_origin.x, scaled_origin.y, scaled_origin.z),
        solidcore::math::Vec3::new(1.0, 0.0, 0.0),
        solidcore::math::Vec3::new(0.0, 1.0, 0.0),
    );
    let mut k = kernel();
    solidcore::topology::brep::p5::transform(
        &mut k,
        &mut out,
        &placement,
        Some(solidcore::math::Vec3::new(factors[0], factors[1], factors[2])),
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore scale: {e}")))?;
    Ok(from_brep(out))
}

/// The per-edge variable-radius fillet: each entry of `per_edge_samples`
/// (parallel to `edge_indices`) carries (u, radius) samples along its
/// edge — none/one sample is the constant `base_radius` law, two the
/// linear law between them, three or more the interpolating B-spline law
/// (`FilletLaw::bspline` over the crate's own point interpolation, the
/// radius in the curve's x). Runs the same session tail as the
/// constant-radius door (`prepare_variable_radius_edge_laws` +
/// `do_fillet`).
#[allow(clippy::type_complexity)]
pub fn fillet_variable_edges_on(
    body: &Body,
    edge_indices: &[usize],
    base_radius: f64,
    per_edge_samples: &[Option<Vec<(f64, f64)>>],
) -> Result<Body, crate::GeometryError> {
    use solidcore::blend::fillet_executive::session::FilletSession;
    use solidcore::blend::fillet_law::FilletLaw;
    if edge_indices.is_empty() {
        return Err(crate::GeometryError::Invalid("fillet: no edges".into()));
    }
    if per_edge_samples.len() != edge_indices.len() {
        return Err(crate::GeometryError::Invalid(
            "fillet: one sample set per edge".into(),
        ));
    }
    if !base_radius.is_finite() || base_radius <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "fillet: base radius must be positive".into(),
        ));
    }
    let mut out = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ids: Vec<solidcore::EdgeId> = edge_indices
        .iter()
        .map(|&i| edge_id_at(&out, i))
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(crate::GeometryError::Invalid)?;
    let mut k = kernel();
    let mut session = FilletSession::new(&mut k, &mut out)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore fillet: {e}")))?;
    let mut laws = Vec::with_capacity(ids.len());
    for samples in per_edge_samples {
        let law = match samples.as_deref() {
            None | Some(&[]) => FilletLaw::linear(base_radius, base_radius, None),
            Some(points) if points.len() <= 1 => {
                let r = points.first().map_or(base_radius, |(_, r)| *r);
                FilletLaw::linear(r, r, None)
            }
            Some(points) if points.len() == 2 => FilletLaw::linear(
                points[0].1,
                points[1].1,
                Some(&solidcore::geom::extent1d::Extent1d::from_min_max(
                    points[0].0,
                    points[1].0,
                )),
            ),
            Some(points) => {
                let mut pts = Vec::with_capacity(points.len());
                let mut params = Vec::with_capacity(points.len());
                for (u, r) in points {
                    if !r.is_finite() || *r <= 0.0 {
                        return Err(crate::GeometryError::Invalid(
                            "fillet: sample radii must be positive".into(),
                        ));
                    }
                    // The law reads the radius off the curve's x; the
                    // u sample is the parameter (the edge_map [0,1]).
                    pts.push(Point3::new(*r, *u, 0.0));
                    params.push(*u);
                }
                let curve = solidcore::nurbs::b_spline_curve::BSplineCurve::interpolate_points(
                    &pts,
                    Some(&params),
                    3,
                    None,
                    None,
                    false,
                    solidcore::nurbs::crv_fit::p1::ParamMethod::ChordLength,
                )
                .map_err(|e| crate::GeometryError::Failed(format!("solidcore fillet law: {e}")))?;
                FilletLaw::bspline(
                    curve,
                    &solidcore::geom::extent1d::Extent1d::from_min_max(0.0, 1.0),
                )
            }
            Some([]) => unreachable!("matched above"),
        };
        laws.push(law);
    }
    session
        .prepare_variable_radius_edge_laws(&mut k, &ids, base_radius, laws, 1, 1)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore fillet: {e}")))?;
    session
        .do_fillet(&mut k)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore fillet: {e}")))?;
    drop(session);
    Ok(from_brep(out))
}

/// The world plane (origin, outward normal) of the arena-order face
/// `index`, when the face's surface is a plane — the UpToFace target
/// probe (the OCCT arm reads the same off the topods face; the solidcore
/// arm reads it off its own arena).
pub fn face_plane_at(
    body: &Body,
    index: usize,
) -> Option<(glam::DVec3, glam::DVec3)> {
    use solidcore::surface::surface::p2::SurfaceKind;
    let brep = crate::repr::lock_solidcore(body);
    let fid = face_id_at(&brep, index).ok()?;
    let surface = solidcore::topology::face::p2::surface(&brep, fid).ok()??;
    match surface.kind() {
        SurfaceKind::Plane(plane) => {
            let o = plane.position().origin();
            let n = plane.position().z_axis();
            Some((
                glam::DVec3::new(o.x, o.y, o.z),
                glam::DVec3::new(n.x, n.y, n.z),
            ))
        }
        _ => None,
    }
}

/// The solidcore prism's derived-face MATCHES (the document naming layer's
/// intents need one wall ordinal per profile segment plus the two caps):
/// the matcher is DISTANCE-SAMPLING-based — the solidcore analytic
/// parameters are not publicly readable, so the segment's probe points
/// (two for a line, three for an arc: the trace ends and the mid) match a
/// boundary edge through `curve_closest_point`'s DISTANCE (~0 means the
/// probe lies on the edge curve), and the caps classify by the face
/// internal point's offset along the sweep (0 = start, depth = end) —
/// the same construction-order-free contract the OCCT analytic matcher
/// carries. A segment with no matching wall (a spline, or anything the
/// crate's edge curves cannot represent) answers None — the caller mints
/// no name for it.
pub fn extrude_face_matches(
    body: &Body,
    segments: &[crate::ProfileSegment],
    direction: glam::DVec3,
    depth: f64,
    world_origin: glam::DVec3,
) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>), crate::GeometryError> {
    use solidcore::query::api_queries as sc_query;
    let dir = direction.normalize_or_zero();
    if dir.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "extrude face matches: a non-zero direction".into(),
        ));
    }
    let tol = |scale: f64| 1e-6 * scale.max(1.0);
    let mut brep = crate::repr::lock_solidcore(body);
    let k = kernel();
    let faces = sc_query::get_faces(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("face matches: {e}")))?;

    // The segment probe points.
    let probes: Vec<Vec<glam::DVec3>> = segments
        .iter()
        .map(|seg| match seg {
            crate::ProfileSegment::Line { p0, p1 } => vec![*p0, *p1],
            crate::ProfileSegment::Arc {
                center,
                x_dir,
                y_dir,
                radius,
                t0,
                t1,
                ..
            } => {
                let at = |t: f64| {
                    *center + *radius * (t.cos() * *x_dir + t.sin() * *y_dir)
                };
                let tm = (*t0 + *t1) / 2.0;
                vec![at(*t0), at(tm), at(*t1)]
            }
            crate::ProfileSegment::Spline { .. } => Vec::new(),
        })
        .collect();

    // Each face's boundary edges (repeats retained — a seam edge uses both
    // orientations, which only helps the match).
    let mut face_edges: Vec<Vec<solidcore::EdgeId>> = Vec::with_capacity(faces.len());
    for f in &faces {
        let loops = sc_query::face_get_boundary_loops(&brep, *f)
            .map_err(|e| crate::GeometryError::Failed(format!("face matches: {e}")))?;
        face_edges.push(loops.edges);
    }

    // The walls: one per segment — the face whose boundary carries an edge
    // all of the segment's probes lie on.
    let mut walls: Vec<Option<usize>> = vec![None; segments.len()];
    let mut claimed = vec![false; faces.len()];
    for (i, probes_i) in probes.iter().enumerate() {
        if probes_i.is_empty() {
            continue;
        }
        let scale = probes_i
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
            .fold(1.0_f64, f64::max);
        for (fi, edges) in face_edges.iter().enumerate() {
            if claimed[fi] {
                continue;
            }
            let matched = edges.iter().any(|e| {
                let Ok((curve, _)) = sc_query::edge_curve_copy(&k, &brep, *e) else {
                    return false;
                };
                probes_i.iter().all(|p| {
                    sc_query::curve_closest_point(
                        &k,
                        &curve,
                        Point3::new(p.x, p.y, p.z),
                    )
                    .map(|c| c.closest.distance <= tol(scale * 2.0))
                    .unwrap_or(false)
                })
            });
            if matched {
                walls[i] = Some(fi);
                claimed[fi] = true;
                break;
            }
        }
    }

    // The caps: the unclaimed faces classified by the internal point's
    // offset along the sweep.
    let mut start = None;
    let mut end = None;
    for (fi, f) in faces.iter().enumerate() {
        if claimed[fi] {
            continue;
        }
        let Ok(pt) = sc_query::face_internal_point(&k, &mut brep, *f) else {
            continue;
        };
        let pt = glam::DVec3::new(pt.x, pt.y, pt.z);
        let offset = (pt - world_origin).dot(dir);
        if offset.abs() <= tol(depth) {
            start = Some(fi);
        } else if (offset - depth).abs() <= tol(depth) {
            end = Some(fi);
        }
    }
    Ok((walls, start, end))
}

/// The solidcore revolution's derived-face MATCHES (the document naming
/// layer's intents need one wall ordinal per profile segment plus the two
/// partial-turn caps): ANALYTIC matching — the sweep puts the native
/// analytic surfaces on the faces (the crate's `analytic_revolution`, the
/// SolidCraft fix tangency-labs/smlib 0b143f7; the probe pinned the
/// carrier frames: the cone's radius lives at the frame origin growing by
/// the semi-angle's tangent along its own axis, the cylinder is the
/// `cyl=true` cone, the torus frame origin rides the axis with
/// `major_radius` the offset to the tube, the sphere carries its centre),
/// so the matcher reads each face's `SurfaceKind` parameters, converts
/// them to the kernel-typed `Surface3` and runs the SAME criteria family
/// matcher the OCCT arm runs
/// ([`rcad_core::occt::profile_features::revolve_wall_matches`] — the
/// revolution classifier's family). Caps classify by their plane's angle
/// about the axis (start = the profile plane, end = its sweep rotation);
/// the half turn folds both planes onto one another and the face internal
/// point's side of the axis splits the pair (a meridian profile keeps its
/// interior strictly off the axis; a frame that rides it stays unnamed).
pub fn revolve_face_matches(
    body: &Body,
    segments: &[crate::ProfileSegment],
    axis_origin: glam::DVec3,
    axis_dir: glam::DVec3,
    angle_rad: f64,
    world_normal: glam::DVec3,
) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>), crate::GeometryError> {
    use solidcore::query::api_queries as sc_query;
    use solidcore::surface::surface::p2::SurfaceKind;
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "revolve face matches: a non-zero axis".into(),
        ));
    }
    let vec = |v: solidcore::math::Point3| glam::DVec3::new(v.x, v.y, v.z);
    let mut brep = crate::repr::lock_solidcore(body);
    let faces = sc_query::get_faces(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("face matches: {e}")))?;

    // Each face's surface, the analytic kinds converted to the kernel
    // carrier (the shared conversion helper).
    let mut surfaces: Vec<Option<crate::geom_math::Surface3>> = Vec::with_capacity(faces.len());
    for (i, _f) in faces.iter().enumerate() {
        let converted = face_surface3(&brep, i).map_err(crate::GeometryError::Invalid)?;
        surfaces.push(converted);
    }

    // The walls: one per segment — the first unclaimed face whose surface
    // passes the shared family matcher (the families are disjoint — a
    // wall plane runs square to the axis, a cap plane along it — so the
    // claimed loop needs no cap pre-pass).
    let mut walls: Vec<Option<usize>> = vec![None; segments.len()];
    let mut claimed = vec![false; faces.len()];
    for (i, segment) in segments.iter().enumerate() {
        for (fi, surface) in surfaces.iter().enumerate() {
            if claimed[fi] {
                continue;
            }
            let Some(surface) = surface else {
                continue;
            };
            let value = crate::backend_ops::surface_value_from_math(surface);
            if crate::profile_features::revolve_wall_matches_value(
                &value,
                segment,
                axis_origin,
                axis,
            ) {
                walls[i] = Some(fi);
                claimed[fi] = true;
                break;
            }
        }
    }

    // The caps: the unclaimed planes classified by their normal's angle
    // about the axis; the half turn folds both onto one another and the
    // internal point's side of the axis splits the pair.
    let n_start = world_normal.normalize_or_zero();
    let n_end = crate::profile_features::revolve_end_plane_normal(n_start, axis, angle_rad);
    let half_turn = (angle_rad - std::f64::consts::PI).abs() <= 1.0e-9;
    let mut start = None;
    let mut end = None;
    let mut k = kernel();
    for (fi, surface) in surfaces.iter().enumerate() {
        if claimed[fi] {
            continue;
        }
        let Some(crate::geom_math::Surface3::Plane(p)) = surface else {
            continue;
        };
        let start_hit = n_start.cross(p.normal).length_squared() <= 1.0e-12;
        let end_hit = n_end.cross(p.normal).length_squared() <= 1.0e-12;
        let role = match (start_hit, end_hit) {
            (true, false) => Some("start"),
            (false, true) => Some("end"),
            (true, true) if half_turn => {
                let Some(f) = faces.get(fi) else {
                    continue;
                };
                let Ok(pt) = sc_query::face_internal_point(&k, &mut brep, *f) else {
                    continue;
                };
                let u = axis.cross(n_start);
                let side = (vec(pt) - axis_origin).dot(u);
                let bound = 1.0e-6 * vec(pt).length().max(1.0);
                if side > bound {
                    Some("start")
                } else if side < -bound {
                    Some("end")
                } else {
                    None
                }
            }
            _ => None,
        };
        let Some(role) = role else {
            continue;
        };
        if role == "start" && start.is_none() {
            start = Some(fi);
        } else if role == "end" && end.is_none() {
            end = Some(fi);
        }
    }
    Ok((walls, start, end))
}

/// The solidcore face's surface at the arena ordinal `index`, the analytic
/// kinds converted to the kernel-typed `Surface3` (the conversion the
/// revolve matcher and the boolean name carry both run; the probe-pinned
/// carrier semantics live in [`revolve_wall_matches`]'s doc). Anything
/// else — the general surfaces of revolution, the B-splines — answers
/// `None`. The backend arm consumes this brep-taking form directly and
/// converts into the neutral value vocabulary at the seam.
pub(crate) fn face_surface3(
    brep: &solidcore::Brep,
    index: usize,
) -> Result<Option<crate::geom_math::Surface3>, String> {
    use solidcore::surface::surface::p2::SurfaceKind;
    let fid = face_id_at(brep, index)?;
    let surface = solidcore::topology::face::p2::surface(brep, fid)
        .map_err(|e| format!("face surface: {e}"))?;
    let Some(surface) = surface else {
        return Ok(None);
    };
    let frame = |s: &solidcore::surface::surf_of_revolution::p1::SurfOfRevolution| {
        let o = s.position.origin();
        let z = s.position.z_axis();
        let x = s.position.x_axis();
        (
            glam::DVec3::new(o.x, o.y, o.z),
            glam::DVec3::new(z.x, z.y, z.z),
            glam::DVec3::new(x.x, x.y, x.z),
        )
    };
    Ok(match surface.kind() {
        SurfaceKind::Plane(p) => {
            let o = p.position().origin();
            let n = p.position().z_axis();
            Some(crate::geom_math::Surface3::Plane(crate::geom_math::Plane::new(
                glam::DVec3::new(o.x, o.y, o.z),
                glam::DVec3::new(n.x, n.y, n.z),
            )))
        }
        SurfaceKind::Cone(c) => {
            let (o, z, x) = frame(&c.rev);
            let radius = c.radius(0.0);
            if c.is_cylinder() {
                Some(crate::geom_math::Surface3::Cylinder(
                    crate::geom_math::CylindricalSurface {
                        origin: o,
                        axis: z,
                        radius,
                        ref_dir: x,
                        y_dir: None,
                    },
                ))
            } else {
                Some(crate::geom_math::Surface3::Cone(crate::geom_math::ConicalSurface {
                    apex: o,
                    axis: z,
                    radius,
                    half_angle_rad: c.semi_angle_deg.to_radians(),
                    ref_dir: x,
                    y_dir: None,
                }))
            }
        }
        SurfaceKind::Sphere(s) => {
            let (o, z, x) = frame(&s.base);
            Some(crate::geom_math::Surface3::Sphere(crate::geom_math::SphericalSurface {
                center: o,
                axis: z,
                radius: s.radius,
                ref_dir: x,
                y_dir: None,
            }))
        }
        SurfaceKind::Torus(t) => {
            let (o, z, x) = frame(&t.base);
            Some(crate::geom_math::Surface3::Torus(crate::geom_math::ToroidalSurface {
                center: o,
                axis: z,
                ref_dir: x,
                major_radius: t.major_radius(),
                minor_radius: t.minor_radius(),
                y_dir: None,
            }))
        }
        _ => None,
    })
}

/// The solidcore face's converted surface at the arena ordinal (the
/// document naming layer's boolean-carry read door).
pub fn face_surface_at(
    body: &Body,
    index: usize,
) -> Result<Option<crate::geom_math::Surface3>, crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    face_surface3(&brep, index).map_err(crate::GeometryError::Invalid)
}

/// The mesh reconstruction door (`mesh_reconstruction::reconstruct`): a
/// welded triangle soup answers the crate's closed reconstructed solid
/// (the analytic patches certified, or the source facets retained — the
/// result's own `kind`). No OCCT-side twin: this is the solidcore
/// kernel's own capability, the STL/3MF import's engine.
pub fn mesh_body(
    positions: &[glam::DVec3],
    triangles: &[[u32; 3]],
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    let points: Vec<solidcore::math::Vec3> = positions
        .iter()
        .map(|p| solidcore::math::Vec3::new(p.x, p.y, p.z))
        .collect();
    let mut k = kernel();
    let rec = solidcore_meshfit::mesh_reconstruction::reconstruct(
        &mut k,
        &points,
        triangles,
        tolerance,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("mesh reconstruction: {e}")))?;
    Ok(from_brep(rec.body))
}

/// The solidcore face's plane normal when the face is planar (`None` for
/// every other surface kind) — the authoring pick's read (the draft
/// walls' pull-perpendicular filter; the neutral form keeps the kernel
/// `Surface3` below rcad-core).
pub fn face_plane_normal_at(
    body: &Body,
    index: usize,
) -> Result<Option<glam::DVec3>, crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    Ok(
        match face_surface3(&brep, index).map_err(crate::GeometryError::Invalid)? {
            Some(crate::geom_math::Surface3::Plane(pl)) => {
                Some(glam::DVec3::new(pl.normal.x, pl.normal.y, pl.normal.z))
            }
            _ => None,
        },
    )
}

/// The piece_order v1 key of the solidcore face at the arena ordinal: the
/// quantized (1e-4) average of the boundary edges' end points — the
/// solidcore read form of the OCCT occurrence walk's `face_piece_key`
/// (the split carry's deterministic piece order).
pub fn face_piece_key_at(body: &Body, index: usize) -> Result<[i64; 3], crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    face_piece_key_on(&brep, index)
}

/// The brep-taking form (the backend arm's entry).
pub(crate) fn face_piece_key_on(
    brep: &solidcore::Brep,
    index: usize,
) -> Result<[i64; 3], crate::GeometryError> {
    use solidcore::query::api_queries as sc_query;
    let k = kernel();
    let fid = face_id_at(brep, index).map_err(crate::GeometryError::Invalid)?;
    let loops = sc_query::face_get_boundary_loops(brep, fid)
        .map_err(|e| crate::GeometryError::Failed(format!("face piece key: {e}")))?;
    let mut acc = glam::DVec3::ZERO;
    let mut n = 0usize;
    for e in loops.edges {
        let Ok((curve, _range)) = sc_query::edge_curve_copy(&k, brep, e) else {
            continue;
        };
        let Ok(ends) = curve.ends(&k) else {
            continue;
        };
        let (s, t) = (ends.start, ends.end);
        acc += glam::DVec3::new(s.x, s.y, s.z);
        acc += glam::DVec3::new(t.x, t.y, t.z);
        n += 2;
    }
    if n == 0 {
        return Ok([i64::MAX; 3]);
    }
    let avg = acc / n as f64;
    Ok([
        (avg.x * 1.0e4).round() as i64,
        (avg.y * 1.0e4).round() as i64,
        (avg.z * 1.0e4).round() as i64,
    ])
}

/// The solidcore face's boundary LINE edges as world segments (the OCCT
/// `Occurrences::face_line_segments` read form: line edges only, the
/// other curve kinds skipped — the rib section is polyhedral). The
/// endpoints come off each curve's own ends (the same walk the piece key
/// runs).
pub fn face_line_segments_at(
    body: &Body,
    index: usize,
) -> Result<Vec<[(f64, f64, f64); 2]>, crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    face_line_segments_on(&brep, index)
}

/// The brep-taking form (the backend arm's entry — the locked payload is
/// already in hand).
pub(crate) fn face_line_segments_on(
    brep: &solidcore::Brep,
    index: usize,
) -> Result<Vec<[(f64, f64, f64); 2]>, crate::GeometryError> {
    use solidcore::query::api_queries as sc_query;
    let k = kernel();
    let fid = face_id_at(brep, index).map_err(crate::GeometryError::Invalid)?;
    let loops = sc_query::face_get_boundary_loops(brep, fid)
        .map_err(|e| crate::GeometryError::Failed(format!("face line segments: {e}")))?;
    let mut out = Vec::new();
    for e in loops.edges {
        let Ok((curve, _range)) = sc_query::edge_curve_copy(&k, brep, e) else {
            continue;
        };
        if !matches!(curve.kind(), solidcore::curve::curve::CurveKind::Line(_)) {
            continue;
        }
        let Ok(ends) = curve.ends(&k) else {
            continue;
        };
        let (s, t) = (ends.start, ends.end);
        out.push([(s.x, s.y, s.z), (t.x, t.y, t.z)]);
    }
    Ok(out)
}

/// The solidcore body's boundary edges as world polylines, one entry per
/// readable edge, each sampled at `samples_per_edge` uniform parameters of
/// the edge's own interval (`Curve::evaluate_point`; the DXF flat
/// projection's read form — the OCCT arm samples each wire edge at the
/// same uniform arithmetic). The read skips: an edge whose curve read or
/// evaluation fails (the `face_piece_key_at` walk's skip form), a
/// degenerate interval answering its two ends instead (the OCCT arm's
/// vertex-endpoint branch), and a face whose boundary loops the crate
/// reports missing (`FaceWithoutLoops` — a closed face has no boundary
/// edges to project). Face grouping is dropped: the DXF LINE entities
/// carry no face identity.
/// The solidcore body's boundary edges as the DXF v2 flat-projection
/// curve forms (the OCCT twin is `crate::dxf::occt_wire_boundary_edge_curves`):
/// a line answers its projected endpoints; an ellipse answers the native
/// ARC/CIRCLE when its plane is parallel to XY (the angles from the
/// ellipse's own x axis, degrees CCW from +X; a closed circle answers the
/// CIRCLE form); every other curve kind answers its sampled polyline (the
/// v1 form). The read skips the same faces/edges as
/// [`boundary_edge_polylines`].
pub fn boundary_edge_curves_at(
    body: &Body,
    samples_per_edge: usize,
) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>, crate::GeometryError> {
    use solidcore::curve::curve::CurveKind;
    use solidcore::query::api_queries as sc_query;
    let n = samples_per_edge.max(1);
    let brep = crate::repr::lock_solidcore(body);
    let k = kernel();
    let faces = faces_or_empty(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("boundary curves: {e}")))?;
    let mut out = Vec::new();
    for fid in faces {
        let Ok(loops) = sc_query::face_get_boundary_loops(&brep, fid) else {
            continue;
        };
        for e in loops.edges {
            let Ok((curve, interval)) = sc_query::edge_curve_copy(&k, &brep, e) else {
                continue;
            };
            match curve.kind() {
                CurveKind::Line(_) => {
                    let Ok(ends) = curve.ends(&k) else {
                        continue;
                    };
                    out.push(crate::dxf::BoundaryEdgeCurve::Line {
                        p0: [ends.start.x, ends.start.y],
                        p1: [ends.end.x, ends.end.y],
                    });
                }
                CurveKind::Ellipse(el) => {
                    let pos = &el.position;
                    let nz = pos.z_axis().z;
                    let round = (el.radius_x - el.radius_y).abs() < 1.0e-9;
                    if nz.abs() > crate::dxf::Z_PARALLEL && round {
                        let c = pos.origin();
                        // The crate's ellipse parameter is the arc length
                        // (the rim edge's interval spans 2*pi*r), so the
                        // ARC's angles come off the evaluated points: the
                        // three points reconstruct the CCW arc whatever
                        // the parameterization's sense.
                        let (Ok(p0), Ok(pm), Ok(p1)) = (
                            curve.evaluate_point(&k, interval.min()),
                            curve.evaluate_point(&k, (interval.min() + interval.max()) * 0.5),
                            curve.evaluate_point(&k, interval.max()),
                        ) else {
                            out.push(sampled_solidcore_edge(
                                &k,
                                &curve,
                                interval.min(),
                                interval.max(),
                                n,
                            ));
                            continue;
                        };
                        if p0.distance(p1) < 1.0e-9 {
                            // The closed circle answers the CIRCLE form.
                            out.push(crate::dxf::BoundaryEdgeCurve::Circle {
                                center: [c.x, c.y],
                                radius: el.radius_x,
                            });
                        } else {
                            let ang = |p: solidcore::math::Point3| (p.y - c.y).atan2(p.x - c.x);
                            let (a0, am, a1) = (ang(p0), ang(pm), ang(p1));
                            let ccw =
                                |from: f64, to: f64| (to - from).rem_euclid(std::f64::consts::TAU);
                            let sweep = ccw(a0, am) + ccw(am, a1);
                            out.push(crate::dxf::BoundaryEdgeCurve::Arc {
                                center: [c.x, c.y],
                                radius: el.radius_x,
                                start_deg: a0.to_degrees().rem_euclid(360.0),
                                end_deg: (a0.to_degrees() + sweep.to_degrees()).rem_euclid(360.0),
                            });
                        }
                    } else {
                        out.push(sampled_solidcore_edge(&k, &curve, interval.min(), interval.max(), n));
                    }
                }
                _ => out.push(sampled_solidcore_edge(
                    &k,
                    &curve,
                    interval.min(),
                    interval.max(),
                    n,
                )),
            }
        }
    }
    Ok(out)
}

/// The per-edge sampled polyline for the v2 read's fallback (the v1
/// per-edge form: `n` segments over the edge's own interval).
fn sampled_solidcore_edge(
    k: &solidcore::Kernel,
    curve: &solidcore::curve::curve::Curve,
    t0: f64,
    t1: f64,
    n: usize,
) -> crate::dxf::BoundaryEdgeCurve {
    let mut points = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let frac = i as f64 / n as f64;
        let Ok(p) = curve.evaluate_point(k, t0 + (t1 - t0) * frac) else {
            break;
        };
        points.push([p.x, p.y]);
    }
    if points.len() <= n {
        // The edge's own evaluation failed mid-run: the read is atomic
        // per edge, the caller's skip form.
        points.clear();
    }
    crate::dxf::BoundaryEdgeCurve::Sampled { points }
}

pub fn boundary_edge_polylines(
    body: &Body,
    samples_per_edge: usize,
) -> Result<Vec<Vec<glam::DVec3>>, crate::GeometryError> {
    use solidcore::query::api_queries as sc_query;
    let n = samples_per_edge.max(1);
    let brep = crate::repr::lock_solidcore(body);
    let k = kernel();
    let faces = faces_or_empty(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("boundary polylines: {e}")))?;
    let mut out = Vec::new();
    for fid in faces {
        // The face's boundary loops; the crate reports a closed face (no
        // loops) as SM_ERR — nothing to project, the read moves on.
        let Ok(loops) = sc_query::face_get_boundary_loops(&brep, fid) else {
            continue;
        };
        for e in loops.edges {
            let Ok((curve, interval)) = sc_query::edge_curve_copy(&k, &brep, e) else {
                continue;
            };
            let (t0, t1) = (interval.min(), interval.max());
            let mut pts: Vec<glam::DVec3> = Vec::with_capacity(n + 1);
            if (t1 - t0).abs() > 1e-12 {
                for i in 0..=n {
                    let frac = i as f64 / n as f64;
                    let Ok(p) = curve.evaluate_point(&k, t0 + (t1 - t0) * frac) else {
                        break;
                    };
                    pts.push(glam::DVec3::new(p.x, p.y, p.z));
                }
                if pts.len() <= n {
                    // The edge's own evaluation failed mid-run: the read
                    // is atomic per edge, the OCCT arm's curve-read form.
                    continue;
                }
            } else {
                // The degenerate interval answers its two ends (the OCCT
                // arm's vertex-endpoint branch).
                let Ok(ends) = curve.ends(&k) else {
                    continue;
                };
                pts.push(glam::DVec3::new(ends.start.x, ends.start.y, ends.start.z));
                pts.push(glam::DVec3::new(ends.end.x, ends.end.y, ends.end.z));
            }
            out.push(pts);
        }
    }
    Ok(out)
}

/// The per-face draft (`ops::offset::draft` — the face-replacement
/// machinery: the selected faces tilt by `angle` radians about their
/// intersections with the neutral plane, pulled along `pull`): the body
/// clones as a standing copy, the clone rides the ops feeding chain
/// (`Body::from_kernel` → `own_order` → the in-place draft →
/// `to_record`), and the produced record rebuilds the kernel Brep
/// through `solidcore_convert::brep::to_kernel_body` (the checked form).
/// The face indices are the arena ordinals (`get_faces` order), resolved
/// to record ordinals through the order's own inverse map. The live body
/// never moves. The crate's typed refusals (`DraftConeCloses`,
/// `DraftNeutralPlanePastApex`, `DraftClosesWall`, `DraftCutsThrough`,
/// `Unsupported` naming the undraftable face) surface verbatim.
pub fn draft_faces_on(
    body: &Body,
    face_indices: &[usize],
    neutral_origin: [f64; 3],
    neutral_normal: [f64; 3],
    pull: [f64; 3],
    angle: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    // A standing clone: the draft edits the copy in place, the live body
    // stays (the remove-faces door's own form). The clone moves into the
    // ops body, which owns the in-place draft.
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep
            .clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("draft: clone: {e}")))?
    };
    // The doc ordinals resolve against the ORIGINAL brep (the clone
    // carries the same ids), then map onto the record order.
    let face_ids: Vec<_> = {
        let brep = crate::repr::lock_solidcore(body);
        face_indices
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<std::result::Result<Vec<_>, _>>()?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_of = order.record_faces();
    let mut ops_faces = Vec::with_capacity(face_ids.len());
    for (doc, fid) in face_indices.iter().zip(&face_ids) {
        let ord = record_of.get(fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "draft: face occurrence {doc} is outside the body's record order"
            ))
        })?;
        ops_faces.push(ord as usize);
    }
    solidcore_ops::offset::draft(
        &ops_body,
        &order,
        &ops_faces,
        neutral_origin,
        neutral_normal,
        pull,
        angle,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("draft: {e}")))?;
    // The drafted body answers its own record; the checked rebuild turns
    // it back into a kernel Brep.
    let (record, _order2) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("draft: record: {e}")))?;
    let mut k = kernel();
    let drafted = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("draft: rebuild: {e}")))?;
    Ok(from_brep(drafted))
}

/// The solidcore face move (`ops::offset::offset_faces`): the selected
/// arena faces move `distance` along their outward normals (negative:
/// inward), the faces around them extended or trimmed to meet, tangent
/// blends following. The standing clone carries the in-place move and the
/// checked record rebuild returns the moved body; the live body never
/// moves. The crate takes one distance for the whole selection.
pub fn move_faces_on(
    body: &Body,
    face_indices: &[usize],
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    if !distance.is_finite() || distance == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "move_faces: distance must be finite and non-zero".into(),
        ));
    }
    if face_indices.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "move_faces: no faces requested".into(),
        ));
    }
    let mut seen = std::collections::HashSet::new();
    for &i in face_indices {
        if !seen.insert(i) {
            return Err(crate::GeometryError::Invalid(format!(
                "move_faces: face occurrence {i} is repeated"
            )));
        }
        if face_plane_normal_at(body, i)?.is_none() {
            return Err(crate::GeometryError::Invalid(format!(
                "move_faces: face occurrence {i} is not planar"
            )));
        }
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("move_faces: clone: {e}")))?
    };
    // The doc ordinals resolve against the ORIGINAL brep (the clone
    // carries the same ids), then map onto the record order.
    let face_ids: Vec<_> = {
        let brep = crate::repr::lock_solidcore(body);
        face_indices
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<std::result::Result<Vec<_>, _>>()?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_of = order.record_faces();
    let mut ops_faces = Vec::with_capacity(face_ids.len());
    for (doc, fid) in face_indices.iter().zip(&face_ids) {
        let ord = record_of.get(fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "move_faces: face occurrence {doc} is outside the body's record order"
            ))
        })?;
        ops_faces.push(ord as usize);
    }
    solidcore_ops::offset::offset_faces(&ops_body, &order, &ops_faces, distance)
        .map_err(|e| crate::GeometryError::Failed(format!("move_faces: {e}")))?;
    let (record, _order2) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("move_faces: record: {e}")))?;
    let mut k = kernel();
    let moved = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("move_faces: rebuild: {e}")))?;
    Ok(from_brep(moved))
}

/// The solidcore face transform (`ops::offset::transform_face`): the
/// selected arena face's supporting surface is rotated about `axis` through
/// `origin` by `angle` radians and then translated by `translation`; the
/// remaining faces keep their supports and extend or trim to meet it. An
/// invariant support answers an unchanged deep clone (the crate's
/// `Ok(false)` no-op form). The standing clone carries the edit and the
/// checked record rebuild returns the moved body; the live body never moves.
pub fn transform_face_on(
    body: &Body,
    face_index: usize,
    translation: [f64; 3],
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    angle: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    if !translation.iter().all(|v| v.is_finite())
        || !axis_origin.iter().all(|v| v.is_finite())
        || !axis_dir.iter().all(|v| v.is_finite())
        || !angle.is_finite()
    {
        return Err(crate::GeometryError::Invalid(
            "transform_face: motion values must be finite".into(),
        ));
    }
    if translation == [0.0, 0.0, 0.0] && angle == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "transform_face: no motion requested".into(),
        ));
    }
    if angle != 0.0 && axis_dir.iter().map(|v| v * v).sum::<f64>() < 1e-24 {
        return Err(crate::GeometryError::Invalid(
            "transform_face: rotation axis must be non-zero".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("transform_face: clone: {e}")))?
    };
    // The doc ordinal resolves against the ORIGINAL brep (the clone
    // carries the same ids), then maps onto the record order.
    let face_id = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_of = order.record_faces();
    let ops_face = record_of.get(&face_id).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "transform_face: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let changed = solidcore_ops::offset::transform_face(
        &ops_body,
        &order,
        ops_face,
        translation,
        axis_origin,
        axis_dir,
        angle,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("transform_face: {e}")))?;
    if !changed {
        return Ok(body.deep_clone());
    }
    let (record, _order2) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("transform_face: record: {e}")))?;
    let mut k = kernel();
    let moved = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("transform_face: rebuild: {e}")))?;
    Ok(from_brep(moved))
}

/// Split a solid in two by a plane through `origin` with `normal`
/// (the solidcore `ops::split::split_body` lane). The answer is
/// `Some((behind, front))`: the part behind the surface (its normal points
/// away, i.e. the negative side) and the part in front (positive side).
/// `None` when the tool does not cut the body into two sides.
pub(crate) fn split_body_by_plane_on(
    body: &Body,
    origin: glam::DVec3,
    normal: glam::DVec3,
) -> Result<Option<(Body, Body)>, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        crate::GeometryError::Invalid("split_body: the body has no geometry".into())
    })?;
    let n = normal.normalize();
    let helper = if n.x.abs() < 0.9 {
        glam::DVec3::X
    } else {
        glam::DVec3::Y
    };
    let u = n.cross(helper).normalize();
    let v = n.cross(u).normalize();
    let mut umin = f64::INFINITY;
    let mut umax = f64::NEG_INFINITY;
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for k in 0..8 {
        let corner = glam::DVec3::new(
            if k & 1 == 0 { mn.x } else { mx.x },
            if k & 2 == 0 { mn.y } else { mx.y },
            if k & 4 == 0 { mn.z } else { mx.z },
        );
        let rel = corner - origin;
        let uu = rel.dot(u);
        let vv = rel.dot(v);
        umin = umin.min(uu);
        umax = umax.max(uu);
        vmin = vmin.min(vv);
        vmax = vmax.max(vv);
    }
    let margin = ((mx - mn).length() * 0.1).max(1.0);
    let domain = [
        [umin - margin, umax + margin],
        [vmin - margin, vmax + margin],
    ];
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split_body: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let tool = solidcore_ops::split::Tool {
        surface: solidcore_record::brep::Surface::Plane {
            origin: [origin.x, origin.y, origin.z],
            u_axis: [u.x, u.y, u.z],
            v_axis: [v.x, v.y, v.z],
        },
        domain,
    };
    let split = solidcore_ops::split::split_body(&ops_body, &tool)
        .map_err(|e| crate::GeometryError::Failed(format!("split_body: {e}")))?;
    let Some((back, front)) = split else {
        return Ok(None);
    };
    let convert = |b: &solidcore_ops::body::Body| -> Result<Body, crate::GeometryError> {
        let (record, _order) = b
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("split_body: record: {e}")))?;
        let mut k = kernel();
        let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
            .map_err(|e| crate::GeometryError::Failed(format!("split_body: rebuild: {e}")))?;
        Ok(from_brep(rebuilt))
    };
    Ok(Some((convert(&back)?, convert(&front)?)))
}

/// Split a solidcore sheet by another sheet (`solidcore_ops::trim::split_sheet`):
/// one body per connected region, each a sheet in the original's backend.
pub(crate) fn split_sheet_on(
    body: &Body,
    cutter: &Body,
) -> Result<Vec<Body>, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let cut = {
        let brep = crate::repr::lock_solidcore(cutter);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let ops_cut = solidcore_ops::body::Body::from_kernel(cut);
    let regions = solidcore_ops::trim::split_sheet(&ops_body, &ops_cut).map_err(|e| match e {
        solidcore_ops::Error::CurveDoesNotCut => crate::GeometryError::Invalid(
            "trim_surface: the plane does not cut the sheet into two sides".into(),
        ),
        solidcore_ops::Error::Argument => {
            crate::GeometryError::Invalid("trim_surface: expected sheet operands".into())
        }
        other => crate::GeometryError::Failed(format!("trim_surface: {other}")),
    })?;
    let mut out = Vec::with_capacity(regions.len());
    for region in &regions {
        let (record, _order) = region
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("trim_surface: record: {e}")))?;
        let mut k = kernel();
        let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
            .map_err(|e| crate::GeometryError::Failed(format!("trim_surface: rebuild: {e}")))?;
        out.push(from_brep(rebuilt));
    }
    Ok(out)
}

/// Fillet two SolidCore sheets that meet along a shared edge
/// (`solidcore_ops::blend_surface::fillet_sheets`): returns the fillet sheet
/// and, when `trim` is true, the two sheets cut back along the contact curves.
#[allow(clippy::too_many_arguments)]
pub fn fillet_sheets_on(
    a: &Body,
    b: &Body,
    section: crate::SheetFilletSection,
    trim: bool,
    tolerance: f64,
    stations: usize,
    seam: crate::SeamContinuityTolerances,
) -> Result<(Body, Option<(Body, Body)>), crate::GeometryError> {
    use solidcore_ops::blend_surface::{fillet_sheets, FilletSheets, Section};
    use solidcore_ops::continuity::ContinuityTolerances;
    if !is_solidcore(a) || !is_solidcore(b) {
        return Err(crate::GeometryError::Invalid(
            "fillet sheets: both bodies must be on the SolidCore backend".into(),
        ));
    }
    let a_one = {
        let brep = crate::repr::lock_solidcore(a);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("fillet sheets: clone a: {e}")))?
    };
    let b_one = {
        let brep = crate::repr::lock_solidcore(b);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("fillet sheets: clone b: {e}")))?
    };
    let ops_a = solidcore_ops::body::Body::from_kernel(a_one);
    let ops_b = solidcore_ops::body::Body::from_kernel(b_one);
    let section = match section {
        crate::SheetFilletSection::Radius(r) => Section::Radius(r),
        crate::SheetFilletSection::Chord(c) => Section::Chord(c),
        crate::SheetFilletSection::Curvature(r) => Section::Curvature(r),
    };
    let how = FilletSheets {
        section,
        trim,
        tolerance,
        stations,
        seam: ContinuityTolerances {
            gap_mm: seam.gap_mm,
            angle_rad: seam.angle_rad,
            curvature_per_mm: seam.curvature_per_mm,
            curvature_change_per_mm2: seam.curvature_change_per_mm2,
            curvature_change_rate_per_mm3: seam.curvature_change_rate_per_mm3,
        },
    };
    let made = fillet_sheets(&ops_a, &ops_b, &how)
        .map_err(|e| crate::GeometryError::Failed(format!("fillet sheets: {e}")))?;
    let convert = |b: &solidcore_ops::body::Body| -> Result<Body, crate::GeometryError> {
        let (record, _order) = b
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("fillet sheets: record: {e}")))?;
        let mut k = kernel();
        let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
            .map_err(|e| crate::GeometryError::Failed(format!("fillet sheets: rebuild: {e}")))?;
        Ok(from_brep(out))
    };
    let fillet = convert(&made.fillet)?;
    let trimmed = match made.trimmed {
        Some((ta, tb)) => Some((convert(&ta)?, convert(&tb)?)),
        None => None,
    };
    Ok((fillet, trimmed))
}

/// Blend a one-face sheet between the edge `edge` of `a` and `other_edge` of
/// `b` (`solidcore_ops::blend_surface::blend_edges`), holding each side's
/// continuity at its seam.
#[allow(clippy::too_many_arguments)]
pub fn blend_sheet_edges_on(
    a: &Body,
    edge: usize,
    b: &Body,
    other_edge: usize,
    continuity_a: crate::BlendContinuity,
    continuity_b: crate::BlendContinuity,
    stations: usize,
    crown: [f64; 2],
    tolerance: f64,
    seam: crate::SeamContinuityTolerances,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::blend_surface::{blend_edges, BlendEdges, BlendSide};
    use solidcore_ops::continuity::ContinuityTolerances;
    use solidcore_ops::sweep::railed::Continuity;
    if !is_solidcore(a) || !is_solidcore(b) {
        return Err(crate::GeometryError::Invalid(
            "blend sheet edges: both bodies must be on the SolidCore backend".into(),
        ));
    }
    let eid_a = {
        let brep = crate::repr::lock_solidcore(a);
        edge_id_at(&brep, edge).map_err(crate::GeometryError::Invalid)?
    };
    let eid_b = {
        let brep = crate::repr::lock_solidcore(b);
        edge_id_at(&brep, other_edge).map_err(crate::GeometryError::Invalid)?
    };
    let a_one = {
        let brep = crate::repr::lock_solidcore(a);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: clone a: {e}")))?
    };
    let b_one = {
        let brep = crate::repr::lock_solidcore(b);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: clone b: {e}")))?
    };
    let ops_a = solidcore_ops::body::Body::from_kernel(a_one);
    let (_, order_a) = ops_a
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: record a: {e}")))?;
    let rec_a = order_a
        .record_edges()
        .get(&eid_a)
        .copied()
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "blend sheet edges: edge A is outside the body's record order".into(),
            )
        })? as usize;
    let ops_b = solidcore_ops::body::Body::from_kernel(b_one);
    let (_, order_b) = ops_b
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: record b: {e}")))?;
    let rec_b = order_b
        .record_edges()
        .get(&eid_b)
        .copied()
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "blend sheet edges: edge B is outside the body's record order".into(),
            )
        })? as usize;
    let cont = |c: crate::BlendContinuity| match c {
        crate::BlendContinuity::G0 => Continuity::G0,
        crate::BlendContinuity::G1 => Continuity::G1,
        crate::BlendContinuity::G2 => Continuity::G2,
        crate::BlendContinuity::G3 => Continuity::G3,
    };
    let how = BlendEdges {
        stations,
        crown,
        stitch_tolerance: tolerance,
        seam: ContinuityTolerances {
            gap_mm: seam.gap_mm,
            angle_rad: seam.angle_rad,
            curvature_per_mm: seam.curvature_per_mm,
            curvature_change_per_mm2: seam.curvature_change_per_mm2,
            curvature_change_rate_per_mm3: seam.curvature_change_rate_per_mm3,
        },
    };
    let (blend, _seams) = blend_edges(
        BlendSide {
            body: &ops_a,
            order: &order_a,
            edge: rec_a,
            continuity: cont(continuity_a),
        },
        BlendSide {
            body: &ops_b,
            order: &order_b,
            edge: rec_b,
            continuity: cont(continuity_b),
        },
        &how,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: {e}")))?;
    let (record, _order) = blend.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("blend sheet edges: result record: {e}"))
    })?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("blend sheet edges: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Fillet two SolidCore sheets that cross each other in the quadrant `sides`
/// names (`solidcore_ops::blend_surface::fillet_crossing`): returns the
/// fillet sheet and, when `trim` is true, the cut sheets.
#[allow(clippy::too_many_arguments)]
pub fn fillet_crossing_on(
    a: &Body,
    b: &Body,
    sides: [crate::SheetSide; 2],
    section: crate::SheetFilletSection,
    trim: bool,
    tolerance: f64,
    stations: usize,
    seam: crate::SeamContinuityTolerances,
) -> Result<(Body, Option<(Body, Body)>), crate::GeometryError> {
    use solidcore_ops::blend_surface::{
        fillet_crossing, FilletCrossing, FilletSheets, Section, SheetSide,
    };
    use solidcore_ops::continuity::ContinuityTolerances;
    if !is_solidcore(a) || !is_solidcore(b) {
        return Err(crate::GeometryError::Invalid(
            "fillet crossing: both bodies must be on the SolidCore backend".into(),
        ));
    }
    let a_one = {
        let brep = crate::repr::lock_solidcore(a);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("fillet crossing: clone a: {e}")))?
    };
    let b_one = {
        let brep = crate::repr::lock_solidcore(b);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("fillet crossing: clone b: {e}")))?
    };
    let ops_a = solidcore_ops::body::Body::from_kernel(a_one);
    let ops_b = solidcore_ops::body::Body::from_kernel(b_one);
    let section = match section {
        crate::SheetFilletSection::Radius(r) => Section::Radius(r),
        crate::SheetFilletSection::Chord(c) => Section::Chord(c),
        crate::SheetFilletSection::Curvature(r) => Section::Curvature(r),
    };
    let side = |s: crate::SheetSide| match s {
        crate::SheetSide::Front => SheetSide::Front,
        crate::SheetSide::Back => SheetSide::Back,
    };
    let how = FilletCrossing {
        sides: [side(sides[0]), side(sides[1])],
        fillet: FilletSheets {
            section,
            trim,
            tolerance,
            stations,
            seam: ContinuityTolerances {
                gap_mm: seam.gap_mm,
                angle_rad: seam.angle_rad,
                curvature_per_mm: seam.curvature_per_mm,
                curvature_change_per_mm2: seam.curvature_change_per_mm2,
                curvature_change_rate_per_mm3: seam.curvature_change_rate_per_mm3,
            },
        },
    };
    let made = fillet_crossing(&ops_a, &ops_b, &how)
        .map_err(|e| crate::GeometryError::Failed(format!("fillet crossing: {e}")))?;
    let convert = |b: &solidcore_ops::body::Body| -> Result<Body, crate::GeometryError> {
        let (record, _order) = b.to_record().map_err(|e| {
            crate::GeometryError::Failed(format!("fillet crossing: record: {e}"))
        })?;
        let mut k = kernel();
        let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false).map_err(|e| {
            crate::GeometryError::Failed(format!("fillet crossing: rebuild: {e}"))
        })?;
        Ok(from_brep(out))
    };
    let fillet = convert(&made.fillet)?;
    let trimmed = match made.trimmed {
        Some((ta, tb)) => Some((convert(&ta)?, convert(&tb)?)),
        None => None,
    };
    Ok((fillet, trimmed))
}

/// Trim a SolidCore sheet by another sheet (`solidcore_ops::trim::trim_sheet`):
/// the cutter splits the sheet into regions; only the regions containing one
/// of `points` survive. The result is a sheet body.
pub fn trim_sheet_by_sheet_on(
    body: &Body,
    sheet: &Body,
    points: &[[f64; 3]],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) || !is_solidcore(sheet) {
        return Err(crate::GeometryError::Invalid(
            "trim sheet by sheet: both bodies must be on the SolidCore backend".into(),
        ));
    }
    if points.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "trim sheet by sheet: no region points".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self().map_err(|e| {
            crate::GeometryError::Failed(format!("trim sheet by sheet: clone: {e}"))
        })?
    };
    let sheet_one = {
        let brep = crate::repr::lock_solidcore(sheet);
        brep.clone_standing_for_self().map_err(|e| {
            crate::GeometryError::Failed(format!("trim sheet by sheet: cutter clone: {e}"))
        })?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let ops_sheet = solidcore_ops::body::Body::from_kernel(sheet_one);
    let made = solidcore_ops::trim::trim_sheet(&ops_body, &ops_sheet, points)
        .map_err(|e| crate::GeometryError::Failed(format!("trim sheet by sheet: {e}")))?;
    let (record, _order) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("trim sheet by sheet: record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("trim sheet by sheet: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Split the chosen faces of a SolidCore solid by a one-face sheet body
/// (`solidcore_ops::split::split_faces`): the sheet's face surface/domain is
/// the tool; the result keeps the solid closed with the split faces cut.
pub fn split_faces_by_sheet_on(
    body: &Body,
    faces: &[usize],
    sheet: &Body,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::split::{split_faces, Tool};
    if !is_solidcore(body) || !is_solidcore(sheet) {
        return Err(crate::GeometryError::Invalid(
            "split face by sheet: both bodies must be on the SolidCore backend".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "split face by sheet: no faces".into(),
        ));
    }
    let fids: Vec<solidcore::FaceId> = {
        let brep = crate::repr::lock_solidcore(body);
        faces
            .iter()
            .map(|&i| face_id_at(&brep, i))
            .collect::<std::result::Result<Vec<_>, _>>()
            .map_err(crate::GeometryError::Invalid)?
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split face by sheet: clone: {e}")))?
    };
    let sheet_one = {
        let brep = crate::repr::lock_solidcore(sheet);
        brep.clone_standing_for_self().map_err(|e| {
            crate::GeometryError::Failed(format!("split face by sheet: sheet clone: {e}"))
        })?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split face by sheet: record: {e}")))?;
    let ops_sheet = solidcore_ops::body::Body::from_kernel(sheet_one);
    let (sheet_record, _sheet_order) = ops_sheet.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("split face by sheet: sheet record: {e}"))
    })?;
    let [face] = sheet_record.faces.as_slice() else {
        return Err(crate::GeometryError::Invalid(
            "split face by sheet: the sheet must carry exactly one face".into(),
        ));
    };
    let tool = Tool {
        surface: face.surface.clone(),
        domain: face.domain,
    };
    let record_faces: Vec<usize> = fids
        .iter()
        .map(|fid| {
            order
                .record_faces()
                .get(fid)
                .copied()
                .map(|i| i as usize)
                .ok_or_else(|| {
                    crate::GeometryError::Invalid(format!(
                        "split face by sheet: face occurrence is outside the body's record order"
                    ))
                })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let split = split_faces(&ops_body, &order, &record_faces, &[tool])
        .map_err(|e| crate::GeometryError::Failed(format!("split face by sheet: {e}")))?;
    let Some((made, _new_faces)) = split else {
        return Err(crate::GeometryError::Invalid(
            "split face by sheet: the tool does not cut the chosen faces".into(),
        ));
    };
    let (made_record, _made_order) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split face by sheet: result record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &made_record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("split face by sheet: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// One projected segment as a `solidcore_ops::sweep::Curve` for the face
/// trimming lane. The arc frame must be right-handed with a positive sweep;
/// a reversed sweep mirrors the axis (same point set, increasing range).
fn sweep_curve_of_segment(
    seg: &crate::ProfileSegment,
) -> Result<solidcore_ops::sweep::Curve, crate::GeometryError> {
    use solidcore_ops::sweep::Curve;
    match seg {
        crate::ProfileSegment::Line { p0, p1 } => Ok(Curve::Line {
            start: [p0.x, p0.y, p0.z],
            end: [p1.x, p1.y, p1.z],
        }),
        crate::ProfileSegment::Arc {
            center,
            normal,
            x_dir,
            radius,
            t0,
            t1,
            ..
        } => {
            let axis = normal.normalize_or_zero();
            let reference = x_dir.normalize_or_zero();
            if axis.length_squared() < 0.5 || reference.length_squared() < 0.5 {
                return Err(crate::GeometryError::Invalid(
                    "imprint: an arc has a degenerate frame".into(),
                ));
            }
            if axis.dot(reference).abs() > 1e-6 {
                return Err(crate::GeometryError::Invalid(
                    "imprint: an arc frame is not orthogonal".into(),
                ));
            }
            if !radius.is_finite() || *radius <= 0.0 || !t0.is_finite() || !t1.is_finite() {
                return Err(crate::GeometryError::Invalid(
                    "imprint: an arc has a non-finite radius or angle".into(),
                ));
            }
            let (axis, start, end) = if t1 > t0 {
                (axis, *t0, *t1)
            } else if t0 > t1 {
                (-axis, -*t0, -*t1)
            } else {
                return Err(crate::GeometryError::Invalid(
                    "imprint: an arc sweeps zero angle".into(),
                ));
            };
            let sweep = end - start;
            if sweep > std::f64::consts::TAU + 1e-6 {
                return Err(crate::GeometryError::Invalid(
                    "imprint: an arc sweeps more than a full turn".into(),
                ));
            }
            Ok(Curve::Arc {
                center: [center.x, center.y, center.z],
                axis: [axis.x, axis.y, axis.z],
                reference: [reference.x, reference.y, reference.z],
                radius: *radius,
                start,
                end,
            })
        }
        crate::ProfileSegment::Spline { curve } => {
            if curve.is_periodic {
                return Err(crate::GeometryError::Invalid(
                    "imprint: periodic spline curves are not supported on the solidcore backend"
                        .into(),
                ));
            }
            let n = curve.control_points.len();
            if curve.degree == 0 || n <= curve.degree {
                return Err(crate::GeometryError::Invalid(
                    "imprint: a spline has an invalid degree or control polygon".into(),
                ));
            }
            let weights = if curve.weights.is_empty() {
                vec![1.0; n]
            } else {
                curve.weights.clone()
            };
            if weights.len() != n || weights.iter().any(|w| !w.is_finite() || *w <= 0.0) {
                return Err(crate::GeometryError::Invalid(
                    "imprint: a spline has invalid weights".into(),
                ));
            }
            let points = curve
                .control_points
                .iter()
                .zip(&weights)
                .map(|(p, &w)| [p.x, p.y, p.z, w])
                .collect();
            Ok(Curve::Nurbs {
                degree: curve.degree,
                points,
                knots: curve.knots.clone(),
            })
        }
    }
}

/// Imprint projected curves onto one face of a solidcore body
/// (`solidcore_ops::trim::split_face_by_curves`): the face splits along the
/// curves while the body stays closed and its volume/area is unchanged.
pub(crate) fn imprint_segments_on_face_on(
    body: &Body,
    face_index: usize,
    segments: &[crate::ProfileSegment],
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let face_id = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_face = order
        .record_faces()
        .get(&face_id)
        .copied()
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "imprint: the face is outside the body's record order".into(),
            )
        })? as usize;
    let curves: Vec<solidcore_ops::sweep::Curve> = segments
        .iter()
        .map(sweep_curve_of_segment)
        .collect::<Result<Vec<_>, _>>()?;
    let (cut, _regions) =
        solidcore_ops::trim::split_face_by_curves(&ops_body, &order, record_face, &curves, tolerance)
            .map_err(|e| match e {
                solidcore_ops::Error::CurveDoesNotCut => crate::GeometryError::Invalid(
                    "imprint: the projected curves do not cut the face".into(),
                ),
                solidcore_ops::Error::Argument => crate::GeometryError::Invalid(
                    "imprint: the face or curves are not valid for cutting".into(),
                ),
                other => crate::GeometryError::Failed(format!("imprint: {other}")),
            })?;
    let (record, _order2) = cut
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("imprint: record: {e}")))?;
    let mut k = kernel();
    let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("imprint: rebuild: {e}")))?;
    Ok(from_brep(rebuilt))
}

/// Split the selected faces of a solid by a plane through `origin` with
/// `normal` (the solidcore `ops::split::split_faces` lane). The body keeps
/// its volume; the selected faces gain the plane's intersection curves.
/// `None` when no selected face is split.
pub(crate) fn split_faces_by_plane_on(
    body: &Body,
    face_indices: &[usize],
    origin: glam::DVec3,
    normal: glam::DVec3,
) -> Result<Option<Body>, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        crate::GeometryError::Invalid("split_face: the body has no geometry".into())
    })?;
    let n = normal.normalize();
    let helper = if n.x.abs() < 0.9 {
        glam::DVec3::X
    } else {
        glam::DVec3::Y
    };
    let u = n.cross(helper).normalize();
    let v = n.cross(u).normalize();
    let mut umin = f64::INFINITY;
    let mut umax = f64::NEG_INFINITY;
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for k in 0..8 {
        let corner = glam::DVec3::new(
            if k & 1 == 0 { mn.x } else { mx.x },
            if k & 2 == 0 { mn.y } else { mx.y },
            if k & 4 == 0 { mn.z } else { mx.z },
        );
        let rel = corner - origin;
        let uu = rel.dot(u);
        let vv = rel.dot(v);
        umin = umin.min(uu);
        umax = umax.max(uu);
        vmin = vmin.min(vv);
        vmax = vmax.max(vv);
    }
    let margin = ((mx - mn).length() * 0.1).max(1.0);
    let domain = [
        [umin - margin, umax + margin],
        [vmin - margin, vmax + margin],
    ];
    let face_ids: Vec<solidcore::FaceId> = {
        let brep = crate::repr::lock_solidcore(body);
        face_indices
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split_face: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_of = order.record_faces();
    let mut ops_faces = Vec::with_capacity(face_ids.len());
    for (doc, fid) in face_indices.iter().zip(&face_ids) {
        let ord = record_of.get(fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "split_face: face occurrence {doc} is outside the body's record order"
            ))
        })?;
        ops_faces.push(ord as usize);
    }
    let tool = solidcore_ops::split::Tool {
        surface: solidcore_record::brep::Surface::Plane {
            origin: [origin.x, origin.y, origin.z],
            u_axis: [u.x, u.y, u.z],
            v_axis: [v.x, v.y, v.z],
        },
        domain,
    };
    let split = solidcore_ops::split::split_faces(&ops_body, &order, &ops_faces, &[tool])
        .map_err(|e| crate::GeometryError::Failed(format!("split_face: {e}")))?;
    let Some((split_body, _made)) = split else {
        return Ok(None);
    };
    let (record, _order) = split_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split_face: record: {e}")))?;
    let mut k = kernel();
    let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("split_face: rebuild: {e}")))?;
    Ok(Some(from_brep(rebuilt)))
}

/// Build the corner-cut tool solid: the triangle `points` (on the three
/// edges at their cut distances) lofts to the removed vertex `apex`
/// (`solidcore_ops::sweep::loft_to_point`, the crate's pyramid/cone
/// builder). The triangle wire is oriented so the apex sits off its plane.
pub(crate) fn loft_triangle_to_apex_on(
    points: [glam::DVec3; 3],
    apex: glam::DVec3,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let line = |a: glam::DVec3, b: glam::DVec3| solidcore_ops::sweep::Curve::Line {
        start: [a.x, a.y, a.z],
        end: [b.x, b.y, b.z],
    };
    let section = [
        line(points[0], points[1]),
        line(points[1], points[2]),
        line(points[2], points[0]),
    ];
    let tool = solidcore_ops::sweep::loft_to_point(&section, [apex.x, apex.y, apex.z])
        .map_err(|e| crate::GeometryError::Failed(format!("chamfer_vertex: tool: {e}")))?;
    let (record, _order) = tool
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("chamfer_vertex: record: {e}")))?;
    let mut k = kernel();
    let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("chamfer_vertex: rebuild: {e}")))?;
    Ok(from_brep(rebuilt))
}

/// Raise one planar face into a dome cap (`solidcore_ops::dome::dome`):
/// the selected face goes away and the sewn cap takes its place. The
/// selected occurrence ordinal maps onto the record face through the
/// body's own order; the crate's typed refusals surface as `Invalid`.
pub(crate) fn dome_face_on(
    body: &Body,
    face_index: usize,
    height: f64,
    shape: solidcore_ops::dome::DomeShape,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    let face_id = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("dome: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let record_of = order.record_faces();
    let ops_face = record_of.get(&face_id).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "dome: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let domed = solidcore_ops::dome::dome(&ops_body, &order, ops_face, height, shape, false)
        .map_err(|e| match e {
            solidcore_ops::Error::Dome(refusal) => {
                crate::GeometryError::Invalid(format!("dome: {refusal}"))
            }
            other => crate::GeometryError::Failed(format!("dome: {other}")),
        })?;
    let (record, _order) = domed
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("dome: record: {e}")))?;
    let mut k = kernel();
    let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("dome: rebuild: {e}")))?;
    Ok(from_brep(rebuilt))
}

/// The solidcore face removal (`p5::remove_faces` semantics): the body
/// clones as a standing copy, the requested faces delete, their
/// now-wire edges and shell vertices follow. NO neighbour healing — the
/// shell stays open where faces went away, the documented fork from the
/// OCCT RemoveFeatures' gap-fill contract (the caller annotates it; this
/// door answers the crate's true form).
pub fn remove_faces_on(
    body: &Body,
    indices: &[usize],
) -> Result<Body, crate::GeometryError> {
    let brep = crate::repr::lock_solidcore(body);
    let mut one = brep
        .clone_standing_for_self()
        .map_err(|e| crate::GeometryError::Failed(format!("remove-faces: {e}")))?;
    let mut ids = Vec::with_capacity(indices.len());
    for &i in indices {
        ids.push(face_id_at(&brep, i).map_err(crate::GeometryError::Invalid)?);
    }
    one.set_editing_enabled(true);
    let mut k = kernel();
    solidcore::topology::brep::p5::remove_faces(&mut k, &mut one, true, &ids)
        .map_err(|e| crate::GeometryError::Failed(format!("remove-faces: {e}")))?;
    Ok(from_brep(one))
}

/// The solid/shell swept from `profile` along the planar `spine` polyline
/// (`sweep::api_brep::create_sweep_along_planar_path` — the profile and
/// the path both planar, the sketch-driven sweep's own contract). The
/// profile stays where authored (`move_profile = false`, the OCCT
/// MakePipeShell add-form's `moveTo = false` mirror); `cap_ends` selects
/// the capped solid over the open shell (the surface sweep).
pub fn sweep_along_path_solid(
    profile: &[crate::ProfileSegment],
    spine: &[crate::ProfileSegment],
    cap_ends: bool,
) -> Result<Body, crate::GeometryError> {
    use solidcore::sweep::api_brep::create_sweep_along_planar_path;
    if spine.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "sweep: a spine needs at least one segment".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let path = profile_curves(&k, spine)?;
    let p_slices: Vec<&solidcore::curve::curve::Curve> = curves.iter().collect();
    let sp_slices: Vec<&solidcore::curve::curve::Curve> = path.iter().collect();
    let brep = create_sweep_along_planar_path(&mut k, &p_slices, &sp_slices, false, if cap_ends { 3 } else { 0 })
        .map_err(|e| crate::GeometryError::Failed(format!("sweep: {e}")))?;
    Ok(from_brep(brep))
}

/// The helical (screw) sweep of a closed `profile` about the axis through
/// `origin` along `axis`: `turns` turns rising `pitch` each — solidcore's
/// own `sweep::screw::screw_sweep` (the construction SolidCraft's screw
/// sweep uses for a thread's groove and a coil). The profile is authored in
/// a meridian half-plane (for the +Z axis, e.g. a circle of radius `r`
/// centred at `(R, 0, 0)`); the result is a capped solid.
pub fn screw_sweep_solid(
    profile: &[crate::ProfileSegment],
    origin: glam::DVec3,
    axis: glam::DVec3,
    pitch: f64,
    turns: f64,
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore::sweep::screw::screw_sweep;
    if profile.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "screw sweep: the profile has no segment".into(),
        ));
    }
    if !(pitch.is_finite() && pitch > 0.0) {
        return Err(crate::GeometryError::Invalid(format!(
            "screw sweep: pitch must be positive, got {pitch}"
        )));
    }
    if !(turns.is_finite() && turns > 0.0) {
        return Err(crate::GeometryError::Invalid(format!(
            "screw sweep: turns must be positive, got {turns}"
        )));
    }
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(crate::GeometryError::Invalid(format!(
            "screw sweep: tolerance must be positive, got {tolerance}"
        )));
    }
    if !origin.is_finite() || !axis.is_finite() || axis.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "screw sweep: the axis needs a finite origin and a non-zero direction".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let brep = screw_sweep(
        &mut k,
        &curves,
        Point3::new(origin.x, origin.y, origin.z),
        solidcore::math::Vec3::new(axis.x, axis.y, axis.z),
        pitch,
        turns,
        tolerance,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("screw sweep: {e}")))?;
    Ok(from_brep(brep))
}

/// The solid (or open shell when `cap_ends` is false) swept from a closed
/// `profile` along an arbitrary 3D polyline `spine_points` — solidcore's own
/// `sweep::api_brep::create_curve_sweep` over a composite path curve built
/// from the segments. The profile stays where authored
/// (`profile_at_path_start`).
pub fn sweep_curve_3d_solid(
    profile: &[crate::ProfileSegment],
    spine_points: &[glam::DVec3],
    cap_ends: bool,
) -> Result<Body, crate::GeometryError> {
    use solidcore::curve::composite_curve::CompositeCurve;
    use solidcore::curve::curve::Curve;
    use solidcore::nurbs::b_spline_curve::p1::BSplineCurve;
    use solidcore::primitive::primitive_creation::SweepOptions;
    use solidcore::sweep::api_brep::create_curve_sweep;
    if profile.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "curve sweep: the profile has no segment".into(),
        ));
    }
    if spine_points.len() < 2 {
        return Err(crate::GeometryError::Invalid(
            "curve sweep: the path needs at least two points".into(),
        ));
    }
    if spine_points.iter().any(|p| !p.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "curve sweep: the path points must be finite".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    // The path: a single line for two points, a composite of the segments
    // otherwise.
    let path = if spine_points.len() == 2 {
        let line = BSplineCurve::create_line_segment(
            3,
            Point3::new(spine_points[0].x, spine_points[0].y, spine_points[0].z),
            Point3::new(spine_points[1].x, spine_points[1].y, spine_points[1].z),
        )
        .map_err(|e| crate::GeometryError::Failed(format!("curve sweep path: {e}")))?;
        Curve::from(line)
    } else {
        let mut lines = Vec::with_capacity(spine_points.len() - 1);
        for w in spine_points.windows(2) {
            if (w[1] - w[0]).length() < 1.0e-9 {
                continue;
            }
            let line = BSplineCurve::create_line_segment(
                3,
                Point3::new(w[0].x, w[0].y, w[0].z),
                Point3::new(w[1].x, w[1].y, w[1].z),
            )
            .map_err(|e| crate::GeometryError::Failed(format!("curve sweep path: {e}")))?;
            lines.push(Curve::from(line));
        }
        if lines.is_empty() {
            return Err(crate::GeometryError::Invalid(
                "curve sweep: the path has no non-degenerate segment".into(),
            ));
        }
        // The path is interpolated as ONE smooth B-spline through the points
        // (a composite of line segments fails the kernel's sweep scaling).
        let pts: Vec<Point3> = spine_points
            .iter()
            .map(|p| Point3::new(p.x, p.y, p.z))
            .collect();
        let degree = 3.min(pts.len() - 1);
        let bspline = BSplineCurve::interpolate_points(
            &pts,
            None,
            degree,
            None,
            None,
            false,
            solidcore::nurbs::crv_fit::p1::ParamMethod::ChordLength,
        )
        .map_err(|e| crate::GeometryError::Failed(format!("curve sweep path: {e}")))?;
        Curve::from(bspline)
    };
    let profile_slices: Vec<Option<&Curve>> = curves.iter().map(Some).collect();
    let options = SweepOptions {
        cap_ends,
        profile_at_path_start: true,
        orient_profile_perpendicular_to_path: true,
        ..SweepOptions::default()
    };
    let swept = create_curve_sweep(&mut k, &profile_slices, Some(&path), None, None, Some(&options))
        .map_err(|e| crate::GeometryError::Failed(format!("curve sweep: {e}")))?;
    Ok(from_brep(swept.brep))
}

/// The guided sweep: `profile` (a closed polyline in the plane whose
/// normal is `profile_normal`) along the `spine` polyline, steered by the
/// auxiliary-spine `guide` polyline — the crate's controlled sweep
/// (`sweep::controlled::sweep_controlled`, the SolidCraft rail-law
/// station sweep): the station plane square to the path meets the rail
/// once; with one rail the profile turns about the path to follow the
/// line from the path to the rail and is scaled by its distance against
/// the start's (`RailFit::Scale`). The profile stays where authored
/// (station 0 is the identity, the OCCT add-form's `moveTo = false`
/// mirror). Solid only: the crate's controlled sweep caps both ends
/// (`create_skin_primitive_with_sources(..., cap_ends = true)` +
/// `Expect::SOLID`) — the open-shell guided sweep has no crate
/// counterpart. A cornered spine and a rail that does not meet each
/// station plane exactly once are the crate's structured refusals.
pub fn sweep_guided_solid(
    profile: &[crate::ProfileSegment],
    profile_normal: glam::DVec3,
    spine: &[crate::ProfileSegment],
    guide: &[crate::ProfileSegment],
) -> Result<Body, crate::GeometryError> {
    sweep_guided_mode(profile, profile_normal, spine, guide, true)
}

/// The guided open-shell sweep: the same rail-law station sweep with the
/// start/end caps removed, answering the lateral surface body (the OCCT
/// pipe-shell surface sweep's counterpart on SolidCore).
pub fn sweep_guided_shell(
    profile: &[crate::ProfileSegment],
    profile_normal: glam::DVec3,
    spine: &[crate::ProfileSegment],
    guide: &[crate::ProfileSegment],
) -> Result<Body, crate::GeometryError> {
    sweep_guided_mode(profile, profile_normal, spine, guide, false)
}

fn sweep_guided_mode(
    profile: &[crate::ProfileSegment],
    profile_normal: glam::DVec3,
    spine: &[crate::ProfileSegment],
    guide: &[crate::ProfileSegment],
    cap_ends: bool,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::sweep::controlled::{ControlledSweep, Piece};
    use solidcore_ops::sweep::Curve;
    if spine.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "sweep: a spine needs at least one segment".into(),
        ));
    }
    if guide.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "sweep: a guide needs at least one segment".into(),
        ));
    }
    let line_of = |seg: &crate::ProfileSegment| -> Result<Curve, crate::GeometryError> {
        match seg {
            crate::ProfileSegment::Line { p0, p1 } => Ok(Curve::Line {
                start: [p0.x, p0.y, p0.z],
                end: [p1.x, p1.y, p1.z],
            }),
            _ => Err(crate::GeometryError::Invalid(
                "solidcore guided sweep: the sketch polylines are line segments".into(),
            )),
        }
    };
    let profile_curves: Vec<Curve> = profile
        .iter()
        .map(line_of)
        .collect::<Result<Vec<_>, _>>()?;
    // The spine as the crate's path pieces: each segment a Line piece (a
    // cornered spine is the crate's own structured refusal, #13639).
    let mut pieces = Vec::with_capacity(spine.len());
    for seg in spine {
        match seg {
            crate::ProfileSegment::Line { p0, p1 } => pieces.push(Piece::Line {
                a: [p0.x, p0.y, p0.z],
                b: [p1.x, p1.y, p1.z],
            }),
            _ => {
                return Err(crate::GeometryError::Invalid(
                    "solidcore guided sweep: the spine polyline is line segments".into(),
                ))
            }
        }
    }
    // The guide as the crate's rail: one segment stays a Line curve;
    // several are a degree-1 clamped B-spline through the chained points
    // (a polyline's NURBS form, `sweep::stations` rail contract).
    let rail = if guide.len() == 1 {
        line_of(&guide[0])?
    } else {
        let mut points: Vec<[f64; 4]> = Vec::with_capacity(guide.len() + 1);
        for (i, seg) in guide.iter().enumerate() {
            match seg {
                crate::ProfileSegment::Line { p0, p1 } => {
                    if i == 0 {
                        points.push([p0.x, p0.y, p0.z, 1.0]);
                    }
                    points.push([p1.x, p1.y, p1.z, 1.0]);
                }
                _ => {
                    return Err(crate::GeometryError::Invalid(
                        "solidcore guided sweep: the guide polyline is line segments".into(),
                    ))
                }
            }
        }
        let n = points.len();
        let mut knots = Vec::with_capacity(n + 2);
        knots.push(0.0);
        knots.push(0.0);
        for i in 1..n - 1 {
            knots.push(i as f64);
        }
        knots.push((n - 1) as f64);
        knots.push((n - 1) as f64);
        Curve::Nurbs {
            degree: 1,
            points,
            knots,
        }
    };
    let laws = ControlledSweep {
        rails: vec![rail],
        ..Default::default()
    };
    let (body, faces) = solidcore_ops::sweep::controlled::sweep_controlled(
        &profile_curves,
        [profile_normal.x, profile_normal.y, profile_normal.z],
        &pieces,
        &laws,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore sweep guided: {e}")))?;
    let body = if cap_ends {
        body
    } else {
        let (_, order) = body
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("sweep guided: record: {e}")))?;
        let walls: std::collections::HashSet<usize> =
            faces.walls.iter().map(|(i, _)| *i).collect();
        let caps: Vec<usize> = (0..order.faces.len())
            .filter(|i| !walls.contains(i))
            .collect();
        solidcore_ops::trim::remove_faces(&body, &order, &caps)
            .map_err(|e| crate::GeometryError::Failed(format!("sweep guided shell: {e}")))?
    };
    let (record, _order) = body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("sweep guided: record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("sweep guided: rebuild: {e}")))?;
    Ok(from_brep(out))
}

// ---------------------------------------------------------------------------
// The surface family's solidcore arms (the document layer's surface
// features: thicken / offset / stitch / extend / untrim / ruled / reverse /
// unstitch). Each door is the crate's own operation — the ops-layer contract
// doors where the crate has one, the kernel door where it does not — fed
// through the standing-clone -> ops Body -> record -> checked-rebuild chain
// the draft/hlr doors carry. The live body never moves.
// ---------------------------------------------------------------------------

/// The ops feeding chain shared by the surface doors: a standing clone of
/// the body's kernel brep moves into an ops `Body`; `edit` runs the crate
/// operation (in place, or answering a new ops Body); the produced record
/// rebuilds the kernel Brep through the checked convert. The input body is
/// never mutated (the standing clone owns the edit).
fn ops_surface_edit(
    body: &Body,
    edit: impl FnOnce(
        &solidcore_ops::body::Body,
    ) -> Result<solidcore_ops::body::Body, String>,
) -> Result<Body, crate::GeometryError> {
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        clone_operand(&brep).map_err(crate::GeometryError::Failed)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let made = edit(&ops_body).map_err(crate::GeometryError::Failed)?;
    let (record, _order) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Thicken a solidcore SURFACE body by `thickness` along its normals into a
/// closed manifold solid: the crate's `SmApiShellBrepFull` with no open
/// faces, the non-symmetric form (the sheet's own offset, not half each
/// way). Gates mirror the OCCT twin ([`crate::surface::Body::thicken`]):
/// a finite non-zero thickness and a body carrying no solids.
pub fn thicken_sheet(body: &Body, thickness: f64) -> Result<Body, crate::GeometryError> {
    thicken_sheet_mode(body, thickness, false)
}

/// Symmetric thicken of a solidcore SURFACE body: half the thickness on
/// each side of the sheet (`solidcore_ops::offset::thicken` with
/// `symmetric = true`). `thickness` is a positive magnitude.
pub fn thicken_sheet_symmetric(body: &Body, thickness: f64) -> Result<Body, crate::GeometryError> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "symmetric thicken needs a positive finite thickness".into(),
        ));
    }
    thicken_sheet_mode(body, thickness, true)
}

fn thicken_sheet_mode(
    body: &Body,
    thickness: f64,
    symmetric: bool,
) -> Result<Body, crate::GeometryError> {
    if !thickness.is_finite() || thickness == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "thicken needs a finite non-zero thickness".into(),
        ));
    }
    if body.nb_solids() > 0 {
        return Err(crate::GeometryError::Invalid(
            "thicken consumes a surface body (an open shell or a lone face); this body carries solids — use hollow to shell it".into(),
        ));
    }
    ops_surface_edit(body, |ob| {
        solidcore_ops::offset::thicken(ob, thickness, symmetric)
            .map_err(|e| format!("solidcore thicken: {e}"))?;
        ob.copy().map_err(|e| format!("solidcore thicken: {e}"))
    })
}

/// Offset a closed solidcore solid along its faces' outward normals into a
/// new closed solid (`solidcore_ops::offset::offset_solid`, sharp convex
/// edges extended to meet). Positive grows, negative shrinks. Gates mirror
/// the OCCT twin ([`crate::surface::Body::offset_solid`]): a finite non-zero
/// distance under 1e6 and a body carrying at least one solid.
pub fn offset_solid_on(body: &Body, distance: f64) -> Result<Body, crate::GeometryError> {
    offset_solid_on_with_round(body, distance, false)
}

/// [`offset_solid_on`] with rounded convex edges (`round = true`).
pub fn offset_solid_on_with_round(
    body: &Body,
    distance: f64,
    round: bool,
) -> Result<Body, crate::GeometryError> {
    if !distance.is_finite() || distance == 0.0 || distance.abs() >= 1e6 {
        return Err(crate::GeometryError::Invalid(
            "offset_solid needs a finite non-zero distance under 1e6".into(),
        ));
    }
    if body.nb_solids() == 0 {
        return Err(crate::GeometryError::Invalid(
            "offset_solid consumes a solid body".into(),
        ));
    }
    ops_surface_edit(body, |ob| {
        solidcore_ops::offset::offset_solid(ob, distance, round)
            .map_err(|e| format!("solidcore offset solid: {e}"))?;
        ob.copy().map_err(|e| format!("solidcore offset solid copy: {e}"))
    })
}

/// Offset a SUBSET of a solidcore body's faces along their surface normals
/// into a NEW body carrying ONLY those faces: the strip (`strip_to_faces`)
/// plus the crate's sheet offset (`SmApiOffsetBrepFull`, the same options the
/// ops `offset_sheet` uses). An empty pick offsets every face. A pick whose
/// extracted shell closes up answers the offset solid (the crate's own
/// promotion). Gates mirror the OCCT twin ([`crate::surface::Body::offset_faces`]).
pub fn offset_sheet_faces(
    body: &Body,
    face_indices: &[usize],
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    if !distance.is_finite() || distance == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "offset_faces needs a finite non-zero distance".into(),
        ));
    }
    if body.face_count() == 0 {
        return Err(crate::GeometryError::Invalid(
            "offset_faces needs a body carrying at least one face".into(),
        ));
    }
    let brep = crate::repr::lock_solidcore(body);
    let all = sc_query::api_queries::get_faces(&brep)
        .map_err(|e| crate::GeometryError::Failed(format!("offset: {e}")))?;
    let picked: Vec<solidcore::FaceId> = if face_indices.is_empty() {
        all.clone()
    } else {
        face_indices
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    let stripped = strip_to_faces(&brep, &picked).map_err(crate::GeometryError::Failed)?;
    drop(brep);
    let mut one = {
        let b = crate::repr::lock_solidcore(&stripped);
        clone_operand(&b).map_err(crate::GeometryError::Failed)?
    };
    let mut k = kernel();
    let options = solidcore::offset::offset_executive::p2::OffsetOptions {
        distance,
        extend_convex_edges: true,
        merge_results: true,
    };
    let out = solidcore::offset::offset_executive::p2::offset_brep_simple(&mut k, &mut one, options)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore offset: {e}")))?;
    Ok(from_brep(out))
}

/// Knit (sew) a set of solidcore SURFACE bodies into one body: the crate's
/// `stitch::sew` (gather + `SmBrep::StitchFaces` + orient). Gates mirror the
/// OCCT twin ([`crate::surface::Body::knit`]): at least one input, every
/// input a surface body (no solids) carrying at least one face, a finite
/// positive tolerance.
/// The SolidCore compound: copies of the bodies gathered into ONE body
/// (`solidcore_ops::stitch::gather` — the first copied, the others
/// merged into it unsewn; disjoint solids stay separate regions, the
/// pieces keep their exact geometry). The same-body-twice contract
/// differs from the OCCT door: the crate takes a body given twice once
/// (its own documented semantics) instead of refusing.
pub(crate) fn compound(bodies: &[Body]) -> Result<Body, crate::GeometryError> {
    if bodies.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "compound: no bodies".into(),
        ));
    }
    // Every body moves in as a standing clone (the gather copies its
    // inputs; the owner-restamped clone keeps the DS cache trees live).
    let mut ops: Vec<solidcore_ops::body::Body> = Vec::with_capacity(bodies.len());
    for b in bodies {
        let one = {
            let brep = crate::repr::lock_solidcore(b);
            clone_operand(&brep).map_err(crate::GeometryError::Failed)?
        };
        ops.push(solidcore_ops::body::Body::from_kernel(one));
    }
    let refs: Vec<&solidcore_ops::body::Body> = ops.iter().collect();
    let gathered = solidcore_ops::stitch::gather(&refs)
        .map_err(|e| crate::GeometryError::Failed(format!("compound: {e}")))?;
    let (record, _order) = gathered
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("compound: record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("compound: rebuild: {e}")))?;
    Ok(from_brep(out))
}

pub fn knit_bodies(bodies: &[Body], tolerance: f64) -> Result<Body, crate::GeometryError> {
    if bodies.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "knit needs at least one body".into(),
        ));
    }
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "knit needs a finite positive tolerance".into(),
        ));
    }
    for (i, b) in bodies.iter().enumerate() {
        if b.nb_solids() > 0 {
            return Err(crate::GeometryError::Invalid(format!(
                "knit consumes surface bodies (open shells or lone faces); input {i} carries solids"
            )));
        }
        if b.face_count() == 0 {
            return Err(crate::GeometryError::Invalid(format!(
                "knit input {i} carries no faces"
            )));
        }
    }
    // The sew copies its inputs; every body moves in as a standing clone.
    let mut ops: Vec<solidcore_ops::body::Body> = Vec::with_capacity(bodies.len());
    for b in bodies {
        let one = {
            let brep = crate::repr::lock_solidcore(b);
            clone_operand(&brep).map_err(crate::GeometryError::Failed)?
        };
        ops.push(solidcore_ops::body::Body::from_kernel(one));
    }
    let refs: Vec<&solidcore_ops::body::Body> = ops.iter().collect();
    let sewn = solidcore_ops::stitch::sew(&refs, tolerance)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore stitch: {e}")))?;
    let (record, _order) = sewn
        .body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Extend a solidcore sheet's picked boundary edges by `distance` across
/// their sides (the crate's `extend_sheet`, `Continuation::Natural`): each
/// pick resolves against the body as it stands and extends in turn. Gates
/// mirror the OCCT twin ([`crate::surface::Body::extend_planar_face`]): a
/// finite positive distance and at least one pick.
///
/// Honest boundary: the OCCT v1 mitres ALL picked edges at once; the crate
/// extends one edge per call, so a pick of two edges sharing a corner can
/// answer differently there (the single-edge form — the common case — is
/// exact).
pub fn extend_sheet_edges(
    body: &Body,
    edge_indices: &[usize],
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    extend_sheet_edges_with_continuation(
        body,
        edge_indices,
        distance,
        crate::ExtendContinuation::Natural,
    )
}

/// [`extend_sheet_edges`] with an explicit continuation mode (natural,
/// tangent or curvature).
pub fn extend_sheet_edges_with_continuation(
    body: &Body,
    edge_indices: &[usize],
    distance: f64,
    continuation: crate::ExtendContinuation,
) -> Result<Body, crate::GeometryError> {
    if !distance.is_finite() || distance <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "extend needs a finite positive distance".into(),
        ));
    }
    if edge_indices.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "extend picks at least one boundary edge".into(),
        ));
    }
    // The picks resolve on the ORIGINAL arena (the clone carries the same
    // ids), then each call maps its kernel edge onto the current record.
    let original: Vec<solidcore::EdgeId> = {
        let brep = crate::repr::lock_solidcore(body);
        edge_indices
            .iter()
            .map(|&i| edge_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    ops_surface_edit(body, |ob| {
        // The chain runs on the standing clone, whose arena ids the picks
        // were resolved against — the ops `Body::copy` compacts and
        // renumbers, so none is taken mid-chain. The gate guarantees at
        // least one pick, so the first step is taken outside the loop.
        let step = |cur: &solidcore_ops::body::Body,
                    eid: &solidcore::EdgeId|
         -> Result<solidcore_ops::body::Body, String> {
            let order = cur.own_order();
            let rec = order
                .record_edges()
                .get(eid)
                .copied()
                .ok_or_else(|| format!("solidcore extend: a picked edge is gone from the body"))?;
            let how = match continuation {
                crate::ExtendContinuation::Natural => {
                    solidcore_ops::extend::Continuation::Natural
                }
                crate::ExtendContinuation::Tangent => {
                    solidcore_ops::extend::Continuation::Tangent
                }
                crate::ExtendContinuation::Curvature => {
                    solidcore_ops::extend::Continuation::Curvature
                }
            };
            solidcore_ops::extend::extend_sheet(
                cur,
                &order,
                rec as usize,
                distance,
                how,
            )
            .map_err(|e| format!("solidcore extend: {e}"))
        };
        let mut cur = step(ob, &original[0])?;
        for eid in &original[1..] {
            cur = step(&cur, eid)?;
        }
        Ok(cur)
    })
}

/// Untrim a solidcore surface body's holes (the crate's `untrim_face`): the
/// named inner loops are taken away, so each face covers the region its
/// outer boundary encloses. `at` addresses the body's inner-loop OCCURRENCE
/// order (face order, then inner-wire order — the document layer's
/// convention, the OCCT twin's [`crate::surface::Body::untrim_holes`]
/// form); an empty slice removes every hole. The face pick is the arena
/// face ordinal; each call re-resolves it against the body as it stands.
pub fn untrim_holes_on(body: &Body, at: &[usize]) -> Result<Body, crate::GeometryError> {
    // Enumerate the holes on the ORIGINAL arena as (face ordinal, inner
    // loop index), face order then inner-wire order.
    let mut holes: Vec<(usize, usize)> = Vec::new();
    {
        let brep = crate::repr::lock_solidcore(body);
        let faces = sc_query::api_queries::get_faces(&brep)
            .map_err(|e| crate::GeometryError::Failed(format!("untrim: {e}")))?;
        for (fi, f) in faces.iter().enumerate() {
            let Ok(loops) = sc_query::api_queries::face_get_boundary_loops(&brep, *f) else {
                continue;
            };
            for li in 1..loops.edge_counts.len() {
                if loops.edge_counts[li] > 0 {
                    // The inner-loop ordinal (0-based among the face's
                    // holes), the document layer's convention.
                    holes.push((fi, li - 1));
                }
            }
        }
    }
    if holes.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "untrim: the body carries no holes to remove".into(),
        ));
    }
    let picked: Vec<usize> = if at.is_empty() {
        (0..holes.len()).collect()
    } else {
        at.iter()
            .map(|&o| {
                if o < holes.len() {
                    Ok(o)
                } else {
                    Err(crate::GeometryError::Invalid(format!(
                        "untrim: hole {o} does not exist (the body has {} holes)",
                        holes.len()
                    )))
                }
            })
            .collect::<Result<Vec<_>, _>>()?
    };
    // Group the picked holes by their face (order-independent: the `at`
    // list may name them in any order), ascending face ordinal.
    let mut groups: Vec<(usize, Vec<usize>)> = Vec::new();
    for &h in &picked {
        let (fi, li) = holes[h];
        match groups.iter_mut().find(|(gfi, _)| *gfi == fi) {
            Some((_, g)) => g.push(li),
            None => groups.push((fi, vec![li])),
        }
    }
    groups.sort_by_key(|(fi, _)| *fi);
    for (_, g) in &mut groups {
        g.sort_unstable();
    }
    ops_surface_edit(body, |ob| {
        // The chain runs on the standing clone (its arena ids are the
        // picks'); each step re-reads the face's CURRENT loops, so a copy
        // an earlier step made does not disturb the later faces. The gate
        // guarantees at least one group, so the first step is outside the
        // loop.
        let step = |cur: &solidcore_ops::body::Body,
                    (fi, loop_idxs): &(usize, Vec<usize>)|
         -> Result<solidcore_ops::body::Body, String> {
            let order = cur.own_order();
            let g = cur.lock();
            let face_id = *order
                .faces
                .get(*fi)
                .ok_or_else(|| format!("solidcore untrim: face {fi} is gone"))?;
            let loops = sc_query::api_queries::face_get_boundary_loops(&g, face_id)
                .map_err(|e| format!("solidcore untrim: {e}"))?;
            let mut offset = 0usize;
            let mut inner: Vec<solidcore::EdgeId> = Vec::new();
            for (li, &count) in loops.edge_counts.iter().enumerate() {
                if li > 0 && count > 0 {
                    inner.push(loops.edges[offset]);
                }
                offset += count;
            }
            drop(g);
            let rec_edges: Vec<usize> = loop_idxs
                .iter()
                .map(|&li| {
                    let e = inner.get(li).ok_or_else(|| {
                        format!("solidcore untrim: hole {li} is gone from face {fi}")
                    })?;
                    order
                        .record_edges()
                        .get(e)
                        .copied()
                        .map(|i| i as usize)
                        .ok_or_else(|| format!("solidcore untrim: a hole edge is gone"))
                })
                .collect::<Result<Vec<_>, _>>()?;
            // `in_place = true`: the whole body comes back with the face's
            // holes deleted (the false form answers a body of the face
            // alone, dropping its neighbours).
            solidcore_ops::untrim::untrim_face(
                cur,
                &order,
                *fi,
                solidcore_ops::untrim::Holes::Along(&rec_edges),
                false,
                true,
            )
            .map_err(|e| format!("solidcore untrim: {e}"))
        };
        let mut cur = step(ob, &groups[0])?;
        for group in &groups[1..] {
            cur = step(&cur, group)?;
        }
        Ok(cur)
    })
}

/// Restore one face's OUTER boundary to its surface's natural box (the
/// crate's `untrim_face` with `outer = true`): the face covers the whole
/// surface again, holes kept. The body must be a sheet (no solids).
pub fn untrim_outer_on(
    body: &Body,
    face_index: usize,
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "untrim outer: the body must be on the SolidCore backend".into(),
        ));
    }
    if body.nb_solids() > 0 {
        return Err(crate::GeometryError::Invalid(
            "untrim outer: the body must be a sheet".into(),
        ));
    }
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    ops_surface_edit(body, |ob| {
        let order = ob.own_order();
        let record_face = order
            .record_faces()
            .get(&fid)
            .copied()
            .ok_or_else(|| "solidcore untrim outer: face is gone".to_string())?
            as usize;
        solidcore_ops::untrim::untrim_face(
            ob,
            &order,
            record_face,
            solidcore_ops::untrim::Holes::Along(&[]),
            true,
            true,
        )
        .map_err(|e| format!("solidcore untrim outer: {e}"))
    })
}

/// Reverse every face of a solidcore SURFACE body (the crate's
/// `SmFace::FlipFaceOrientation` per face): each face's outward side
/// re-aims, so a closed shell's signed volume changes sign. Gates mirror
/// the OCCT twin ([`crate::surface::Body::reverse_faces`]): no solids, at
/// least one face.
pub fn reverse_faces_on(body: &Body) -> Result<Body, crate::GeometryError> {
    reverse_faces_selected_on(body, &[])
}

/// Reverse the selected face occurrences of a solidcore SURFACE body (the
/// crate's `SmFace::FlipFaceOrientation` per picked face; empty selection
/// flips every face, the [`reverse_faces_on`] contract). Ordinals follow
/// the body's face occurrence order.
pub fn reverse_faces_selected_on(
    body: &Body,
    face_indices: &[usize],
) -> Result<Body, crate::GeometryError> {
    if body.nb_solids() > 0 {
        return Err(crate::GeometryError::Invalid(
            "reverse_faces consumes surface bodies (open shells or lone faces); a solid's faces already face out".into(),
        ));
    }
    if body.face_count() == 0 {
        return Err(crate::GeometryError::Invalid(
            "reverse_faces needs a body carrying at least one face".into(),
        ));
    }
    let brep = crate::repr::lock_solidcore(body);
    let mut one = clone_operand(&brep).map_err(crate::GeometryError::Failed)?;
    drop(brep);
    let faces: Vec<solidcore::FaceId> = if face_indices.is_empty() {
        sc_query::api_queries::get_faces(&one)
            .map_err(|e| crate::GeometryError::Failed(format!("reverse: {e}")))?
    } else {
        face_indices
            .iter()
            .map(|&i| face_id_at(&one, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    for f in faces {
        solidcore::topology::face::p1::flip_face_orientation(&mut one, f)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore reverse: {e}")))?;
    }
    Ok(from_brep(one))
}

/// Take a solidcore body's faces apart (the crate's `SmBrep::UnStitch`):
/// every face is copied out on its own and comes back separate, so the
/// pieces are genuinely independent. Gates mirror the OCCT twin
/// ([`crate::surface::Body::unstitch`]): at least two faces.
pub fn unstitch_on(body: &Body) -> Result<Body, crate::GeometryError> {
    if body.face_count() < 2 {
        return Err(crate::GeometryError::Invalid(
            "unstitch needs a body carrying at least two faces".into(),
        ));
    }
    let brep = crate::repr::lock_solidcore(body);
    let mut one = clone_operand(&brep).map_err(crate::GeometryError::Failed)?;
    drop(brep);
    let mut k = kernel();
    solidcore::topology::brep::p7::unstitch(&mut k, &mut one, None)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore unstitch: {e}")))?;
    Ok(from_brep(one))
}

/// Build a ruled strip off ONE of a solidcore body's edges: the edge's own
/// curve swept along `direction` by `distance` with no caps (the crate's
/// `SmApiCreateLinearSweep`, the same construction the extrude door feeds) —
/// the ruled patch between the edge and its translated copy, standing on
/// the body's own edge. Gates mirror the OCCT twin
/// ([`crate::surface::Body::ruled_strip`]): a finite positive distance and a
/// direction with a length.
pub fn ruled_strip_on(
    body: &Body,
    edge: usize,
    direction: glam::DVec3,
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    if !distance.is_finite() || distance <= 0.0 || distance >= 1e6 {
        return Err(crate::GeometryError::Invalid(
            "ruled_strip needs a finite positive distance".into(),
        ));
    }
    let direction = direction.normalize();
    if !direction.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "ruled_strip needs a direction with a length".into(),
        ));
    }
    let brep = crate::repr::lock_solidcore(body);
    let eid = edge_id_at(&brep, edge).map_err(crate::GeometryError::Invalid)?;
    let (mut curve, mut interval) = sc_query::api_queries::edge_curve_copy(&kernel(), &brep, eid)
        .map_err(|e| crate::GeometryError::Failed(format!("ruled_strip: {e}")))?;
    drop(brep);
    use solidcore::nurbs::b_spline_curve_n_lib::TrimMode;
    curve
        .trim(&kernel(), &mut interval, TrimMode::Silent)
        .map_err(|e| crate::GeometryError::Failed(format!("ruled_strip: trim: {e}")))?;
    let mut k = kernel();
    let refs = [Some(&curve)];
    let out = solidcore::sweep::api_brep::create_linear_sweep(
        &mut k,
        &refs,
        solidcore::math::Vec3::new(direction.x, direction.y, direction.z),
        distance,
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("solidcore ruled strip: {e}")))?;
    Ok(from_brep(out))
}

// ---------------------------------------------------------------------------
// The sketch-armed surface constructs' solidcore arms (Patch / Boundary):
// the two C-class producers that still built OCCT-form bodies on a
// solidcore document (the C1b-form leak the 6bf batch pinned at
// Reconstruct). The neutral form is the crate's own face construction over
// the profile curves (`profile_curves`, the extrude/revolve/sweep same
// source).
// ---------------------------------------------------------------------------

/// Fill a closed solidcore profile with a planar FACE (the crate's
/// `SmApiCreatePlanarFaces`: the planar faces bounded by the closed loops
/// of the coplanar curves). Gates mirror the OCCT twin
/// ([`crate::surface::Body::patch_profile`]): at least one segment and a
/// CLOSED profile (the last segment's end meets the first's start within
/// the twin's 1e-7).
pub fn patch_profile_solidcore(
    profile: &[crate::ProfileSegment],
) -> Result<Body, crate::GeometryError> {
    if profile.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "patch needs at least one profile segment".into(),
        ));
    }
    let endpoint = |seg: &crate::ProfileSegment, start: bool| match seg {
        crate::ProfileSegment::Line { p0, p1 } => {
            if start {
                *p0
            } else {
                *p1
            }
        }
        crate::ProfileSegment::Arc { p0, p1, .. } => {
            if start {
                *p0
            } else {
                *p1
            }
        }
        crate::ProfileSegment::Spline { curve } => {
            use crate::geom_math::CurveEval;
            let range = curve.default_domain();
            if start {
                curve.point_at(range[0])
            } else {
                curve.point_at(range[1])
            }
        }
    };
    let first = endpoint(&profile[0], true);
    let last = endpoint(profile.last().expect("non-empty"), false);
    if (last - first).length() > 1e-7 {
        return Err(crate::GeometryError::Invalid(
            "patch needs a closed profile".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, profile)?;
    let brep = solidcore::primitive::api_trim_ops::create_planar_faces(&mut k, &curves)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore patch: {e}")))?;
    Ok(from_brep(brep))
}

/// Fill MULTIPLE closed profiles with planar faces: the first profile is the
/// outer loop, the rest are holes. SolidCore's `create_planar_faces` builds
/// the loops natively (the face constructor deletes the natural face at odd
/// nesting levels), so all profiles' curves are passed in one call.
pub fn patch_profiles_solidcore(
    profiles: &[Vec<crate::ProfileSegment>],
) -> Result<Body, crate::GeometryError> {
    if profiles.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "patch needs at least one profile".into(),
        ));
    }
    let mut curves = Vec::new();
    for profile in profiles {
        if profile.is_empty() {
            return Err(crate::GeometryError::Invalid(
                "a patch profile is empty".into(),
            ));
        }
        let endpoint = |seg: &crate::ProfileSegment, start: bool| match seg {
            crate::ProfileSegment::Line { p0, p1 } => {
                if start { *p0 } else { *p1 }
            }
            crate::ProfileSegment::Arc { p0, p1, .. } => {
                if start { *p0 } else { *p1 }
            }
            crate::ProfileSegment::Spline { curve } => {
                use crate::geom_math::CurveEval;
                let range = curve.default_domain();
                if start {
                    curve.point_at(range[0])
                } else {
                    curve.point_at(range[1])
                }
            }
        };
        let first = endpoint(&profile[0], true);
        let last = endpoint(profile.last().expect("non-empty"), false);
        if (last - first).length() > 1e-7 {
            return Err(crate::GeometryError::Invalid(
                "patch needs a closed profile".into(),
            ));
        }
        let mut k = kernel();
        curves.extend(profile_curves(&k, profile)?);
    }
    let mut k = kernel();
    let brep = solidcore::primitive::api_trim_ops::create_planar_faces(&mut k, &curves)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore patch: {e}")))?;
    Ok(from_brep(brep))
}

/// Build a solidcore boundary patch face through 2 to 8 boundary curves
/// (the crate's `ops::surface::ruled` for two — the `GeomFill_BSplineCurves`
/// two-curve stretch form, the curves paired in their own directions —
/// `ops::surface::boundary` for three or four (the Coons patch / its
/// degenerate corner form), and `ops::surface::n_sided` for five to eight:
/// the n-sided fill patch). The curves are the sketch's exact pieces, in
/// loop order. The OCCT twin ([`crate::surface::Body::boundary_patch`]) keeps
/// the 2 to 4 curve gate.
pub fn boundary_patch_solidcore(
    segments: &[crate::ProfileSegment],
) -> Result<Body, crate::GeometryError> {
    if !(2..=8).contains(&segments.len()) {
        return Err(crate::GeometryError::Invalid(format!(
            "a boundary patch joins 2 to 8 boundary curves, {} given",
            segments.len()
        )));
    }
    let k = kernel();
    let curves = profile_curves(&k, segments)?;
    let record_curves: Vec<solidcore_record::brep::Curve> = curves
        .iter()
        .map(|c| {
            // The kernel curve as the record's: `record_of` writes its
            // record form over its natural interval, then the convert
            // layer's `record_curve` takes that to the record's curve.
            let made = solidcore::curve::from_parameters::record_of(&k, c, &c.natural_interval())
                .map_err(|e| crate::GeometryError::Failed(format!("boundary: record: {e}")))?;
            solidcore_convert::record_curve(made.curve)
                .map_err(|e| crate::GeometryError::Failed(format!("boundary: {e}")))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let record = if record_curves.len() == 2 {
        // The two-curve form pairs the poles in the curves' own directions
        // (the OCCT `init2` form: no reversal).
        solidcore_ops::surface::ruled(&record_curves[0], &record_curves[1], false)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore boundary: {e}")))?
    } else if record_curves.len() <= 4 {
        solidcore_ops::surface::boundary(&record_curves)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore boundary: {e}")))?
    } else {
        // 5..=8 curves: the kernel's n-sided patch.
        solidcore_ops::surface::n_sided(&record_curves)
            .map(|(record, _bound)| record)
            .map_err(|e| crate::GeometryError::Failed(format!("solidcore boundary: {e}")))?
    };
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("boundary: rebuild: {e}")))?;
    Ok(from_brep(out))
}

// ---------------------------------------------------------------------------
// The reconstruction write-back's solidcore arm (ReconstructFeature): the
// C1b-form leak family's last station (6bf pinned it answering an OCCT body
// on a solidcore document). One trimmed face per region — planes through
// `SmApiCreatePlanarFaces` (nested loops are voids), cylinder and sphere
// patches through `SmApiTrimSurfaceWith3dCurves` over the analytic surface —
// sewn into a single shell (`stitch::sew`, the knit door's own chain).
// ---------------------------------------------------------------------------

/// One straight-edged loop of a reconstructed face as solidcore line curves.
fn loop_line_curves(points: &[glam::DVec3]) -> Result<Vec<solidcore::curve::curve::Curve>, String> {
    use solidcore::curve::line::Line;
    if points.len() < 3 {
        return Err("a boundary loop needs at least 3 points".to_string());
    }
    let mut out = Vec::with_capacity(points.len());
    for i in 0..points.len() {
        let a = points[i];
        let b = points[(i + 1) % points.len()];
        let line = Line::create_line_segment(
            3,
            Point3::new(a.x, a.y, a.z),
            Point3::new(b.x, b.y, b.z),
            None,
        )
        .map_err(|e| format!("line: {e}"))?;
        out.push(solidcore::curve::curve::Curve::from(line));
    }
    Ok(out)
}

/// The unit normal of a 3D polygon by Newell's method (the pole axis of a
/// sphere patch — the OCCT twin's [`loop_normal`] form).
fn loop_normal(points: &[glam::DVec3]) -> glam::DVec3 {
    let mut normal = glam::DVec3::ZERO;
    for i in 0..points.len() {
        normal += points[i].cross(points[(i + 1) % points.len()]);
    }
    let normalized = normal.normalize_or_zero();
    if normalized.length_squared() > 0.0 {
        normalized
    } else {
        glam::DVec3::Z
    }
}

/// A unit vector perpendicular to `axis` (the analytic surfaces' x axis).
fn axis_perpendicular(axis: glam::DVec3) -> glam::DVec3 {
    let pick = if axis.x.abs() < 0.9 {
        glam::DVec3::X
    } else {
        glam::DVec3::Y
    };
    (pick - pick.dot(axis) * axis).normalize_or_zero()
}

/// One reconstructed face as a standalone one-face Brep of the solidcore
/// kernel: a plane through `SmApiCreatePlanarFaces` (all its loops at once
/// — nested loops are voids), a cylinder/sphere patch through
/// `SmApiTrimSurfaceWith3dCurves` over the analytic surface. The curved
/// faces take a simply connected loop (the OCCT twin's contract: a cylinder
/// band's two rims cannot be one face's outer and inner wire).
fn reconstructed_face_solidcore(
    k: &mut Kernel,
    face: &crate::mesh::ReconstructedFace,
) -> Result<solidcore::Brep, String> {
    use crate::mesh::Primitive;
    use solidcore::geom::vector3d::Vec3;
    let outer = face
        .loops
        .first()
        .ok_or_else(|| "no boundary loop".to_string())?;
    match &face.primitive {
        Primitive::Plane { .. } => {
            let mut curves = Vec::new();
            for lp in &face.loops {
                curves.extend(loop_line_curves(lp)?);
            }
            solidcore::primitive::api_trim_ops::create_planar_faces(k, &curves)
                .map_err(|e| format!("plane: {e}"))
        }
        Primitive::Cylinder {
            axis_point,
            axis_dir,
            radius,
        } => {
            if face.loops.len() != 1 {
                return Err(format!(
                    "a cylinder/sphere face must be simply connected, got {} boundary loops (split the band along a generator first)",
                    face.loops.len()
                ));
            }
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(format!("cylinder radius must be positive, got {radius}"));
            }
            let axis = axis_dir.normalize_or_zero();
            if axis.length_squared() < 1e-24 {
                return Err("the cylinder axis has no length".to_string());
            }
            let x = axis_perpendicular(axis);
            let y = axis.cross(x);
            let cone = solidcore::surface::cone::p1::Cone::new_cylinder_unbounded(
                k,
                Point3::new(axis_point.x, axis_point.y, axis_point.z),
                Vec3::new(x.x, x.y, x.z),
                Vec3::new(y.x, y.y, y.z),
                *radius,
                false,
                false,
            )
            .map_err(|e| format!("cylinder surface: {e}"))?;
            let surf: solidcore::surface::surface::p2::Surface = cone.into();
            let curves = loop_line_curves(outer)?;
            let count = curves.len();
            solidcore::primitive::api_trim_ops::trim_surface_with_3d_curves(
                k,
                surf,
                &[count],
                curves,
            )
            .map_err(|e| format!("cylinder trim: {e}"))
        }
        Primitive::Sphere { center, radius } => {
            if face.loops.len() != 1 {
                return Err(format!(
                    "a cylinder/sphere face must be simply connected, got {} boundary loops (split the band along a generator first)",
                    face.loops.len()
                ));
            }
            if !radius.is_finite() || *radius <= 0.0 {
                return Err(format!("sphere radius must be positive, got {radius}"));
            }
            // The patch's centre direction is its Newell normal; take a
            // pole axis square to it so the patch sits on the equator away
            // from both poles, and put the seam (u = 0) on the far side
            // (`x = -c`) so the patch spans no seam: a pole inside the
            // patch or a seam through it makes the trim edges carry no
            // B-spline record (the crate's record contract refuses them —
            // the 6bh sphere refusal).
            let c = loop_normal(outer);
            let axis = axis_perpendicular(c);
            let x = -c;
            let y = axis.cross(x).normalize_or_zero();
            let domain = solidcore::geom::extent2d::Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0);
            let sphere = solidcore::surface::sphere::Sphere::new(
                k,
                Point3::new(center.x, center.y, center.z),
                Vec3::new(x.x, x.y, x.z),
                Vec3::new(y.x, y.y, y.z),
                domain,
                *radius,
                solidcore::surface::sphere::SphereOptions::default(),
            )
            .map_err(|e| format!("sphere surface: {e}"))?;
            let surf: solidcore::surface::surface::p2::Surface = sphere.into();
            let curves = loop_line_curves(outer)?;
            let count = curves.len();
            solidcore::primitive::api_trim_ops::trim_surface_with_3d_curves(
                k,
                surf,
                &[count],
                curves,
            )
            .map_err(|e| format!("sphere trim: {e}"))
        }
    }
}

/// The solidcore reconstruction shell: one trimmed face per region, sewn
/// into a single shell — the OCCT twin is `build_reconstruction_brep`
/// (document layer). An empty model refuses (the twin's "the reconstruction
/// carries no face"); an open scan answers an open shell (the sewn faces'
/// free boundary edges stay).
pub fn reconstruct_shell(
    model: &crate::mesh::ReconstructionModel,
) -> Result<Body, crate::GeometryError> {
    if model.faces.is_empty() {
        return Err(crate::GeometryError::Failed(
            "the reconstruction carries no face".into(),
        ));
    }
    let mut k = kernel();
    let mut ops: Vec<solidcore_ops::body::Body> = Vec::with_capacity(model.faces.len());
    for face in &model.faces {
        let brep = reconstructed_face_solidcore(&mut k, face)
            .map_err(|e| crate::GeometryError::Failed(format!("face {}: {e}", face.label)))?;
        ops.push(solidcore_ops::body::Body::from_kernel(brep));
    }
    let refs: Vec<&solidcore_ops::body::Body> = ops.iter().collect();
    let sewn = solidcore_ops::stitch::sew(&refs, 1.0e-7)
        .map_err(|e| crate::GeometryError::Failed(format!("solidcore reconstruct: sew: {e}")))?;
    // The sewn body's brep itself — no record round-trip: `to_record` ->
    // `to_kernel_body` refuses an edge tolerance over the crate's record
    // limit (1.0), which a chord-trimmed sphere patch's projection
    // tolerance (r (1 - cos half-span)) exceeds while trim + sew answer
    // the brep cleanly. The standing clone is the crate's own brep copy
    // (the surface doors' `clone_standing_for_self`).
    let brep = {
        let guard = sewn.body.kernel();
        guard
            .clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("reconstruct: copy: {e}")))?
    };
    Ok(from_brep(brep))
}

/// One planar face's AREA centroid (the SolidCore arm of the plate
/// pick's support-face read): the face's boundary loops chained into
/// polygons, projected onto the face plane's basis, the signed-shoelace
/// centroid combined as Σ A_k c_k / Σ A_k (the global winding sign
/// cancels; the holes ride their own opposite winding). Straight-sided
/// faces are exact; a curved boundary's is its sampled reading. `None`
/// answers a face the loop read cannot serve (the caller skips it).
pub(crate) fn face_area_centroid_on(
    b: &mut solidcore::Brep,
    face_index: usize,
    plane_point: glam::DVec3,
    plane_normal: glam::DVec3,
) -> solidcore::Result<Option<glam::DVec3>> {
    use solidcore::query::api_queries as sc_query;
    let faces = faces_or_empty(b)?;
    let Some(&fid) = faces.get(face_index) else {
        return Ok(None);
    };
    let Ok(loops) = sc_query::face_get_boundary_loops(b, fid) else {
        return Ok(None);
    };
    let n = glam::DVec3::new(plane_normal.x, plane_normal.y, plane_normal.z).normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return Ok(None);
    }
    // The in-plane basis (u, v) ⊥ n: the world axis least parallel to n.
    let axes = [glam::DVec3::X, glam::DVec3::Y, glam::DVec3::Z];
    let u_world = axes
        .iter()
        .copied()
        .min_by(|a, b| a.dot(n).abs().total_cmp(&b.dot(n).abs()))
        .expect("three axes");
    let u = (u_world - n * u_world.dot(n)).normalize_or_zero();
    let v = n.cross(u).normalize_or_zero();
    let k = kernel();
    let mut area_sum = 0.0f64;
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut edge_cursor = 0usize;
    for &loop_edge_count in &loops.edge_counts {
        // The loop's edges chained GEOMETRICALLY: each edge contributes
        // its two ends and the ring assembles by matching endpoints
        // (greedy, flipping as needed) — the loop's own edgeuse
        // orientations need no semantics here.
        let mut segs: Vec<(glam::DVec3, glam::DVec3)> = Vec::new();
        for &edge in &loops.edges[edge_cursor..edge_cursor + loop_edge_count] {
            let Ok((curve, interval)) = sc_query::edge_curve_copy(&k, b, edge) else {
                continue;
            };
            let (t0, t1) = (interval.min(), interval.max());
            if (t1 - t0).abs() > 1e-12 {
                let Ok(a) = curve.evaluate_point(&k, t0) else { continue };
                let Ok(c) = curve.evaluate_point(&k, t1) else { continue };
                segs.push((
                    glam::DVec3::new(a.x, a.y, a.z),
                    glam::DVec3::new(c.x, c.y, c.z),
                ));
            } else if let Ok(ends) = curve.ends(&k) {
                segs.push((
                    glam::DVec3::new(ends.start.x, ends.start.y, ends.start.z),
                    glam::DVec3::new(ends.end.x, ends.end.y, ends.end.z),
                ));
            }
        }
        edge_cursor += loop_edge_count;
        // The greedy chain: the current end matches the next segment's
        // nearer endpoint (1e-6 — the curve copies' own ends).
        let mut ring3: Vec<glam::DVec3> = Vec::new();
        if let Some(&(first_a, first_b)) = segs.first() {
            ring3.push(first_a);
            ring3.push(first_b);
            let mut consumed = vec![0usize];
            while consumed.len() < segs.len() {
                let tip = *ring3.last().expect("seeded");
                let next = segs.iter().enumerate().find_map(|(i, &(sa, sb))| {
                    if consumed.contains(&i) {
                        return None;
                    }
                    if sa.distance(tip) <= 1e-6 {
                        Some((i, sb))
                    } else if sb.distance(tip) <= 1e-6 {
                        Some((i, sa))
                    } else {
                        None
                    }
                });
                match next {
                    Some((i, p)) => {
                        ring3.push(p);
                        consumed.push(i);
                    }
                    None => break, // an open loop: the caller's skip form
                }
            }
        }
        // The polygon closes implicitly (the last vertex joins the first).
        if ring3.len() < 3 {
            continue;
        }
        let mut ring: Vec<(f64, f64)> = ring3
            .iter()
            .map(|p| {
                let rel = *p - plane_point;
                (rel.dot(u), rel.dot(v))
            })
            .collect();
        let mut a = 0.0f64;
        let mut sx = 0.0f64;
        let mut sy = 0.0f64;
        for i in 0..ring.len() {
            let (x0, y0) = ring[i];
            let (x1, y1) = ring[(i + 1) % ring.len()];
            let cross = x0 * y1 - x1 * y0;
            a += cross;
            sx += (x0 + x1) * cross;
            sy += (y0 + y1) * cross;
        }
        if a.abs() < 1e-12 {
            continue;
        }
        // The signed-shoelace accumulation: A_k = a/2 and the moment
        // (Σ (x_i + x_j) cross) / 6 — the loops' own windings compose
        // (the outer and its holes carry opposite senses, so the bore
        // subtracts), and the global sign cancels in the division.
        area_sum += a / 2.0;
        cx += sx / 6.0;
        cy += sy / 6.0;
    }
    if area_sum.abs() < 1e-12 {
        return Ok(None);
    }
    let cu = cx / area_sum;
    let cv = cy / area_sum;
    Ok(Some(plane_point + u * cu + v * cv))
}

/// One planar face's AREA centroid on a SolidCore body (the plate-mounting
/// support-face read): reads the face's plane through the arena ordinal and
/// delegates to [`face_area_centroid_on`]; `None` for a non-planar face or a
/// loop read the helper cannot serve.
pub fn face_area_centroid(
    body: &Body,
    face_index: usize,
) -> Result<Option<glam::DVec3>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face area centroid: the body must be on the SolidCore backend".into(),
        ));
    }
    let Some((origin, normal)) = face_plane_at(body, face_index) else {
        return Ok(None);
    };
    let mut brep = crate::repr::lock_solidcore(body);
    face_area_centroid_on(&mut brep, face_index, origin, normal).map_err(|e| {
        crate::GeometryError::Failed(format!("solidcore face area centroid: {e}"))
    })
}

/// Indexed-mesh reduction (SolidCore faceted `mesh_reduce::reduce_mesh`):
/// collapse edges of the indexed triangle mesh toward `target_triangles`
/// (manifold topology, open-boundary, sharp-crease and seam guards; the
/// result may exceed the target when the guards stop collapses). The
/// reduced triangles publish as a triangle-soup body with the input winding
/// preserved.
pub fn reduce_mesh(
    positions: &[[f64; 3]],
    indices: &[u32],
    target_triangles: usize,
) -> Result<Body, crate::GeometryError> {
    if indices.is_empty() || indices.len() % 3 != 0 {
        return Err(crate::GeometryError::Invalid(
            "mesh reduce: the input carries no triangle triples".into(),
        ));
    }
    if target_triangles == 0 {
        return Err(crate::GeometryError::Invalid(
            "mesh reduce: target triangle count must be positive".into(),
        ));
    }
    let reduced = ::solidcore::mesh_reduce::reduce_mesh(positions, indices, None, target_triangles)
        .map_err(|e| crate::GeometryError::Failed(format!("mesh reduce: {e}")))?;
    if reduced.indices.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "mesh reduce: the reduction removed every triangle".into(),
        ));
    }
    let nodes: Vec<glam::DVec3> = reduced
        .positions
        .iter()
        .map(|p| glam::DVec3::new(p[0], p[1], p[2]))
        .collect();
    let triangles: Vec<[u32; 3]> = reduced
        .indices
        .chunks_exact(3)
        .map(|t| [t[0], t[1], t[2]])
        .collect();
    Body::from_triangle_soup(&nodes, &triangles)
}

/// The exact solid swept by `body` under a rigid motion (the SolidCore
/// swept-volume engine: `solidcore_ops::swept_volume::swept_volume`, which
/// sequences the kernel's characteristic cuts, face sorts and envelope
/// assembly). The slide/turn/screw motion is `crate::SweptMotion`; a
/// SolidCore body is required and the live body never moves.
pub fn swept_volume(
    body: &Body,
    motion: &crate::SweptMotion,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::swept_volume::{Motion as OpsMotion, swept_volume as ops_swept};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "swept volume: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("swept volume: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let ops_motion = match motion {
        crate::SweptMotion::Slide { by } => OpsMotion::Slide {
            by: [by.x, by.y, by.z],
        },
        crate::SweptMotion::Turn {
            point,
            axis,
            angle_deg,
        } => OpsMotion::Turn {
            point: [point.x, point.y, point.z],
            axis: [axis.x, axis.y, axis.z],
            angle: angle_deg.to_radians(),
        },
        crate::SweptMotion::Screw {
            point,
            axis,
            angle_deg,
            rise,
        } => OpsMotion::Screw {
            point: [point.x, point.y, point.z],
            axis: [axis.x, axis.y, axis.z],
            angle: angle_deg.to_radians(),
            rise: *rise,
        },
    };
    let swept = ops_swept(&ops_body, &ops_motion)
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume: {e}")))?;
    let (record, _) = swept
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume: record: {e}")))?;
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The exact solid swept by `body` along a tool path of straight slides and
/// arcs, end to end (`solidcore_ops::swept_volume::swept_volume_along`):
/// each piece's swept volume is taken from where the last one ended and the
/// pieces are united. SolidCore body required.
pub fn swept_volume_along(
    body: &Body,
    path: &[crate::SweptPathPiece],
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::swept_volume::{PathPiece, swept_volume_along as ops_swept_along};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "swept volume along: the body must be on the SolidCore backend".into(),
        ));
    }
    if path.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "swept volume along: the path carries no pieces".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("swept volume along: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let ops_path: Vec<PathPiece> = path
        .iter()
        .map(|piece| match piece {
            crate::SweptPathPiece::Line { by } => PathPiece::Line {
                by: [by.x, by.y, by.z],
            },
            crate::SweptPathPiece::Arc {
                center,
                axis,
                angle_deg,
            } => PathPiece::Arc {
                center: [center.x, center.y, center.z],
                axis: [axis.x, axis.y, axis.z],
                angle: angle_deg.to_radians(),
            },
        })
        .collect();
    let swept = ops_swept_along(&ops_body, &ops_path)
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume along: {e}")))?;
    let (record, _) = swept
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume along: record: {e}")))?;
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("swept volume along: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Heal the tolerance-scale defects of a SolidCore body (`solidcore_ops::heal::
/// heal_tolerance_defects`: short edges squeezed, sliver faces collapsed,
/// over-wide edge/vertex tolerances tightened, each edit certified; a heal
/// that proves nothing better returns the body as it came). The live body is
/// unchanged; the answer is a fresh body (the healed copy when the check
/// proved it strictly better, else an equivalent clone).
pub fn heal_body(body: &Body) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::heal::heal_tolerance_defects;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let (healed, _report) = heal_tolerance_defects(&ops_body, &order)
        .map_err(|e| crate::GeometryError::Failed(format!("heal: {e}")))?;
    let Some(healed) = healed else {
        let copy = {
            let brep = crate::repr::lock_solidcore(body);
            brep.clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("heal: clone: {e}")))?
        };
        return Ok(from_brep(copy));
    };
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &healed.record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("heal: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Repair a damaged triangle mesh toward a closed one (SolidCore faceted
/// `repair`: holes, flipped/doubled/stray facets, near-coincident corners,
/// edges of more than two facets, slivers and folds; each corner stays within
/// 10 µm of where its own was). The answer is a triangle-soup body.
pub fn repair_mesh(
    positions: &[[f64; 3]],
    indices: &[u32],
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::mesh_fit::repair_mesh as ops_repair;
    if positions.is_empty() || indices.is_empty() || indices.len() % 3 != 0 {
        return Err(crate::GeometryError::Invalid(
            "mesh repair: the input carries no triangle triples".into(),
        ));
    }
    let native: Vec<solidcore_record::Vec3> = positions
        .iter()
        .map(|p| solidcore_record::Vec3 {
            x: p[0],
            y: p[1],
            z: p[2],
        })
        .collect();
    let triangles: Vec<[u32; 3]> = indices
        .chunks_exact(3)
        .map(|t| [t[0], t[1], t[2]])
        .collect();
    let repaired = ops_repair(&native, &triangles, &|| false)
        .map_err(|e| crate::GeometryError::Failed(format!("mesh repair: {e}")))?;
    if repaired.triangles.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "mesh repair: the repair left no triangles".into(),
        ));
    }
    let nodes: Vec<glam::DVec3> = repaired
        .positions
        .iter()
        .map(|p| glam::DVec3::new(p.x, p.y, p.z))
        .collect();
    Body::from_triangle_soup(&nodes, &repaired.triangles)
}

/// Repair a SolidCore body's bad gaps up to `max_gap` mm
/// (`solidcore_ops::heal::repair_bad_gaps`: SmBrep Test #0-#4 Bad Gap, #61
/// and SmTrimmingTools Test #0-#2, with certified bounds; a body already
/// passing the check or not strictly better comes back as an equivalent
/// clone; the live body is unchanged).
pub fn heal_gaps(body: &Body, max_gap: f64) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::heal::repair_bad_gaps;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal gaps: the body must be on the SolidCore backend".into(),
        ));
    }
    if !max_gap.is_finite() || max_gap <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "heal gaps: max_gap must be positive and finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal gaps: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let (healed, _report) = repair_bad_gaps(&ops_body, &order, max_gap)
        .map_err(|e| crate::GeometryError::Failed(format!("heal gaps: {e}")))?;
    let Some(healed) = healed else {
        let copy = {
            let brep = crate::repr::lock_solidcore(body);
            brep.clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("heal gaps: clone: {e}")))?
        };
        return Ok(from_brep(copy));
    };
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &healed.record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("heal gaps: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The foot blend along one edge of a SolidCore body
/// (`solidcore_ops::foot_blend::foot_blend_body`): a solid bead of its own
/// (the body is only read) whose section between the two feet, measured
/// straight from the edge in the plane square to it, is the chord (`sagitta`
/// 0) or the arc rising/sinking by `sagitta` at its middle. The edge index is
/// the arena ordinal (`get_edges` order).
pub fn foot_blend(
    body: &Body,
    edge_index: usize,
    legs: [f64; 2],
    sagitta: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::foot_blend::foot_blend_body;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "foot blend: the body must be on the SolidCore backend".into(),
        ));
    }
    if !(legs.iter().all(|l| l.is_finite() && *l > 0.0) && sagitta.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "foot blend: legs must be positive finite and sagitta finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("foot blend: clone: {e}")))?
    };
    let edge_id = {
        let brep = crate::repr::lock_solidcore(body);
        edge_id_at(&brep, edge_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let ordinal = order
        .edges
        .iter()
        .position(|&e| e == edge_id)
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "foot blend: edge occurrence is outside the body's record order".into(),
            )
        })?;
    let made = foot_blend_body(&ops_body, &order, ordinal, legs, sagitta)
        .map_err(|e| crate::GeometryError::Failed(format!("foot blend: {e}")))?;
    let (record, _) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("foot blend: record: {e}")))?;
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("foot blend: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Heal curve-cusp defects of a SolidCore body
/// (`solidcore_ops::heal::heal_curve_cusps`: edges trimmed/split/refit at
/// cusps, trims healed with certified bounds). A body already passing or not
/// strictly better comes back as an equivalent clone.
pub fn heal_curve_cusps(body: &Body) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::heal::heal_curve_cusps as ops_heal;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal cusps: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal cusps: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let (healed, _report) = ops_heal(&ops_body, &order)
        .map_err(|e| crate::GeometryError::Failed(format!("heal cusps: {e}")))?;
    let Some(healed) = healed else {
        let copy = {
            let brep = crate::repr::lock_solidcore(body);
            brep.clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("heal cusps: clone: {e}")))?
        };
        return Ok(from_brep(copy));
    };
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &healed.record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("heal cusps: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Heal periodic-surface seam defects of a SolidCore body
/// (`solidcore_ops::heal::heal_periodic_seams`: near-miss, crossed and
/// missing seams on periodic surfaces without raising any tolerance).
pub fn heal_periodic_seams(body: &Body) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::heal::heal_periodic_seams as ops_heal;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal seams: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal seams: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let (healed, _report) = ops_heal(&ops_body, &order)
        .map_err(|e| crate::GeometryError::Failed(format!("heal seams: {e}")))?;
    let Some(healed) = healed else {
        let copy = {
            let brep = crate::repr::lock_solidcore(body);
            brep.clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("heal seams: clone: {e}")))?
        };
        return Ok(from_brep(copy));
    };
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &healed.record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("heal seams: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The body's round holes and bosses grouped by size
/// (`solidcore_ops::like_features::like_features` on the body's record):
/// summaries sorted by (inward, diameter, length). SolidCore bodies only.
pub fn like_features_summary(
    body: &Body,
) -> Result<Vec<crate::RoundFeatureGroup>, crate::GeometryError> {
    use solidcore_ops::like_features::like_features;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "like features: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("like features: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("like features: record: {e}")))?;
    let groups = like_features(&record)
        .map_err(|e| crate::GeometryError::Failed(format!("like features: {e}")))?;
    let mut summaries: Vec<crate::RoundFeatureGroup> = groups
        .iter()
        .filter_map(|group| {
            let first = group.first()?;
            Some(crate::RoundFeatureGroup {
                diameter: 2.0 * first.radius,
                length: first.length,
                inward: first.inward,
                count: group.len(),
            })
        })
        .collect();
    summaries.sort_by(|a, b| {
        a.inward
            .cmp(&b.inward)
            .then(a.diameter.total_cmp(&b.diameter))
            .then(a.length.total_cmp(&b.length))
    });
    Ok(summaries)
}

/// Whether `body`'s material is its own mirror image in the plane through
/// `origin` square to `normal` (`solidcore_ops::symmetry::mirror_symmetric`:
/// join, reflect, subtract; the difference must leave nothing). SolidCore
/// bodies only.
pub fn mirror_symmetric(
    body: &Body,
    origin: [f64; 3],
    normal: [f64; 3],
) -> Result<bool, crate::GeometryError> {
    use solidcore_ops::symmetry::mirror_symmetric as ops_mirror;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "mirror symmetry: the body must be on the SolidCore backend".into(),
        ));
    }
    let normal_len2 = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
    if !(origin.iter().all(|v| v.is_finite())
        && normal.iter().all(|v| v.is_finite())
        && normal_len2 > 1.0e-18)
    {
        return Err(crate::GeometryError::Invalid(
            "mirror symmetry: the plane origin/normal must be finite and the normal non-zero"
                .into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("mirror symmetry: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    ops_mirror(vec![ops_body], origin, normal)
        .map_err(|e| crate::GeometryError::Failed(format!("mirror symmetry: {e}")))
}

fn sample_seg2(seg: &solidcore_record::Seg2, out: &mut Vec<[f64; 2]>) {
    use solidcore_record::Seg2;
    match seg {
        Seg2::Line { a, b } => {
            out.push([a.x, a.y]);
            out.push([b.x, b.y]);
        }
        Seg2::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            for i in 0..=24 {
                let a = start + sweep * f64::from(i) / 24.0;
                out.push([
                    center.x + radius * a.cos(),
                    center.y + radius * a.sin(),
                ]);
            }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => {
            for i in 0..=16 {
                let t = f64::from(i) / 16.0;
                let s = 1.0 - t;
                let x = s * s * s * p0.x
                    + 3.0 * s * s * t * p1.x
                    + 3.0 * s * t * t * p2.x
                    + t * t * t * p3.x;
                let y = s * s * s * p0.y
                    + 3.0 * s * s * t * p1.y
                    + 3.0 * s * t * t * p2.y
                    + t * t * t * p3.y;
                out.push([x, y]);
            }
        }
        Seg2::Conic { a, apex, b, .. } => {
            out.push([a.x, a.y]);
            out.push([apex.x, apex.y]);
            out.push([b.x, b.y]);
        }
        Seg2::Bezier { n, p } => {
            let count = (*n as usize).min(p.len().saturating_sub(1));
            for i in 0..=count {
                out.push([p[i].x, p[i].y]);
            }
        }
    }
}

/// Lay one developable face of a SolidCore body flat (`solidcore_ops::develop::
/// flatten`) and summarize the flat: loop/edge counts, bounding box and the
/// largest certified edge bound. Face index is the arena ordinal.
pub fn develop_face_summary(
    body: &Body,
    face_index: usize,
    depth: f64,
    target: f64,
) -> Result<crate::DevelopSummary, crate::GeometryError> {
    use solidcore_ops::develop::{FlatEdge, flatten};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "develop: the body must be on the SolidCore backend".into(),
        ));
    }
    if !(depth.is_finite() && target.is_finite() && target > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "develop: depth and target must be finite and target positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("develop: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("develop: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "develop: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let flat = flatten(&record, record_face, depth, target)
        .map_err(|e| crate::GeometryError::Failed(format!("develop: {e}")))?;
    let mut points: Vec<[f64; 2]> = Vec::new();
    let mut edges = 0usize;
    for lp in &flat.loops {
        for edge in lp {
            edges += 1;
            match edge {
                FlatEdge::Seg { seg, .. } => sample_seg2(seg, &mut points),
                FlatEdge::Spans { spans, .. } => {
                    for s in spans {
                        sample_seg2(&s.seg, &mut points);
                    }
                }
                FlatEdge::Curve { curve, .. } => match curve {
                    solidcore_record::brep::Curve2::Spline { points: cps, .. } => {
                        for p in cps {
                            points.push(*p);
                        }
                    }
                    solidcore_record::brep::Curve2::RationalSpline { homogeneous, .. } => {
                        for h in homogeneous {
                            if h[2].abs() > 1.0e-12 {
                                points.push([h[0] / h[2], h[1] / h[2]]);
                            }
                        }
                    }
                },
            }
        }
    }
    if points.is_empty() {
        return Err(crate::GeometryError::Failed(
            "develop: the flat carried no sampleable edge points".into(),
        ));
    }
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for p in &points {
        for k in 0..2 {
            min[k] = min[k].min(p[k]);
            max[k] = max[k].max(p[k]);
        }
    }
    Ok(crate::DevelopSummary {
        face: record_face,
        loops: flat.loops.len(),
        edges,
        min,
        max,
        bound: flat.bound,
    })
}

/// Sample one flat edge as an ordered 2D polyline (in the flat frame): the
/// exact classes sample lines/arcs/cubics/beziers, pcurve images evaluate the
/// kernel 2D curve over its interval.
fn flat_edge_points(
    edge: &solidcore_ops::develop::FlatEdge,
    out: &mut Vec<[f64; 2]>,
) -> Result<(), crate::GeometryError> {
    use solidcore_ops::develop::FlatEdge;
    match edge {
        FlatEdge::Seg { seg, .. } => sample_seg2(seg, out),
        FlatEdge::Spans { spans, .. } => {
            for span in spans {
                if let solidcore_record::Seg2::Cubic { p0, p1, p2, p3 } = &span.seg {
                    for i in 0..=8 {
                        let t = f64::from(i) / 8.0;
                        let s = 1.0 - t;
                        out.push([
                            s * s * s * p0.x
                                + 3.0 * s * s * t * p1.x
                                + 3.0 * s * t * t * p2.x
                                + t * t * t * p3.x,
                            s * s * s * p0.y
                                + 3.0 * s * s * t * p1.y
                                + 3.0 * s * t * t * p2.y
                                + t * t * t * p3.y,
                        ]);
                    }
                } else {
                    sample_seg2(&span.seg, out);
                }
            }
        }
        FlatEdge::Curve { curve, .. } => {
            let interval = curve.interval().ok_or_else(|| {
                crate::GeometryError::Failed("develop: a flat pcurve has no interval".into())
            })?;
            let kernel_curve = solidcore_convert::curve2(curve);
            for i in 0..=16 {
                let t = interval[0] + (interval[1] - interval[0]) * f64::from(i) / 16.0;
                let p = kernel_curve.eval(t).ok_or_else(|| {
                    crate::GeometryError::Failed(
                        "develop: a flat pcurve did not evaluate".into(),
                    )
                })?;
                out.push(p);
            }
        }
    }
    Ok(())
}

/// Lay one developable face of a SolidCore body flat and build a planar
/// sheet in the XY plane (z = 0) from every flat loop
/// (`solidcore_ops::develop::flatten` + the kernel planar-face builder:
/// nested loops become void holes). Curved flat edges are polyline-sampled
/// (arcs 24 segments, cubics 16, pcurves 16).
pub fn develop_face_sheet(
    body: &Body,
    face_index: usize,
    depth: f64,
    target: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::develop::flatten;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "develop: the body must be on the SolidCore backend".into(),
        ));
    }
    if !(depth.is_finite() && target.is_finite() && target > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "develop: depth and target must be finite and target positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("develop: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("develop: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "develop: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let flat = flatten(&record, record_face, depth, target)
        .map_err(|e| crate::GeometryError::Failed(format!("develop: {e}")))?;
    if flat.loops.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "develop: the flat carries no loops".into(),
        ));
    }
    // Every loop becomes a closed polygon on z = 0; the kernel's planar-face
    // builder nests them (outer loops surround faces, loops directly inside
    // them voids, any order and orientation).
    let mut segments: Vec<crate::ProfileSegment> = Vec::new();
    for lp in &flat.loops {
        let mut points: Vec<[f64; 2]> = Vec::new();
        for edge in lp {
            let mut edge_points = Vec::new();
            flat_edge_points(edge, &mut edge_points)?;
            for p in edge_points {
                if points.last().is_some_and(|last| {
                    (last[0] - p[0]).abs() < 1e-9 && (last[1] - p[1]).abs() < 1e-9
                }) {
                    continue;
                }
                points.push(p);
            }
        }
        if points.len() >= 2 {
            let first = points[0];
            let last = *points.last().expect("non-empty");
            if (first[0] - last[0]).abs() < 1e-9 && (first[1] - last[1]).abs() < 1e-9 {
                points.pop();
            }
        }
        if points.len() < 3 {
            return Err(crate::GeometryError::Invalid(
                "develop: a flat loop carries fewer than three points".into(),
            ));
        }
        for i in 0..points.len() {
            let a = points[i];
            let b = points[(i + 1) % points.len()];
            segments.push(crate::ProfileSegment::Line {
                p0: glam::DVec3::new(a[0], a[1], 0.0),
                p1: glam::DVec3::new(b[0], b[1], 0.0),
            });
        }
    }
    let mut k = kernel();
    let curves = profile_curves(&k, &segments)?;
    let brep = solidcore::primitive::api_trim_ops::create_planar_faces(&mut k, &curves)
        .map_err(|e| crate::GeometryError::Failed(format!("develop: planar sheet: {e}")))?;
    Ok(from_brep(brep))
}

/// Lay several connected developable faces of a SolidCore body flat together
/// and build one planar sheet in the XY plane (z = 0) from their flat loops
/// (`solidcore_ops::develop::flatten_faces` + `create_planar_faces`): each
/// loop becomes a closed polygon; the kernel's planar builder nests them.
pub fn develop_faces_sheet(
    body: &Body,
    faces: &[usize],
    depth: f64,
    target: f64,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::develop::flatten_faces;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "develop faces sheet: the body must be on the SolidCore backend".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "develop faces sheet: no faces given".into(),
        ));
    }
    if !(depth.is_finite() && target.is_finite() && target > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "develop faces sheet: depth and target must be finite and target positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("develop faces sheet: clone: {e}")))?
    };
    let fids: Vec<solidcore::FaceId> = {
        let brep = crate::repr::lock_solidcore(body);
        faces
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("develop faces sheet: record: {e}")))?;
    let mut record_faces = Vec::with_capacity(fids.len());
    for (k, fid) in fids.iter().enumerate() {
        let rf = order.record_faces().get(fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "develop faces sheet: face occurrence {} is outside the body's record order",
                faces[k]
            ))
        })? as usize;
        record_faces.push(rf);
    }
    let flats = flatten_faces(&record, &record_faces, depth, target)
        .map_err(|e| crate::GeometryError::Failed(format!("develop faces sheet: {e}")))?;
    let mut segments: Vec<crate::ProfileSegment> = Vec::new();
    for flat in &flats {
        for lp in &flat.loops {
            let mut points: Vec<[f64; 2]> = Vec::new();
            for edge in lp {
                let mut edge_points = Vec::new();
                flat_edge_points(edge, &mut edge_points)?;
                for p in edge_points {
                    if points.last().is_some_and(|last| {
                        (last[0] - p[0]).abs() < 1e-9 && (last[1] - p[1]).abs() < 1e-9
                    }) {
                        continue;
                    }
                    points.push(p);
                }
            }
            if points.len() >= 2 {
                let first = points[0];
                let last = *points.last().expect("non-empty");
                if (first[0] - last[0]).abs() < 1e-9 && (first[1] - last[1]).abs() < 1e-9 {
                    points.pop();
                }
            }
            if points.len() < 3 {
                return Err(crate::GeometryError::Invalid(
                    "develop faces sheet: a flat loop carries fewer than three points".into(),
                ));
            }
            for i in 0..points.len() {
                let a = points[i];
                let b = points[(i + 1) % points.len()];
                segments.push(crate::ProfileSegment::Line {
                    p0: glam::DVec3::new(a[0], a[1], 0.0),
                    p1: glam::DVec3::new(b[0], b[1], 0.0),
                });
            }
        }
    }
    if segments.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "develop faces sheet: the flats carry no loops".into(),
        ));
    }
    let mut k = kernel();
    let curves = profile_curves(&k, &segments)?;
    let brep = solidcore::primitive::api_trim_ops::create_planar_faces(&mut k, &curves)
        .map_err(|e| crate::GeometryError::Failed(format!("develop faces sheet: planar sheet: {e}")))?;
    Ok(from_brep(brep))
}

/// Run the SolidCore full-body check on `body` at `level` (`basic` /
/// `geometry` / `all`; `solidcore_ops::check::CheckLevel`) and summarize the
/// failures. SolidCore bodies only.
pub fn check_body(
    body: &Body,
    level: &str,
) -> Result<crate::CheckSummary, crate::GeometryError> {
    use solidcore_ops::check::CheckLevel;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "check: the body must be on the SolidCore backend".into(),
        ));
    }
    let check_level = match level.trim().to_ascii_lowercase().as_str() {
        "basic" => CheckLevel::Basic,
        "geometry" | "" => CheckLevel::Geometry,
        "all" => CheckLevel::All,
        other => {
            return Err(crate::GeometryError::Invalid(format!(
                "check: unknown level '{other}' (basic/geometry/all)"
            )))
        }
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("check: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let report = ops_body
        .check(check_level)
        .map_err(|e| crate::GeometryError::Failed(format!("check: {e}")))?;
    Ok(crate::CheckSummary {
        failures: report.failures,
        text: report.text,
    })
}

/// The control-net summary of a face (`solidcore_ops::surface_cvs::face_net`):
/// grid dimensions, degrees, knot lengths, clamped/periodic flags, tie groups,
/// rationality and natural domain. Face index is the arena ordinal.
pub fn face_net_summary(
    body: &Body,
    face_index: usize,
) -> Result<crate::SurfaceNetSummary, crate::GeometryError> {
    use solidcore_ops::surface_cvs::face_net;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face net: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face net: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face net: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face net: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let net = face_net(&record, record_face)
        .map_err(|e| crate::GeometryError::Failed(format!("face net: {e}")))?;
    Ok(crate::SurfaceNetSummary {
        rows: net.rows,
        cols: net.cols,
        degree: net.degree,
        knots: [net.knots[0].len(), net.knots[1].len()],
        clamped: net.clamped,
        periodic: net.periodic,
        ties: net.ties.len(),
        rational: !net.weights.is_empty(),
        domain: net.domain,
    })
}

/// The control-point grid positions of one face of a SolidCore body
/// (`solidcore_ops::surface_cvs::face_net`, row-major u then v: point
/// `i * cols + j` is grid position `(i, j)`; a plane/analytic face is read
/// through its exact editable sheet). Read-only.
pub fn face_net_points(
    body: &Body,
    face_index: usize,
) -> Result<Vec<[f64; 3]>, crate::GeometryError> {
    use solidcore_ops::surface_cvs::face_net;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face net points: the body must be on the SolidCore backend".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face net points: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face net points: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face net points: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let net = face_net(&record, record_face)
        .map_err(|e| crate::GeometryError::Failed(format!("face net points: {e}")))?;
    Ok(net.points)
}

/// Move control points of a face by deltas (`solidcore_ops::surface_cvs::
/// move_face_cvs`): each move `(u_i, v_j, delta)` targets the surface's
/// control point at grid position `(u_i, v_j)` and moves it by `delta` (its
/// tied twins follow; the test's face/edge indices stay valid and adjacent
/// edges are rebuilt). Returns the modified body. SolidCore bodies only.
pub fn move_face_cvs_delta(
    body: &Body,
    face_index: usize,
    moves: &[(usize, usize, [f64; 3])],
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::surface_cvs::{face_net, move_face_cvs};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "move cv: the body must be on the SolidCore backend".into(),
        ));
    }
    if moves.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "move cv: no control-point moves given".into(),
        ));
    }
    if moves
        .iter()
        .any(|(_, _, d)| d.iter().any(|v| !v.is_finite()))
    {
        return Err(crate::GeometryError::Invalid(
            "move cv: move deltas must be finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("move cv: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("move cv: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "move cv: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let net = face_net(&record, record_face)
        .map_err(|e| crate::GeometryError::Failed(format!("move cv: net: {e}")))?;
    let mut absolute: Vec<((usize, usize), [f64; 3])> = Vec::with_capacity(moves.len());
    for &(i, j, [dx, dy, dz]) in moves {
        if i >= net.rows || j >= net.cols {
            return Err(crate::GeometryError::Invalid(format!(
                "move cv: control point ({i}, {j}) is outside the {} x {} net",
                net.rows, net.cols
            )));
        }
        let idx = i * net.cols + j;
        let p = net.points.get(idx).copied().ok_or_else(|| {
            crate::GeometryError::Invalid("move cv: control point missing".into())
        })?;
        absolute.push(((i, j), [p[0] + dx, p[1] + dy, p[2] + dz]));
    }
    let moved = move_face_cvs(&record, record_face, &absolute)
        .map_err(|e| crate::GeometryError::Failed(format!("move cv: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &moved, false)
        .map_err(|e| crate::GeometryError::Failed(format!("move cv: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Rebuild a one-face SolidCore sheet to a new B-spline degree and span
/// count (`solidcore_ops::surface_cvs::rebuild`): the surface is refitted
/// through its boundary rows and certified within `tol`. Returns the new
/// body and the kernel's certified distance bound. SolidCore bodies only.
pub fn rebuild_surface_sheet(
    body: &Body,
    deg_u: usize,
    deg_v: usize,
    spans_u: usize,
    spans_v: usize,
    tol: f64,
) -> Result<(Body, f64), crate::GeometryError> {
    use solidcore_ops::surface_cvs::rebuild;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "surface rebuild: the body must be on the SolidCore backend".into(),
        ));
    }
    if !(tol.is_finite() && tol >= 0.0) {
        return Err(crate::GeometryError::Invalid(
            "surface rebuild: tolerance must be finite and non-negative".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("surface rebuild: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("surface rebuild: record: {e}")))?;
    let (made, bound) = rebuild(&record, deg_u, deg_v, spans_u, spans_v, tol).map_err(|e| {
        crate::GeometryError::Failed(format!("surface rebuild: {e}"))
    })?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &made, false)
        .map_err(|e| crate::GeometryError::Failed(format!("surface rebuild: rebuild: {e}")))?;
    Ok((from_brep(out), bound))
}

/// Match a one-face SolidCore sheet's record `edge` to its own mirror in the
/// given plane (`solidcore_ops::surface_cvs::match_plane`). SolidCore only.
#[allow(clippy::too_many_arguments)]
pub fn match_surface_plane(
    body: &Body,
    edge: usize,
    plane_origin: [f64; 3],
    plane_normal: [f64; 3],
    order: crate::SurfaceMatchOrder,
    rows: usize,
    blend: f64,
    held: crate::SurfaceSeamBounds,
) -> Result<(Body, crate::SurfaceSeamBounds), crate::GeometryError> {
    use solidcore_ops::surface_cvs::{match_plane, MatchOrder, MatchRows, MirrorPlane, SeamBounds};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "surface match plane: the body must be on the SolidCore backend".into(),
        ));
    }
    if !plane_origin.iter().all(|v| v.is_finite())
        || !plane_normal.iter().all(|v| v.is_finite())
        || !blend.is_finite()
        || ![held.gap, held.angle, held.curvature]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
    {
        return Err(crate::GeometryError::Invalid(
            "surface match plane: values must be finite and held bounds non-negative".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self().map_err(|e| {
            crate::GeometryError::Failed(format!("surface match plane: clone: {e}"))
        })?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("surface match plane: record: {e}"))
    })?;
    let order = match order {
        crate::SurfaceMatchOrder::G0 => MatchOrder::G0,
        crate::SurfaceMatchOrder::G1 => MatchOrder::G1,
        crate::SurfaceMatchOrder::G2 => MatchOrder::G2,
    };
    let (made, seam) = match_plane(
        &record,
        edge,
        MirrorPlane {
            origin: plane_origin,
            normal: plane_normal,
        },
        order,
        MatchRows { rows, blend },
        SeamBounds {
            gap: held.gap,
            angle: held.angle,
            curvature: held.curvature,
        },
    )
    .map_err(|e| crate::GeometryError::Failed(format!("surface match plane: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &made, false).map_err(|e| {
        crate::GeometryError::Failed(format!("surface match plane: rebuild: {e}"))
    })?;
    Ok((
        from_brep(out),
        crate::SurfaceSeamBounds {
            gap: seam.gap,
            angle: seam.angle,
            curvature: seam.curvature,
        },
    ))
}

/// Match a one-face SolidCore sheet's record `edge` to record edge
/// `target_edge` of another sheet `other` (`solidcore_ops::surface_cvs::match_edge`).
/// SolidCore only.
#[allow(clippy::too_many_arguments)]
pub fn match_surface_edge(
    body: &Body,
    edge: usize,
    other: &Body,
    target_edge: usize,
    order: crate::SurfaceMatchOrder,
    rows: usize,
    blend: f64,
    held: crate::SurfaceSeamBounds,
) -> Result<(Body, crate::SurfaceSeamBounds), crate::GeometryError> {
    use solidcore_ops::surface_cvs::{match_edge, MatchOrder, MatchRows, SeamBounds};
    if !is_solidcore(body) || !is_solidcore(other) {
        return Err(crate::GeometryError::Invalid(
            "surface match edge: both bodies must be on the SolidCore backend".into(),
        ));
    }
    if !blend.is_finite()
        || ![held.gap, held.angle, held.curvature]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
    {
        return Err(crate::GeometryError::Invalid(
            "surface match edge: values must be finite and held bounds non-negative".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("surface match edge: clone: {e}")))?
    };
    let other_one = {
        let brep = crate::repr::lock_solidcore(other);
        brep.clone_standing_for_self().map_err(|e| {
            crate::GeometryError::Failed(format!("surface match edge: target clone: {e}"))
        })?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("surface match edge: record: {e}")))?;
    let ops_other = solidcore_ops::body::Body::from_kernel(other_one);
    let (other_record, _other_order) = ops_other.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("surface match edge: target record: {e}"))
    })?;
    let order = match order {
        crate::SurfaceMatchOrder::G0 => MatchOrder::G0,
        crate::SurfaceMatchOrder::G1 => MatchOrder::G1,
        crate::SurfaceMatchOrder::G2 => MatchOrder::G2,
    };
    let (made, seam) = match_edge(
        &record,
        edge,
        &other_record,
        target_edge,
        order,
        MatchRows { rows, blend },
        SeamBounds {
            gap: held.gap,
            angle: held.angle,
            curvature: held.curvature,
        },
    )
    .map_err(|e| crate::GeometryError::Failed(format!("surface match edge: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &made, false).map_err(|e| {
        crate::GeometryError::Failed(format!("surface match edge: rebuild: {e}"))
    })?;
    Ok((
        from_brep(out),
        crate::SurfaceSeamBounds {
            gap: seam.gap,
            angle: seam.angle,
            curvature: seam.curvature,
        },
    ))
}

/// Move control-net picks of one face of a SolidCore body by `delta`
/// (`solidcore_ops::surface_cvs::move_face_net`): picked rows/columns/points
/// move by `delta`, optionally neighbours within `falloff` radius by their
/// weight; ties follow, edges and neighbours are rebuilt. Returns the modified
/// body; the source is only read.
pub fn move_face_net_delta(
    body: &Body,
    face_index: usize,
    picks: &crate::CvNetPicks,
    delta: [f64; 3],
    falloff: Option<(u32, crate::CvFalloffShape)>,
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::surface_cvs::{Falloff, Picks, Shape, move_face_net};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "move face net: the body must be on the SolidCore backend".into(),
        ));
    }
    if delta.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "move face net: delta must be finite".into(),
        ));
    }
    let ops_picks = match picks {
        crate::CvNetPicks::Rows(r) => Picks::Rows(r.clone()),
        crate::CvNetPicks::Columns(c) => Picks::Columns(c.clone()),
        crate::CvNetPicks::Cvs(p) => Picks::Cvs(p.clone()),
    };
    let empty = match &ops_picks {
        Picks::Rows(v) | Picks::Columns(v) => v.is_empty(),
        Picks::Cvs(v) => v.is_empty(),
    };
    if empty {
        return Err(crate::GeometryError::Invalid(
            "move face net: no picks given".into(),
        ));
    }
    let falloff = falloff.map(|(radius, shape)| Falloff {
        radius,
        shape: match shape {
            crate::CvFalloffShape::Linear => Shape::Linear,
            crate::CvFalloffShape::Smooth => Shape::Smooth,
        },
    });
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("move face net: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("move face net: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "move face net: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let moved = move_face_net(&record, record_face, &ops_picks, delta, falloff)
        .map_err(|e| crate::GeometryError::Failed(format!("move face net: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &moved, false)
        .map_err(|e| crate::GeometryError::Failed(format!("move face net: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Merge co-surface faces of a SolidCore body across their shared edges
/// (`solidcore_ops::stitch::merge_faces`): faces the kernel can join into
/// one, e.g. coplanar neighbours of a boolean union or the halves of a
/// split face. `keep_edges` are record edge indices the merge must not
/// cross (empty: the kernel decides every edge). Returns the merged body;
/// the source is only read.
pub fn merge_faces_on(
    body: &Body,
    keep_edges: &[usize],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "merge faces needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        crate::solidcore::clone_operand(&brep)
            .map_err(|e| crate::GeometryError::Failed(format!("merge faces: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("merge faces: record: {e}")))?;
    let merged = solidcore_ops::stitch::merge_faces(ops_body, &order, keep_edges)
        .map_err(|e| crate::GeometryError::Failed(format!("merge faces: {e}")))?;
    let (record, _order) = merged
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("merge faces: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("merge faces: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The open (free) edges of a SolidCore body: record edge indices used by
/// exactly one face (`solidcore_ops::stitch::open_edges`, ascending). A
/// closed manifold solid answers none; an opened shell answers its boundary.
pub fn open_edges_on(body: &Body) -> Result<Vec<usize>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "open edges needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("open edges: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    solidcore_ops::stitch::open_edges(&ops_body)
        .map_err(|e| crate::GeometryError::Failed(format!("open edges: {e}")))
}

/// Seam continuity of a SolidCore body: edges that bound two faces (or the
/// requested record edges), measured at `stations` stations against the five
/// order tolerances (`solidcore_ops::continuity::Body::continuity_report`).
/// The body is only read.
pub fn seam_continuity(
    body: &Body,
    edges: &[usize],
    stations: usize,
    tolerances: crate::SeamContinuityTolerances,
) -> Result<crate::SeamContinuitySummary, crate::GeometryError> {
    use solidcore_ops::continuity::{ContinuityTolerances, G1AllAlong, MAX_STATIONS, MIN_STATIONS};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "seam continuity needs a SolidCore body".into(),
        ));
    }
    if !(MIN_STATIONS..=MAX_STATIONS).contains(&stations) {
        return Err(crate::GeometryError::Invalid(format!(
            "seam continuity: stations must be in {MIN_STATIONS}..={MAX_STATIONS}, got {stations}"
        )));
    }
    let tol = [
        tolerances.gap_mm,
        tolerances.angle_rad,
        tolerances.curvature_per_mm,
        tolerances.curvature_change_per_mm2,
        tolerances.curvature_change_rate_per_mm3,
    ];
    if tol.iter().any(|t| !t.is_finite() || *t < 0.0) {
        return Err(crate::GeometryError::Invalid(
            "seam continuity: tolerances must be finite and non-negative".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("seam continuity: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("seam continuity: record: {e}")))?
        .1;
    let report = ops_body
        .continuity_report(
            &order,
            edges,
            stations,
            ContinuityTolerances {
                gap_mm: tolerances.gap_mm,
                angle_rad: tolerances.angle_rad,
                curvature_per_mm: tolerances.curvature_per_mm,
                curvature_change_per_mm2: tolerances.curvature_change_per_mm2,
                curvature_change_rate_per_mm3: tolerances.curvature_change_rate_per_mm3,
            },
        )
        .map_err(|e| crate::GeometryError::Failed(format!("seam continuity: {e}")))?;
    let seams = report
        .seams
        .into_iter()
        .map(|seam| {
            let mut w = [0.0f64; 5];
            for (o, slot) in w.iter_mut().enumerate() {
                let idx = seam.worst[o];
                if let Some(st) = seam.stations.get(idx) {
                    *slot = match o {
                        0 => st.gap_mm,
                        1 => st.normal_angle_rad,
                        2 => st.curvature_jump_per_mm,
                        3 => st.curvature_change_jump_per_mm2,
                        _ => st.curvature_change_rate_jump_per_mm3,
                    };
                }
            }
            let g1 = match seam.g1_all_along {
                G1AllAlong::Tangent => crate::SeamG1AllAlong::Tangent,
                G1AllAlong::NotTangent => crate::SeamG1AllAlong::NotTangent,
                G1AllAlong::Undecided => crate::SeamG1AllAlong::Undecided,
                G1AllAlong::NotDecided(_) => crate::SeamG1AllAlong::NotDecided,
            };
            crate::SeamContinuityEntry {
                edge: seam.edge,
                stations: seam.stations.len(),
                order_at_stations: seam.order_at_stations,
                g1_all_along: g1,
                worst: w,
            }
        })
        .collect();
    Ok(crate::SeamContinuitySummary {
        seams,
        unmeasured: report.unmeasured,
    })
}

/// The record-order vertex positions of a SolidCore body (`to_record`'s
/// vertex list): index i here is record vertex i, the index
/// [`join_edges_at_vertices`] takes. The body is only read.
pub fn vertex_positions(body: &Body) -> Result<Vec<[f64; 3]>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "vertex positions need a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("vertex positions: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("vertex positions: record: {e}")))?;
    Ok(record.vertices.iter().map(|v| v.point).collect())
}

/// The curvature comb of one record edge of a SolidCore body
/// (`solidcore_ops::continuity::Body::edge_comb`): `teeth` teeth at even
/// steps of the edge curve over the edge, the ends included, each carrying
/// the kernel's curvature vector. The body is only read.
pub fn edge_comb(
    body: &Body,
    edge: usize,
    teeth: usize,
) -> Result<Vec<crate::EdgeCombTooth>, crate::GeometryError> {
    use solidcore_ops::continuity::{MAX_COMB_TEETH, MIN_COMB_TEETH};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "edge comb needs a SolidCore body".into(),
        ));
    }
    if !(MIN_COMB_TEETH..=MAX_COMB_TEETH).contains(&teeth) {
        return Err(crate::GeometryError::Invalid(format!(
            "edge comb: teeth must be in {MIN_COMB_TEETH}..={MAX_COMB_TEETH}, got {teeth}"
        )));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("edge comb: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("edge comb: record: {e}")))?
        .1;
    let comb = ops_body
        .edge_comb(&order, edge, teeth)
        .map_err(|e| crate::GeometryError::Failed(format!("edge comb: {e}")))?;
    Ok(comb
        .into_iter()
        .map(|t| crate::EdgeCombTooth {
            at: t.at,
            curvature: t.curvature,
        })
        .collect())
}

/// Remove a round, or a chain of adjacent rounds, from a SolidCore body
/// (`solidcore_ops::blend::delete_fillet_chain`): the fillet faces named by
/// record face index are removed and the neighbouring faces heal across the
/// gap to restore the sharp edge. A face the kernel does not recognize as a
/// removable fillet is an error. Returns the healed body; the source is only
/// read.
pub fn delete_fillet_chain_on(
    body: &Body,
    faces: &[usize],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "delete fillet needs a SolidCore body".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "delete fillet: no faces given".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("delete fillet: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("delete fillet: record: {e}")))?;
    let removed = solidcore_ops::blend::delete_fillet_chain(&ops_body, &order, faces)
        .map_err(|e| crate::GeometryError::Failed(format!("delete fillet: {e}")))?
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "delete fillet: the kernel does not recognize a removable fillet in the selection"
                    .into(),
            )
        })?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &removed.record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("delete fillet: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Check the control net of one face of a SolidCore body
/// (`solidcore_ops::surface_cvs::face_net_check`: the kernel's findings on
/// the net — nearly coincident point pairs, uneven crease runs — and the
/// knots removable within `tol`). The face must lie on a B-spline surface of
/// its own (a plane or analytic face is refused by kind). Read-only.
pub fn face_net_check_summary(
    body: &Body,
    face_index: usize,
    max_points: usize,
    tol: f64,
) -> Result<crate::NetCheckSummary, crate::GeometryError> {
    use solidcore_ops::surface_cvs::{NetRefusal, face_net_check};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face net check: the body must be on the SolidCore backend".into(),
        ));
    }
    if max_points == 0 {
        return Err(crate::GeometryError::Invalid(
            "face net check: max_points must be positive".into(),
        ));
    }
    if !tol.is_finite() || tol <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "face net check: tolerance must be finite and positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face net check: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face net check: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face net check: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let check = face_net_check(&record, record_face, max_points, tol).map_err(|e| match e {
        NetRefusal::NoFace { face, faces } => crate::GeometryError::Invalid(format!(
            "face net check: face {face} is past the record's {faces} faces"
        )),
        NetRefusal::NotSpline { kind } => crate::GeometryError::Invalid(format!(
            "face net check: the face's surface is a {kind}, not a B-spline surface of its own"
        )),
        NetRefusal::TooLarge { count, max } => crate::GeometryError::Invalid(format!(
            "face net check: the net has {count} points, above the {max} limit"
        )),
        NetRefusal::Unreadable => {
            crate::GeometryError::Failed("face net check: the net is unreadable".into())
        }
        NetRefusal::Trimmed => crate::GeometryError::Invalid(
            "face net check: the face is trimmed on its surface".into(),
        ),
        NetRefusal::Periodic => crate::GeometryError::Invalid(
            "face net check: a knot vector is periodic".into(),
        ),
        NetRefusal::Unclamped => crate::GeometryError::Invalid(
            "face net check: a knot vector is unclamped".into(),
        ),
    })?;
    use solidcore_ops::surface_cvs::{KnotCheck, KnotSkip};
    let knots = match check.knots {
        KnotCheck::Removable {
            removed,
            count,
            bound,
        } => {
            let pairs = |list: &[solidcore_ops::surface_cvs::RemovedKnot]| {
                list.iter().map(|r| (r.value, r.times)).collect::<Vec<_>>()
            };
            crate::NetKnotCheck::Removable {
                removed_u: pairs(&removed[0]),
                removed_v: pairs(&removed[1]),
                count,
                bound,
            }
        }
        KnotCheck::NoneRemovable => crate::NetKnotCheck::NoneRemovable,
        KnotCheck::Skipped(reason) => crate::NetKnotCheck::Skipped(
            match reason {
                KnotSkip::Rational => "rational surface",
                KnotSkip::Unclamped => "unclamped knots",
                KnotSkip::Tolerance => "non-positive tolerance",
                KnotSkip::PastTolerance => "certified bound past tolerance",
                KnotSkip::Failed => "kernel refused the removal",
            }
            .to_string(),
        ),
    };
    Ok(crate::NetCheckSummary {
        rows: check.net.net.rows,
        cols: check.net.net.cols,
        rational: check.net.rational,
        trimmed: check.net.trimmed,
        spacing: check.findings.spacing,
        near_pairs: check.findings.near.len(),
        near_truncated: check.findings.near_truncated,
        crease_runs: check.findings.creases.len(),
        knots,
    })
}

/// Lay one weld bead along the record edges `edges` of a SolidCore body
/// (`solidcore_ops::bead::weld_body`): one bead body along the edges as one
/// weld, sized by the two legs `leg_a`, `leg_b` (mm, positive) with arc
/// sagitta over the chord (`sagitta` 0 = flat chord), along the optional
/// spans (fractions `[from, to]` of each edge's length, ascending; empty =
/// the whole edge) with square ends. The source body is only read; the bead
/// is a separate body.
pub fn weld_bead_body(
    body: &Body,
    edges: &[usize],
    leg_a: f64,
    leg_b: f64,
    sagitta: f64,
    spans: &[[f64; 2]],
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::bead::{BeadFace, End, Run, Size, weld_body};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "weld bead needs a SolidCore body".into(),
        ));
    }
    if edges.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "weld bead: no edges given".into(),
        ));
    }
    if !(leg_a.is_finite() && leg_a > 0.0 && leg_b.is_finite() && leg_b > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "weld bead: legs must be positive and finite".into(),
        ));
    }
    if !sagitta.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "weld bead: sagitta must be finite".into(),
        ));
    }
    for span in spans {
        if !(span[0].is_finite()
            && span[1].is_finite()
            && span[0] >= 0.0
            && span[0] < span[1]
            && span[1] <= 1.0)
        {
            return Err(crate::GeometryError::Invalid(
                "weld bead: each span must be [from, to] with 0 <= from < to <= 1".into(),
            ));
        }
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("weld bead: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead: record: {e}")))?;
    let runs: Vec<Run> = edges
        .iter()
        .map(|&edge| Run {
            edge,
            faces: None,
            size: Size::Legs([leg_a, leg_b]),
        })
        .collect();
    let made = weld_body(
        &ops_body,
        &order,
        &runs,
        BeadFace::Arc(sagitta),
        spans,
        [End::Square; 2],
    )
    .map_err(|e| crate::GeometryError::Failed(format!("weld bead: {e}")))?;
    let (record, _order) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Read the facing wall pairs among the record faces `faces` of a SolidCore
/// body (empty: every face) with the kernel's wall reader
/// (`solidcore_ops::offset_wall::offset_walls`): each pair's thickness range,
/// offset-wall relation, whole-sides flag and refusal words.
#[allow(clippy::too_many_arguments)]
pub fn wall_pairs(
    body: &Body,
    faces: &[usize],
    min_thickness: f64,
    max_thickness: f64,
    max_draft_degrees: f64,
    slack: f64,
    tolerance: f64,
) -> Result<Vec<crate::WallPairSummary>, crate::GeometryError> {
    use solidcore_ops::offset_wall::{OffsetWall, WallLimits, WallRelation, offset_walls};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "wall pairs needs a SolidCore body".into(),
        ));
    }
    let limits = WallLimits {
        min_thickness,
        max_thickness,
        max_draft_degrees,
        slack,
        tolerance,
        tolerance_share: 0.0,
    };
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("wall pairs: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("wall pairs: record: {e}")))?;
    let list: Vec<usize> = if faces.is_empty() {
        (0..record.faces.len()).collect()
    } else {
        faces.to_vec()
    };
    let found = offset_walls(&ops_body, &order, &list, &[], &limits).map_err(|e| match e {
        solidcore_ops::Error::Argument => {
            crate::GeometryError::Invalid("wall pairs: bad faces or limits".into())
        }
        other => crate::GeometryError::Failed(format!("wall pairs: {other}")),
    })?;
    let convert = |wall: OffsetWall| -> crate::WallPairSummary {
        let relation = match wall.relation {
            WallRelation::Exact { thickness, bound } => {
                crate::WallRelationSummary::Exact { thickness, bound }
            }
            WallRelation::Certified { thickness, bound } => {
                crate::WallRelationSummary::Certified { thickness, bound }
            }
            WallRelation::Unproved => crate::WallRelationSummary::Unproved,
        };
        crate::WallPairSummary {
            faces: wall.faces,
            thickness: wall.thickness,
            relation,
            whole: wall.sides[0].whole() && wall.sides[1].whole(),
            refused: wall.refused,
        }
    };
    Ok(found.into_iter().map(convert).collect())
}

/// Split record edges of a SolidCore body at points on them
/// (`solidcore_ops::trim::split_edges_at`): each `(edge, point)` puts a
/// vertex at the point strictly inside that edge and makes the edge two
/// pieces on its own curve; faces and other edges stay unchanged. Returns
/// the new body; the source is only read. A point that cuts no edge is an
/// error.
pub fn split_edges_at_points(
    body: &Body,
    cuts: &[(usize, [f64; 3])],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "split edge needs a SolidCore body".into(),
        ));
    }
    if cuts.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "split edge: no cuts given".into(),
        ));
    }
    if cuts.iter().any(|(_, p)| p.iter().any(|v| !v.is_finite())) {
        return Err(crate::GeometryError::Invalid(
            "split edge: points must be finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split edge: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split edge: record: {e}")))?;
    let split = solidcore_ops::trim::split_edges_at(&ops_body, &order, cuts)
        .map_err(|e| crate::GeometryError::Failed(format!("split edge: {e}")))?
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "split edge: no point lies strictly inside its edge".into(),
            )
        })?;
    let (record, _order) = split
        .0
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split edge: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("split edge: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Join the two collinear/tangent edges meeting at each record vertex in
/// `vertices` (`solidcore_ops::stitch::join_edges_at`: a vertex of exactly
/// two edges, no pole or seam, leaving in one direction or agreeing to second
/// order). Returns the joined body; the source is only read. A vertex that is
/// not such a join is an error.
pub fn join_edges_at_vertices(
    body: &Body,
    vertices: &[usize],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "join edges needs a SolidCore body".into(),
        ));
    }
    if vertices.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "join edges: no vertices given".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("join edges: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("join edges: record: {e}")))?;
    let (joined, _history) = solidcore_ops::stitch::join_edges_at(&ops_body, &order, vertices)
        .map_err(|e| crate::GeometryError::Failed(format!("join edges: {e}")))?;
    let (record, _order) = joined
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("join edges: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("join edges: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Pick the face, edge and vertex nearest `point` of a SolidCore body within
/// `tolerance` (`solidcore_ops::pick::{faces, edges, vertices}`): each result
/// is the nearest entity's index in its native list, `Miss` beyond the
/// tolerance or `Ambiguous` where two tie. The body is only read.
pub fn pick_summary(
    body: &Body,
    point: [f64; 3],
    tolerance: f64,
) -> Result<crate::PickSummary, crate::GeometryError> {
    use solidcore_ops::pick::{Miss, Picked, edges, faces, vertices};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "pick needs a SolidCore body".into(),
        ));
    }
    if point.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "pick: point must be finite".into(),
        ));
    }
    if !tolerance.is_finite() || tolerance <= 0.0 || tolerance >= 1.0e6 {
        return Err(crate::GeometryError::Invalid(
            "pick: tolerance must be finite, positive and below 1e6".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("pick: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let convert = |picked: Picked| match picked {
        Ok(mut idx) if idx.len() == 1 => crate::PickOutcome::Hit(idx.remove(0)),
        Ok(_) => crate::PickOutcome::Miss,
        Err(Miss::None(_)) => crate::PickOutcome::Miss,
        Err(Miss::Ambiguous(_)) => crate::PickOutcome::Ambiguous,
    };
    let face = convert(faces(&ops_body, &[point], tolerance).map_err(|e| {
        crate::GeometryError::Failed(format!("pick face: {e}"))
    })?);
    let edge = convert(edges(&ops_body, &[point], tolerance).map_err(|e| {
        crate::GeometryError::Failed(format!("pick edge: {e}"))
    })?);
    let vertex = convert(vertices(&ops_body, &[point], tolerance).map_err(|e| {
        crate::GeometryError::Failed(format!("pick vertex: {e}"))
    })?);
    Ok(crate::PickSummary {
        face,
        edge,
        vertex,
    })
}

/// The record face a point lies on, classified against the body within `reach`
/// (`solidcore_ops::pick::Body::face_at`: the kernel's point classification,
/// never a face guessed by nearness): `None` for a point off the body or on an
/// edge/vertex (more than one face). Read-only.
pub fn face_at_point(
    body: &Body,
    point: [f64; 3],
    reach: f64,
) -> Result<Option<usize>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face at point needs a SolidCore body".into(),
        ));
    }
    if point.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "face at point: point must be finite".into(),
        ));
    }
    if !reach.is_finite() || reach <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "face at point: reach must be finite and positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face at point: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face at point: record: {e}")))?;
    ops_body
        .face_at(&order, point, reach)
        .map_err(|e| crate::GeometryError::Failed(format!("face at point: {e}")))
}

/// Grow record faces `faces` of a SolidCore body across every shared edge the
/// kernel proves continues one surface with the same outward side
/// (`solidcore_ops::pick::Body::faces_on_one_surface`), not crossing the record
/// edges `keep_edges`. Returns record face indices: the seeds first, then each
/// face as reached. Read-only.
pub fn faces_on_one_surface(
    body: &Body,
    faces: &[usize],
    keep_edges: &[usize],
) -> Result<Vec<usize>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "same surface faces needs a SolidCore body".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "same surface faces: no seed faces given".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("same surface faces: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("same surface faces: record: {e}")))?;
    ops_body
        .faces_on_one_surface(&order, faces, keep_edges)
        .map_err(|e| crate::GeometryError::Failed(format!("same surface faces: {e}")))
}

/// Cast a ray from `origin` along `direction` against a SolidCore body
/// (`solidcore_ops::probe`: the kernel's `face_hits` on the body's faces):
/// each hit gives the record face index, the point and the distance along
/// the ray. Read-only.
pub fn ray_hits(
    body: &Body,
    origin: [f64; 3],
    direction: [f64; 3],
) -> Result<Vec<crate::RayHitSummary>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "ray hits needs a SolidCore body".into(),
        ));
    }
    if origin.iter().any(|v| !v.is_finite()) || direction.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "ray hits: origin and direction must be finite".into(),
        ));
    }
    if direction.iter().all(|v| *v == 0.0) {
        return Err(crate::GeometryError::Invalid(
            "ray hits: direction must have non-zero length".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("ray hits: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("ray hits: record: {e}")))?;
    let hits = ops_body
        .probe(&order, "ray hits", |probe| probe.ray_hits(origin, direction))
        .map_err(|e| crate::GeometryError::Failed(format!("ray hits: {e}")))?
        .ok_or_else(|| {
            crate::GeometryError::Failed("ray hits: the kernel refused the ray".into())
        })?;
    Ok(hits
        .into_iter()
        .map(|h| crate::RayHitSummary {
            face: h.face,
            point: h.point,
            distance: h.distance,
        })
        .collect())
}

/// Probe record face `face` of a SolidCore body at `point` with the kernel's
/// probe (`solidcore_ops::probe`): outward normal, principal curvatures,
/// trimmed on-face and outline membership, planarity. Read-only.
pub fn surface_probe_at(
    body: &Body,
    face: usize,
    point: [f64; 3],
    tolerance: f64,
) -> Result<crate::SurfaceProbeSummary, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "surface probe needs a SolidCore body".into(),
        ));
    }
    if point.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "surface probe: point must be finite".into(),
        ));
    }
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "surface probe: tolerance must be finite and positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("surface probe: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("surface probe: record: {e}")))?;
    if face >= record.faces.len() {
        return Err(crate::GeometryError::Invalid(format!(
            "surface probe: record face {face} is past the {} faces",
            record.faces.len()
        )));
    }
    let (outward_normal, curvatures, lies_on_face, within_outline, planar) = ops_body
        .probe(&order, "surface probe", |probe| {
            (
                probe.outward_normal(face, point),
                probe.principal_curvatures(face, point),
                probe.lies_on_face(face, point, tolerance),
                probe.within_outline(face, point, tolerance),
                probe.planar(face),
            )
        })
        .map_err(|e| crate::GeometryError::Failed(format!("surface probe: {e}")))?;
    Ok(crate::SurfaceProbeSummary {
        outward_normal,
        curvatures,
        lies_on_face,
        within_outline,
        planar,
    })
}

/// Grow record faces `faces` of a SolidCore body across smooth shared edges
/// (`solidcore_ops::tangent::tangent_face_chain_ordered`): faces meeting
/// tangentially within `angle_rad` across an edge join the chain. Returns the
/// record face indices (seeds first) and any undecided edges. Read-only.
pub fn tangent_face_chain(
    body: &Body,
    faces: &[usize],
    angle_rad: f64,
) -> Result<crate::TangentChainSummary, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "tangent faces needs a SolidCore body".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "tangent faces: no seed faces given".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad >= std::f64::consts::FRAC_PI_2 {
        return Err(crate::GeometryError::Invalid(
            "tangent faces: angle must be finite and in (0, pi/2)".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("tangent faces: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("tangent faces: record: {e}")))?;
    let chain = solidcore_ops::tangent::tangent_face_chain_ordered(
        &ops_body, &order, faces, angle_rad,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("tangent faces: {e}")))?;
    Ok(crate::TangentChainSummary {
        members: chain.members,
        undecided: chain.undecided,
    })
}

/// Grow record edges `edges` of a SolidCore body along tangentially
/// continuing edges at shared vertices (`solidcore_ops::blend::tangent_chain`):
/// edges meeting within `angle_rad` at a shared vertex continue one another
/// (smooth edges and convexity reversals do not join). Returns the record
/// edge indices (seeds first) and any undecided edges. Read-only.
pub fn tangent_edge_chain(
    body: &Body,
    edges: &[usize],
    angle_rad: f64,
) -> Result<crate::TangentChainSummary, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "tangent edges needs a SolidCore body".into(),
        ));
    }
    if edges.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "tangent edges: no seed edges given".into(),
        ));
    }
    if !angle_rad.is_finite() || angle_rad <= 0.0 || angle_rad >= std::f64::consts::FRAC_PI_2 {
        return Err(crate::GeometryError::Invalid(
            "tangent edges: angle must be finite and in (0, pi/2)".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("tangent edges: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("tangent edges: record: {e}")))?;
    let chain = solidcore_ops::blend::tangent_chain(
        &ops_body,
        Some(&order),
        edges,
        &[],
        angle_rad,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("tangent edges: {e}")))?;
    Ok(crate::TangentChainSummary {
        members: chain.members,
        undecided: chain.undecided,
    })
}

/// Remove a selected ring groove from a SolidCore body
/// (`solidcore_ops::trim::remove_ring_groove`): the selected groove faces are
/// removed and the neighbouring annular supports closed across the groove. A
/// selection the kernel does not recognize as a ring groove is an error.
/// Returns the new body; the source is only read.
pub fn remove_ring_groove_on(
    body: &Body,
    faces: &[usize],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "remove ring groove needs a SolidCore body".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "remove ring groove: no faces given".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("remove ring groove: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("remove ring groove: record: {e}")))?;
    let removed = solidcore_ops::trim::remove_ring_groove(&ops_body, &order, faces)
        .map_err(|e| crate::GeometryError::Failed(format!("remove ring groove: {e}")))?
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "remove ring groove: the selection is not a recognizable ring groove".into(),
            )
        })?;
    let (record, _order) = removed
        .0
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("remove ring groove: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("remove ring groove: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// Remove a connected group of faces bounded by a single loop and heal the
/// opening by extending the neighbours into the loop, retrying shorter and
/// capped extensions (`solidcore_ops::trim::remove_extending_neighbours_
/// retrying`): e.g. a pocket's walls and floor swallowed by its top face. A
/// selection the kernel cannot close is an error. Returns the healed body;
/// the source is only read.
pub fn remove_faces_healing_on(
    body: &Body,
    faces: &[usize],
) -> Result<Body, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "remove faces with healing needs a SolidCore body".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "remove faces with healing: no faces given".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| {
                crate::GeometryError::Failed(format!("remove faces with healing: clone: {e}"))
            })?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("remove faces with healing: record: {e}"))
    })?;
    let healed = solidcore_ops::trim::remove_extending_neighbours_retrying(&ops_body, &order, faces)
        .map_err(|e| {
            crate::GeometryError::Failed(format!("remove faces with healing: {e}"))
        })?
        .ok_or_else(|| {
            crate::GeometryError::Invalid(
                "remove faces with healing: the selection cannot be closed by extending neighbours"
                    .into(),
            )
        })?;
    let (record, _order) = healed.0.to_record().map_err(|e| {
        crate::GeometryError::Failed(format!("remove faces with healing: out record: {e}"))
    })?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false).map_err(|e| {
        crate::GeometryError::Failed(format!("remove faces with healing: rebuild: {e}"))
    })?;
    Ok(from_brep(out))
}

/// Whether every point of `points` lies inside the wall `thickness` thick
/// between record faces `faces` of a SolidCore body
/// (`solidcore_ops::offset_wall::offset_wall_holds`: distances to the two
/// faces' surfaces add up to no more than `thickness + slack`). Read-only.
pub fn points_in_wall(
    body: &Body,
    faces: [usize; 2],
    thickness: f64,
    slack: f64,
    points: &[[f64; 3]],
) -> Result<bool, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "wall holds needs a SolidCore body".into(),
        ));
    }
    if points.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "wall holds: no points given".into(),
        ));
    }
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "wall holds: points must be finite".into(),
        ));
    }
    if !thickness.is_finite() || thickness <= 0.0 || !slack.is_finite() || slack <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "wall holds: thickness and slack must be finite and positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("wall holds: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("wall holds: record: {e}")))?;
    solidcore_ops::offset_wall::offset_wall_holds(&ops_body, &order, faces, thickness, points, slack)
        .map_err(|e| match e {
            solidcore_ops::Error::Argument => {
                crate::GeometryError::Invalid("wall holds: bad faces or arguments".into())
            }
            other => crate::GeometryError::Failed(format!("wall holds: {other}")),
        })
}

/// Fold a flat point back onto the surface of one face of a SolidCore body
/// (`solidcore_ops::develop::flatten` + `fold_point`): the face is developed
/// at `depth` (target edge bound `target`), the point `flat` in that chart
/// folds onto the surface at normal offset `at`. Read-only.
pub fn fold_point_on_face(
    body: &Body,
    face_index: usize,
    depth: f64,
    target: f64,
    flat: [f64; 2],
    at: f64,
) -> Result<[f64; 3], crate::GeometryError> {
    use solidcore_ops::develop::{flatten, fold_point};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "fold point needs a SolidCore body".into(),
        ));
    }
    if !(depth.is_finite()
        && target.is_finite()
        && target > 0.0
        && flat.iter().all(|v| v.is_finite())
        && at.is_finite())
    {
        return Err(crate::GeometryError::Invalid(
            "fold point: finite coordinates, finite depth, positive target".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("fold point: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("fold point: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "fold point: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let made = flatten(&record, record_face, depth, target)
        .map_err(|e| crate::GeometryError::Failed(format!("fold point: develop: {e}")))?;
    fold_point(&made.development, flat, at)
        .map_err(|e| crate::GeometryError::Failed(format!("fold point: {e}")))
}

/// Lay one weld bead body along the inside corner where face `face_a` of
/// `part_a` meets face `face_b` of `part_b` (SolidCore ops `bead::weld_among`
/// with a `Placed::Meet` joint: e.g. a tube standing on a plate, along its
/// foot edge), sized by legs `leg_a`, `leg_b` (mm, positive), arc `sagitta`
/// (`0` = flat chord), optional spans (fractions of joint length; empty =
/// whole) and square ends. Both parts are only read; the bead is a separate
/// body.
#[allow(clippy::too_many_arguments)]
pub fn weld_bead_meet(
    part_a: &Body,
    face_a: usize,
    part_b: &Body,
    face_b: usize,
    leg_a: f64,
    leg_b: f64,
    sagitta: f64,
    spans: &[[f64; 2]],
) -> Result<Body, crate::GeometryError> {
    use solidcore_ops::bead::{BeadFace, End, Meet, Placed, Size, weld_among};
    if !is_solidcore(part_a) || !is_solidcore(part_b) {
        return Err(crate::GeometryError::Invalid(
            "weld bead meet needs two SolidCore bodies".into(),
        ));
    }
    if !(leg_a.is_finite() && leg_a > 0.0 && leg_b.is_finite() && leg_b > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "weld bead meet: legs must be positive and finite".into(),
        ));
    }
    if !sagitta.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "weld bead meet: sagitta must be finite".into(),
        ));
    }
    for span in spans {
        if !(span[0].is_finite()
            && span[1].is_finite()
            && span[0] >= 0.0
            && span[0] < span[1]
            && span[1] <= 1.0)
        {
            return Err(crate::GeometryError::Invalid(
                "weld bead meet: each span must be [from, to] with 0 <= from < to <= 1".into(),
            ));
        }
    }
    let one_a = {
        let brep = crate::repr::lock_solidcore(part_a);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: clone a: {e}")))?
    };
    let one_b = {
        let brep = crate::repr::lock_solidcore(part_b);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: clone b: {e}")))?
    };
    let ops_a = solidcore_ops::body::Body::from_kernel(one_a);
    let ops_b = solidcore_ops::body::Body::from_kernel(one_b);
    let (_rec_a, order_a) = ops_a
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: record a: {e}")))?;
    let (_rec_b, order_b) = ops_b
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: record b: {e}")))?;
    let parts: [(&solidcore_ops::body::Body, &solidcore_ops::Order); 2] =
        [(&ops_a, &order_a), (&ops_b, &order_b)];
    let joints = [Placed::Meet(Meet {
        parts: [0, 1],
        faces: [face_a, face_b],
        size: Size::Legs([leg_a, leg_b]),
    })];
    let made = weld_among(&parts, &joints, BeadFace::Arc(sagitta), spans, [End::Square; 2])
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: {e}")))?;
    let (record, _order) = made
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: out record: {e}")))?;
    let mut k = kernel();
    let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| crate::GeometryError::Failed(format!("weld bead meet: rebuild: {e}")))?;
    Ok(from_brep(out))
}

/// The two faces of record edge `edge` of a SolidCore body, each with how far
/// its outward normal at the middle of the edge faces along `dir`
/// (`solidcore_ops::blend::edge_faces_along_ordered`: for choosing the face a
/// chamfer's first distance is along). Returns `(face_index, cosine)` pairs.
/// Read-only.
pub fn edge_faces_along_on(
    body: &Body,
    edge: usize,
    dir: [f64; 3],
) -> Result<[(usize, f64); 2], crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "edge faces along needs a SolidCore body".into(),
        ));
    }
    if dir.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "edge faces along: direction must be finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("edge faces along: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("edge faces along: record: {e}")))?;
    solidcore_ops::blend::edge_faces_along_ordered(&ops_body, &order, edge, dir).map_err(|e| {
        match e {
            solidcore_ops::Error::Argument => {
                crate::GeometryError::Invalid("edge faces along: bad edge or direction".into())
            }
            other => crate::GeometryError::Failed(format!("edge faces along: {other}")),
        }
    })
}

/// Whether the faces of every record edge of a SolidCore body at `edges` meet
/// at the same wedge angle at the edge's middle
/// (`solidcore_ops::blend::edges_share_wedge`, within 1e-6 rad). Read-only.
pub fn edges_share_wedge_on(
    body: &Body,
    edges: &[usize],
) -> Result<bool, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "share wedge needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("share wedge: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    solidcore_ops::blend::edges_share_wedge(&ops_body, edges).map_err(|e| match e {
        solidcore_ops::Error::Argument => {
            crate::GeometryError::Invalid("share wedge: edge index past the body".into())
        }
        other => crate::GeometryError::Failed(format!("share wedge: {other}")),
    })
}

/// Check whether a saved record face and/or edge index still names that exact
/// trimmed entity at `point` (`solidcore_ops::pick::stored_face` /
/// `stored_edge`): the allowance is a thousandth of the exact body box
/// diagonal, at least 1e-3 and the record tolerance. Read-only.
pub fn stored_pick_check(
    body: &Body,
    face: Option<usize>,
    edge: Option<usize>,
    point: [f64; 3],
) -> Result<crate::StoredPickCheckSummary, crate::GeometryError> {
    use solidcore_ops::pick::{stored_edge, stored_face};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "stored pick check needs a SolidCore body".into(),
        ));
    }
    if face.is_none() && edge.is_none() {
        return Err(crate::GeometryError::Invalid(
            "stored pick check: give a face or an edge index".into(),
        ));
    }
    if point.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "stored pick check: point must be finite".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("stored pick check: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("stored pick check: record: {e}")))?;
    let convert = |result: std::result::Result<bool, solidcore_ops::Error>, what: &str| match result {
        Ok(v) => Ok(Some(v)),
        Err(solidcore_ops::Error::Argument) => Err(crate::GeometryError::Invalid(format!(
            "stored pick check: {what} index past the record"
        ))),
        Err(e) => Err(crate::GeometryError::Failed(format!(
            "stored pick check: {what}: {e}"
        ))),
    };
    let face_hit = match face {
        Some(f) => convert(stored_face(&record, f, point), "face")?,
        None => None,
    };
    let edge_hit = match edge {
        Some(e) => convert(stored_edge(&record, e, point), "edge")?,
        None => None,
    };
    Ok(crate::StoredPickCheckSummary { face_hit, edge_hit })
}

/// What a pick `point` for the end of an extrusion along `direction` stands
/// for when it lies on or near an edge of a SolidCore body
/// (`solidcore_ops::pick::edge_end`): no edge (`NotEdge`), one ending face, or
/// several faces that do not meet smoothly there (`Both`). Read-only.
pub fn edge_end_at(
    body: &Body,
    point: [f64; 3],
    direction: [f64; 3],
    tolerance: f64,
) -> Result<crate::EdgeEndSummary, crate::GeometryError> {
    use solidcore_ops::pick::{EdgeEnd, edge_end};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "edge end needs a SolidCore body".into(),
        ));
    }
    if point.iter().any(|v| !v.is_finite()) || direction.iter().any(|v| !v.is_finite()) {
        return Err(crate::GeometryError::Invalid(
            "edge end: point and direction must be finite".into(),
        ));
    }
    if direction.iter().all(|v| *v == 0.0) {
        return Err(crate::GeometryError::Invalid(
            "edge end: direction must have non-zero length".into(),
        ));
    }
    if !tolerance.is_finite() || tolerance <= 0.0 || tolerance >= 1.0e6 {
        return Err(crate::GeometryError::Invalid(
            "edge end: tolerance must be finite, positive and below 1e6".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("edge end: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, _order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("edge end: record: {e}")))?;
    edge_end(&record, point, direction, tolerance)
        .map(|end| match end {
            EdgeEnd::NotEdge => crate::EdgeEndSummary::NotEdge,
            EdgeEnd::Face(f) => crate::EdgeEndSummary::Face(f),
            EdgeEnd::Both => crate::EdgeEndSummary::Both,
        })
        .map_err(|e| crate::GeometryError::Failed(format!("edge end: {e}")))
}

/// The face's own B-spline surface net info (`solidcore_ops::surface_cvs::
/// face_surface_net`): rows/cols, rational, trimmed and same-sense flags. A
/// face on a plane or analytic surface is refused by its kind. Read-only.
pub fn face_surface_net_info(
    body: &Body,
    face_index: usize,
    max_points: usize,
) -> Result<crate::FaceSurfaceNetInfo, crate::GeometryError> {
    use solidcore_ops::surface_cvs::{NetRefusal, face_surface_net};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face surface net: the body must be on the SolidCore backend".into(),
        ));
    }
    if max_points == 0 {
        return Err(crate::GeometryError::Invalid(
            "face surface net: max_points must be positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face surface net: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face surface net: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face surface net: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let read = face_surface_net(&record, record_face, max_points).map_err(|e| match e {
        NetRefusal::NoFace { face, faces } => crate::GeometryError::Invalid(format!(
            "face surface net: face {face} is past the record's {faces} faces"
        )),
        NetRefusal::NotSpline { kind } => crate::GeometryError::Invalid(format!(
            "face surface net: the face's surface is a {kind}, not a B-spline surface of its own"
        )),
        NetRefusal::TooLarge { count, max } => crate::GeometryError::Invalid(format!(
            "face surface net: the net has {count} points, above the {max} limit"
        )),
        NetRefusal::Unreadable => {
            crate::GeometryError::Failed("face surface net: the net is unreadable".into())
        }
        NetRefusal::Trimmed => crate::GeometryError::Invalid(
            "face surface net: the face is trimmed on its surface".into(),
        ),
        NetRefusal::Periodic => crate::GeometryError::Invalid(
            "face surface net: a knot vector is periodic".into(),
        ),
        NetRefusal::Unclamped => crate::GeometryError::Invalid(
            "face surface net: a knot vector is unclamped".into(),
        ),
    })?;
    Ok(crate::FaceSurfaceNetInfo {
        rows: read.net.rows,
        cols: read.net.cols,
        rational: read.rational,
        trimmed: read.trimmed,
        same_sense: read.same_sense,
    })
}

/// Lay several developable faces of a SolidCore body flat together
/// (`solidcore_ops::develop::flatten_faces`): each face's flat loop/edge
/// counts and largest certified edge bound, in input order. Read-only.
pub fn develop_faces_entries(
    body: &Body,
    faces: &[usize],
    depth: f64,
    target: f64,
) -> Result<Vec<crate::DevelopFaceEntry>, crate::GeometryError> {
    use solidcore_ops::develop::flatten_faces;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "develop faces: the body must be on the SolidCore backend".into(),
        ));
    }
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "develop faces: no faces given".into(),
        ));
    }
    if !(depth.is_finite() && target.is_finite() && target > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "develop faces: depth and target must be finite and target positive".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("develop faces: clone: {e}")))?
    };
    let fids: Vec<solidcore::FaceId> = {
        let brep = crate::repr::lock_solidcore(body);
        faces
            .iter()
            .map(|&i| face_id_at(&brep, i).map_err(crate::GeometryError::Invalid))
            .collect::<Result<Vec<_>, _>>()?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("develop faces: record: {e}")))?;
    let mut record_faces = Vec::with_capacity(fids.len());
    for (k, fid) in fids.iter().enumerate() {
        let rf = order.record_faces().get(fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "develop faces: face occurrence {} is outside the body's record order",
                faces[k]
            ))
        })? as usize;
        record_faces.push(rf);
    }
    let flats = flatten_faces(&record, &record_faces, depth, target)
        .map_err(|e| crate::GeometryError::Failed(format!("develop faces: {e}")))?;
    Ok(record_faces
        .iter()
        .zip(flats)
        .map(|(&face, flat)| crate::DevelopFaceEntry {
            face,
            loops: flat.loops.len(),
            edges: flat.loops.iter().map(|l| l.len()).sum(),
            bound: flat.bound,
        })
        .collect())
}

/// Preview the tolerance-defect heal on a SolidCore body
/// (`solidcore_ops::heal::heal_tolerance_defects` report): whether it finds
/// and keeps a fix and the count of each kind. The body is only read.
pub fn heal_tolerance_preview(
    body: &Body,
) -> Result<crate::HealToleranceSummary, crate::GeometryError> {
    use solidcore_ops::heal::heal_tolerance_defects;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal preview needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal preview: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let (healed, report) = heal_tolerance_defects(&ops_body, &order)
        .map_err(|e| crate::GeometryError::Failed(format!("heal preview: {e}")))?;
    Ok(crate::HealToleranceSummary {
        changed: healed.is_some(),
        kept: report.kept,
        tightened_edges: report.tightened_edges,
        tightened_vertices: report.tightened_vertices,
        squeezed_edges: report.squeezed_edges,
        re_ended_edges: report.re_ended_edges,
        collapsed_faces: report.collapsed_faces,
        folded_hairpins: report.folded_hairpins,
        rebuilt_trims: report.rebuilt_trims,
        cut_pieces: report.cut_pieces,
        largest_bound: report.largest_bound,
        refused: report.refused.len(),
        why_not: report.why_not,
    })
}

/// The record edges of a SolidCore body that lie in inside corners
/// (`solidcore_ops::bead::inside_corners` / `pair_angle`): each edge's corner
/// face pairs and the angle between the faces at the edge's middle. Read-only.
pub fn inner_corner_edges(
    body: &Body,
) -> Result<Vec<crate::InnerCornerEdge>, crate::GeometryError> {
    use solidcore_ops::bead::{inside_corners, pair_angle};
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "inner corners needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("inner corners: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("inner corners: record: {e}")))?;
    let edge_count = record.edges.len();
    let mut out = Vec::new();
    for edge in 0..edge_count {
        let corners = inside_corners(&ops_body, &order, edge)
            .map_err(|e| crate::GeometryError::Failed(format!("inner corners: edge {edge}: {e}")))?;
        if corners.is_empty() {
            continue;
        }
        let first = corners[0];
        let angle = pair_angle(&ops_body, &order, edge, Some(first)).map_err(|e| {
            crate::GeometryError::Failed(format!("inner corners: angle at edge {edge}: {e}"))
        })?;
        out.push(crate::InnerCornerEdge {
            edge,
            corners,
            angle_deg: angle.to_degrees(),
        });
    }
    Ok(out)
}

/// Preview the named heal mode on a SolidCore body without modifying it
/// (`solidcore_ops::heal` reports): `tolerance`, `gaps` (with `max_gap`),
/// `cusps` or `seams`. The body is only read.
pub fn heal_mode_preview(
    body: &Body,
    mode: &str,
    max_gap: f64,
) -> Result<crate::HealModePreview, crate::GeometryError> {
    use solidcore_ops::heal::{
        heal_curve_cusps, heal_periodic_seams, heal_tolerance_defects, repair_bad_gaps,
    };
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "heal preview needs a SolidCore body".into(),
        ));
    }
    let name = mode.trim().to_ascii_lowercase();
    let name = if name.is_empty() {
        "tolerance".to_string()
    } else {
        name
    };
    if name == "gaps" && (!max_gap.is_finite() || max_gap <= 0.0) {
        return Err(crate::GeometryError::Invalid(
            "heal preview: max_gap must be finite and positive".into(),
        ));
    }
    if !["tolerance", "gaps", "cusps", "seams"].contains(&name.as_str()) {
        return Err(crate::GeometryError::Invalid(format!(
            "heal preview: unknown mode '{mode}' (tolerance/gaps/cusps/seams)"
        )));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("heal preview: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let order = ops_body.own_order();
    let item = |n: &str, v: usize| (n.to_string(), v);
    let out = match name.as_str() {
        "tolerance" => {
            let (healed, r) = heal_tolerance_defects(&ops_body, &order)
                .map_err(|e| crate::GeometryError::Failed(format!("heal preview: {e}")))?;
            crate::HealModePreview {
                mode: name,
                changed: healed.is_some(),
                kept: r.kept,
                refused: r.refused.len(),
                why_not: r.why_not,
                items: vec![
                    item("tightened_edges", r.tightened_edges),
                    item("tightened_vertices", r.tightened_vertices),
                    item("squeezed_edges", r.squeezed_edges),
                    item("re_ended_edges", r.re_ended_edges),
                    item("collapsed_faces", r.collapsed_faces),
                    item("folded_hairpins", r.folded_hairpins),
                    item("rebuilt_trims", r.rebuilt_trims),
                    item("cut_pieces", r.cut_pieces),
                ],
                largest: Some(r.largest_bound),
            }
        }
        "gaps" => {
            let (healed, r) = repair_bad_gaps(&ops_body, &order, max_gap)
                .map_err(|e| crate::GeometryError::Failed(format!("heal preview: {e}")))?;
            crate::HealModePreview {
                mode: name,
                changed: healed.is_some(),
                kept: r.kept,
                refused: r.refused.len(),
                why_not: r.why_not,
                items: vec![
                    item("moved_vertices", r.moved_vertices),
                    item("grown_edges", r.grown_edges),
                    item("grown_vertices", r.grown_vertices),
                    item("snapped_edges", r.snapped_edges),
                    item("rebuilt_trims", r.rebuilt_trims),
                ],
                largest: Some(r.largest_gap.max(r.largest_tolerance)),
            }
        }
        "cusps" => {
            let (healed, r) = heal_curve_cusps(&ops_body, &order)
                .map_err(|e| crate::GeometryError::Failed(format!("heal preview: {e}")))?;
            crate::HealModePreview {
                mode: name,
                changed: healed.is_some(),
                kept: r.kept,
                refused: r.refused.len(),
                why_not: r.why_not,
                items: vec![
                    item("trimmed_edges", r.trimmed_edges),
                    item("split_edges", r.split_edges),
                    item("refit_edges", r.refit_edges),
                    item("healed_trims", r.healed_trims),
                ],
                largest: Some(r.largest_gap),
            }
        }
        _ => {
            let (healed, r) = heal_periodic_seams(&ops_body, &order)
                .map_err(|e| crate::GeometryError::Failed(format!("heal preview: {e}")))?;
            crate::HealModePreview {
                mode: name,
                changed: healed.is_some(),
                kept: r.kept,
                refused: r.refused.len(),
                why_not: r.why_not,
                items: vec![
                    item("moved_seams", r.moved_seams),
                    item("opened_analytics", r.opened_analytics),
                    item("split_seams", r.split_seams),
                ],
                largest: None,
            }
        }
    };
    Ok(out)
}

/// The tight bounding box of one record face of a SolidCore body
/// (`solidcore_ops::probe::Probe::face_box`): `([min], [max])`, or `None`
/// when the face is past the record or the query fails. Read-only.
pub fn face_box_on(
    body: &Body,
    face_index: usize,
) -> Result<Option<([f64; 3], [f64; 3])>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "face box needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("face box: clone: {e}")))?
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("face box: record: {e}")))?;
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face box: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    if record_face >= record.faces.len() {
        return Ok(None);
    }
    ops_body
        .probe(&order, "face box", |probe| probe.face_box(record_face))
        .map_err(|e| crate::GeometryError::Failed(format!("face box: {e}")))
}

/// Whether two planar faces of a SolidCore body face each other across
/// material (`solidcore_ops::face_pair::facing_planes`): their wall thickness
/// and halfway plane; `None` when not opposite across material. Read-only.
fn outward_plane_of(
    body: &Body,
    ops_body: &solidcore_ops::body::Body,
    order: &solidcore_ops::Order,
    face_index: usize,
) -> Result<solidcore_ops::face_pair::OutwardPlane, crate::GeometryError> {
    let Some((origin, normal)) = face_plane_at(body, face_index) else {
        return Err(crate::GeometryError::Invalid(format!(
            "face pair: face {face_index} is not planar"
        )));
    };
    let fid = {
        let brep = crate::repr::lock_solidcore(body);
        face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
    };
    let record_face = order.record_faces().get(&fid).copied().ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "face pair: face occurrence {face_index} is outside the body's record order"
        ))
    })? as usize;
    let outward = ops_body
        .probe(order, "face pair", |probe| {
            let box_ = probe.face_box(record_face)?;
            let centre = [
                0.5 * (box_.0[0] + box_.1[0]),
                0.5 * (box_.0[1] + box_.1[1]),
                0.5 * (box_.0[2] + box_.1[2]),
            ];
            probe
                .outward_normal(record_face, centre)
                .or(Some([normal.x, normal.y, normal.z]))
        })
        .map_err(|e| crate::GeometryError::Failed(format!("face pair: probe: {e}")))?
        .unwrap_or([normal.x, normal.y, normal.z]);
    Ok(solidcore_ops::face_pair::OutwardPlane {
        point: [origin.x, origin.y, origin.z],
        outward,
    })
}

/// Whether two planar faces of a SolidCore body face each other across
/// material (`solidcore_ops::face_pair::facing_planes`): their wall thickness
/// and halfway plane; `None` when not opposite across material. Read-only.
pub fn facing_planes_on(
    body: &Body,
    face_a: usize,
    face_b: usize,
) -> Result<Option<crate::FacingPlanesSummary>, crate::GeometryError> {
    use solidcore_ops::face_pair::facing_planes;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "facing planes needs a SolidCore body".into(),
        ));
    }
    if face_a == face_b {
        return Err(crate::GeometryError::Invalid(
            "facing planes: the two faces must differ".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("facing planes: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("facing planes: record: {e}")))?;
    let a = outward_plane_of(body, &ops_body, &order, face_a)?;
    let b = outward_plane_of(body, &ops_body, &order, face_b)?;
    let found = facing_planes(&a, &b)
        .map_err(|e| crate::GeometryError::Failed(format!("facing planes: {e}")))?;
    Ok(found.map(|f| crate::FacingPlanesSummary {
        thickness: f.thickness,
        mid_point: f.mid_point,
        toward_first: f.toward_first,
    }))
}

/// Whether two planar faces of a SolidCore body form a drafted wall
/// (`solidcore_ops::face_pair::drafted_planes`): draft angle and bisector.
/// Read-only.
pub fn drafted_planes_on(
    body: &Body,
    face_a: usize,
    face_b: usize,
) -> Result<Option<crate::DraftedPlanesSummary>, crate::GeometryError> {
    use solidcore_ops::face_pair::drafted_planes;
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "drafted planes needs a SolidCore body".into(),
        ));
    }
    if face_a == face_b {
        return Err(crate::GeometryError::Invalid(
            "drafted planes: the two faces must differ".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("drafted planes: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let (_record, order) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("drafted planes: record: {e}")))?;
    let a = outward_plane_of(body, &ops_body, &order, face_a)?;
    let b = outward_plane_of(body, &ops_body, &order, face_b)?;
    let found = drafted_planes(&a, &b)
        .map_err(|e| crate::GeometryError::Failed(format!("drafted planes: {e}")))?;
    Ok(found.map(|d| crate::DraftedPlanesSummary {
        draft_degrees: d.draft_degrees,
        bisector_point: d.bisector.point,
        bisector_normal: d.bisector.outward,
    }))
}

/// The length of record edge `edge` of a SolidCore body inside each span
/// (`solidcore_ops::bead::span_lengths`: `(from, to)` fractions of the edge's
/// length, in order). Read-only.
pub fn edge_span_lengths(
    body: &Body,
    edge: usize,
    spans: &[(f64, f64)],
) -> Result<Vec<f64>, crate::GeometryError> {
    if !is_solidcore(body) {
        return Err(crate::GeometryError::Invalid(
            "span lengths needs a SolidCore body".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("span lengths: clone: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    solidcore_ops::bead::span_lengths(&ops_body, edge, spans).map_err(|e| match e {
        solidcore_ops::Error::Argument => {
            crate::GeometryError::Invalid("span lengths: bad edge or spans".into())
        }
        other => crate::GeometryError::Failed(format!("span lengths: {other}")),
    })
}

/// Split a SolidCore solid body in two by a SolidCore sheet body crossing it
/// (`solidcore_ops::split::split_body_by_sheet`): the sheet's face
/// `sheet_face` (its record index) orients the sides; returns `(behind,
/// front)` or `None` when the sheet does not divide the body. Both inputs are
/// only read.
pub fn split_body_by_sheet_on(
    body: &Body,
    sheet: &Body,
    sheet_face: usize,
) -> Result<Option<(Body, Body)>, crate::GeometryError> {
    if !is_solidcore(body) || !is_solidcore(sheet) {
        return Err(crate::GeometryError::Invalid(
            "split body by sheet needs two SolidCore bodies".into(),
        ));
    }
    let one = {
        let brep = crate::repr::lock_solidcore(body);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split sheet: clone body: {e}")))?
    };
    let two = {
        let brep = crate::repr::lock_solidcore(sheet);
        brep.clone_standing_for_self()
            .map_err(|e| crate::GeometryError::Failed(format!("split sheet: clone sheet: {e}")))?
    };
    let ops_body = solidcore_ops::body::Body::from_kernel(one);
    let ops_sheet = solidcore_ops::body::Body::from_kernel(two);
    let (_rec_b, _order_b) = ops_body
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split sheet: record body: {e}")))?;
    let (_rec_s, order_s) = ops_sheet
        .to_record()
        .map_err(|e| crate::GeometryError::Failed(format!("split sheet: record sheet: {e}")))?;
    let parts = solidcore_ops::split::split_body_by_sheet(&ops_body, &ops_sheet, &order_s, sheet_face)
        .map_err(|e| match e {
            solidcore_ops::Error::Argument => {
                crate::GeometryError::Invalid("split sheet: bad sheet or face".into())
            }
            solidcore_ops::Error::NotSolid => {
                crate::GeometryError::Invalid("split sheet: the body is not a manifold solid".into())
            }
            other => crate::GeometryError::Failed(format!("split sheet: {other}")),
        })?;
    let Some((behind, front)) = parts else {
        return Ok(None);
    };
    let convert = |part: solidcore_ops::body::Body| -> Result<Body, crate::GeometryError> {
        let (record, _order) = part
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("split sheet: out record: {e}")))?;
        let mut k = kernel();
        let out = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)
            .map_err(|e| crate::GeometryError::Failed(format!("split sheet: rebuild: {e}")))?;
        Ok(from_brep(out))
    };
    let behind = convert(behind)?;
    let front = convert(front)?;
    // A sheet that misses the body can come back as two whole-body copies; treat
    // that (both siblings adding up to more than the body) as "not divided".
    let whole = body.volume();
    if whole.is_finite() && whole > 0.0 {
        let sum = behind.volume() + front.volume();
        if sum > whole * (1.0 + 1.0e-4) {
            return Ok(None);
        }
    }
    Ok(Some((behind, front)))
}

/// Surface-to-surface morph: deform `body` (the target) by mapping its face
/// `base_face` (the initial surface) onto `control`'s face `control_face`
/// (the target surface). The whole target body deforms; `scale` blends
/// (0 = identity, 1 = full target). Drives the SolidCore ops morph
/// (`solidcore_ops::morph::morph_by_surface`: projection Normal, map mode
/// NormalToNormal, tolerance 1e-2); both bodies must be SolidCore bodies and
/// the face indices are their arena ordinals (`get_faces` order).
pub fn morph_by_surface(
    body: &Body,
    base_face: usize,
    control: &Body,
    control_face: usize,
    scale: f64,
) -> Result<Body, crate::GeometryError> {
    morph_by_surface_opts(
        body,
        base_face,
        control,
        control_face,
        scale,
        &crate::MorphOptions::default(),
    )
}

/// [`morph_by_surface`] with explicit mapping options (directional
/// projection, Translate map mode, UV flips/swap).
pub fn morph_by_surface_opts(
    body: &Body,
    base_face: usize,
    control: &Body,
    control_face: usize,
    scale: f64,
    options: &crate::MorphOptions,
) -> Result<Body, crate::GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    use solidcore_ops::morph::{
        MorphMapMode as OpsMapMode, MorphOptions as OpsMorphOptions,
        morph_by_surface as ops_morph,
    };
    if !scale.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "morph: scale must be finite".into(),
        ));
    }
    if !is_solidcore(body) || !is_solidcore(control) {
        return Err(crate::GeometryError::Invalid(
            "morph: the target and control bodies must be on the SolidCore backend".into(),
        ));
    }
    let record_and_face = |source: &Body,
                           face_index: usize,
                           what: &str|
     -> Result<(solidcore_record::brep::Brep, usize), crate::GeometryError> {
        let one = {
            let brep = crate::repr::lock_solidcore(source);
            brep.clone_standing_for_self()
                .map_err(|e| crate::GeometryError::Failed(format!("morph: {what} clone: {e}")))?
        };
        let fid = {
            let brep = crate::repr::lock_solidcore(source);
            face_id_at(&brep, face_index).map_err(crate::GeometryError::Invalid)?
        };
        let ops_body = solidcore_ops::body::Body::from_kernel(one);
        let order = ops_body.own_order();
        let ordinal = order.record_faces().get(&fid).copied().ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "morph: {what} face occurrence {face_index} is outside the body's record order"
            ))
        })?;
        let (record, _) = ops_body
            .to_record()
            .map_err(|e| crate::GeometryError::Failed(format!("morph: {what} record: {e}")))?;
        Ok((record, ordinal as usize))
    };
    let (target_record, base_ordinal) = record_and_face(body, base_face, "target")?;
    let (control_record, control_ordinal) = record_and_face(control, control_face, "control")?;
    let map_mode = if options.translate {
        OpsMapMode::Translate
    } else {
        OpsMapMode::NormalToNormal
    };
    let ops_options = OpsMorphOptions {
        map_mode,
        scale,
        flip_u: options.flip_u,
        flip_v: options.flip_v,
        swap_uv: options.swap_uv,
        ..OpsMorphOptions::default()
    };
    let morphed = ops_morph(
        &target_record,
        &target_record,
        base_ordinal,
        &control_record,
        control_ordinal,
        &ops_options,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("morph: {e}")))?;
    let mut k = kernel();
    let out = sc_convert_brep::to_kernel_body(&mut k, &morphed, false)
        .map_err(|e| crate::GeometryError::Failed(format!("morph: rebuild: {e}")))?;
    Ok(from_brep(out))
}

// ---------------------------------------------------------------------------
// The subdivision-form doors (SolidCore forms: control cage + Catmull-Clark).
// ---------------------------------------------------------------------------

/// A subdivision-form body: the primitive control cage from the SolidCore
/// forms layer (`form_cage::build`), `levels` Catmull-Clark smoothing steps
/// (`form_subdivision::step_points` with the caller-side quad topology
/// update), triangulated into a triangle-soup body.
///
/// Primitive semantics (mm):
/// - `box`: width × depth × height box;
/// - `plane`: width × depth open grid;
/// - `quadball`: a spherified cube of diameter `width`;
/// - `cylinder`: a cylinder of diameter `width` and `height`;
/// - `sphere`: a latitude-longitude sphere of diameter `width`;
/// - `torus`: major radius `width`, minor radius `depth`;
/// - `tube`: outer radius `width`, inner radius `depth`, `height`;
/// - `pipe`: a capped pipe of diameter `width` and `height` on the
///   generator's default sampled path.
///
/// `levels` is clamped to 0..=6 (the cage bounds and the face growth both
/// stay inside the kernel's sampling budgets).
pub fn form_body(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
) -> Result<Body, crate::GeometryError> {
    form_body_with_path(primitive, width, depth, height, levels, &[])
}

/// [`form_body`] with an explicit sampled path for the `pipe` primitive (2 to
/// 128 points; empty uses the generator's default path; ignored by the other
/// primitives).
pub fn form_body_with_path(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
) -> Result<Body, crate::GeometryError> {
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    form_body_from_cage(cage.points, cage.faces, levels)
}

/// [`form_body_with_path`] with authored cage-edge creases: each
/// `(midpoint, sharpness)` pair creases the nearest cage edge (midpoint
/// within `tolerance` mm). Sharpness is 0..=10 (10 = permanent); the
/// SolidCore stencil decays semi-sharp values once per subdivision step.
///
/// SolidCore arm only.
pub fn form_body_creased(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    creases: &[(glam::DVec3, f64)],
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    form_body_from_cage_edits(
        cage.points,
        cage.faces,
        levels,
        &FormCageEdits {
            creases: creases.to_vec(),
            moves: Vec::new(),
            tolerance,
        },
    )
}

/// [`form_body_with_path`] with authored control-point moves: each
/// `(point, delta)` pair moves the nearest cage control (within `tolerance`
/// mm) by `delta` before subdivision. SolidCore arm only.
pub fn form_body_control_moved(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    moves: &[(glam::DVec3, glam::DVec3)],
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    form_body_from_cage_edits(
        cage.points,
        cage.faces,
        levels,
        &FormCageEdits {
            creases: Vec::new(),
            moves: moves.to_vec(),
            tolerance,
        },
    )
}
/// along their incident face normals by `offset` mm before subdivision (the
/// form shell/offset operation).
pub fn form_body_offset_controls(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    offset: f64,
) -> Result<Body, crate::GeometryError> {
    use ::solidcore::form_cage;
    if !offset.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form offset: offset must be finite".into(),
        ));
    }
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    let points = form_cage::offset_controls(&cage.points, &cage.faces, offset)
        .map_err(|e| crate::GeometryError::Failed(format!("form offset: {e}")))?;
    form_body_from_cage(points, cage.faces, levels)
}

/// [`form_body_with_path`] with one control-cage quad face extruded along
/// its outward normal by `distance` mm before subdivision (the form
/// face-extrude operation). `face` is a cage face index (0-based in the
/// primitive's face order).
pub fn form_body_extruded_face(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    face: usize,
    distance: f64,
) -> Result<Body, crate::GeometryError> {
    form_body_extruded_face_along(
        primitive, width, depth, height, levels, path, face, distance, None,
    )
}

/// [`form_body_extruded_face`] with an explicit extrusion direction (absent
/// = the selected cage face's outward normal).
pub fn form_body_extruded_face_along(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    face: usize,
    distance: f64,
    direction: Option<glam::DVec3>,
) -> Result<Body, crate::GeometryError> {
    use ::solidcore::form_cage::extrusion::{extrude as cage_extrude, Selection};
    if !distance.is_finite() || distance == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "form extrude: distance must be finite and non-zero".into(),
        ));
    }
    if let Some(dir) = direction {
        if !dir.is_finite() || dir.length_squared() < 1.0e-24 {
            return Err(crate::GeometryError::Invalid(
                "form extrude: direction must be finite and non-zero".into(),
            ));
        }
    }
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    let quad = cage.faces.get(face).ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "form extrude: face {face} is out of range (the cage has {} faces)",
            cage.faces.len()
        ))
    })?;
    if quad.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "form extrude: the selected cage face has fewer than three controls".into(),
        ));
    }
    let unit = match direction {
        Some(dir) => dir.normalize(),
        None => {
            let mut normal = ::solidcore::Vec3::new(0.0, 0.0, 0.0);
            for i in 0..quad.len() {
                let a = cage.points[quad[i]];
                let b = cage.points[quad[(i + 1) % quad.len()]];
                normal = normal + a.cross(b);
            }
            let length = normal.length();
            if !length.is_finite() || length < 1.0e-12 {
                return Err(crate::GeometryError::Invalid(
                    "form extrude: the selected cage face has no measurable normal".into(),
                ));
            }
            glam::DVec3::new(normal.x / length, normal.y / length, normal.z / length)
        }
    };
    let delta = ::solidcore::Vec3::new(
        unit.x * distance,
        unit.y * distance,
        unit.z * distance,
    );
    let extrusion = cage_extrude(
        &cage.points,
        &cage.faces,
        Selection::Faces(&[face]),
        delta,
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("form extrude: {e}")))?;
    form_body_from_cage(extrusion.cage.points, extrusion.cage.faces, levels)
}

/// An editable control cage in millimetres: control points plus quad faces
/// (indices into `points`). This is the authoring form of a subdivision
/// body — the prototype family edits it before [`form_body_from_cage_data`]
/// subdivides it.
#[derive(Clone, Debug, PartialEq)]
pub struct FormCage {
    /// Control points (mm).
    pub points: Vec<glam::DVec3>,
    /// Quad faces (indices into `points`).
    pub faces: Vec<Vec<usize>>,
}

/// Build the primitive control cage (the authoring form of a form body).
pub fn form_cage_build(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    path: &[glam::DVec3],
) -> Result<FormCage, crate::GeometryError> {
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    Ok(FormCage {
        points: cage
            .points
            .iter()
            .map(|point| glam::DVec3::new(point.x, point.y, point.z))
            .collect(),
        faces: cage.faces,
    })
}

/// One Catmull-Clark refinement of the cage (the "smooth" prototype edit):
/// the control points and quad topology are replaced by the subdivided ones.
pub fn form_cage_refine(cage: &FormCage) -> Result<FormCage, crate::GeometryError> {
    let points: Vec<::solidcore::Vec3> = cage
        .points
        .iter()
        .map(|point| ::solidcore::Vec3::new(point.x, point.y, point.z))
        .collect();
    let (next_points, next_faces) = catmull_clark_step(&points, &cage.faces)?;
    Ok(FormCage {
        points: next_points
            .iter()
            .map(|point| glam::DVec3::new(point.x, point.y, point.z))
            .collect(),
        faces: next_faces,
    })
}

/// Subdivide an authored cage into a triangle-soup body. `creases` are
/// `(a, b, sharpness)` edge keys with `a < b` and sharpness 0..=10 (10 =
/// permanent). SolidCore arm only.
pub fn form_body_from_cage_data(
    cage: &FormCage,
    levels: u32,
    creases: &[(usize, usize, f64)],
) -> Result<Body, crate::GeometryError> {
    use std::collections::BTreeMap;
    if cage.points.is_empty() || cage.faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "form cage: the cage carries no points or faces".into(),
        ));
    }
    let mut sharp = BTreeMap::new();
    for &(a, b, value) in creases {
        if a >= cage.points.len() || b >= cage.points.len() || a == b {
            return Err(crate::GeometryError::Invalid(format!(
                "form cage: crease edge ({a}, {b}) is out of range"
            )));
        }
        if !value.is_finite() || !(0.0..=10.0).contains(&value) {
            return Err(crate::GeometryError::Invalid(
                "form cage: crease sharpness must be in 0..=10".into(),
            ));
        }
        sharp.insert((a.min(b), a.max(b)), value);
    }
    let points: Vec<::solidcore::Vec3> = cage
        .points
        .iter()
        .map(|point| ::solidcore::Vec3::new(point.x, point.y, point.z))
        .collect();
    form_body_from_cage_sharp(points, cage.faces.clone(), levels, sharp)
}

/// Split one cage edge: the edge's midpoint becomes a new control, and each
/// adjacent face is fanned into triangles from that midpoint. The shared
/// midpoint is added once, so a two-face edge stays watertight (no
/// T-junctions: the fan only adds edges inside each face).
pub fn form_cage_insert_edge(
    cage: &FormCage,
    edge: (usize, usize),
) -> Result<FormCage, crate::GeometryError> {
    let (a, b) = (edge.0.min(edge.1), edge.0.max(edge.1));
    if a == b || b >= cage.points.len() {
        return Err(crate::GeometryError::Invalid(format!(
            "form cage: edge ({a}, {b}) is out of range"
        )));
    }
    let mut faces = cage.faces.clone();
    let mut points = cage.points.clone();
    let mut adjacent = Vec::new();
    for (face_id, face) in faces.iter().enumerate() {
        for i in 0..face.len() {
            let (u, v) = (face[i], face[(i + 1) % face.len()]);
            if (u.min(v), u.max(v)) == (a, b) {
                adjacent.push((face_id, i));
                break;
            }
        }
    }
    if adjacent.is_empty() {
        return Err(crate::GeometryError::Invalid(format!(
            "form cage: edge ({a}, {b}) is not used by any face"
        )));
    }
    let midpoint = (points[a] + points[b]) * 0.5;
    let shared = points.len();
    points.push(midpoint);
    for &(face_id, i) in &adjacent {
        let face = faces[face_id].clone();
        let n = face.len();
        let v0 = face[i];
        let v1 = face[(i + 1) % n];
        let mut replacement = Vec::with_capacity(n - 1);
        // [v0, m, v2], [m, v1, v2], then the remaining fan from v0.
        replacement.push(vec![v0, shared, face[(i + 2) % n]]);
        replacement.push(vec![shared, v1, face[(i + 2) % n]]);
        for k in 3..n {
            replacement.push(vec![v0, face[(i + k - 1) % n], face[(i + k) % n]]);
        }
        faces[face_id] = replacement[0].clone();
        faces.extend(replacement.into_iter().skip(1));
    }
    Ok(FormCage { points, faces })
}

/// Insert an edge ring: split every edge parallel to `edge` (same direction
/// within `parallel_tolerance`). v1 refuses when two selected edges share a
/// face (the independent splits would create T-junctions).
pub fn form_cage_insert_loop(
    cage: &FormCage,
    edge: (usize, usize),
    parallel_tolerance: f64,
) -> Result<FormCage, crate::GeometryError> {
    let (a, b) = (edge.0.min(edge.1), edge.0.max(edge.1));
    if a == b || b >= cage.points.len() {
        return Err(crate::GeometryError::Invalid(format!(
            "form cage: edge ({a}, {b}) is out of range"
        )));
    }
    let direction = (cage.points[b] - cage.points[a]).normalize_or_zero();
    if direction.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the seed edge has zero length".into(),
        ));
    }
    let mut edge_faces: std::collections::BTreeMap<(usize, usize), Vec<usize>> =
        std::collections::BTreeMap::new();
    for (face_id, face) in cage.faces.iter().enumerate() {
        for i in 0..face.len() {
            let (u, v) = (face[i], face[(i + 1) % face.len()]);
            edge_faces
                .entry((u.min(v), u.max(v)))
                .or_default()
                .push(face_id);
        }
    }
    let mut selected: Vec<(usize, usize)> = edge_faces
        .keys()
        .copied()
        .filter(|&(u, v)| {
            let dir = (cage.points[v] - cage.points[u]).normalize_or_zero();
            dir.dot(direction).abs() >= parallel_tolerance
        })
        .collect();
    selected.sort_unstable();
    // Refuse overlapping splits (two selected edges in one face).
    let mut seen_faces = std::collections::BTreeSet::new();
    for key in &selected {
        for &face_id in &edge_faces[key] {
            if !seen_faces.insert(face_id) {
                return Err(crate::GeometryError::Invalid(
                    "form cage: the parallel edge ring shares a face; insert edges one at a time".into(),
                ));
            }
        }
    }
    let mut result = cage.clone();
    for key in selected {
        result = form_cage_insert_edge(&result, key)?;
    }
    Ok(result)
}

/// Insert a point at a face's centroid and fan the face into triangles
/// (v1: triangles, not quads; the subdivision stencil accepts n-gons).
pub fn form_cage_insert_face_point(
    cage: &FormCage,
    face: usize,
) -> Result<FormCage, crate::GeometryError> {
    let source = cage.faces.get(face).ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "form cage: face {face} is out of range ({} faces)",
            cage.faces.len()
        ))
    })?;
    if source.len() < 3 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the selected face has fewer than three controls".into(),
        ));
    }
    let mut points = cage.points.clone();
    let mut sum = glam::DVec3::ZERO;
    for &index in source {
        if index >= points.len() {
            return Err(crate::GeometryError::Invalid(
                "form cage: the selected face has an out-of-range control".into(),
            ));
        }
        sum += points[index];
    }
    let center = sum / source.len() as f64;
    let center_index = points.len();
    points.push(center);
    let mut faces = cage.faces.clone();
    faces.remove(face);
    for i in 0..source.len() {
        faces.push(vec![source[i], source[(i + 1) % source.len()], center_index]);
    }
    Ok(FormCage { points, faces })
}

/// Set one control point's absolute position (the prototype `set_vertices`).
pub fn form_cage_set_vertex(
    cage: &mut FormCage,
    index: usize,
    position: glam::DVec3,
) -> Result<(), crate::GeometryError> {
    if !position.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form cage: the new control position must be finite".into(),
        ));
    }
    if index >= cage.points.len() {
        return Err(crate::GeometryError::Invalid(format!(
            "form cage: control {index} is out of range ({} controls)",
            cage.points.len()
        )));
    }
    cage.points[index] = position;
    Ok(())
}

/// Unweld one control: every incident face except the first gets its own
/// copy of the point, disconnecting the vertex (boundary edges appear).
pub fn form_cage_unweld(
    cage: &FormCage,
    index: usize,
) -> Result<FormCage, crate::GeometryError> {
    if index >= cage.points.len() {
        return Err(crate::GeometryError::Invalid(format!(
            "form cage: control {index} is out of range ({} controls)",
            cage.points.len()
        )));
    }
    let position = cage.points[index];
    let mut points = cage.points.clone();
    let mut faces = cage.faces.clone();
    let mut first = true;
    for face in &mut faces {
        if face.contains(&index) {
            if first {
                first = false;
                continue;
            }
            let copy = points.len();
            points.push(position);
            for slot in face.iter_mut() {
                if *slot == index {
                    *slot = copy;
                }
            }
        }
    }
    Ok(FormCage { points, faces })
}

/// Transform the whole cage: `scale * (R_axis(angle) * p) + translation`.
/// The rotation is about the axis through the origin; `scale` is uniform.
pub fn form_cage_transform(
    cage: &FormCage,
    translation: glam::DVec3,
    axis: glam::DVec3,
    angle_deg: f64,
    scale: f64,
) -> Result<FormCage, crate::GeometryError> {
    if !translation.is_finite() || !axis.is_finite() || !angle_deg.is_finite() || !scale.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form cage: the transform must be finite".into(),
        ));
    }
    if scale <= 0.0 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the scale must be positive".into(),
        ));
    }
    let rotation = if angle_deg.abs() > 1.0e-12 {
        if axis.length_squared() < 1.0e-24 {
            return Err(crate::GeometryError::Invalid(
                "form cage: a non-zero rotation needs a non-zero axis".into(),
            ));
        }
        glam::DQuat::from_axis_angle(axis.normalize(), angle_deg.to_radians())
    } else {
        glam::DQuat::IDENTITY
    };
    Ok(FormCage {
        points: cage
            .points
            .iter()
            .map(|point| rotation * (*point * scale) + translation)
            .collect(),
        faces: cage.faces.clone(),
    })
}

/// Pull (extrude) one quad face along its outward normal by `distance`:
/// the face becomes the new top, and four side quads connect it to the
/// original ring. v1: quads only.
pub fn form_cage_pull(
    cage: &FormCage,
    face: usize,
    distance: f64,
) -> Result<FormCage, crate::GeometryError> {
    if !distance.is_finite() || distance == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the pull distance must be finite and non-zero".into(),
        ));
    }
    let source = cage.faces.get(face).ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "form cage: face {face} is out of range ({} faces)",
            cage.faces.len()
        ))
    })?;
    if source.len() != 4 {
        return Err(crate::GeometryError::Invalid(
            "form cage: pull needs a quad face".into(),
        ));
    }
    let mut normal = glam::DVec3::ZERO;
    for i in 0..4 {
        let a = cage.points[source[i]];
        let b = cage.points[source[(i + 1) % 4]];
        normal += a.cross(b);
    }
    if normal.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the pulled face has no measurable normal".into(),
        ));
    }
    let unit = normal.normalize();
    let mut points = cage.points.clone();
    let mut top = Vec::with_capacity(4);
    for &index in source {
        top.push(points.len());
        points.push(points[index] + unit * distance);
    }
    let mut faces = cage.faces.clone();
    faces[face] = top.clone();
    for i in 0..4 {
        faces.push(vec![
            source[i],
            source[(i + 1) % 4],
            top[(i + 1) % 4],
            top[i],
        ]);
    }
    Ok(FormCage { points, faces })
}

/// Project every control onto the plane through `origin` with `normal`.
pub fn form_cage_project_plane(
    cage: &FormCage,
    origin: glam::DVec3,
    normal: glam::DVec3,
) -> Result<FormCage, crate::GeometryError> {
    if !origin.is_finite() || !normal.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form cage: the plane must be finite".into(),
        ));
    }
    if normal.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form cage: the plane normal must be non-zero".into(),
        ));
    }
    let unit = normal.normalize();
    Ok(FormCage {
        points: cage
            .points
            .iter()
            .map(|point| *point - (point - origin).dot(unit) * unit)
            .collect(),
        faces: cage.faces.clone(),
    })
}

/// How a cage is matched to a reference cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormMatchMode {
    /// Translate the target so its point centroid meets the reference's.
    Translation,
    /// Scale (per axis) and translate the target so its bounding box meets
    /// the reference's.
    Bbox,
}

/// Match a cage to a reference cage (the prototype `match` tool).
pub fn form_cage_match(
    target: &FormCage,
    reference: &FormCage,
    mode: FormMatchMode,
) -> Result<FormCage, crate::GeometryError> {
    if target.points.is_empty() || reference.points.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "form cage: match needs two non-empty cages".into(),
        ));
    }
    let bounds = |cage: &FormCage| {
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for point in &cage.points {
            for axis in 0..3 {
                min[axis] = min[axis].min(point[axis]);
                max[axis] = max[axis].max(point[axis]);
            }
        }
        (min, max)
    };
    let points = match mode {
        FormMatchMode::Translation => {
            let centroid = |cage: &FormCage| {
                let mut sum = glam::DVec3::ZERO;
                for point in &cage.points {
                    sum += *point;
                }
                sum / cage.points.len() as f64
            };
            let delta = centroid(reference) - centroid(target);
            target
                .points
                .iter()
                .map(|point| *point + delta)
                .collect()
        }
        FormMatchMode::Bbox => {
            let (target_min, target_max) = bounds(target);
            let (reference_min, reference_max) = bounds(reference);
            let mut scale = [1.0_f64; 3];
            for axis in 0..3 {
                let target_extent = target_max[axis] - target_min[axis];
                let reference_extent = reference_max[axis] - reference_min[axis];
                if target_extent > 1.0e-12 {
                    scale[axis] = reference_extent / target_extent;
                }
            }
            target
                .points
                .iter()
                .map(|point| {
                    glam::DVec3::new(
                        (point.x - target_min[0]) * scale[0] + reference_min[0],
                        (point.y - target_min[1]) * scale[1] + reference_min[1],
                        (point.z - target_min[2]) * scale[2] + reference_min[2],
                    )
                })
                .collect()
        }
    };
    Ok(FormCage {
        points,
        faces: target.faces.clone(),
    })
}

/// Linear blend between two cages with matching topology: `p' = (1-t)·a +
/// t·b`. v1 requires the same point count and identical faces.
pub fn form_cage_blend(
    target: &FormCage,
    reference: &FormCage,
    t: f64,
) -> Result<FormCage, crate::GeometryError> {
    if !t.is_finite() || !(0.0..=1.0).contains(&t) {
        return Err(crate::GeometryError::Invalid(
            "form cage: the blend factor must be in 0..=1".into(),
        ));
    }
    if target.points.len() != reference.points.len() || target.faces != reference.faces {
        return Err(crate::GeometryError::Invalid(
            "form cage: blend needs matching point counts and faces".into(),
        ));
    }
    Ok(FormCage {
        points: target
            .points
            .iter()
            .zip(reference.points.iter())
            .map(|(a, b)| *a * (1.0 - t) + *b * t)
            .collect(),
        faces: target.faces.clone(),
    })
}

/// Repair a cage: drop degenerate faces (repeated/out-of-range indices) and
/// merge control points closer than `tolerance` (union-find), remapping the
/// faces. Returns the repaired cage.
pub fn form_cage_repair(cage: &FormCage, tolerance: f64) -> FormCage {
    let tolerance = if tolerance.is_finite() && tolerance > 0.0 {
        tolerance
    } else {
        1.0e-6
    };
    let mut faces: Vec<Vec<usize>> = cage
        .faces
        .iter()
        .filter(|face| {
            let mut seen = std::collections::BTreeSet::new();
            face.len() >= 3
                && face
                    .iter()
                    .all(|&index| index < cage.points.len() && seen.insert(index))
        })
        .cloned()
        .collect();
    // Union-find over the control points.
    let mut parent: Vec<usize> = (0..cage.points.len()).collect();
    fn find(parent: &mut [usize], index: usize) -> usize {
        let mut root = index;
        while parent[root] != root {
            root = parent[root];
        }
        let mut current = index;
        while parent[current] != current {
            let next = parent[current];
            parent[current] = root;
            current = next;
        }
        root
    }
    for i in 0..cage.points.len() {
        for j in (i + 1)..cage.points.len() {
            if (cage.points[i] - cage.points[j]).length() <= tolerance {
                let root_i = find(&mut parent, i);
                let root_j = find(&mut parent, j);
                if root_i != root_j {
                    parent[root_j] = root_i;
                }
            }
        }
    }
    // Remap to the surviving roots, in first-occurrence order.
    let mut remap: std::collections::BTreeMap<usize, usize> = std::collections::BTreeMap::new();
    let mut points = Vec::new();
    for (index, point) in cage.points.iter().enumerate() {
        let root = find(&mut parent, index);
        let next = *remap.entry(root).or_insert_with(|| {
            points.push(*point);
            points.len() - 1
        });
        let _ = next;
    }
    for face in &mut faces {
        for index in face.iter_mut() {
            let root = find(&mut parent, *index);
            *index = remap[&root];
        }
    }
    faces.retain(|face| {
        let mut seen = std::collections::BTreeSet::new();
        face.len() >= 3 && face.iter().all(|& index| seen.insert(index))
    });
    FormCage { points, faces }
}

/// Edge/face quality of a cage (prototype "quality").
#[derive(Clone, Debug, PartialEq)]
pub struct FormCageQuality {
    pub edges: usize,
    pub min_edge: f64,
    pub max_edge: f64,
    pub mean_edge: f64,
    pub faces: usize,
    pub min_area: f64,
    pub max_area: f64,
    pub mean_area: f64,
    /// Worst face aspect ratio (longest edge / shortest edge).
    pub worst_aspect: f64,
}

/// Measure the cage's edge lengths and face areas/aspects.
pub fn form_cage_quality(cage: &FormCage) -> FormCageQuality {
    use std::collections::BTreeMap;
    let mut edge_lengths: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    let mut min_area = f64::INFINITY;
    let mut max_area = 0.0_f64;
    let mut area_sum = 0.0;
    let mut worst_aspect = 1.0_f64;
    let mut faces = 0usize;
    for face in &cage.faces {
        if face.len() < 3 {
            continue;
        }
        faces += 1;
        let mut area = 0.0;
        let mut shortest = f64::INFINITY;
        let mut longest = 0.0_f64;
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            if a >= cage.points.len() || b >= cage.points.len() {
                continue;
            }
            let length = (cage.points[b] - cage.points[a]).length();
            shortest = shortest.min(length);
            longest = longest.max(length);
            edge_lengths.entry((a.min(b), a.max(b))).or_insert(length);
            let next = face[(i + 2) % face.len()];
            if next < cage.points.len() {
                area += cage.points[a]
                    .cross(cage.points[b])
                    .dot(cage.points[next]);
            }
        }
        let area = (area * 0.5).abs();
        min_area = min_area.min(area);
        max_area = max_area.max(area);
        area_sum += area;
        if shortest > 0.0 {
            worst_aspect = worst_aspect.max(longest / shortest);
        }
    }
    let lengths: Vec<f64> = edge_lengths.values().copied().collect();
    let (min_edge, max_edge, mean_edge) = if lengths.is_empty() {
        (0.0, 0.0, 0.0)
    } else {
        (
            lengths.iter().copied().fold(f64::INFINITY, f64::min),
            lengths.iter().copied().fold(0.0_f64, f64::max),
            lengths.iter().sum::<f64>() / lengths.len() as f64,
        )
    };
    FormCageQuality {
        edges: lengths.len(),
        min_edge,
        max_edge,
        mean_edge,
        faces,
        min_area: if faces == 0 { 0.0 } else { min_area },
        max_area,
        mean_area: if faces == 0 { 0.0 } else { area_sum / faces as f64 },
        worst_aspect,
    }
}

/// Topology summary: Euler characteristic, genus, boundary loops.
#[derive(Clone, Debug, PartialEq)]
pub struct FormCageTopology {
    pub points: usize,
    pub edges: usize,
    pub faces: usize,
    pub euler: i64,
    /// Boundary loops (connected components of boundary edges).
    pub boundary_loops: usize,
    /// Genus of the closed surface (0 = sphere, 1 = torus); `None` when the
    /// surface has a boundary.
    pub genus: Option<i64>,
}

/// Count boundary loops and derive the Euler characteristic/genus.
pub fn form_cage_topology(cage: &FormCage) -> FormCageTopology {
    use std::collections::{BTreeMap, BTreeSet};
    let mut edge_faces: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for face in &cage.faces {
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            if a >= cage.points.len() || b >= cage.points.len() || a == b {
                continue;
            }
            *edge_faces.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let boundary: Vec<(usize, usize)> = edge_faces
        .iter()
        .filter(|&(_, &uses)| uses == 1)
        .map(|(&edge, _)| edge)
        .collect();
    // Connected components of the boundary edge graph.
    let mut adjacency: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &(a, b) in &boundary {
        adjacency.entry(a).or_default().push(b);
        adjacency.entry(b).or_default().push(a);
    }
    let mut seen = BTreeSet::new();
    let mut loops = 0usize;
    for &start in adjacency.keys() {
        if !seen.insert(start) {
            continue;
        }
        loops += 1;
        let mut stack = vec![start];
        while let Some(node) = stack.pop() {
            if let Some(neighbours) = adjacency.get(&node) {
                for &next in neighbours {
                    if seen.insert(next) {
                        stack.push(next);
                    }
                }
            }
        }
    }
    let euler = cage.points.len() as i64 - edge_faces.len() as i64 + cage.faces.len() as i64;
    let genus = if boundary.is_empty() {
        Some((2 - euler) / 2)
    } else {
        None
    };
    FormCageTopology {
        points: cage.points.len(),
        edges: edge_faces.len(),
        faces: cage.faces.len(),
        euler,
        boundary_loops: loops,
        genus,
    }
}

/// The cage's topology/geometry report (prototype "validate"/"inspect").
#[derive(Clone, Debug, PartialEq)]
pub struct FormCageReport {
    pub points: usize,
    pub faces: usize,
    pub edges: usize,
    /// Edges used by exactly one face (an open boundary).
    pub boundary_edges: usize,
    /// Edges used by more than two faces (non-manifold).
    pub non_manifold_edges: usize,
    /// Degenerate faces (repeated or out-of-range indices).
    pub degenerate_faces: usize,
    pub creases: usize,
    pub min_point: [f64; 3],
    pub max_point: [f64; 3],
}

/// Count the cage's edges and report boundary/non-manifold/degenerate use.
pub fn form_cage_report(
    cage: &FormCage,
    creases: &[(usize, usize, f64)],
) -> FormCageReport {
    use std::collections::BTreeMap;
    let mut edge_faces: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut degenerate = 0usize;
    for face in &cage.faces {
        let mut seen = std::collections::BTreeSet::new();
        let mut bad = face.len() < 3;
        for &index in face {
            if index >= cage.points.len() || !seen.insert(index) {
                bad = true;
            }
        }
        if bad {
            degenerate += 1;
            continue;
        }
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            *edge_faces.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let boundary_edges = edge_faces.values().filter(|&&uses| uses == 1).count();
    let non_manifold_edges = edge_faces.values().filter(|&&uses| uses > 2).count();
    let mut min_point = [f64::INFINITY; 3];
    let mut max_point = [f64::NEG_INFINITY; 3];
    for point in &cage.points {
        for axis in 0..3 {
            min_point[axis] = min_point[axis].min(point[axis]);
            max_point[axis] = max_point[axis].max(point[axis]);
        }
    }
    if cage.points.is_empty() {
        min_point = [0.0; 3];
        max_point = [0.0; 3];
    }
    FormCageReport {
        points: cage.points.len(),
        faces: cage.faces.len(),
        edges: edge_faces.len(),
        boundary_edges,
        non_manifold_edges,
        degenerate_faces: degenerate,
        creases: creases.len(),
        min_point,
        max_point,
    }
}

/// Mirror a subdivision form's control cage about the plane through/// `plane_origin` with `plane_normal`, then subdivide: a new mirrored form
/// body (the source form feature is only read for its primitive parameters).
/// SolidCore arm only.
pub fn form_body_mirrored(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    plane_origin: glam::DVec3,
    plane_normal: glam::DVec3,
) -> Result<Body, crate::GeometryError> {
    if !plane_origin.is_finite() || !plane_normal.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form mirror: the plane origin and normal must be finite".into(),
        ));
    }
    if plane_normal.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form mirror: the plane normal must be non-zero".into(),
        ));
    }
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    let unit = plane_normal.normalize();
    let points = cage
        .points
        .iter()
        .map(|point| {
            let p = glam::DVec3::new(point.x, point.y, point.z);
            let mirrored = p - 2.0 * (p - plane_origin).dot(unit) * unit;
            ::solidcore::Vec3::new(mirrored.x, mirrored.y, mirrored.z)
        })
        .collect();
    form_body_from_cage(points, cage.faces, levels)
}

/// Make a subdivision form's control cage symmetric about the plane through
/// `plane_origin` with `plane_normal` (`cad_geom::cage_symmetry::mirrored`),
/// then subdivide: a new form body, the source form feature only read.
pub fn form_body_symmetrized(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    plane_origin: glam::DVec3,
    plane_normal: glam::DVec3,
    keep: crate::FormMirrorKeep,
    tolerance: f64,
) -> Result<Body, crate::GeometryError> {
    use cad_geom::cage_symmetry::{mirrored, Cage, MirrorKeep};
    use cad_geom::symmetry::MirrorPlane;
    if !plane_origin.is_finite() || !plane_normal.is_finite() {
        return Err(crate::GeometryError::Invalid(
            "form symmetry: the mirror plane needs a finite origin and normal".into(),
        ));
    }
    if plane_normal.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form symmetry: the mirror plane normal must be non-zero".into(),
        ));
    }
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(crate::GeometryError::Invalid(
            "form symmetry: tolerance must be finite and non-negative".into(),
        ));
    }
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    let plane = MirrorPlane::through(
        [plane_origin.x, plane_origin.y, plane_origin.z].into(),
        [plane_normal.x, plane_normal.y, plane_normal.z].into(),
    )
    .ok_or_else(|| {
        crate::GeometryError::Invalid(
            "form symmetry: the mirror plane normal must be non-zero".into(),
        )
    })?;
    let points: Vec<_> = cage
        .points
        .iter()
        .map(|p| [p.x, p.y, p.z].into())
        .collect();
    let view = Cage {
        points: &points,
        faces: &cage.faces,
    };
    let mirror_keep = match keep {
        crate::FormMirrorKeep::Positive => MirrorKeep::Positive,
        crate::FormMirrorKeep::Negative => MirrorKeep::Negative,
        crate::FormMirrorKeep::Average => MirrorKeep::Average,
    };
    let made = mirrored(view, plane, mirror_keep, tolerance)
        .map_err(|e| crate::GeometryError::Invalid(format!("form symmetry: {e:?}")))?;
    let out: Vec<::solidcore::Vec3> = made
        .points
        .iter()
        .map(|p| ::solidcore::Vec3::new(p.x, p.y, p.z))
        .collect();
    form_body_from_cage(out, cage.faces, levels)
}

/// [`form_body_extruded_face_along`] for several control-cage faces at once
/// (the same extrusion vector for every selected face).
pub fn form_body_extruded_faces_along(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    levels: u32,
    path: &[glam::DVec3],
    faces: &[usize],
    distance: f64,
    direction: Option<glam::DVec3>,
) -> Result<Body, crate::GeometryError> {
    use ::solidcore::form_cage::extrusion::{extrude as cage_extrude, Selection};
    if faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "form extrude: no cage faces selected".into(),
        ));
    }
    if !distance.is_finite() || distance == 0.0 {
        return Err(crate::GeometryError::Invalid(
            "form extrude: distance must be finite and non-zero".into(),
        ));
    }
    if let Some(dir) = direction {
        if !dir.is_finite() || dir.length_squared() < 1.0e-24 {
            return Err(crate::GeometryError::Invalid(
                "form extrude: direction must be finite and non-zero".into(),
            ));
        }
    }
    let cage = form_cage_for(primitive, width, depth, height, path)?;
    for &face in faces {
        let quad = cage.faces.get(face).ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "form extrude: face {face} is out of range (the cage has {} faces)",
                cage.faces.len()
            ))
        })?;
        if quad.len() < 3 {
            return Err(crate::GeometryError::Invalid(
                "form extrude: a selected cage face has fewer than three controls".into(),
            ));
        }
    }
    let unit = match direction {
        Some(dir) => dir.normalize(),
        None => {
            let quad = &cage.faces[faces[0]];
            let mut normal = ::solidcore::Vec3::new(0.0, 0.0, 0.0);
            for i in 0..quad.len() {
                let a = cage.points[quad[i]];
                let b = cage.points[quad[(i + 1) % quad.len()]];
                normal = normal + a.cross(b);
            }
            let length = normal.length();
            if !length.is_finite() || length < 1.0e-12 {
                return Err(crate::GeometryError::Invalid(
                    "form extrude: the selected cage face has no measurable normal".into(),
                ));
            }
            glam::DVec3::new(normal.x / length, normal.y / length, normal.z / length)
        }
    };
    let delta = ::solidcore::Vec3::new(
        unit.x * distance,
        unit.y * distance,
        unit.z * distance,
    );
    let extrusion = cage_extrude(
        &cage.points,
        &cage.faces,
        Selection::Faces(faces),
        delta,
        false,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("form extrude: {e}")))?;
    form_body_from_cage(extrusion.cage.points, extrusion.cage.faces, levels)
}

/// Build the primitive control cage for a form primitive.
fn form_cage_for(
    primitive: &str,
    width: f64,
    depth: f64,
    height: f64,
    path: &[glam::DVec3],
) -> Result<::solidcore::form_cage::CageGeometry, crate::GeometryError> {
    use ::solidcore::form_cage::{self, Primitive};
    if !(width.is_finite() && width > 0.0) {
        return Err(crate::GeometryError::Invalid(
            "form: width must be positive and finite".into(),
        ));
    }
    let name = primitive.trim().to_ascii_lowercase();
    let kind = match name.as_str() {
        "box" => Primitive::Box,
        "plane" => Primitive::Plane,
        "quadball" => Primitive::Quadball,
        "cylinder" => Primitive::Cylinder,
        "sphere" => Primitive::Sphere,
        "torus" => Primitive::Torus,
        "tube" => Primitive::Tube,
        "pipe" => Primitive::Pipe,
        other => {
            return Err(crate::GeometryError::Invalid(format!(
                "form: unknown primitive '{other}' (box/plane/quadball/cylinder/sphere/torus/tube/pipe)"
            )))
        }
    };
    let positive = |value: f64, what: &str| -> Result<f64, crate::GeometryError> {
        if value.is_finite() && value > 0.0 {
            Ok(value)
        } else {
            Err(crate::GeometryError::Invalid(format!(
                "form: {what} must be positive and finite"
            )))
        }
    };
    let (dimensions, radii, segments): ([f64; 3], [f64; 2], [usize; 3]) = match kind {
        Primitive::Box => (
            [width, positive(depth, "depth")?, positive(height, "height")?],
            [0.0, 0.0],
            [1, 1, 1],
        ),
        Primitive::Plane => (
            [width, positive(depth, "depth")?, width],
            [0.0, 0.0],
            [2, 2, 1],
        ),
        Primitive::Quadball => ([width, width, width], [0.0, 0.0], [2, 2, 2]),
        Primitive::Cylinder => (
            [width, width, positive(height, "height")?],
            [0.0, 0.0],
            [2, 2, 1],
        ),
        Primitive::Sphere => ([width, width, width], [0.0, 0.0], [2, 2, 1]),
        Primitive::Torus => {
            let minor = positive(depth, "minor radius")?;
            if minor >= width {
                return Err(crate::GeometryError::Invalid(
                    "form: torus minor radius must be smaller than its major radius".into(),
                ));
            }
            ([width, width, width], [width, minor], [2, 2, 1])
        }
        Primitive::Tube => {
            let inner = positive(depth, "inner radius")?;
            if inner >= width {
                return Err(crate::GeometryError::Invalid(
                    "form: tube inner radius must be smaller than its outer radius".into(),
                ));
            }
            (
                [width, width, positive(height, "height")?],
                [width, inner],
                [2, 2, 1],
            )
        }
        Primitive::Pipe => (
            [width, width, positive(height, "height")?],
            [0.0, 0.0],
            [2, 2, 1],
        ),
    };
    let native_path: Vec<::solidcore::Vec3> = path
        .iter()
        .map(|p| ::solidcore::Vec3::new(p.x, p.y, p.z))
        .collect();
    form_cage::build(kind, dimensions, segments, radii, &native_path)
        .map_err(|e| crate::GeometryError::Failed(format!("form cage: {e}")))
}

/// Cage edits applied before subdivision: edge creases (a cage-edge midpoint
/// plus its sharpness) and control-point moves (the nearest cage control to a
/// point, moved by a delta). Coordinates are cage-space millimetres.
#[derive(Clone, Default)]
pub struct FormCageEdits {
    /// (edge midpoint, sharpness 0..=10; 10 = permanent crease).
    pub creases: Vec<(glam::DVec3, f64)>,
    /// (nearest control point, delta).
    pub moves: Vec<(glam::DVec3, glam::DVec3)>,
    /// Match tolerance in mm (default 1e-6).
    pub tolerance: f64,
}

/// Subdivide a form cage and triangulate it into the triangle-soup body.
fn form_body_from_cage(
    points: Vec<::solidcore::Vec3>,
    faces: Vec<Vec<usize>>,
    levels: u32,
) -> Result<Body, crate::GeometryError> {
    form_body_from_cage_edits(points, faces, levels, &FormCageEdits::default())
}

/// [`form_body_from_cage`] with authored cage edits (creases + control moves).
fn form_body_from_cage_edits(
    mut points: Vec<::solidcore::Vec3>,
    mut faces: Vec<Vec<usize>>,
    levels: u32,
    edits: &FormCageEdits,
) -> Result<Body, crate::GeometryError> {
    let tolerance = if edits.tolerance.is_finite() && edits.tolerance > 0.0 {
        edits.tolerance
    } else {
        1.0e-6
    };
    let sharp = resolve_crease_sharpness(&points, &faces, &edits.creases, tolerance)?;
    for &(point, delta) in &edits.moves {
        move_nearest_control(&mut points, point, delta, tolerance)?;
    }
    form_body_from_cage_sharp(points, faces, levels, sharp)
}

/// Subdivide a cage with a pre-resolved edge-sharpness map (index keys).
fn form_body_from_cage_sharp(
    mut points: Vec<::solidcore::Vec3>,
    mut faces: Vec<Vec<usize>>,
    levels: u32,
    mut sharp: std::collections::BTreeMap<(usize, usize), f64>,
) -> Result<Body, crate::GeometryError> {
    if levels > 6 {
        return Err(crate::GeometryError::Invalid(format!(
            "form: subdivision level {levels} exceeds the 0..=6 budget"
        )));
    }
    for _ in 0..levels {
        let (next_points, next_faces, next_sharp) =
            catmull_clark_step_sharp(&points, &faces, &sharp)?;
        points = next_points;
        faces = next_faces;
        sharp = next_sharp;
    }
    let nodes: Vec<glam::DVec3> = points
        .iter()
        .map(|p| glam::DVec3::new(p.x, p.y, p.z))
        .collect();
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(faces.len() * 2);
    for face in &faces {
        for i in 1..face.len().saturating_sub(1) {
            triangles.push([face[0] as u32, face[i] as u32, face[i + 1] as u32]);
        }
    }
    // A closed cage winds outward in the generator; guard the sign so the
    // soup's signed-volume measure answers positive.
    let signed_six: f64 = triangles
        .iter()
        .map(|t| {
            let a = nodes[t[0] as usize];
            let b = nodes[t[1] as usize];
            let c = nodes[t[2] as usize];
            a.dot(b.cross(c))
        })
        .sum();
    if signed_six < -1.0e-9 {
        for t in &mut triangles {
            t.swap(1, 2);
        }
    }
    Body::from_triangle_soup(&nodes, &triangles)
}

/// Resolve authored crease midpoints to cage-edge keys. An edge whose
/// midpoint lies within `tolerance` of the authored point is creased; the
/// nearest such edge wins and later authors override earlier ones.
fn resolve_crease_sharpness(
    points: &[::solidcore::Vec3],
    faces: &[Vec<usize>],
    creases: &[(glam::DVec3, f64)],
    tolerance: f64,
) -> Result<std::collections::BTreeMap<(usize, usize), f64>, crate::GeometryError> {
    use std::collections::BTreeMap;
    let mut sharp = BTreeMap::new();
    if creases.is_empty() {
        return Ok(sharp);
    }
    let table = cage_edge_table(points, faces)?;
    for &(authored, value) in creases {
        if !authored.is_finite() || !value.is_finite() || !(0.0..=10.0).contains(&value) {
            return Err(crate::GeometryError::Invalid(
                "form crease: sharpness must be a finite number in 0..=10".into(),
            ));
        }
        let mut best: Option<(f64, (usize, usize))> = None;
        for (&key, _) in &table.ids {
            let a = points[key.0];
            let b = points[key.1];
            let mid = glam::DVec3::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5);
            let distance = (mid - authored).length();
            if distance <= tolerance && best.is_none_or(|(best_distance, _)| distance < best_distance) {
                best = Some((distance, key));
            }
        }
        let (_, key) = best.ok_or_else(|| {
            crate::GeometryError::Invalid(format!(
                "form crease: no cage edge midpoint within {tolerance} mm of ({}, {}, {})",
                authored.x, authored.y, authored.z
            ))
        })?;
        sharp.insert(key, value);
    }
    Ok(sharp)
}

/// Move the cage control nearest `point` by `delta`; the nearest control
/// within `tolerance` wins and the move is refused when none matches.
fn move_nearest_control(
    points: &mut [::solidcore::Vec3],
    point: glam::DVec3,
    delta: glam::DVec3,
    tolerance: f64,
) -> Result<(), crate::GeometryError> {
    if !point.is_finite() || !delta.is_finite() || delta.length_squared() < 1.0e-24 {
        return Err(crate::GeometryError::Invalid(
            "form control move: point and delta must be finite and delta non-zero".into(),
        ));
    }
    let mut best: Option<(f64, usize)> = None;
    for (index, control) in points.iter().enumerate() {
        let distance = (glam::DVec3::new(control.x, control.y, control.z) - point).length();
        if distance <= tolerance && best.is_none_or(|(best_distance, _)| distance < best_distance) {
            best = Some((distance, index));
        }
    }
    let (_, index) = best.ok_or_else(|| {
        crate::GeometryError::Invalid(format!(
            "form control move: no cage control within {tolerance} mm of ({}, {}, {})",
            point.x, point.y, point.z
        ))
    })?;
    let control = &mut points[index];
    *control = ::solidcore::Vec3::new(control.x + delta.x, control.y + delta.y, control.z + delta.z);
    Ok(())
}

/// The canonical cage edge table: `(min, max)` endpoint pair -> edge id, the
/// incident face ids in encounter order, and per-vertex edge lists.
struct CageEdgeTable {
    edges: Vec<::solidcore::form_subdivision::StepEdge>,
    incident: Vec<Vec<usize>>,
    ids: std::collections::BTreeMap<(usize, usize), usize>,
}

fn cage_edge_table(
    points: &[::solidcore::Vec3],
    faces: &[Vec<usize>],
) -> Result<CageEdgeTable, crate::GeometryError> {
    use ::solidcore::form_subdivision::StepEdge;
    use std::collections::BTreeMap;
    if points.is_empty() || faces.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "form subdivision: the cage carries no points or faces".into(),
        ));
    }
    let mut edge_ids: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut edges: Vec<StepEdge> = Vec::new();
    let mut incident: Vec<Vec<usize>> = vec![Vec::new(); points.len()];
    for (face_id, face) in faces.iter().enumerate() {
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            if a == b || a >= points.len() || b >= points.len() {
                return Err(crate::GeometryError::Invalid(
                    "form subdivision: degenerate cage face".into(),
                ));
            }
            let key = (a.min(b), a.max(b));
            match edge_ids.get(&key) {
                Some(&edge_id) => {
                    let edge = &mut edges[edge_id];
                    if edge.faces[0].is_none() {
                        edge.faces[0] = Some(face_id);
                    } else if edge.faces[1].is_none() {
                        edge.faces[1] = Some(face_id);
                    }
                }
                None => {
                    let edge_id = edges.len();
                    edge_ids.insert(key, edge_id);
                    edges.push(StepEdge {
                        vertices: [key.0, key.1],
                        faces: [Some(face_id), None],
                        sharpness: 0.0,
                    });
                    incident[key.0].push(edge_id);
                    incident[key.1].push(edge_id);
                }
            }
        }
    }
    Ok(CageEdgeTable {
        edges,
        incident,
        ids: edge_ids,
    })
}

/// One Catmull-Clark step: the SolidCore forms stencil (`step_points`)
/// computes the new control coordinates (old vertices, edge points, face
/// points); this helper owns the connectivity update (each n-gon becomes n
/// quads: old vertex, next edge point, face point, previous edge point).
fn catmull_clark_step(
    points: &[::solidcore::Vec3],
    faces: &[Vec<usize>],
) -> Result<(Vec<::solidcore::Vec3>, Vec<Vec<usize>>), crate::GeometryError> {
    let (next_points, next_faces, _) =
        catmull_clark_step_sharp(points, faces, &std::collections::BTreeMap::new())?;
    Ok((next_points, next_faces))
}

/// [`catmull_clark_step`] with authored edge sharpness. The returned map
/// carries each crease onto the child edge the next step subdivides, with
/// [`::solidcore::form_subdivision::decay_sharpness`] applied once per step.
fn catmull_clark_step_sharp(
    points: &[::solidcore::Vec3],
    faces: &[Vec<usize>],
    sharp: &std::collections::BTreeMap<(usize, usize), f64>,
) -> Result<
    (
        Vec<::solidcore::Vec3>,
        Vec<Vec<usize>>,
        std::collections::BTreeMap<(usize, usize), f64>,
    ),
    crate::GeometryError,
> {
    use ::solidcore::form_subdivision::{decay_sharpness, step_points};
    use std::collections::BTreeMap;
    let table = cage_edge_table(points, faces)?;
    let mut edges = table.edges;
    for edge in &mut edges {
        let key = (edge.vertices[0].min(edge.vertices[1]), edge.vertices[0].max(edge.vertices[1]));
        edge.sharpness = sharp.get(&key).copied().unwrap_or(0.0);
    }
    let corners = vec![0.0_f64; points.len()];
    let next_points = step_points(points, faces, &edges, &table.incident, &corners)
        .map_err(|e| crate::GeometryError::Failed(format!("form subdivision: {e}")))?;
    let vertex_count = points.len();
    let face_base = vertex_count + edges.len();
    let mut next_faces: Vec<Vec<usize>> = Vec::with_capacity(faces.len() * 4);
    let mut next_sharp: BTreeMap<(usize, usize), f64> = BTreeMap::new();
    for (face_id, face) in faces.iter().enumerate() {
        let n = face.len();
        let face_point = face_base + face_id;
        for i in 0..n {
            let v = face[i];
            let next_v = face[(i + 1) % n];
            let prev_v = face[(i + n - 1) % n];
            let old_key = (v.min(next_v), v.max(next_v));
            let e_next = table.ids[&old_key];
            let e_prev = table.ids[&(v.min(prev_v), v.max(prev_v))];
            // The child edge from `v` to the old edge's point carries the
            // old edge's crease into the next step.
            let child = (v.min(vertex_count + e_next), v.max(vertex_count + e_next));
            let decayed = decay_sharpness(sharp.get(&old_key).copied().unwrap_or(0.0));
            next_sharp.insert(child, decayed);
            next_faces.push(vec![
                v,
                vertex_count + e_next,
                face_point,
                vertex_count + e_prev,
            ]);
        }
    }
    Ok((next_points, next_faces, next_sharp))
}

#[cfg(test)]
mod screw_sweep_tests {
    use super::*;
    use crate::ProfileSegment;
    use glam::DVec3;

    /// A closed 64-gon circle of radius `r` centred at `(cx, 0, cz)` in the
    /// XZ plane (a meridian profile for a Z-axis screw sweep).
    fn xz_circle(cx: f64, cz: f64, r: f64, n: usize) -> Vec<ProfileSegment> {
        let mut pts = Vec::with_capacity(n);
        for k in 0..n {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            pts.push(DVec3::new(cx + r * a.cos(), 0.0, cz + r * a.sin()));
        }
        (0..n)
            .map(|k| ProfileSegment::Line {
                p0: pts[k],
                p1: pts[(k + 1) % n],
            })
            .collect()
    }

    /// The helical sweep of a round wire about +Z: its volume is the wire's
    /// area times the helix arc length.
    #[test]
    fn a_screw_sweep_of_a_round_wire_has_the_helix_volume() {
        let (big_r, wire_r, pitch, turns) = (10.0, 1.0, 4.0, 2.0);
        let profile = xz_circle(big_r, 0.0, wire_r, 64);
        let body = screw_sweep_solid(&profile, DVec3::ZERO, DVec3::Z, pitch, turns, 1e-4)
            .expect("screw sweep");
        let area = 0.5 * 64.0 * wire_r * wire_r * (std::f64::consts::TAU / 64.0).sin();
        let helix = ((std::f64::consts::TAU * big_r).powi(2) + pitch * pitch).sqrt();
        let expected = area * helix * turns;
        let volume = body.volume();
        assert!(
            (volume - expected).abs() < 0.02 * expected,
            "coil volume {volume} vs analytic {expected}"
        );
    }

    /// The OCCT arm builds the same coil from a helix wire + pipe shell:
    /// its volume matches the same analytic helix value.
    #[test]
    fn an_occt_coil_sweep_has_the_helix_volume() {
        let (big_r, wire_r, pitch, turns) = (10.0, 1.0, 4.0, 2.0);
        let n = 64usize;
        let profile: Vec<DVec3> = (0..n)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                DVec3::new(big_r + wire_r * a.cos(), 0.0, wire_r * a.sin())
            })
            .collect();
        let body = crate::Body::occt_coil_sweep(&profile, 2.0 * big_r, pitch, turns)
            .expect("occt coil sweep");
        let area = 0.5 * n as f64 * wire_r * wire_r * (std::f64::consts::TAU / n as f64).sin();
        let helix = ((std::f64::consts::TAU * big_r).powi(2) + pitch * pitch).sqrt();
        let expected = area * helix * turns;
        let volume = body.volume();
        assert!(
            (volume - expected).abs() < 0.03 * expected,
            "occt coil volume {volume} vs analytic {expected}"
        );
    }

    /// The curve sweep along a 3D polyline: a circle swept up a straight
    /// segment gives a cylinder (area x length); a bent 3D path gives a
    /// solid; bad inputs are refused.
    #[test]
    fn a_curve_sweep_follows_a_3d_path() {
        let n = 64usize;
        let r = 2.0;
        let pts: Vec<DVec3> = (0..n)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                DVec3::new(r * a.cos(), r * a.sin(), 0.0)
            })
            .collect();
        let profile: Vec<ProfileSegment> = (0..n)
            .map(|k| ProfileSegment::Line { p0: pts[k], p1: pts[(k + 1) % n] })
            .collect();
        let area = 0.5 * n as f64 * r * r * (std::f64::consts::TAU / n as f64).sin();

        // A straight vertical path.
        let straight = sweep_curve_3d_solid(
            &profile,
            &[DVec3::ZERO, DVec3::new(0.0, 0.0, 10.0)],
            true,
        )
        .expect("straight 3D sweep");
        let expected = area * 10.0;
        assert!(
            (straight.volume() - expected).abs() < 0.03 * expected,
            "straight 3D sweep volume {} vs {expected}",
            straight.volume()
        );

        // A gentle curve in the XY plane (a quarter arc of R 10): the profile
        // turned into the YZ plane (normal to the path start along +X); the
        // volume is the area times the arc length (pi/2 x 10).
        let arc: Vec<DVec3> = (0..=24)
            .map(|k| {
                let a = std::f64::consts::FRAC_PI_2 * k as f64 / 24.0;
                DVec3::new(10.0 * a.sin(), 10.0 * (1.0 - a.cos()), 0.0)
            })
            .collect();
        let yz_profile: Vec<ProfileSegment> = (0..n)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                let p0 = DVec3::new(0.0, r * a.cos(), r * a.sin());
                let b = std::f64::consts::TAU * (k + 1) as f64 / n as f64;
                let p1 = DVec3::new(0.0, r * b.cos(), r * b.sin());
                ProfileSegment::Line { p0, p1 }
            })
            .collect();
        let curved = sweep_curve_3d_solid(&yz_profile, &arc, true).expect("curved 3D sweep");
        let expected_arc = area * (std::f64::consts::FRAC_PI_2 * 10.0);
        assert!(
            (curved.volume() - expected_arc).abs() < 0.03 * expected_arc,
            "curved 3D sweep volume {} vs {expected_arc}",
            curved.volume()
        );

        // Bad inputs are refused.
        assert!(sweep_curve_3d_solid(&profile, &[DVec3::ZERO], true).is_err());
        assert!(sweep_curve_3d_solid(&[], &[DVec3::ZERO, DVec3::Z], true).is_err());
    }

    /// A non-positive pitch, a zero axis and an empty profile are refused.
    #[test]
    fn a_screw_sweep_refuses_bad_inputs() {
        let profile = xz_circle(10.0, 0.0, 1.0, 16);
        assert!(screw_sweep_solid(&profile, DVec3::ZERO, DVec3::Z, 0.0, 1.0, 1e-4).is_err());
        assert!(screw_sweep_solid(&profile, DVec3::ZERO, DVec3::Z, 2.0, 0.0, 1e-4).is_err());
        assert!(screw_sweep_solid(&profile, DVec3::ZERO, DVec3::ZERO, 2.0, 1.0, 1e-4).is_err());
        assert!(screw_sweep_solid(&[], DVec3::ZERO, DVec3::Z, 2.0, 1.0, 1e-4).is_err());
    }
}

#[cfg(test)]
mod form_tests {
    use super::*;

    /// The form box: level 0 is the faceted cage (the exact w x d x h box),
    /// and each Catmull-Clark level smooths it while keeping a positive
    /// closed volume.
    #[test]
    fn a_form_box_is_a_closed_subdivided_mesh() {
        let cage = form_body("box", 60.0, 40.0, 20.0, 0).expect("form box level 0");
        let v0 = cage.volume();
        assert!((v0 - 48000.0).abs() < 1e-6 * 48000.0, "cage volume {v0}");
        let level1 = form_body("box", 60.0, 40.0, 20.0, 1).expect("level 1");
        let v1 = level1.volume();
        assert!(v1 > 0.0 && v1 < v0, "level 1 volume {v1} vs cage {v0}");
        let level2 = form_body("box", 60.0, 40.0, 20.0, 2).expect("level 2");
        let v2 = level2.volume();
        assert!(v2 > 0.0 && v2 < v1, "level 2 volume {v2} vs level 1 {v1}");
    }

    /// A subdivided sphere stays inside the analytic ball volume (the
    /// inscribed cage's Catmull-Clark limit surface) and lands within 15%
    /// of it at four levels.
    #[test]
    fn a_form_sphere_approaches_the_ball_volume() {
        let expected = std::f64::consts::PI * 4.0 / 3.0 * 20.0_f64.powi(3);
        let cage = form_body("sphere", 40.0, 40.0, 40.0, 0)
            .expect("form sphere cage")
            .volume();
        let volume = form_body("sphere", 40.0, 40.0, 40.0, 4)
            .expect("form sphere")
            .volume();
        assert!(volume < expected, "sphere form volume {volume} exceeds the ball {expected}");
        assert!(volume < cage, "smoothing shrinks the inscribed cage: {volume} vs {cage}");
        assert!(
            (volume - expected).abs() < 0.15 * expected,
            "sphere form volume {volume} vs analytic {expected}"
        );
    }

    /// Torus, tube and cylinder forms build closed positive-volume bodies.
    #[test]
    fn a_form_torus_tube_and_cylinder_answer_positive_volumes() {
        let torus = form_body("torus", 20.0, 4.0, 20.0, 1).expect("form torus").volume();
        let torus_ideal = 2.0 * std::f64::consts::PI.powi(2) * 20.0 * 16.0;
        assert!(
            torus > 0.0 && (torus - torus_ideal).abs() < 0.5 * torus_ideal,
            "torus form volume {torus} vs ideal {torus_ideal}"
        );
        let tube = form_body("tube", 10.0, 6.0, 20.0, 1).expect("form tube").volume();
        let tube_ideal = std::f64::consts::PI * (100.0 - 36.0) * 20.0;
        assert!(
            tube > 0.0 && (tube - tube_ideal).abs() < 0.3 * tube_ideal,
            "tube form volume {tube} vs ideal {tube_ideal}"
        );
        let cylinder = form_body("cylinder", 20.0, 20.0, 30.0, 2)
            .expect("form cylinder")
            .volume();
        let cylinder_ideal = std::f64::consts::PI * 100.0 * 30.0;
        assert!(
            cylinder > 0.0 && (cylinder - cylinder_ideal).abs() < 0.25 * cylinder_ideal,
            "cylinder form volume {cylinder} vs ideal {cylinder_ideal}"
        );
    }

    /// The pipe primitive builds a closed positive-volume form body.
    #[test]
    fn a_form_pipe_answers_a_positive_volume() {
        let pipe = form_body("pipe", 20.0, 20.0, 60.0, 1).expect("form pipe");
        let volume = pipe.volume();
        assert!(volume > 0.0, "pipe form volume {volume}");
        let [lo, hi] = pipe.bounding_box().expect("bbox");
        assert!(hi.z - lo.z > 10.0, "the pipe spans its path: {}", hi.z - lo.z);
    }

    /// Bad form inputs are refused: unknown primitive, non-positive size,
    /// level over budget and a degenerate torus.
    #[test]
    fn a_form_refuses_bad_inputs() {
        assert!(form_body("teapot", 10.0, 10.0, 10.0, 1).is_err());
        assert!(form_body("box", 0.0, 10.0, 10.0, 1).is_err());
        assert!(form_body("box", 10.0, -1.0, 10.0, 1).is_err());
        assert!(form_body("box", 10.0, 10.0, 10.0, 7).is_err());
        assert!(form_body("torus", 4.0, 6.0, 4.0, 1).is_err());
        assert!(form_body("tube", 6.0, 8.0, 4.0, 1).is_err());
    }
}
