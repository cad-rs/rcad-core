//! Product-layer direct edit — `move face` first card.
//!
//! User ruling (2026-12-14): a capability OCCT has **no 1:1 class** for is a
//! product-layer capability; the kernel only supplies support. Direct
//! editing's *move face* / *replace face* are exactly that — OCCT ships no
//! single "drag a face" operator (SpaceClaim/NX build it bespoke), so this
//! module assembles the novel product behaviour from the existing 1:1 doors:
//! [`BRepPrimAPI_MakePrism`] for the swept slab and the BOPAlgo boolean for
//! re-closing. Nothing here enters the parity chain.
//!
//! The first card is deliberately narrow: a **planar** face moved along its
//! oriented outward normal (`BRep_Tool::Surface` + the face's
//! `TopAbs_REVERSED`). `delta > 0` extrudes outward and unions the slab;
//! `delta < 0` extrudes inward and cuts it. That equals the real drag only
//! where the swept slab is the intended edit (a convex planar region); the
//! honest boundary is recorded, not papered over.

use crate::{BoolOp, Body, GeometryError};
use glam::DVec3;

/// Build a **cell grid** (网格筋) on one rectangular planar face of a
/// SolidCore body: internal ribs at `cells_x` x `cells_y` cell divisions,
/// each `rib_thickness` wide and standing `rib_height` out of the face along
/// its outward normal. The rib slabs are unioned into the body. Only a
/// rectangular planar face is accepted (area matches its plane bounding box
/// within 5%).

pub fn cell_grid_on(
    body: &Body,
    face_index: usize,
    cells_x: usize,
    cells_y: usize,
    rib_thickness: f64,
    rib_height: f64,
) -> Result<Body, GeometryError> {
    use glam::{DAffine3, DMat3, DVec3};
    if !body.is_solidcore() {
        return Err(GeometryError::Invalid(
            "cell_grid: the body must be on the SolidCore backend".into(),
        ));
    }
    if body.face_count() == 0 {
        return Err(GeometryError::Invalid(
            "cell_grid: the body carries no face".into(),
        ));
    }
    if !(cells_x >= 1 && cells_y >= 1 && cells_x <= 32 && cells_y <= 32) {
        return Err(GeometryError::Invalid(
            "cell_grid: cells must be in 1..=32 each way".into(),
        ));
    }
    if cells_x == 1 && cells_y == 1 {
        return Err(GeometryError::Invalid(
            "cell_grid: a 1 x 1 grid leaves no internal rib".into(),
        ));
    }
    if !(rib_thickness.is_finite() && rib_thickness > 0.0 && rib_height.is_finite() && rib_height > 0.0)
    {
        return Err(GeometryError::Invalid(
            "cell_grid: rib thickness and height must be finite and positive".into(),
        ));
    }
    let (origin, normal) = body.solidcore_face_plane(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!("cell_grid: face {face_index} is missing or not planar"))
    })?;
    let n = normal.normalize_or_zero();
    if n.length_squared() < 0.5 {
        return Err(GeometryError::Invalid(
            "cell_grid: the face plane normal is degenerate".into(),
        ));
    }
    let faces = body.face_bodies();
    let face_body = faces.get(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "cell_grid: face occurrence {face_index} is outside the body's faces"
        ))
    })?;
    let face_area = face_body.area();
    let positions = face_body
        .solidcore_vertex_positions()
        .map_err(|e| GeometryError::Failed(format!("cell_grid: face vertices: {e}")))?;
    if positions.is_empty() {
        return Err(GeometryError::Invalid(
            "cell_grid: the face carries no boundary points".into(),
        ));
    }
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    let reference = axes
        .iter()
        .copied()
        .min_by(|a, b| a.dot(n).abs().total_cmp(&b.dot(n).abs()))
        .unwrap_or(DVec3::X);
    let u_world = n.cross(reference).normalize_or_zero();
    if u_world.length_squared() < 0.5 {
        return Err(GeometryError::Invalid(
            "cell_grid: cannot build an in-plane frame".into(),
        ));
    }
    let v_world = n.cross(u_world).normalize();
    let u_world = v_world.cross(n).normalize();
    let project = |p: DVec3| -> (f64, f64) {
        let d = p - origin;
        (d.dot(u_world), d.dot(v_world))
    };
    let mut umin = f64::INFINITY;
    let mut umax = f64::NEG_INFINITY;
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for p in &positions {
        let (u, v) = project(DVec3::from_array(*p));
        umin = umin.min(u);
        umax = umax.max(u);
        vmin = vmin.min(v);
        vmax = vmax.max(v);
    }
    let width = umax - umin;
    let height = vmax - vmin;
    if !(width.is_finite() && height.is_finite() && width > 0.0 && height > 0.0) {
        return Err(GeometryError::Invalid(
            "cell_grid: the face has a degenerate bounding rectangle".into(),
        ));
    }
    let rect_area = width * height;
    if !face_area.is_finite() || face_area <= 0.0 || (face_area - rect_area).abs() > 0.05 * rect_area {
        return Err(GeometryError::Invalid(
            "cell_grid: the face must be rectangular (its area must match its plane bounding box)"
                .into(),
        ));
    }
    let cell_w = width / cells_x as f64;
    let cell_h = height / cells_y as f64;
    if rib_thickness >= cell_w || rib_thickness >= cell_h {
        return Err(GeometryError::Invalid(format!(
            "cell_grid: rib thickness {rib_thickness} must be smaller than both cells ({cell_w}, {cell_h})"
        )));
    }
    let embed = 0.05f64.min(rib_height * 0.2);
    let basis = DMat3::from_cols(u_world, v_world, n);
    let xform = DAffine3::from_mat3_translation(basis, origin);
    let mut ribs: Vec<Body> = Vec::new();
    let mut slab = |u0: f64, u1: f64, v0: f64, v1: f64| -> Result<(), GeometryError> {
        let local = Body::solidcore_box_at(
            DVec3::new(u0, v0, -embed),
            u1 - u0,
            v1 - v0,
            rib_height + embed,
        )?;
        ribs.push(local.transformed(xform)?);
        Ok(())
    };
    for i in 1..cells_x {
        let u = umin + cell_w * i as f64;
        slab(
            u - 0.5 * rib_thickness,
            u + 0.5 * rib_thickness,
            vmin,
            vmax,
        )?;
    }
    for j in 1..cells_y {
        let v = vmin + cell_h * j as f64;
        slab(
            umin,
            umax,
            v - 0.5 * rib_thickness,
            v + 0.5 * rib_thickness,
        )?;
    }
    let mut out = body.clone();
    for rib in ribs {
        out = out.boolean(&rib, BoolOp::Union)?;
    }
    Ok(out)
}

/// Move the `face_index`-th live face of `body` by `delta` along its plane
/// normal, re-closing the solid.
///
/// Refusals are structured, never silent: a non-finite or zero delta, a
/// face index past the end or a non-planar face answers `Invalid`. The
/// solidcore backend rides its own `offset_faces` lane with the same
/// outward-normal sign convention.
pub fn move_planar_face(
    body: &Body,
    face_index: usize,
    delta: f64,
) -> Result<Body, GeometryError> {
    if !delta.is_finite() || delta == 0.0 {
        return Err(GeometryError::Invalid(
            "move_planar_face: delta must be finite and non-zero".into(),
        ));
    }
    if body.is_solidcore() {
        return crate::solidcore::move_faces_on(body, &[face_index], delta);
    }
    let faces = body.face_bodies();
    let face = faces.get(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "move_planar_face: no face #{face_index} (the body has {})",
            faces.len()
        ))
    })?;
    let (normal, _origin) = face_outward_plane(face).ok_or_else(|| {
        GeometryError::Invalid("move_planar_face: the face is not planar".into())
    })?;
    let prism = face_prism(face, normal * delta)?;
    let op = if delta >= 0.0 { BoolOp::Union } else { BoolOp::Cut };
    body.boolean(&prism, op)
}

/// Move several planar faces in one edit: every `(face_index, delta)` pair
/// is resolved against the **input** body, each swept slab is built there,
/// and the slabs are applied per direction with a single compound-tool
/// boolean each. Moving a set together is the direct-edit norm (two faces
/// sharing an edge dragged as one); for disjoint faces this equals the
/// sequential edits.
///
/// The same refusals as [`move_planar_face`] apply, plus: an empty selection
/// answers `Invalid` (nothing requested is never a silent success).
pub fn move_planar_faces(
    body: &Body,
    moves: &[(usize, f64)],
) -> Result<Body, GeometryError> {
    if moves.is_empty() {
        return Err(GeometryError::Invalid(
            "move_planar_faces: no faces requested".into(),
        ));
    }
    for &(face_index, delta) in moves {
        if !delta.is_finite() || delta == 0.0 {
            return Err(GeometryError::Invalid(format!(
                "move_planar_faces: face #{face_index} delta must be finite and non-zero"
            )));
        }
    }
    if body.is_solidcore() {
        // The solidcore `offset_faces` lane takes one distance for the whole
        // selection; mixed per-face deltas are an honest refusal there.
        let distance = moves[0].1;
        if moves.iter().any(|&(_, d)| d != distance) {
            return Err(GeometryError::Failed(
                "move_planar_faces: the solidcore offset_faces lane takes one distance for all faces".into(),
            ));
        }
        let indices: Vec<usize> = moves.iter().map(|&(i, _)| i).collect();
        return crate::solidcore::move_faces_on(body, &indices, distance);
    }
    let faces = body.face_bodies();
    let mut unions: Vec<Body> = Vec::new();
    let mut cuts: Vec<Body> = Vec::new();
    for &(face_index, delta) in moves {
        let face = faces.get(face_index).ok_or_else(|| {
            GeometryError::Invalid(format!(
                "move_planar_faces: no face #{face_index} (the body has {})",
                faces.len()
            ))
        })?;
        let (normal, _origin) = face_outward_plane(face).ok_or_else(|| {
            GeometryError::Invalid(format!(
                "move_planar_faces: face #{face_index} is not planar"
            ))
        })?;
        let slab = face_prism(face, normal * delta)?;
        if delta >= 0.0 {
            unions.push(slab);
        } else {
            cuts.push(slab);
        }
    }
    // One boolean per direction, each over a single compound tool. A
    // slab-per-boolean chain is NOT used: successive adopted-pool booleans
    // meet the kernel's curve-conversion limit
    // (`Geom2dConvert::CurveToBSplineCurve: No such curve`, recorded).
    let mut result = body.clone();
    if !unions.is_empty() {
        let tool = Body::compound(&unions);
        result = result.boolean(&tool, BoolOp::Union)?;
    }
    if !cuts.is_empty() {
        let tool = Body::compound(&cuts);
        result = result.boolean(&tool, BoolOp::Cut)?;
    }
    Ok(result)
}

/// Transform one face: rotate its supporting surface about `axis_origin`
/// along `axis_dir` by `angle` radians, then translate it by `translation`;
/// the neighbouring faces extend or trim to meet it.
///
/// The solidcore backend rides `ops::offset::transform_face` (planar and
/// curved faces; an invariant support is a no-op answering an unchanged
/// body). The OCCT chain handles planar faces: translation shifts the
/// support plane by its normal component, and rotation maps the old plane
/// through the same rigid motion before reusing `replace_face_with_plane`
/// (neighbouring faces retrim); an invariant support answers an unchanged
/// body like the solidcore check.
pub fn transform_face(
    body: &Body,
    face_index: usize,
    translation: DVec3,
    axis_origin: DVec3,
    axis_dir: DVec3,
    angle: f64,
) -> Result<Body, GeometryError> {
    if !translation.is_finite()
        || !axis_origin.is_finite()
        || !axis_dir.is_finite()
        || !angle.is_finite()
    {
        return Err(GeometryError::Invalid(
            "transform_face: motion values must be finite".into(),
        ));
    }
    if translation == DVec3::ZERO && angle == 0.0 {
        return Err(GeometryError::Invalid(
            "transform_face: no motion requested".into(),
        ));
    }
    if angle != 0.0 && axis_dir.length_squared() < 1e-24 {
        return Err(GeometryError::Invalid(
            "transform_face: rotation axis must be non-zero".into(),
        ));
    }
    if body.is_solidcore() {
        return crate::solidcore::transform_face_on(
            body,
            face_index,
            [translation.x, translation.y, translation.z],
            [axis_origin.x, axis_origin.y, axis_origin.z],
            [axis_dir.x, axis_dir.y, axis_dir.z],
            angle,
        );
    }
    // Planar face support: rotation maps the plane through the same rigid
    // motion (then translation) and rides the replace-face plane lane;
    // pure translation shifts the support by the translation's normal
    // component. An in-plane/invariant motion leaves the support unchanged
    // (the solidcore no-op form, answered with an unchanged body).
    let faces = body.face_bodies();
    let face = faces.get(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "transform_face: no face #{face_index} (the body has {})",
            faces.len()
        ))
    })?;
    let (normal, origin) = face_outward_plane(face).ok_or_else(|| {
        GeometryError::Invalid("transform_face: the face is not planar".into())
    })?;
    if angle != 0.0 {
        let q = glam::DQuat::from_axis_angle(axis_dir.normalize(), angle);
        let rotated_normal = q * normal;
        let rotated_origin = q * (origin - axis_origin) + axis_origin;
        let new_origin = rotated_origin + translation;
        let plane_shift = (new_origin - origin).dot(normal);
        if normal.cross(rotated_normal).length() <= 1e-9 && plane_shift.abs() <= 1e-12 {
            return Ok(body.deep_clone());
        }
        return replace_face_with_plane(body, face_index, new_origin, rotated_normal).map_err(
            |e| match e {
                GeometryError::Invalid(msg) => {
                    GeometryError::Invalid(msg.replacen("replace_face:", "transform_face:", 1))
                }
                other => other,
            },
        );
    }
    let delta = translation.dot(normal);
    if delta.abs() <= 1e-12 {
        return Ok(body.deep_clone());
    }
    move_planar_face(body, face_index, delta)
}

/// Replace the supporting plane of one planar face with the plane through
/// `origin` with direction `normal`; the neighbouring faces extend or trim
/// to meet the new plane.
///
/// The plane normal is unoriented input: it is aligned with the face's
/// outward normal so the material side stays the same whichever sign the
/// caller supplies. The solidcore backend rides `ops::offset::transform_face`
/// (rotate the support about a point on the old face plane onto the new
/// normal, then translate along the normal onto the new plane). The OCCT
/// chain composes the existing direct-edit lanes: a parallel replacement is
/// one `move_planar_face`; a tilted replacement extends the face past the
/// new plane and intersects a half-space box lying on the material side of
/// the new plane. Edge-on planes, the unchanged plane, non-planar faces and
/// out-of-range ordinals are structured refusals.
pub fn replace_face_with_plane(
    body: &Body,
    face_index: usize,
    origin: DVec3,
    normal: DVec3,
) -> Result<Body, GeometryError> {
    if !origin.is_finite() || !normal.is_finite() || normal.length_squared() < 1e-24 {
        return Err(GeometryError::Invalid(
            "replace_face: the replacement plane needs a finite origin and a non-zero normal"
                .into(),
        ));
    }
    if body.is_solidcore() {
        let face_count = body.face_count();
        if face_index >= face_count {
            return Err(GeometryError::Invalid(format!(
                "replace_face: no face #{face_index} (the body has {face_count})"
            )));
        }
        let (old_origin, old_normal) =
            crate::solidcore::face_plane_at(body, face_index).ok_or_else(|| {
                GeometryError::Invalid("replace_face: the face is not planar".into())
            })?;
        let old_normal = old_normal.normalize();
        let mut new_normal = normal.normalize();
        if new_normal.dot(old_normal) < 0.0 {
            new_normal = -new_normal;
        }
        let dot = new_normal.dot(old_normal);
        if dot < 1e-6 {
            return Err(GeometryError::Invalid(
                "replace_face: the replacement plane is edge-on to the face".into(),
            ));
        }
        let cross = old_normal.cross(new_normal);
        let sin = cross.length();
        let translation = new_normal * (origin - old_origin).dot(new_normal);
        let moved = if sin <= 1e-9 {
            if translation.length() <= 1e-12 {
                return Err(GeometryError::Invalid(
                    "replace_face: the replacement plane is the same as the face plane".into(),
                ));
            }
            crate::solidcore::transform_face_on(
                body,
                face_index,
                [translation.x, translation.y, translation.z],
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                0.0,
            )?
        } else {
            let axis = cross / sin;
            let angle = sin.atan2(dot);
            crate::solidcore::transform_face_on(
                body,
                face_index,
                [translation.x, translation.y, translation.z],
                [old_origin.x, old_origin.y, old_origin.z],
                [axis.x, axis.y, axis.z],
                angle,
            )?
        };
        if moved.nb_solids() == 0 || moved.volume() <= 1e-12 {
            return Err(GeometryError::Invalid(
                "replace_face: the replacement collapses the solid".into(),
            ));
        }
        return Ok(moved);
    }
    let faces = body.face_bodies();
    let face = faces.get(face_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "replace_face: no face #{face_index} (the body has {})",
            faces.len()
        ))
    })?;
    let (old_normal, old_origin) = face_outward_plane(face).ok_or_else(|| {
        GeometryError::Invalid("replace_face: the face is not planar".into())
    })?;
    let old_normal = old_normal.normalize();
    let mut new_normal = normal.normalize();
    if new_normal.dot(old_normal) < 0.0 {
        new_normal = -new_normal;
    }
    let dot = new_normal.dot(old_normal);
    if dot < 1e-6 {
        return Err(GeometryError::Invalid(
            "replace_face: the replacement plane is edge-on to the face".into(),
        ));
    }
    let cross = old_normal.cross(new_normal);
    if cross.length() <= 1e-9 {
        let delta = (origin - old_origin).dot(old_normal);
        if delta.abs() <= 1e-9 {
            return Err(GeometryError::Invalid(
                "replace_face: the replacement plane is the same as the face plane".into(),
            ));
        }
        return move_planar_face(body, face_index, delta);
    }
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        GeometryError::Invalid("replace_face: the body has no geometry".into())
    })?;
    let diag = (mx - mn).length().max(1.0);
    let mut max_height = f64::NEG_INFINITY;
    for k in 0..8 {
        let corner = DVec3::new(
            if k & 1 == 0 { mn.x } else { mx.x },
            if k & 2 == 0 { mn.y } else { mx.y },
            if k & 4 == 0 { mn.z } else { mx.z },
        );
        let rel = corner - old_origin;
        let on_old = corner - old_normal * rel.dot(old_normal);
        let height = (origin - on_old).dot(new_normal) / dot;
        max_height = max_height.max(height);
    }
    let height = max_height.max(0.0) + diag * 1e-3 + 1e-3;
    let center = (mn + mx) * 0.5;
    let helper = if new_normal.x.abs() < 0.9 {
        DVec3::X
    } else {
        DVec3::Y
    };
    let u = new_normal.cross(helper).normalize();
    let v = new_normal.cross(u).normalize();
    let center_on_plane = center - new_normal * (center - origin).dot(new_normal);
    let lateral = diag * 2.0 + height + 1.0;
    let mut min_signed = f64::INFINITY;
    for k in 0..8 {
        let corner = DVec3::new(
            if k & 1 == 0 { mn.x } else { mx.x },
            if k & 2 == 0 { mn.y } else { mx.y },
            if k & 4 == 0 { mn.z } else { mx.z },
        );
        min_signed = min_signed.min((corner - origin).dot(new_normal));
    }
    if min_signed >= -1e-9 {
        return Err(GeometryError::Invalid(
            "replace_face: the replacement plane leaves no solid on the interior side".into(),
        ));
    }
    let depth = -min_signed + height + diag * 2.0 + 1.0;
    let box_origin = center_on_plane - u * lateral - v * lateral - new_normal * depth;
    let halfspace = box_axes_like(body, box_origin, u, v, 2.0 * lateral, 2.0 * lateral, depth)
        .map_err(|e| GeometryError::Failed(format!("replace_face: half-space tool: {e}")))?;
    // Do not intersect a boolean result with the half-space (the OCCT lane
    // answers an empty body on that chain): split the edit into the old
    // body clipped by the plane and the extra prism above the old face
    // clipped by the same plane, then fuse the two pieces.
    let mut result = body.boolean(&halfspace, BoolOp::Intersection)?;
    if max_height > 0.0 {
        let prism = face_prism(face, old_normal * height)?;
        let clipped = prism.boolean(&halfspace, BoolOp::Intersection)?;
        if clipped.nb_solids() > 0 && clipped.volume() > 1e-12 {
            result = result.boolean(&clipped, BoolOp::Union)?;
        }
    }
    if result.nb_solids() == 0 || result.volume() <= 1e-12 {
        return Err(GeometryError::Invalid(
            "replace_face: the replacement leaves no solid".into(),
        ));
    }
    if result.nb_solids() != 1 {
        return Err(GeometryError::Failed(format!(
            "replace_face: the replacement produced {} solids",
            result.nb_solids()
        )));
    }
    Ok(result)
}

/// An axis-aligned bounding box solid around `body`'s tight bounding box,
/// enlarged by `margin` on every side. Both backends reuse the existing box
/// primitive (`solidcore_box_at` / box_axes). The box needs a positive extent
/// on all three axes; a flat sheet therefore answers `Invalid` at margin 0
/// and is accepted once the margin gives it thickness.
pub fn bounding_solid(body: &Body, margin: f64) -> Result<Body, GeometryError> {
    if !margin.is_finite() || margin < 0.0 {
        return Err(GeometryError::Invalid(
            "bounding_solid: margin must be finite and non-negative".into(),
        ));
    }
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        GeometryError::Invalid("bounding_solid: the body has no geometry".into())
    })?;
    let size = mx - mn + DVec3::splat(2.0 * margin);
    // The Thrivima bounding box carries OCCT BndLib's 1e-7 per-side Gap
    // padding; a planar sheet therefore reports a ~2e-7 thickness.
    let zero_extent = 1.0e-6;
    if size.x <= zero_extent || size.y <= zero_extent || size.z <= zero_extent {
        return Err(GeometryError::Invalid(
            "bounding_solid: the bounding box has zero extent; give a positive margin".into(),
        ));
    }
    let origin = mn - DVec3::splat(margin);
    if body.is_solidcore() {
        Body::solidcore_box_at(origin, size.x, size.y, size.z)
    } else {
        box_axes_like(body, origin, DVec3::X, DVec3::Y, size.x, size.y, size.z)
    }
}

/// Convex-hull shrinkwrap envelope of `body`: a closed faceted solid on the
/// same backend enclosing the body's tessellated point cloud. The body must
/// have 3D extent; flat sheets answer `Invalid`.
pub fn shrinkwrap_body(body: &Body) -> Result<Body, GeometryError> {
    crate::shrinkwrap::shrinkwrap_body(body)
}

/// [`shrinkwrap_body`] with an optional tessellation deflection in mm.
pub fn shrinkwrap_body_with_tolerance(
    body: &Body,
    tolerance: Option<f64>,
) -> Result<Body, GeometryError> {
    crate::shrinkwrap::shrinkwrap_body_with_tolerance(body, tolerance)
}

/// Which meridian a dome cap uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DomeShape {
    /// Quarter-ellipse meridian: half an ellipsoid on a circular face.
    Elliptical,
    /// Spherical cap through the rim and the apex; needs a circular face.
    Spherical,
}

/// Raise one planar face into a dome cap of `height` along the face's
/// outward normal; the face's own outline is the cap's rim, the remaining
/// faces stay.
///
/// The solidcore backend rides `solidcore_ops::dome::dome` (single planar
/// outline, star-shaped about the face centroid; the volume is `(2/3) A h`
/// for the elliptical meridian). The OCCT chain assembles the same rational
/// cap (one face per line/circular outline piece) and unions it with the
/// body.
pub fn dome_face(
    body: &Body,
    face_index: usize,
    height: f64,
    shape: DomeShape,
) -> Result<Body, GeometryError> {
    if !height.is_finite() || height <= 0.0 {
        return Err(GeometryError::Invalid(
            "dome_face: height must be finite and positive".into(),
        ));
    }
    #[cfg(feature = "kernel-solidcore")]
    if body.is_solidcore() {
        let kernel_shape = match shape {
            DomeShape::Elliptical => solidcore_ops::dome::DomeShape::Elliptical,
            DomeShape::Spherical => solidcore_ops::dome::DomeShape::Spherical,
        };
        return crate::solidcore::dome_face_on(body, face_index, height, kernel_shape);
    }
    crate::dome_thrivima::dome_face_thrivima(body, face_index, height, shape)
}

/// Chamfer one corner vertex: cut the corner by the plane through the three
/// points `distance` along its three straight edges, removing the corner
/// tetrahedron. Only a corner of three straight edges is chamfered; the
/// distance must be positive and shorter than every incident edge.
///
/// The tool is a triangle-to-apex loft (SolidCore
/// `solidcore_ops::sweep::loft_to_point`; OCCT `BRepOffsetAPI_ThruSections`
/// through the triangle wire and the apex vertex), cut from the body with
/// the ordinary boolean door. The result volume is checked against
/// `original - tool`.
pub fn chamfer_vertex(
    body: &Body,
    vertex_index: usize,
    distance: f64,
) -> Result<Body, GeometryError> {
    if !distance.is_finite() || distance <= 0.0 {
        return Err(GeometryError::Invalid(
            "chamfer_vertex: distance must be finite and positive".into(),
        ));
    }
    let vertex_bodies = body.vertex_bodies();
    let vertex_body = vertex_bodies.get(vertex_index).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "chamfer_vertex: no vertex #{vertex_index} (the body has {})",
            vertex_bodies.len()
        ))
    })?;
    let [lo, hi] = vertex_body.bounding_box().ok_or_else(|| {
        GeometryError::Invalid("chamfer_vertex: the vertex carries no point".into())
    })?;
    let point = (lo + hi) * 0.5;
    let tol = 1e-6 * (body.bounding_box().map(|b| (b[1] - b[0]).length()).unwrap_or(1.0)).max(1.0);
    let mut directions: Vec<DVec3> = Vec::new();
    for edge in body.edges() {
        let Some(ps) = body.vertex_point(edge.start) else { continue };
        let Some(pe) = body.vertex_point(edge.end) else { continue };
        let other = if ps.distance(point) <= tol {
            pe
        } else if pe.distance(point) <= tol {
            ps
        } else {
            continue;
        };
        if !matches!(edge.curve, crate::EdgeCurve::Line { .. }) {
            return Err(GeometryError::Invalid(
                "chamfer_vertex: an edge at the vertex is curved; only a corner of three straight edges is chamfered".into(),
            ));
        }
        let vec = other - point;
        let len = vec.length();
        if len <= 1e-12 {
            continue;
        }
        if distance >= len - 1e-9 {
            return Err(GeometryError::Invalid(format!(
                "chamfer_vertex: distance {distance} reaches the end of an edge at the vertex ({len} long)"
            )));
        }
        let dir = vec / len;
        if !directions.iter().any(|d| d.dot(dir) > 1.0 - 1e-9) {
            directions.push(dir);
        }
    }
    if directions.len() != 3 {
        return Err(GeometryError::Invalid(format!(
            "chamfer_vertex: the vertex has {} edges: only a corner of three edges is chamfered",
            directions.len()
        )));
    }
    let cuts = [
        point + directions[0] * distance,
        point + directions[1] * distance,
        point + directions[2] * distance,
    ];
    if (cuts[1] - cuts[0]).cross(cuts[2] - cuts[0]).length() <= 1e-12 {
        return Err(GeometryError::Invalid(
            "chamfer_vertex: the edges at the vertex lie in one plane; there is no corner to cut".into(),
        ));
    }
    let tool = if body.is_solidcore() {
        crate::solidcore::loft_triangle_to_apex_on(cuts, point)?
    } else {
        loft_triangle_to_apex_thrivima(cuts, point)?
    };
    let removed = tool.volume();
    if !removed.is_finite() || removed <= 1e-12 {
        return Err(GeometryError::Failed(
            "chamfer_vertex: the corner tool has no volume".into(),
        ));
    }
    let out = body.boolean(&tool, BoolOp::Cut)?;
    let want = body.volume() - removed;
    if out.nb_solids() == 0 || (out.volume() - want).abs() > 1e-6 * body.volume().max(1.0) {
        return Err(GeometryError::Failed(format!(
            "chamfer_vertex: cut volume {} vs expected {want}",
            out.volume()
        )));
    }
    Ok(out)
}

/// Triangle-to-apex tool on the Thrivima chain: the section wire and the
/// apex vertex through the occt-brepfill `ThruSections` loft.
fn loft_triangle_to_apex_thrivima(
    points: [DVec3; 3],
    apex: DVec3,
) -> Result<Body, GeometryError> {
    let wire = crate::thrivima_bridge::polygon_wire(&points, true)
        .map_err(|e| GeometryError::Failed(format!("chamfer_vertex: {e}")))?;
    let builder = occt_topo::Builder;
    let apex_v = builder.make_vertex(
        &occt_gp::Pnt::new(apex.x, apex.y, apex.z),
        1.0e-7,
    );
    let mut ts = occt_brepfill::api::ThruSections::new(true, true, 1.0e-6);
    ts.add_wire(&wire);
    ts.add_vertex(&apex_v)
        .map_err(|e| GeometryError::Failed(format!("chamfer_vertex: {e}")))?;
    ts.build()
        .map_err(|e| GeometryError::Failed(format!("chamfer_vertex: {e}")))?;
    if !ts.is_done() {
        return Err(GeometryError::Failed(
            "chamfer_vertex: the loft tool did not build".into(),
        ));
    }
    Ok(crate::occt_payload::body_from_thrivima(vec![
        ts.shape().clone(),
    ]))
}

#[derive(Clone, Copy)]
struct CylinderSurfaceInfo {
    origin: DVec3,
    axis: DVec3,
    radius: f64,
}

fn normalize_cylinder_info(
    origin: DVec3,
    axis: DVec3,
    radius: f64,
) -> Option<CylinderSurfaceInfo> {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 0.5
        || !origin.is_finite()
        || !axis.is_finite()
        || !radius.is_finite()
        || radius <= 0.0
    {
        return None;
    }
    Some(CylinderSurfaceInfo {
        origin,
        axis,
        radius,
    })
}

fn solidcore_cylinder_info(body: &Body, index: usize) -> Option<CylinderSurfaceInfo> {
    match body.solidcore_face_surface(index).ok()?? {
        crate::geom_math::Surface3::Cylinder(c) => normalize_cylinder_info(
            DVec3::new(c.origin.x, c.origin.y, c.origin.z),
            DVec3::new(c.axis.x, c.axis.y, c.axis.z),
            c.radius,
        ),
        _ => None,
    }
}

fn occt_cylinder_info(face: &Body) -> Option<CylinderSurfaceInfo> {
    if face.is_occt_rust() {
        let sv = face.face_surface_value(0).ok().flatten()?;
        return match sv {
            crate::geom_value::SurfaceValue::Cylinder { origin, axis, radius, .. } => {
                normalize_cylinder_info(origin, axis, radius)
            }
            _ => None,
        };
    }
    None
}

#[derive(Clone, Copy)]
struct ConeSurfaceInfo {
    origin: DVec3,
    axis: DVec3,
}

fn normalize_cone_info(origin: DVec3, axis: DVec3, half_angle: f64) -> Option<ConeSurfaceInfo> {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 0.5
        || !origin.is_finite()
        || !axis.is_finite()
        || !half_angle.is_finite()
        || half_angle.abs() >= std::f64::consts::FRAC_PI_2 - 1e-6
    {
        return None;
    }
    Some(ConeSurfaceInfo { origin, axis })
}

fn solidcore_cone_info(body: &Body, index: usize) -> Option<ConeSurfaceInfo> {
    match body.solidcore_face_surface(index).ok()?? {
        crate::geom_math::Surface3::Cone(c) => normalize_cone_info(
            DVec3::new(c.apex.x, c.apex.y, c.apex.z),
            DVec3::new(c.axis.x, c.axis.y, c.axis.z),
            c.half_angle_rad,
        ),
        _ => None,
    }
}

fn occt_cone_info(face: &Body) -> Option<ConeSurfaceInfo> {
    if face.is_occt_rust() {
        let sv = face.face_surface_value(0).ok().flatten()?;
        return match sv {
            crate::geom_value::SurfaceValue::Cone { apex, axis, half_angle_rad, .. } => {
                normalize_cone_info(apex, axis, half_angle_rad)
            }
            _ => None,
        };
    }
    None
}

#[derive(Clone, Copy)]
struct SphereSurfaceInfo {
    center: DVec3,
    radius: f64,
}

fn normalize_sphere_info(center: DVec3, radius: f64) -> Option<SphereSurfaceInfo> {
    if !center.is_finite() || !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    Some(SphereSurfaceInfo { center, radius })
}

fn solidcore_sphere_info(body: &Body, index: usize) -> Option<SphereSurfaceInfo> {
    match body.solidcore_face_surface(index).ok()?? {
        crate::geom_math::Surface3::Sphere(s) => normalize_sphere_info(
            DVec3::new(s.center.x, s.center.y, s.center.z),
            s.radius,
        ),
        _ => None,
    }
}

fn occt_sphere_info(face: &Body) -> Option<SphereSurfaceInfo> {
    if face.is_occt_rust() {
        let sv = face.face_surface_value(0).ok().flatten()?;
        return match sv {
            crate::geom_value::SurfaceValue::Sphere { center, radius } => {
                normalize_sphere_info(center, radius)
            }
            _ => None,
        };
    }
    None
}

fn full_sphere_area(radius: f64) -> f64 {
    4.0 * std::f64::consts::PI * radius * radius
}

/// Mid-surface of a pair of concentric full spherical faces (a spherical
/// shell): a spherical sheet at the mean radius around the shared center.
fn sphere_mid_surface(
    body: &Body,
    fa: &Body,
    fb: &Body,
    sa: SphereSurfaceInfo,
    sb: SphereSurfaceInfo,
) -> Result<Body, GeometryError> {
    let scale = sa.radius.max(sb.radius).max(1.0);
    if (sa.radius - sb.radius).abs() <= 1e-9 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two spherical faces have the same radius".into(),
        ));
    }
    let delta = sb.center - sa.center;
    if !delta.is_finite() || delta.length() > 1e-6 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two spherical faces must be concentric".into(),
        ));
    }
    let full_a = full_sphere_area(sa.radius);
    let full_b = full_sphere_area(sb.radius);
    let area_a = fa.area();
    let area_b = fb.area();
    if !area_a.is_finite()
        || !area_b.is_finite()
        || (area_a - full_a).abs() > 1e-4 * full_a.max(1.0)
        || (area_b - full_b).abs() > 1e-4 * full_b.max(1.0)
    {
        return Err(GeometryError::Invalid(
            "mid_surface: only full 360-degree spherical faces are supported (partial caps are not yet)"
                .into(),
        ));
    }
    let mid_radius = 0.5 * (sa.radius + sb.radius);
    let template_segments = [
        crate::ProfileSegment::Arc {
            p0: DVec3::new(mid_radius, 0.0, 0.0),
            p1: DVec3::new(-mid_radius, 0.0, 0.0),
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: mid_radius,
            t0: 0.0,
            t1: std::f64::consts::PI,
        },
        crate::ProfileSegment::Line {
            p0: DVec3::new(-mid_radius, 0.0, 0.0),
            p1: DVec3::new(mid_radius, 0.0, 0.0),
        },
    ];
    let sheet = if body.is_solidcore() {
        Body::solidcore_revolve_profile_shell(
            &template_segments,
            DVec3::ZERO,
            DVec3::X,
            std::f64::consts::TAU,
        )?
    } else {
        Body::revolve_segments_surface(
            &template_segments,
            DVec3::ZERO,
            DVec3::X,
            std::f64::consts::TAU,
        )?
    };
    sheet.apply_transform(glam::DAffine3::from_translation(sa.center));
    let sheet_area = sheet.area();
    let want_area = full_sphere_area(mid_radius);
    if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
        return Err(GeometryError::Failed(format!(
            "mid_surface: the spherical mid-sheet area {sheet_area} does not match {want_area}"
        )));
    }
    Ok(sheet)
}

#[derive(Clone, Copy)]
struct TorusSurfaceInfo {
    center: DVec3,
    axis: DVec3,
    major_radius: f64,
    minor_radius: f64,
}

fn normalize_torus_info(
    center: DVec3,
    axis: DVec3,
    major_radius: f64,
    minor_radius: f64,
) -> Option<TorusSurfaceInfo> {
    let axis = axis.normalize_or_zero();
    if axis.length_squared() < 0.5
        || !center.is_finite()
        || !axis.is_finite()
        || !major_radius.is_finite()
        || !minor_radius.is_finite()
        || major_radius <= 0.0
        || minor_radius <= 0.0
    {
        return None;
    }
    Some(TorusSurfaceInfo {
        center,
        axis,
        major_radius,
        minor_radius,
    })
}

fn solidcore_torus_info(body: &Body, index: usize) -> Option<TorusSurfaceInfo> {
    match body.solidcore_face_surface(index).ok()?? {
        crate::geom_math::Surface3::Torus(t) => normalize_torus_info(
            DVec3::new(t.center.x, t.center.y, t.center.z),
            DVec3::new(t.axis.x, t.axis.y, t.axis.z),
            t.major_radius,
            t.minor_radius,
        ),
        _ => None,
    }
}

fn occt_torus_info(face: &Body) -> Option<TorusSurfaceInfo> {
    if face.is_occt_rust() {
        let sv = face.face_surface_value(0).ok().flatten()?;
        return match sv {
            crate::geom_value::SurfaceValue::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
                ..
            } => normalize_torus_info(center, axis, major_radius, minor_radius),
            _ => None,
        };
    }
    None
}

fn full_torus_area(major_radius: f64, minor_radius: f64) -> f64 {
    4.0 * std::f64::consts::PI * std::f64::consts::PI * major_radius * minor_radius
}

/// Mid-surface of a pair of coaxial full toroidal faces (a toroidal shell
/// wall): a toroidal sheet at the mean minor radius around the shared
/// center/axis with the shared major radius.
fn torus_mid_surface(
    body: &Body,
    fa: &Body,
    fb: &Body,
    ta: TorusSurfaceInfo,
    tb: TorusSurfaceInfo,
) -> Result<Body, GeometryError> {
    let scale = ta
        .major_radius
        .max(ta.minor_radius)
        .max(tb.minor_radius)
        .max(1.0);
    if ta.axis.dot(tb.axis).abs() < 1.0 - 1e-6 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must have parallel axes".into(),
        ));
    }
    let axis = ta.axis;
    if (tb.center - ta.center).length() > 1e-6 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must share one center".into(),
        ));
    }
    if (ta.major_radius - tb.major_radius).abs() > 1e-6 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must have the same major radius".into(),
        ));
    }
    if (ta.minor_radius - tb.minor_radius).abs() <= 1e-9 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces have the same minor radius".into(),
        ));
    }
    let full_a = full_torus_area(ta.major_radius, ta.minor_radius);
    let full_b = full_torus_area(tb.major_radius, tb.minor_radius);
    let area_a = fa.area();
    let area_b = fb.area();
    if !area_a.is_finite() || !area_b.is_finite() || area_a <= 0.0 || area_b <= 0.0 {
        return Err(GeometryError::Invalid(
            "mid_surface: the toroidal faces have invalid area".into(),
        ));
    }
    let is_full_a = (area_a - full_a).abs() <= 1e-4 * full_a.max(1.0);
    let is_full_b = (area_b - full_b).abs() <= 1e-4 * full_b.max(1.0);
    if is_full_a != is_full_b {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must cover the same angular span".into(),
        ));
    }
    let major = ta.major_radius;
    let mid_minor = 0.5 * (ta.minor_radius + tb.minor_radius);
    if mid_minor >= major - 1e-9 || mid_minor <= 1e-9 {
        return Err(GeometryError::Invalid(
            "mid_surface: the mid toroidal sheet has invalid radii".into(),
        ));
    }
    let helper = if axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let x_axis = helper.cross(axis).normalize();
    let y_axis = axis.cross(x_axis).normalize();
    if is_full_a {
        let solid = if body.is_solidcore() {
            Body::solidcore_torus(DVec3::ZERO, major, mid_minor)?
        } else {
            Body::torus(DVec3::ZERO, DVec3::Z, DVec3::X, major, mid_minor)?
        };
        let side = if body.is_solidcore() {
            let faces = solid.face_bodies();
            let idx = (0..faces.len())
                .find(|&i| solidcore_torus_info(&solid, i).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the torus template has no toroidal face".into(),
                    )
                })?;
            faces.into_iter().nth(idx).expect("checked index")
        } else {
            solid
                .face_bodies()
                .into_iter()
                .find(|f| occt_torus_info(f).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the torus template has no toroidal face".into(),
                    )
                })?
        };
        let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_axis, y_axis, axis));
        let transform = glam::DAffine3::from_translation(ta.center) * rotation;
        let sheet = side;
        sheet.apply_transform(transform);
        let sheet_area = sheet.area();
        let want_area = full_torus_area(major, mid_minor);
        if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
            return Err(GeometryError::Failed(format!(
                "mid_surface: the toroidal mid-sheet area {sheet_area} does not match {want_area}"
            )));
        }
        return Ok(sheet);
    }
    let span_a = area_a / (std::f64::consts::TAU * major * ta.minor_radius);
    let span_b = area_b / (std::f64::consts::TAU * major * tb.minor_radius);
    if !span_a.is_finite()
        || !span_b.is_finite()
        || span_a <= 1e-6
        || span_b <= 1e-6
        || span_a >= std::f64::consts::TAU - 1e-4
        || span_b >= std::f64::consts::TAU - 1e-4
        || (span_a - span_b).abs() > 1e-4 * span_a.max(span_b).max(1.0)
    {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must cover the same positive angular span (full minor circle)"
                .into(),
        ));
    }
    let span = 0.5 * (span_a + span_b);
    let mut opts = crate::TessellationOptions::default();
    let defl = (scale * 0.01).max(1e-3);
    opts.deflection = defl;
    opts.angle = 0.2;
    let mesh = body.tessellate(&opts);
    let cloud: Vec<DVec3> = mesh
        .nodes
        .iter()
        .map(|p| DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
        .collect();
    let mid_a = partial_torus_mid_angle(&cloud, ta, x_axis, y_axis)?;
    let mid_b = partial_torus_mid_angle(&cloud, tb, x_axis, y_axis)?;
    let mut angle_delta = (mid_b - mid_a).rem_euclid(std::f64::consts::TAU);
    if angle_delta > std::f64::consts::PI {
        angle_delta -= std::f64::consts::TAU;
    }
    if angle_delta.abs() > 2e-2 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two toroidal faces must cover the same angular sector".into(),
        ));
    }
    let mid_angle = mid_a + 0.5 * angle_delta;
    let start_angle = mid_angle - 0.5 * span;
    let template_segments = [crate::ProfileSegment::Arc {
        p0: DVec3::new(major + mid_minor, 0.0, 0.0),
        p1: DVec3::new(major + mid_minor, 0.0, 0.0),
        center: DVec3::new(major, 0.0, 0.0),
        normal: DVec3::new(0.0, -1.0, 0.0),
        x_dir: DVec3::X,
        y_dir: DVec3::Z,
        radius: mid_minor,
        t0: 0.0,
        t1: std::f64::consts::TAU,
    }];
    let sheet = if body.is_solidcore() {
        Body::solidcore_revolve_profile_shell(&template_segments, DVec3::ZERO, DVec3::Z, span)?
    } else {
        Body::revolve_segments_surface(&template_segments, DVec3::ZERO, DVec3::Z, span)?
    };
    let x_start = x_axis * start_angle.cos() + y_axis * start_angle.sin();
    let y_start = axis.cross(x_start).normalize();
    let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_start, y_start, axis));
    let transform = glam::DAffine3::from_translation(ta.center) * rotation;
    sheet.apply_transform(transform);
    let sheet_area = sheet.area();
    let want_area = std::f64::consts::TAU * major * mid_minor * span;
    if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
        return Err(GeometryError::Failed(format!(
            "mid_surface: the partial toroidal mid-sheet area {sheet_area} does not match {want_area}"
        )));
    }
    Ok(sheet)
}

fn partial_torus_mid_angle(
    nodes: &[DVec3],
    info: TorusSurfaceInfo,
    x_axis: DVec3,
    y_axis: DVec3,
) -> Result<f64, GeometryError> {
    let center = info.center;
    let axis = info.axis;
    let major = info.major_radius;
    let minor = info.minor_radius;
    let tol = 1e-3 * major.max(minor).max(1.0);
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut count = 0usize;
    for &p in nodes {
        let d = p - center;
        let axial = d.dot(axis);
        let radial = d - axis * axial;
        let len = radial.length();
        if len <= 1e-9 {
            continue;
        }
        let dist = ((len - major).powi(2) + axial * axial).sqrt();
        if (dist - minor).abs() > tol {
            continue;
        }
        sx += radial.dot(x_axis) / len;
        sy += radial.dot(y_axis) / len;
        count += 1;
    }
    if count == 0 || sx.hypot(sy) <= 1e-7 * count as f64 {
        return Err(GeometryError::Failed(
            "mid_surface: cannot determine the toroidal sector location".into(),
        ));
    }
    Ok(sy.atan2(sx))
}

/// Angular interval of a partial revolution face's boundary vertices around
/// `axis` through `origin`, measured in the right-handed `(x_axis, y_axis,
/// axis)` frame: `(start_angle, span)` with `start_angle` in `[0, TAU)` and
/// `span` in `(0, TAU)`.
fn face_angular_interval(
    face: &Body,
    origin: DVec3,
    axis: DVec3,
    x_axis: DVec3,
    y_axis: DVec3,
) -> Option<(f64, f64)> {
    let tau = std::f64::consts::TAU;
    let push_point = |p: DVec3, angles: &mut Vec<f64>| {
        let d = p - origin;
        let radial = d - axis * d.dot(axis);
        if radial.length() <= 1e-9 {
            return;
        }
        let angle = radial.dot(y_axis).atan2(radial.dot(x_axis)).rem_euclid(tau);
        angles.push(angle);
    };
    let mut angles = Vec::new();
    for edge in face.edges() {
        for idx in [edge.start, edge.end] {
            if idx == usize::MAX {
                continue;
            }
            if let Some(p) = face.vertex_point(idx) {
                push_point(p, &mut angles);
            }
        }
    }
    let unique_count = |angles: &[f64]| -> usize {
        let mut sorted = angles.to_vec();
        sorted.sort_by(f64::total_cmp);
        let mut count = 0usize;
        let mut last: Option<f64> = None;
        for a in sorted {
            if last.map_or(true, |b| (a - b).abs() > 1e-5) {
                count += 1;
                last = Some(a);
            }
        }
        count
    };
    if unique_count(&angles) < 2 {
        // Some B-reps (the OCCT swept-face form) put every boundary vertex on
        // one seam: recover the arc extent from the circular boundary edge
        // ranges instead.
        for edge in face.edges() {
            let crate::EdgeCurve::Circle {
                center,
                normal,
                x_dir,
                radius,
            } = edge.curve
            else {
                continue;
            };
            let n = normal.normalize_or_zero();
            let x = x_dir.normalize_or_zero();
            if n.length_squared() < 0.5 || x.length_squared() < 0.5 || radius <= 0.0 {
                continue;
            }
            let y = n.cross(x);
            for t in edge.range {
                let (s, c) = t.sin_cos();
                push_point(center + x * (radius * c) + y * (radius * s), &mut angles);
            }
        }
    }
    if angles.len() < 2 {
        return None;
    }
    angles.sort_by(f64::total_cmp);
    let mut uniq: Vec<f64> = Vec::with_capacity(angles.len());
    for a in angles {
        if uniq.last().map_or(true, |&b| (a - b).abs() > 1e-5) {
            uniq.push(a);
        }
    }
    if uniq.len() > 1 && (uniq[0] + tau - *uniq.last().expect("non-empty")).abs() <= 1e-5 {
        uniq.pop();
    }
    if uniq.len() < 2 {
        return None;
    }
    let k = uniq.len();
    let mut max_gap = -1.0f64;
    let mut gap_after = 0usize;
    for i in 0..k {
        let j = (i + 1) % k;
        let next = if j == 0 { uniq[0] + tau } else { uniq[j] };
        let gap = next - uniq[i];
        if gap > max_gap {
            max_gap = gap;
            gap_after = j;
        }
    }
    let span = tau - max_gap;
    if !span.is_finite() || span <= 1e-6 || span >= tau - 1e-4 {
        return None;
    }
    Some((uniq[gap_after], span))
}

/// Signed shortest angular difference `a - b` in `(-PI, PI]`.
fn angular_diff(a: f64, b: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut d = (a - b).rem_euclid(tau);
    if d > std::f64::consts::PI {
        d -= tau;
    }
    d
}

/// Axial extent and end radii of a conical face's boundary vertices along
/// `axis`, measured from `origin`: `(t_min, t_max, r_at_min, r_at_max)`.
fn face_axial_radial(
    face: &Body,
    origin: DVec3,
    axis: DVec3,
) -> Option<(f64, f64, f64, f64)> {
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for edge in face.edges() {
        for idx in [edge.start, edge.end] {
            if idx == usize::MAX {
                continue;
            }
            if let Some(p) = face.vertex_point(idx) {
                let delta = p - origin;
                let t = delta.dot(axis);
                let radial = (delta - axis * t).length();
                if t.is_finite() && radial.is_finite() {
                    pts.push((t, radial));
                }
            }
        }
    }
    if pts.is_empty() {
        return None;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for (t, _) in &pts {
        lo = lo.min(*t);
        hi = hi.max(*t);
    }
    if !lo.is_finite() || !hi.is_finite() || hi <= lo + 1e-9 {
        return None;
    }
    let tol = 1e-5 * lo.abs().max(hi.abs()).max(1.0);
    let mut r_lo = 0.0;
    let mut n_lo = 0usize;
    let mut r_hi = 0.0;
    let mut n_hi = 0usize;
    for (t, r) in &pts {
        if (*t - lo).abs() <= tol {
            r_lo += *r;
            n_lo += 1;
        }
        if (*t - hi).abs() <= tol {
            r_hi += *r;
            n_hi += 1;
        }
    }
    if n_lo == 0 || n_hi == 0 {
        return None;
    }
    let r0 = r_lo / n_lo as f64;
    let r1 = r_hi / n_hi as f64;
    if !r0.is_finite() || !r1.is_finite() || r0 < -1e-9 || r1 < -1e-9 {
        return None;
    }
    Some((lo, hi, r0.max(0.0), r1.max(0.0)))
}

fn full_cone_lateral_area(r0: f64, r1: f64, height: f64) -> f64 {
    let slant = (height * height + (r1 - r0) * (r1 - r0)).sqrt();
    std::f64::consts::PI * (r0 + r1) * slant
}

/// Mid-surface of a pair of coaxial full conical faces (a frustum wall):
/// a conical sheet at the mean end radii spanning the shared axial extent.
fn cone_mid_surface(
    body: &Body,
    fa: &Body,
    fb: &Body,
    ca: ConeSurfaceInfo,
    cb: ConeSurfaceInfo,
) -> Result<Body, GeometryError> {
    let axis = ca.axis;
    if ca.axis.dot(cb.axis).abs() < 1.0 - 1e-6 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must have parallel axes".into(),
        ));
    }
    let ext_a = face_axial_radial(fa, ca.origin, axis).ok_or_else(|| {
        GeometryError::Invalid(
            "mid_surface: cannot determine the first conical face's axial extent".into(),
        )
    })?;
    let ext_b = face_axial_radial(fb, ca.origin, axis).ok_or_else(|| {
        GeometryError::Invalid(
            "mid_surface: cannot determine the second conical face's axial extent".into(),
        )
    })?;
    let height = ext_a.1 - ext_a.0;
    if !height.is_finite() || height <= 1e-9 {
        return Err(GeometryError::Invalid(
            "mid_surface: the conical faces have no axial height".into(),
        ));
    }
    let scale = ext_a
        .2
        .max(ext_a.3)
        .max(ext_b.2)
        .max(ext_b.3)
        .max(1.0);
    let delta = cb.origin - ca.origin;
    let perp = delta - axis * delta.dot(axis);
    if perp.length() > 1e-6 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must share one axis".into(),
        ));
    }
    let axial_tol = 1e-6 * height.max(1.0);
    if (ext_a.0 - ext_b.0).abs() > axial_tol || (ext_a.1 - ext_b.1).abs() > axial_tol {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must span the same axial extent".into(),
        ));
    }
    if (ext_a.2 - ext_b.2).abs() <= 1e-7 * scale
        && (ext_a.3 - ext_b.3).abs() <= 1e-7 * scale
    {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces coincide".into(),
        ));
    }
    let area_a = fa.area();
    let area_b = fb.area();
    if !area_a.is_finite() || !area_b.is_finite() || area_a <= 0.0 || area_b <= 0.0 {
        return Err(GeometryError::Invalid(
            "mid_surface: the conical faces have invalid area".into(),
        ));
    }
    let tau = std::f64::consts::TAU;
    let full_a = full_cone_lateral_area(ext_a.2, ext_a.3, height);
    let full_b = full_cone_lateral_area(ext_b.2, ext_b.3, height);
    let is_full_a = (area_a - full_a).abs() <= 1e-4 * full_a.max(1.0);
    let is_full_b = (area_b - full_b).abs() <= 1e-4 * full_b.max(1.0);
    if is_full_a != is_full_b {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must cover the same angular span".into(),
        ));
    }
    let mid_bottom = 0.5 * (ext_a.2 + ext_b.2);
    let mid_top = 0.5 * (ext_a.3 + ext_b.3);
    if mid_bottom <= 1e-9 || mid_top <= 1e-9 {
        return Err(GeometryError::Invalid(
            "mid_surface: the mid conical sheet has a zero end radius".into(),
        ));
    }
    let base_center = ca.origin + axis * ext_a.0;
    let helper = if axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let x_axis = helper.cross(axis).normalize();
    let y_axis = axis.cross(x_axis).normalize();
    if is_full_a {
        let solid = if body.is_solidcore() {
            Body::solidcore_cone(DVec3::ZERO, mid_bottom, mid_top, height)?
        } else {
            Body::cone(
                DVec3::ZERO,
                DVec3::Z,
                DVec3::X,
                mid_bottom,
                mid_top,
                height,
            )?
        };
        let side = if body.is_solidcore() {
            let faces = solid.face_bodies();
            let idx = (0..faces.len())
                .find(|&i| solidcore_cone_info(&solid, i).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the cone template has no conical side face".into(),
                    )
                })?;
            faces.into_iter().nth(idx).expect("checked index")
        } else {
            solid
                .face_bodies()
                .into_iter()
                .find(|f| occt_cone_info(f).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the cone template has no conical side face".into(),
                    )
                })?
        };
        let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_axis, y_axis, axis));
        let transform = glam::DAffine3::from_translation(base_center) * rotation;
        let sheet = side;
        sheet.apply_transform(transform);
        let sheet_area = sheet.area();
        let want_area = full_cone_lateral_area(mid_bottom, mid_top, height);
        if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
            return Err(GeometryError::Failed(format!(
                "mid_surface: the conical mid-sheet area {sheet_area} does not match {want_area}"
            )));
        }
        return Ok(sheet);
    }
    let (start_a, span_a) = face_angular_interval(fa, ca.origin, axis, x_axis, y_axis)
        .ok_or_else(|| {
            GeometryError::Invalid(
                "mid_surface: cannot determine the first conical face's angular span".into(),
            )
        })?;
    let (start_b, span_b) = face_angular_interval(fb, ca.origin, axis, x_axis, y_axis)
        .ok_or_else(|| {
            GeometryError::Invalid(
                "mid_surface: cannot determine the second conical face's angular span".into(),
            )
        })?;
    if (span_a - span_b).abs() > 1e-4 * span_a.max(span_b).max(1.0) {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must cover the same angular span".into(),
        ));
    }
    let want_a = full_a * span_a / tau;
    let want_b = full_b * span_b / tau;
    if (area_a - want_a).abs() > 2e-3 * want_a.max(1.0)
        || (area_b - want_b).abs() > 2e-3 * want_b.max(1.0)
    {
        return Err(GeometryError::Invalid(
            "mid_surface: the conical faces must be full angular sectors over their axial extent"
                .into(),
        ));
    }
    let delta_start = angular_diff(start_a, start_b);
    if delta_start.abs() > 2e-2 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two conical faces must cover the same angular sector".into(),
        ));
    }
    let span = 0.5 * (span_a + span_b);
    let start = start_a + 0.5 * delta_start;
    let template = [
        DVec3::new(mid_bottom, 0.0, 0.0),
        DVec3::new(mid_top, 0.0, height),
    ];
    let sheet = if body.is_solidcore() {
        Body::solidcore_revolve_open_profile_shell(&template, DVec3::ZERO, DVec3::Z, span)?
    } else {
        Body::revolve_open_profile_surface(&template, DVec3::ZERO, DVec3::Z, span)?
    };
    let x_start = x_axis * start.cos() + y_axis * start.sin();
    let y_start = axis.cross(x_start).normalize();
    let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_start, y_start, axis));
    let transform = glam::DAffine3::from_translation(base_center) * rotation;
    sheet.apply_transform(transform);
    let sheet_area = sheet.area();
    let want_area = full_cone_lateral_area(mid_bottom, mid_top, height) * span / tau;
    if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
        return Err(GeometryError::Failed(format!(
            "mid_surface: the partial conical mid-sheet area {sheet_area} does not match {want_area}"
        )));
    }
    Ok(sheet)
}

/// Axial extent of a face's vertices along `axis`, measured from `origin`.
fn face_axial_range(face: &Body, origin: DVec3, axis: DVec3) -> Option<(f64, f64)> {
    let mut values = Vec::new();
    for edge in face.edges() {
        for idx in [edge.start, edge.end] {
            if idx == usize::MAX {
                continue;
            }
            if let Some(p) = face.vertex_point(idx) {
                values.push((p - origin).dot(axis));
            }
        }
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for t in values {
        if t.is_finite() {
            lo = lo.min(t);
            hi = hi.max(t);
        }
    }
    if lo.is_finite() && hi.is_finite() && hi > lo + 1e-9 {
        Some((lo, hi))
    } else {
        None
    }
}

/// Mid-surface of a pair of coaxial full cylindrical faces: a cylindrical
/// sheet at the mean radius spanning the shared axial extent.
fn cylinder_mid_surface(
    body: &Body,
    fa: &Body,
    fb: &Body,
    ca: CylinderSurfaceInfo,
    cb: CylinderSurfaceInfo,
) -> Result<Body, GeometryError> {
    let axis = ca.axis;
    if ca.axis.dot(cb.axis).abs() < 1.0 - 1e-6 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must have parallel axes".into(),
        ));
    }
    let scale = ca.radius.max(cb.radius).max(1.0);
    if (ca.radius - cb.radius).abs() <= 1e-9 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces have the same radius".into(),
        ));
    }
    let delta = cb.origin - ca.origin;
    let perp = delta - axis * delta.dot(axis);
    if perp.length() > 1e-6 * scale {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must share one axis".into(),
        ));
    }
    let range_a = face_axial_range(fa, ca.origin, axis).ok_or_else(|| {
        GeometryError::Invalid(
            "mid_surface: cannot determine the first cylindrical face's axial extent".into(),
        )
    })?;
    let range_b = face_axial_range(fb, ca.origin, axis).ok_or_else(|| {
        GeometryError::Invalid(
            "mid_surface: cannot determine the second cylindrical face's axial extent".into(),
        )
    })?;
    let height = range_a.1 - range_a.0;
    if height <= 1e-9 || !height.is_finite() {
        return Err(GeometryError::Invalid(
            "mid_surface: the cylindrical faces have no axial height".into(),
        ));
    }
    let axial_tol = 1e-6 * height.max(1.0);
    if (range_a.0 - range_b.0).abs() > axial_tol
        || (range_a.1 - range_b.1).abs() > axial_tol
    {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must span the same axial extent".into(),
        ));
    }
    let tau = std::f64::consts::TAU;
    let full_a = tau * ca.radius * height;
    let full_b = tau * cb.radius * height;
    let area_a = fa.area();
    let area_b = fb.area();
    if !area_a.is_finite() || !area_b.is_finite() || area_a <= 0.0 || area_b <= 0.0 {
        return Err(GeometryError::Invalid(
            "mid_surface: the cylindrical faces have invalid area".into(),
        ));
    }
    let is_full_a = (area_a - full_a).abs() <= 1e-4 * full_a.max(1.0);
    let is_full_b = (area_b - full_b).abs() <= 1e-4 * full_b.max(1.0);
    if is_full_a != is_full_b {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must cover the same angular span".into(),
        ));
    }
    let mid_radius = 0.5 * (ca.radius + cb.radius);
    let base_center = ca.origin + axis * range_a.0;
    let helper = if axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let x_axis = helper.cross(axis).normalize();
    let y_axis = axis.cross(x_axis).normalize();
    if is_full_a {
        let solid = if body.is_solidcore() {
            Body::solidcore_cylinder(DVec3::ZERO, mid_radius, height)?
        } else {
            Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, mid_radius, height)?
        };
        let side = if body.is_solidcore() {
            let faces = solid.face_bodies();
            let idx = (0..faces.len())
                .find(|&i| solidcore_cylinder_info(&solid, i).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the cylinder template has no cylindrical side face".into(),
                    )
                })?;
            faces.into_iter().nth(idx).expect("checked index")
        } else {
            solid
                .face_bodies()
                .into_iter()
                .find(|f| occt_cylinder_info(f).is_some())
                .ok_or_else(|| {
                    GeometryError::Failed(
                        "mid_surface: the cylinder template has no cylindrical side face".into(),
                    )
                })?
        };
        let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_axis, y_axis, axis));
        let transform = glam::DAffine3::from_translation(base_center) * rotation;
        let sheet = side;
        sheet.apply_transform(transform);
        let sheet_area = sheet.area();
        let want_area = tau * mid_radius * height;
        if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
            return Err(GeometryError::Failed(format!(
                "mid_surface: the cylindrical mid-sheet area {sheet_area} does not match {want_area}"
            )));
        }
        return Ok(sheet);
    }
    let (start_a, span_a) = face_angular_interval(fa, ca.origin, axis, x_axis, y_axis)
        .ok_or_else(|| {
            GeometryError::Invalid(
                "mid_surface: cannot determine the first cylindrical face's angular span".into(),
            )
        })?;
    let (start_b, span_b) = face_angular_interval(fb, ca.origin, axis, x_axis, y_axis)
        .ok_or_else(|| {
            GeometryError::Invalid(
                "mid_surface: cannot determine the second cylindrical face's angular span".into(),
            )
        })?;
    if (span_a - span_b).abs() > 1e-4 * span_a.max(span_b).max(1.0) {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must cover the same angular span".into(),
        ));
    }
    let want_a = ca.radius * height * span_a;
    let want_b = cb.radius * height * span_b;
    if (area_a - want_a).abs() > 2e-3 * want_a.max(1.0)
        || (area_b - want_b).abs() > 2e-3 * want_b.max(1.0)
    {
        return Err(GeometryError::Invalid(
            "mid_surface: the cylindrical faces must be full angular sectors over their axial extent"
                .into(),
        ));
    }
    let delta_start = angular_diff(start_a, start_b);
    if delta_start.abs() > 2e-2 {
        return Err(GeometryError::Invalid(
            "mid_surface: the two cylindrical faces must cover the same angular sector".into(),
        ));
    }
    let span = 0.5 * (span_a + span_b);
    let start = start_a + 0.5 * delta_start;
    let template = [
        DVec3::new(mid_radius, 0.0, 0.0),
        DVec3::new(mid_radius, 0.0, height),
    ];
    let sheet = if body.is_solidcore() {
        Body::solidcore_revolve_open_profile_shell(&template, DVec3::ZERO, DVec3::Z, span)?
    } else {
        Body::revolve_open_profile_surface(&template, DVec3::ZERO, DVec3::Z, span)?
    };
    let x_start = x_axis * start.cos() + y_axis * start.sin();
    let y_start = axis.cross(x_start).normalize();
    let rotation = glam::DAffine3::from_mat3(glam::DMat3::from_cols(x_start, y_start, axis));
    let transform = glam::DAffine3::from_translation(base_center) * rotation;
    sheet.apply_transform(transform);
    let sheet_area = sheet.area();
    let want_area = mid_radius * height * span;
    if !sheet_area.is_finite() || (sheet_area - want_area).abs() > 1e-4 * want_area.max(1.0) {
        return Err(GeometryError::Failed(format!(
            "mid_surface: the partial cylindrical mid-sheet area {sheet_area} does not match {want_area}"
        )));
    }
    Ok(sheet)
}

/// Mid-surface sheet between two opposite parallel planar faces of
/// `body`: the first face's trimmed face translated to the halfway plane.
/// Both faces must be planar, face opposite directions, lie on distinct
/// parallel planes, and carry the same area (congruent prism caps / plate
/// faces); the result is a sheet body carrying the first face's boundary.
///
/// Also accepts a pair of coaxial cylindrical faces (a tube wall, full
/// 360-degree or a same-span partial arc): the result is a cylindrical
/// sheet at the mean radius spanning the shared axial and angular extent;
/// a pair of coaxial conical faces (a frustum wall, full or same-span
/// partial arc) gives a conical sheet at the mean end radii; a pair of
/// concentric full spherical faces (a spherical shell) gives a spherical
/// sheet at the mean radius around the shared center; and a pair of coaxial
/// toroidal faces (a toroidal shell wall, full ring or same-span partial
/// bend with full minor circles) gives a toroidal sheet at the mean minor
/// radius around the shared center/axis with the shared major radius over
/// that angular span.
pub fn mid_surface_between_faces(
    body: &Body,
    face_a: usize,
    face_b: usize,
) -> Result<Body, GeometryError> {
    let faces = body.face_bodies();
    let fa = faces.get(face_a).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "mid_surface: no face #{face_a} (the body has {})",
            faces.len()
        ))
    })?;
    let fb = faces.get(face_b).ok_or_else(|| {
        GeometryError::Invalid(format!(
            "mid_surface: no face #{face_b} (the body has {})",
            faces.len()
        ))
    })?;
    let planar = if body.is_solidcore() {
        match (
            crate::solidcore::face_plane_at(body, face_a),
            crate::solidcore::face_plane_at(body, face_b),
        ) {
            (Some((origin_a, normal_a)), Some((origin_b, normal_b))) => Some((
                origin_a,
                normal_a.normalize(),
                origin_b,
                normal_b.normalize(),
            )),
            _ => None,
        }
    } else {
        match (face_outward_plane(fa), face_outward_plane(fb)) {
            (Some((normal_a, origin_a)), Some((normal_b, origin_b))) => Some((
                origin_a,
                normal_a.normalize(),
                origin_b,
                normal_b.normalize(),
            )),
            _ => None,
        }
    };
    if let Some((origin_a, normal_a, origin_b, normal_b)) = planar {
        if normal_a.dot(normal_b) > -1.0 + 1e-6 {
            return Err(GeometryError::Invalid(
                "mid_surface: the two faces must be opposite parallel planar faces".into(),
            ));
        }
        let d = (origin_b - origin_a).dot(normal_a);
        if d.abs() <= 1e-9 {
            return Err(GeometryError::Invalid(
                "mid_surface: the two faces lie in the same plane".into(),
            ));
        }
        let area_a = fa.area();
        let area_b = fb.area();
        if !area_a.is_finite()
            || !area_b.is_finite()
            || (area_a - area_b).abs() > 1e-6 * area_a.max(area_b).max(1.0)
            || area_a <= 1e-12
        {
            return Err(GeometryError::Invalid(
                "mid_surface: the two faces must have the same positive area (congruent caps)"
                    .into(),
            ));
        }
        let sheet = fa.deep_clone();
        sheet.apply_transform(glam::DAffine3::from_translation(normal_a * (d * 0.5)));
        return Ok(sheet);
    }
    let ca = if body.is_solidcore() {
        solidcore_cylinder_info(body, face_a)
    } else {
        occt_cylinder_info(fa)
    };
    let cb = if body.is_solidcore() {
        solidcore_cylinder_info(body, face_b)
    } else {
        occt_cylinder_info(fb)
    };
    match (ca, cb) {
        (Some(ca), Some(cb)) => return cylinder_mid_surface(body, fa, fb, ca, cb),
        _ => {}
    }
    let ca = if body.is_solidcore() {
        solidcore_cone_info(body, face_a)
    } else {
        occt_cone_info(fa)
    };
    let cb = if body.is_solidcore() {
        solidcore_cone_info(body, face_b)
    } else {
        occt_cone_info(fb)
    };
    match (ca, cb) {
        (Some(ca), Some(cb)) => return cone_mid_surface(body, fa, fb, ca, cb),
        _ => {}
    }
    let sa = if body.is_solidcore() {
        solidcore_sphere_info(body, face_a)
    } else {
        occt_sphere_info(fa)
    };
    let sb = if body.is_solidcore() {
        solidcore_sphere_info(body, face_b)
    } else {
        occt_sphere_info(fb)
    };
    match (sa, sb) {
        (Some(sa), Some(sb)) => return sphere_mid_surface(body, fa, fb, sa, sb),
        _ => {}
    }
    let ta = if body.is_solidcore() {
        solidcore_torus_info(body, face_a)
    } else {
        occt_torus_info(fa)
    };
    let tb = if body.is_solidcore() {
        solidcore_torus_info(body, face_b)
    } else {
        occt_torus_info(fb)
    };
    match (ta, tb) {
        (Some(ta), Some(tb)) => torus_mid_surface(body, fa, fb, ta, tb),
        _ => Err(GeometryError::Invalid(
            "mid_surface: the two faces must be opposite parallel planar faces, coaxial cylindrical faces (full or same-span partial arc), coaxial conical faces (full or same-span partial arc), concentric full spherical faces, or coaxial toroidal faces (full ring or same-span partial bend)".into(),
        )),
    }
}

/// Which bounding-box measure of a body is aligned to a target coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlignAnchor {
    /// The minimum coordinate along the axis.
    Min,
    /// The midpoint of the extent along the axis.
    Center,
    /// The maximum coordinate along the axis.
    Max,
}

/// Translate `body` along one world axis (`0 = X`, `1 = Y`, `2 = Z`) so the
/// chosen bounding-box measure (`anchor`) lands on `target`. The body is
/// returned as a new value; the input stays untouched.
pub fn align_body(
    body: &Body,
    axis: usize,
    anchor: AlignAnchor,
    target: f64,
) -> Result<Body, GeometryError> {

    if axis > 2 {
        return Err(GeometryError::Invalid(format!(
            "align_body: axis must be 0, 1 or 2, got {axis}"
        )));
    }
    if !target.is_finite() {
        return Err(GeometryError::Invalid(
            "align_body: target must be finite".into(),
        ));
    }
    let [mn, mx] = body.bounding_box().ok_or_else(|| {
        GeometryError::Invalid("align_body: the body has no geometry".into())
    })?;
    let current = match anchor {
        AlignAnchor::Min => mn[axis],
        AlignAnchor::Center => (mn[axis] + mx[axis]) * 0.5,
        AlignAnchor::Max => mx[axis],
    };
    let delta = target - current;
    let out = body.deep_clone();
    if delta.abs() > 1e-12 {
        let mut shift = DVec3::ZERO;
        shift[axis] = delta;
        out.apply_transform(glam::DAffine3::from_translation(shift));
    }
    Ok(out)
}

/// The two sides of a split body: `negative` lies behind the plane (the
/// side the normal points away from), `positive` in front of it.
#[derive(Debug, Clone)]
pub struct SplitBodyParts {
    pub negative: Body,
    pub positive: Body,
}

/// Split a solid by the plane through `origin` with direction `normal`.
///
/// The split is the product-layer counterpart of the two kernel lanes:
/// SolidCore rides `solidcore_ops::split::split_body`; the OCCT chain rides
/// the `BRepAlgoAPI_Splitter` facade (`rocct_algo::bop::brep_algo_api::
/// splitter`) with a large planar tool face covering the body's box. Each
/// resulting solid is grouped by its centroid's side of the plane, so a
/// non-convex body that yields several pieces per side still answers one
/// compound per side. A plane that leaves either side empty (or does not
/// cut the body at all) is a structured `Invalid` refusal.
pub fn split_body_by_plane(
    body: &Body,
    origin: DVec3,
    normal: DVec3,
) -> Result<SplitBodyParts, GeometryError> {
    if !origin.is_finite() || !normal.is_finite() || normal.length_squared() < 1e-24 {
        return Err(GeometryError::Invalid(
            "split_body: the plane needs a finite origin and a non-zero normal".into(),
        ));
    }
    let n = normal.normalize();
    if body.is_solidcore() {
        let Some((negative, positive)) =
            crate::solidcore::split_body_by_plane_on(body, origin, n)?
        else {
            return Err(GeometryError::Invalid(
                "split_body: the plane does not cut the body into two sides".into(),
            ));
        };
        validate_split_parts(body, &negative, &positive)?;
        return Ok(SplitBodyParts { negative, positive });
    }
    if body.nb_solids() == 0 {
        return Err(GeometryError::Invalid(
            "split_body: the body carries no solid to split".into(),
        ));
    }
    if body.is_occt_rust() {
        let [mn, mx] = body.bounding_box().ok_or_else(|| {
            GeometryError::Invalid("split_body: the body has no geometry".into())
        })?;
        let helper = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u = n.cross(helper).normalize();
        let v = n.cross(u).normalize();
        let center = (mn + mx) * 0.5;
        let origin_on_plane = center - n * (center - origin).dot(n);
        let diag = (mx - mn).length().max(1.0);
        let radius = diag * 2.0 + 1.0;
        let tool = thrivima_planar_face(origin_on_plane, u, v, radius)?;
        let split_body = thrivima_split(body, vec![tool], "split_body")?;
        let solids = split_body.solid_bodies();
        let mut negative_parts = Vec::new();
        let mut positive_parts = Vec::new();
        for piece in solids {
            let side = (piece.centroid() - origin).dot(n);
            if side > 0.0 {
                positive_parts.push(piece);
            } else {
                negative_parts.push(piece);
            }
        }
        if negative_parts.is_empty() || positive_parts.is_empty() {
            return Err(GeometryError::Invalid(
                "split_body: the plane does not cut the body into two sides".into(),
            ));
        }
        let negative = if negative_parts.len() == 1 {
            negative_parts.pop().expect("checked length")
        } else {
            Body::compound(&negative_parts)
        };
        let positive = if positive_parts.len() == 1 {
            positive_parts.pop().expect("checked length")
        } else {
            Body::compound(&positive_parts)
        };
        validate_split_parts(body, &negative, &positive)?;
        return Ok(SplitBodyParts { negative, positive });
    }
    Err(GeometryError::BackendUnsupported(
        "split_body: the body's backend is not supported".into(),
    ))
}

/// The side of a sheet body relative to a plane, read from its live
/// vertices (`None` when every vertex lies on the plane). Mixed signs mean
/// the plane did not separate the sheet cleanly and are refused.
fn sheet_side_of_points(
    body: &Body,
    origin: DVec3,
    n: DVec3,
    tol: f64,
) -> Result<Option<bool>, GeometryError> {
    let mut points: Vec<DVec3> = Vec::new();
    for edge in body.edges() {
        for idx in [edge.start, edge.end] {
            if idx == usize::MAX {
                continue;
            }
            if let Some(p) = body.vertex_point(idx) {
                points.push(p);
            }
        }
    }
    if points.is_empty() {
        if let Some([lo, hi]) = body.bounding_box() {
            points.push((lo + hi) * 0.5);
        }
    }
    let mut positive = false;
    let mut negative = false;
    for p in points {
        let d = (p - origin).dot(n);
        if d > tol {
            positive = true;
        } else if d < -tol {
            negative = true;
        }
    }
    if positive && negative {
        return Err(GeometryError::Invalid(
            "trim_surface: the plane does not separate the sheet cleanly".into(),
        ));
    }
    Ok(match (positive, negative) {
        (true, false) => Some(true),
        (false, true) => Some(false),
        _ => None,
    })
}

/// A trim result must be a sheet on the requested side whose area shrank
/// (the cut actually removed material) without exceeding the input area.
fn validate_trim_sheet(
    original: &Body,
    result: &Body,
    origin: DVec3,
    n: DVec3,
    keep_positive: bool,
) -> Result<(), GeometryError> {
    if result.nb_solids() != 0 || result.face_count() == 0 {
        return Err(GeometryError::Failed(
            "trim_surface: the result is not a surface body with faces".into(),
        ));
    }
    let before = original.area();
    let after = result.area();
    let scale = before.abs().max(1.0);
    if !before.is_finite() || !after.is_finite() {
        return Err(GeometryError::Failed(
            "trim_surface: non-finite area after trimming".into(),
        ));
    }
    if after > before + 1e-6 * scale {
        return Err(GeometryError::Failed(format!(
            "trim_surface: the trimmed sheet area grew ({before} -> {after})"
        )));
    }
    if after <= 1e-12 * scale {
        return Err(GeometryError::Invalid(
            "trim_surface: the kept side has no area".into(),
        ));
    }
    if after >= before - 1e-7 * scale {
        return Err(GeometryError::Invalid(
            "trim_surface: the plane does not cut the sheet into two sides".into(),
        ));
    }
    let diag = original
        .bounding_box()
        .map(|[lo, hi]| (hi - lo).length())
        .unwrap_or(1.0);
    let tol = (diag * 1e-7).max(1e-7);
    if let Some(side) = sheet_side_of_points(result, origin, n, tol)? {
        if side != keep_positive {
            return Err(GeometryError::Failed(
                "trim_surface: the result lies on the wrong side of the plane".into(),
            ));
        }
    }
    Ok(())
}

/// Trim a sheet body by the plane through `origin` with direction `normal`,
/// keeping the positive side (`keep_positive`, where the normal points) or
/// the negative side.
///
/// SolidCore rides `solidcore_ops::trim::split_sheet` with a covering planar
/// patch and keeps the regions on the requested side; the OCCT chain rides
/// `BRepAlgoAPI_Splitter` with the same covering plane face and groups the
/// resulting faces by side. A solid input, a bad plane, a plane that does
/// not cut the sheet into two sides, or a result whose area does not shrink
/// is a structured `Invalid` refusal.
pub fn trim_sheet_by_plane(
    body: &Body,
    origin: DVec3,
    normal: DVec3,
    keep_positive: bool,
) -> Result<Body, GeometryError> {
    if !origin.is_finite() || !normal.is_finite() || normal.length_squared() < 1e-24 {
        return Err(GeometryError::Invalid(
            "trim_surface: the plane needs a finite origin and a non-zero normal".into(),
        ));
    }
    if body.nb_solids() > 0 || body.face_count() == 0 {
        return Err(GeometryError::Invalid(
            "trim_surface: the body must be a surface body carrying at least one face".into(),
        ));
    }
    let n = normal.normalize();
    let (origin_on_plane, u, v, radius) = covering_plane_frame(body, origin, n)?;
    let diag = body
        .bounding_box()
        .map(|[lo, hi]| (hi - lo).length())
        .unwrap_or(1.0);
    let tol = (diag * 1e-9).max(1e-9);
    let regions = if body.is_solidcore() {
        let o = origin_on_plane;
        let corners = [
            o - u * radius - v * radius,
            o + u * radius - v * radius,
            o + u * radius + v * radius,
            o - u * radius + v * radius,
        ];
        let segments = [
            crate::ProfileSegment::Line { p0: corners[0], p1: corners[1] },
            crate::ProfileSegment::Line { p0: corners[1], p1: corners[2] },
            crate::ProfileSegment::Line { p0: corners[2], p1: corners[3] },
            crate::ProfileSegment::Line { p0: corners[3], p1: corners[0] },
        ];
        let cutter = Body::solidcore_patch_profile(&segments)?;
        crate::solidcore::split_sheet_on(body, &cutter)?
    } else {
        let cutter = thrivima_planar_face(origin_on_plane, u, v, radius)?;
        let split_body = thrivima_split(body, vec![cutter], "trim_surface")?;
        split_body.face_bodies()
    };
    let mut kept = Vec::new();
    let mut other = 0usize;
    for region in regions {
        match sheet_side_of_points(&region, origin, n, tol)? {
            Some(side) if side == keep_positive => kept.push(region),
            Some(_) => other += 1,
            None => {
                return Err(GeometryError::Invalid(
                    "trim_surface: the sheet lies in the cutting plane".into(),
                ));
            }
        }
    }
    if kept.is_empty() || other == 0 {
        return Err(GeometryError::Invalid(
            "trim_surface: the plane does not cut the sheet into two sides".into(),
        ));
    }
    let out = if kept.len() == 1 {
        kept.pop().expect("checked length")
    } else {
        Body::compound(&kept)
    };
    validate_trim_sheet(body, &out, origin, n, keep_positive)?;
    Ok(out)
}

/// Project 3D profile segments along the face normal `n` onto the plane
/// through `origin`, preserving line/arc geometry. Arcs must lie in planes
/// parallel to the face plane (their angular frame is re-expressed in the
/// face plane basis and normalized to a positive right-handed sweep).
fn project_segments_onto_plane(
    segments: &[crate::ProfileSegment],
    origin: DVec3,
    n: DVec3,
) -> Result<Vec<crate::ProfileSegment>, GeometryError> {
    if segments.is_empty() {
        return Err(GeometryError::Invalid(
            "imprint: no curves to project".into(),
        ));
    }
    let helper = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u = n.cross(helper).normalize();
    let v = n.cross(u).normalize();
    let project = |p: DVec3| p - n * ((p - origin).dot(n));
    let tau = std::f64::consts::TAU;
    let mut out = Vec::with_capacity(segments.len());
    for seg in segments {
        match seg {
            crate::ProfileSegment::Line { p0, p1 } => {
                let a = project(*p0);
                let b = project(*p1);
                if (b - a).length_squared() <= 1e-18 {
                    return Err(GeometryError::Invalid(
                        "imprint: a projected line is degenerate".into(),
                    ));
                }
                out.push(crate::ProfileSegment::Line { p0: a, p1: b });
            }
            crate::ProfileSegment::Arc {
                p0,
                p1,
                center,
                normal: seg_normal,
                radius,
                t0,
                t1,
                ..
            } => {
                let sn = seg_normal.normalize_or_zero();
                if sn.length_squared() < 0.5 || sn.dot(n).abs() < 1.0 - 1e-6 {
                    return Err(GeometryError::Invalid(
                        "imprint: arc curves must lie in planes parallel to the face plane".into(),
                    ));
                }
                if !radius.is_finite() || *radius <= 0.0 || !t0.is_finite() || !t1.is_finite() {
                    return Err(GeometryError::Invalid(
                        "imprint: an arc has a non-finite radius or angle".into(),
                    ));
                }
                let c = project(*center);
                let a = project(*p0);
                let b = project(*p1);
                let rel = a - c;
                if rel.length_squared() <= 1e-18 {
                    return Err(GeometryError::Invalid(
                        "imprint: a projected arc has a degenerate start".into(),
                    ));
                }
                let a0 = rel.dot(v).atan2(rel.dot(u));
                let raw_sweep = *t1 - *t0;
                let sweep_abs = raw_sweep.abs();
                if sweep_abs <= 1e-12 {
                    return Err(GeometryError::Invalid(
                        "imprint: an arc sweeps zero angle".into(),
                    ));
                }
                let sweep = if (sweep_abs - tau).abs() < 1e-6 {
                    tau
                } else {
                    sweep_abs
                };
                if sweep > tau + 1e-6 {
                    return Err(GeometryError::Invalid(
                        "imprint: an arc sweeps more than a full turn".into(),
                    ));
                }
                let orientation = if sn.dot(n) >= 0.0 { 1.0 } else { -1.0 };
                let sweep_sign = if raw_sweep >= 0.0 { 1.0 } else { -1.0 };
                let mut t_start = a0;
                let mut t_end = a0 + orientation * sweep_sign * sweep;
                let mut arc_normal = n;
                let mut arc_y = v;
                if t_end < t_start {
                    // Mirror the frame: (-n, u, -v) parameterizes the same
                    // points with the angle negated and an increasing range.
                    let old_start = t_start;
                    let old_end = t_end;
                    arc_normal = -n;
                    arc_y = -v;
                    t_start = -old_start;
                    t_end = -old_end;
                }
                out.push(crate::ProfileSegment::Arc {
                    p0: a,
                    p1: b,
                    center: c,
                    normal: arc_normal,
                    x_dir: u,
                    y_dir: arc_y,
                    radius: *radius,
                    t0: t_start,
                    t1: t_end,
                });
            }
            crate::ProfileSegment::Spline { curve } => {
                use crate::geom_math::BSplineCurve3;
                if curve.is_periodic {
                    return Err(GeometryError::Invalid(
                        "imprint: periodic spline curves are not supported".into(),
                    ));
                }
                if curve.degree == 0
                    || curve.control_points.len() <= curve.degree
                    || curve.knots.len() != curve.control_points.len() + curve.degree + 1
                {
                    return Err(GeometryError::Invalid(
                        "imprint: a spline has an invalid degree, control polygon or knot vector"
                            .into(),
                    ));
                }
                let weights = if curve.weights.is_empty() {
                    vec![1.0; curve.control_points.len()]
                } else {
                    curve.weights.clone()
                };
                if weights.len() != curve.control_points.len()
                    || weights.iter().any(|w| !w.is_finite() || *w <= 0.0)
                {
                    return Err(GeometryError::Invalid(
                        "imprint: a spline has invalid weights".into(),
                    ));
                }
                let control_points: Vec<DVec3> =
                    curve.control_points.iter().map(|p| project(*p)).collect();
                out.push(crate::ProfileSegment::Spline {
                    curve: BSplineCurve3 {
                        degree: curve.degree,
                        knots: curve.knots.clone(),
                        control_points,
                        weights,
                        is_periodic: false,
                    },
                });
            }
        }
    }
    Ok(out)
}

/// Build one OCCT edge shape on the face plane from a projected segment,

/// Imprint 3D curve segments onto one planar face of `body` by projecting
/// them along the face normal and splitting the face along the projected
/// curves: the solid stays closed with unchanged volume (a sheet keeps its
/// area) and the face grows by the cut regions.
///
/// SolidCore rides `solidcore_ops::trim::split_face_by_curves`; the OCCT
/// Thrivima arm projects the curves into edges and splits with occt-bop.
pub fn imprint_segments_on_face(
    body: &Body,
    face_index: usize,
    segments: &[crate::ProfileSegment],
    tolerance: f64,
) -> Result<Body, GeometryError> {
    if !tolerance.is_finite() || !(1e-9..1e3).contains(&tolerance) {
        return Err(GeometryError::Invalid(
            "imprint: tolerance must be finite and in [1e-9, 1e3)".into(),
        ));
    }
    if body.face_count() == 0 {
        return Err(GeometryError::Invalid(
            "imprint: the body carries no face".into(),
        ));
    }
    let (origin, normal) = if body.is_solidcore() {
        crate::solidcore::face_plane_at(body, face_index).ok_or_else(|| {
            GeometryError::Invalid(format!(
                "imprint: face #{face_index} is missing or not planar"
            ))
        })?
    } else {
        let faces = body.face_bodies();
        let face = faces.get(face_index).ok_or_else(|| {
            GeometryError::Invalid(format!(
                "imprint: no face #{face_index} (the body has {})",
                faces.len()
            ))
        })?;
        let (normal, origin) = face_outward_plane(face).ok_or_else(|| {
            GeometryError::Invalid(format!(
                "imprint: face #{face_index} is not planar"
            ))
        })?;
        (origin, normal)
    };
    let n = normal.normalize_or_zero();
    if n.length_squared() < 0.5 {
        return Err(GeometryError::Invalid(
            "imprint: the face plane normal is degenerate".into(),
        ));
    }
    let projected = project_segments_onto_plane(segments, origin, n)?;
    let out = if body.is_solidcore() {
        crate::solidcore::imprint_segments_on_face_on(body, face_index, &projected, tolerance)?
    } else {
        thrivima_imprint(body, face_index, &projected)?
    };
    validate_imprint(body, &out)?;
    Ok(out)
}

/// Validation for an imprint result: same solid count, same volume (or
/// area for a sheet) and more faces than the input.
fn validate_imprint(original: &Body, result: &Body) -> Result<(), GeometryError> {
    if result.nb_solids() != original.nb_solids() {
        return Err(GeometryError::Failed(
            "imprint: the result changed the body's solid count".into(),
        ));
    }
    if result.face_count() == 0 {
        return Err(GeometryError::Failed(
            "imprint: the result carries no faces".into(),
        ));
    }
    let (before, after, what) = if original.nb_solids() > 0 {
        (original.volume(), result.volume(), "volume")
    } else {
        (original.area(), result.area(), "area")
    };
    if !before.is_finite() || !after.is_finite() {
        return Err(GeometryError::Failed(format!(
            "imprint: non-finite {what} after splitting"
        )));
    }
    let scale = before.abs().max(1.0);
    if (after - before).abs() > 1e-6 * scale {
        return Err(GeometryError::Failed(format!(
            "imprint: the split changed the {what} ({before} -> {after})"
        )));
    }
    if result.face_count() <= original.face_count() {
        return Err(GeometryError::Invalid(
            "imprint: the projected curves do not split the face".into(),
        ));
    }
    Ok(())
}

/// Split selected faces of a solid by the plane through `origin` with
/// direction `normal`, keeping the solid closed and its volume unchanged.
///
/// SolidCore rides `solidcore_ops::split::split_faces`; the OCCT chain
/// intersects each selected face with the plane (`BRepAlgoAPI_Section`) and
/// feeds the resulting edge(s) to `BRepFeat_SplitShape` on the original solid.
/// A plane that splits none of the selected faces is a structured `Invalid`
/// refusal; the result must conserve the original volume and add at least one
/// face.
pub fn split_face_by_plane(
    body: &Body,
    face_indices: &[usize],
    origin: DVec3,
    normal: DVec3,
) -> Result<Body, GeometryError> {
    if !origin.is_finite() || !normal.is_finite() || normal.length_squared() < 1e-24 {
        return Err(GeometryError::Invalid(
            "split_face: the plane needs a finite origin and a non-zero normal".into(),
        ));
    }
    if face_indices.is_empty() {
        return Err(GeometryError::Invalid(
            "split_face: no faces selected".into(),
        ));
    }
    let mut seen = std::collections::HashSet::new();
    for &i in face_indices {
        if !seen.insert(i) {
            return Err(GeometryError::Invalid(format!(
                "split_face: face occurrence {i} is repeated"
            )));
        }
    }
    if body.nb_solids() == 0 {
        return Err(GeometryError::Invalid(
            "split_face: the body carries no solid to split".into(),
        ));
    }
    let n = normal.normalize();
    if body.is_solidcore() {
        let Some(out) =
            crate::solidcore::split_faces_by_plane_on(body, face_indices, origin, n)?
        else {
            return Err(GeometryError::Invalid(
                "split_face: the plane does not split the selected faces".into(),
            ));
        };
        validate_split_face(body, &out)?;
        return Ok(out);
    }
    if body.is_occt_rust() {
        let faces = body.face_bodies();
        for &idx in face_indices {
            if idx >= faces.len() {
                return Err(GeometryError::Invalid(format!(
                    "split_face: no face #{idx} (the body has {})",
                    faces.len()
                )));
            }
        }
        let (o, u, v, radius) = covering_plane_frame(body, origin, n)?;
        let plane_face = thrivima_planar_face(o, u, v, radius)?;
        let mut tools: Vec<occt_topo::Shape> = Vec::new();
        for &idx in face_indices {
            for root in faces[idx].thrivima_roots() {
                let mut sec = occt_bop::SectionApi::new(root, plane_face.clone(), false);
                sec.set_compute_pcurve_on1(false);
                sec.set_compute_pcurve_on2(false);
                sec.build();
                if sec.is_done() {
                    tools.push(sec.shape().clone());
                }
            }
        }
        if tools.is_empty() {
            return Err(GeometryError::Invalid(
                "split_face: the plane does not split the selected faces".into(),
            ));
        }
        let out = thrivima_split(body, tools, "split_face")?;
        validate_split_face(body, &out)?;
        return Ok(out);
    }
    Err(GeometryError::BackendUnsupported(
        "split_face: the body's backend is not supported".into(),
    ))
}


/// The frame of a large rectangle on the plane through `origin` with
/// normal `n` covering the body's bounding box: the plane point nearest the
/// box center, in-plane axes `u`/`v`, and the half-size `radius`.
fn covering_plane_frame(
    body: &Body,
    origin: DVec3,
    n: DVec3,
) -> Result<(DVec3, DVec3, DVec3, f64), GeometryError> {
    let [mn, mx] = body
        .bounding_box()
        .ok_or_else(|| GeometryError::Invalid("split: the body has no geometry".into()))?;
    let helper = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u = n.cross(helper).normalize();
    let v = n.cross(u).normalize();
    let center = (mn + mx) * 0.5;
    let origin_on_plane = center - n * (center - origin).dot(n);
    let diag = (mx - mn).length().max(1.0);
    let radius = diag * 2.0 + 1.0;
    Ok((origin_on_plane, u, v, radius))
}

/// A Thrivima planar face polygon (four corners about `origin` in the
/// (u, v) frame) — the splitter/section tool shape.
fn thrivima_planar_face(
    origin: DVec3,
    u: DVec3,
    v: DVec3,
    radius: f64,
) -> Result<occt_topo::Shape, GeometryError> {
    let corners = [
        origin - u * radius - v * radius,
        origin + u * radius - v * radius,
        origin + u * radius + v * radius,
        origin - u * radius + v * radius,
    ];
    let wire = crate::thrivima_bridge::polygon_wire(&corners, true)
        .map_err(|e| GeometryError::Failed(format!("split tool face: {e}")))?;
    let face = crate::occt_payload::thrivima_face_from_wire(&wire)
        .map_err(|e| GeometryError::Failed(format!("split tool face: {e}")))?;
    Ok(occt_topo::Shape::from(face))
}

/// The Thrivima `BRepAlgoAPI_Splitter` call: arguments = the body roots,
/// tools = the split tool shape; answers the result body.
fn thrivima_split(
    body: &Body,
    tools: Vec<occt_topo::Shape>,
    what: &str,
) -> Result<Body, GeometryError> {
    let roots = body.thrivima_roots();
    let mut sp = occt_bop::SplitterApi::new();
    sp.set_arguments(roots);
    sp.set_tools(tools);
    sp.build();
    if !sp.is_done() {
        return Err(GeometryError::Failed(format!(
            "{what}: the splitter did not converge"
        )));
    }
    Ok(crate::occt_payload::body_from_thrivima(vec![
        sp.shape().clone(),
    ]))
}

/// The Thrivima imprint lane: the projected curves become line/arc/BSpline
/// edges lying on the face plane; `occt-bop`'s Splitter splits the body
/// along them (one solid, unchanged volume, the face split into regions).
fn thrivima_imprint(
    body: &Body,
    face_index: usize,
    segments: &[crate::ProfileSegment],
) -> Result<Body, GeometryError> {
    let faces = body.face_bodies();
    if face_index >= faces.len() {
        return Err(GeometryError::Invalid(format!(
            "imprint: no face #{face_index} (the body has {})",
            faces.len()
        )));
    }
    let mut tools: Vec<occt_topo::Shape> = Vec::with_capacity(segments.len());
    for seg in segments {
        let edge = thrivima_imprint_edge(seg)?;
        tools.push(edge.as_shape().clone());
    }
    let roots = body.thrivima_roots();
    let mut sp = occt_bop::SplitterApi::new();
    sp.set_arguments(roots);
    sp.set_tools(tools);
    sp.build();
    if !sp.is_done() {
        return Err(GeometryError::Invalid(
            "imprint: the projected curves do not cut the face".into(),
        ));
    }
    Ok(crate::occt_payload::body_from_thrivima(vec![
        sp.shape().clone(),
    ]))
}

fn thrivima_imprint_edge(
    seg: &crate::ProfileSegment,
) -> Result<occt_topo::Edge, GeometryError> {
    use crate::ProfileSegment;
    let pnt = |p: DVec3| occt_gp::Pnt::new(p.x, p.y, p.z);
    match seg {
        ProfileSegment::Line { p0, p1 } => {
            let length = (*p1 - *p0).length();
            if length <= 1e-9 {
                return Err(GeometryError::Invalid(
                    "imprint: a projected line is degenerate".into(),
                ));
            }
            let mk = occt_brepbuilder::MakeEdge::from_points(&pnt(*p0), &pnt(*p1))
                .map_err(|e| GeometryError::Failed(format!("imprint line edge: {e}")))?;
            mk.edge()
                .cloned()
                .map_err(|e| GeometryError::Failed(format!("imprint line edge: {e}")))
        }
        ProfileSegment::Arc {
            center,
            normal,
            x_dir,
            radius,
            t0,
            t1,
            ..
        } => {
            if !radius.is_finite() || *radius <= 0.0 || !t0.is_finite() || !t1.is_finite() {
                return Err(GeometryError::Invalid(
                    "imprint: an arc has a non-finite radius or angle".into(),
                ));
            }
            let n = normal.normalize_or_zero();
            let x = x_dir.normalize_or_zero();
            if n.length_squared() < 0.5 || x.length_squared() < 0.5 {
                return Err(GeometryError::Invalid(
                    "imprint: an arc has a degenerate frame".into(),
                ));
            }
            let axes = occt_gp::Ax2::new(
                pnt(*center),
                occt_gp::Dir::new(n.x, n.y, n.z)
                    .map_err(|e| GeometryError::Failed(format!("imprint arc axis: {e}")))?,
                occt_gp::Dir::new(x.x, x.y, x.z)
                    .map_err(|e| GeometryError::Failed(format!("imprint arc axis: {e}")))?,
            )
            .map_err(|e| GeometryError::Failed(format!("imprint arc axis: {e}")))?;
            let circ = occt_gp::Circ::new(axes, *radius)
                .map_err(|e| GeometryError::Failed(format!("imprint arc: {e}")))?;
            let hc = occt_brepbuilder::MakeEdge::circle(&circ);
            let mk = occt_brepbuilder::MakeEdge::curve_params(&hc, *t0, *t1)
                .map_err(|e| GeometryError::Failed(format!("imprint arc edge: {e}")))?;
            mk.edge()
                .cloned()
                .map_err(|e| GeometryError::Failed(format!("imprint arc edge: {e}")))
        }
        ProfileSegment::Spline { curve } => {
            let mut knots: Vec<f64> = Vec::new();
            let mut mults: Vec<i32> = Vec::new();
            for &k in &curve.knots {
                if let (Some(last), Some(mult)) = (knots.last_mut(), mults.last_mut()) {
                    if (*last - k).abs() <= 1e-12 {
                        *mult += 1;
                        continue;
                    }
                }
                knots.push(k);
                mults.push(1);
            }
            let weights = if curve.weights.is_empty() {
                vec![1.0; curve.control_points.len()]
            } else {
                curve.weights.clone()
            };
            let bc = occt_geom::BSplineCurve::new_rational(
                curve.control_points.iter().map(|&p| pnt(p)).collect(),
                weights,
                knots,
                mults,
                curve.degree as i32,
                curve.is_periodic,
                true,
            )
            .map_err(|e| GeometryError::Failed(format!("imprint spline: {e}")))?;
            use occt_geom::GeomCurve;
            let u0 = bc.first_parameter();
            let u1 = bc.last_parameter();
            let q0 = bc
                .value(u0)
                .map_err(|e| GeometryError::Failed(format!("imprint spline: {e}")))?;
            let q1 = bc
                .value(u1)
                .map_err(|e| GeometryError::Failed(format!("imprint spline: {e}")))?;
            let hc: occt_geom::HCurve = std::sync::Arc::new(occt_geom::Curve::BSpline(bc));
            let builder = occt_topo::Builder;
            let tol = 1.0e-7;
            let edge = builder.make_edge(Some(hc), tol);
            let v0 = builder.make_vertex(&q0, tol);
            let v1 = builder.make_vertex(&q1, tol);
            for (v, orient) in [
                (&v0, occt_topo::Orientation::Forward),
                (&v1, occt_topo::Orientation::Reversed),
            ] {
                let ov = v.clone().oriented(orient);
                builder
                    .add(edge.as_shape(), ov.as_shape())
                    .map_err(|e| GeometryError::Failed(format!("imprint spline edge: {e}")))?;
            }
            Ok(edge)
        }
    }
}

/// A split face must conserve the solid's volume and actually add a face.
fn validate_split_face(original: &Body, result: &Body) -> Result<(), GeometryError> {
    let before = original.volume();
    let after = result.volume();
    let scale = before.abs().max(1.0);
    if !before.is_finite() || !after.is_finite() {
        return Err(GeometryError::Failed(
            "split_face: non-finite volume after splitting".into(),
        ));
    }
    if (after - before).abs() > 1e-6 * scale {
        return Err(GeometryError::Failed(format!(
            "split_face: the split changed the volume ({before} -> {after})"
        )));
    }
    if result.face_bodies().len() <= original.face_bodies().len() {
        return Err(GeometryError::Invalid(
            "split_face: the plane does not split the selected faces".into(),
        ));
    }
    Ok(())
}

/// The split must produce material on both sides and conserve the volume:
/// a missed plane (the kernel lane can answer the whole body on both sides)
/// or a tangent touch is refused, never returned as a fake split.
fn validate_split_parts(
    original: &Body,
    negative: &Body,
    positive: &Body,
) -> Result<(), GeometryError> {
    if negative.nb_solids() == 0 || positive.nb_solids() == 0 {
        return Err(GeometryError::Invalid(
            "split_body: the plane does not cut the body into two sides".into(),
        ));
    }
    let whole = original.volume();
    let neg = negative.volume();
    let pos = positive.volume();
    let scale = whole.abs().max(1.0);
    if !whole.is_finite() || !neg.is_finite() || !pos.is_finite() {
        return Err(GeometryError::Failed(
            "split_body: non-finite volume after splitting".into(),
        ));
    }
    if neg <= 1e-9 * scale || pos <= 1e-9 * scale {
        return Err(GeometryError::Invalid(
            "split_body: the plane does not cut the body into two sides".into(),
        ));
    }
    if ((neg + pos) - whole).abs() > 1e-6 * scale {
        return Err(GeometryError::Invalid(format!(
            "split_body: the plane does not cut the body cleanly (parts {neg} + {pos} vs original {whole})"
        )));
    }
    Ok(())
}

/// An axis-aligned box built in the SAME backend as `body` (helper tools
/// must pair with the body they boolean against).
fn box_axes_like(
    body: &Body,
    origin: DVec3,
    x: DVec3,
    y: DVec3,
    w: f64,
    h: f64,
    d: f64,
) -> Result<Body, GeometryError> {
    let _ = body;
    Body::box_axes(origin, x, y, w, h, d)
}

/// The face body's outward normal and plane origin on either backend: the
/// world-placed surface value with the face orientation sign.
pub fn face_outward_plane(face: &Body) -> Option<(DVec3, DVec3)> {
    let sv = face.face_surface_value(0).ok().flatten()?;
    let crate::geom_value::SurfaceValue::Plane { origin, normal, .. } = sv else {
        return None;
    };
    let root = face.thrivima_roots().into_iter().next()?;
    let sign = if root.orientation() == occt_topo::Orientation::Reversed {
        -1.0
    } else {
        1.0
    };
    Some((normal.normalize_or_zero() * sign, origin))
}

/// The swept prism body of a face along `vec` (the move/replace slab).
fn face_prism(face: &Body, vec: DVec3) -> Result<Body, GeometryError> {
    let roots = face.thrivima_roots();
    let root = roots
        .first()
        .ok_or_else(|| GeometryError::Invalid("face prism: the face body is empty".into()))?;
    let v = occt_gp::Vec3::new(vec.x, vec.y, vec.z);
    let prism = occt_prim::prism::MakePrism::new(root, &v, false, false)
        .map_err(|e| GeometryError::Failed(format!("face prism: {e}")))?;
    Ok(crate::occt_payload::body_from_thrivima(vec![
        prism.shape.clone(),
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(name: &str, got: f64, want: f64, tol: f64) -> Result<(), String> {
        if (got - want).abs() <= tol {
            Ok(())
        } else {
            Err(format!("{name}: {got} vs {want}"))
        }
    }

    fn box_body() -> Body {
        Body::box_axes(DVec3::ZERO, DVec3::X, DVec3::Y, 10.0, 6.0, 8.0).expect("box")
    }

    /// A 10 x 10 planar sheet on z = 0 in the requested backend.
    fn sheet_rect_body(solidcore: bool) -> Body {
        if solidcore {
            let corners = [
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(10.0, 0.0, 0.0),
                DVec3::new(10.0, 10.0, 0.0),
                DVec3::new(0.0, 10.0, 0.0),
            ];
            let segments = [
                crate::ProfileSegment::Line { p0: corners[0], p1: corners[1] },
                crate::ProfileSegment::Line { p0: corners[1], p1: corners[2] },
                crate::ProfileSegment::Line { p0: corners[2], p1: corners[3] },
                crate::ProfileSegment::Line { p0: corners[3], p1: corners[0] },
            ];
            Body::solidcore_patch_profile(&segments).expect("solidcore sheet")
        } else {
            Body::planar_rect(DVec3::ZERO, DVec3::X, DVec3::Y, 0.0, 10.0, 0.0, 10.0)
                .expect("OCCT sheet")
        }
    }

    /// The index of the top (+Z, maximal plane-origin Z) face in pool order.
    fn top_face_index(body: &Body) -> usize {
        let faces = body.face_bodies();
        let mut best: Option<(usize, f64)> = None;
        for (i, f) in faces.iter().enumerate() {
            if let Some((n, origin)) = face_outward_plane(f) {
                if n.z > 0.9 && best.map(|(_, z)| origin.z > z).unwrap_or(true) {
                    best = Some((i, origin.z));
                }
            }
        }
        best.expect("the box has a top face").0
    }

    #[test]
    fn moving_the_top_face_outward_grows_the_box() {
        let body = box_body();
        let idx = top_face_index(&body);
        let moved = move_planar_face(&body, idx, 2.0).expect("outward move");
        close("volume", moved.volume(), 600.0, 1e-6).expect("volume");
        let [mn, mx] = moved.bounding_box().expect("bbox");
        close("z max", mx.z, 10.0, 1e-6).expect("zmax");
        close("x max", mx.x, 10.0, 1e-6).expect("xmax");
        close("y max", mx.y, 6.0, 1e-6).expect("ymax");
        close("z min", mn.z, 0.0, 1e-6).expect("zmin");
    }

    #[test]
    fn moving_the_top_face_inward_shrinks_the_box() {
        let body = box_body();
        let idx = top_face_index(&body);
        let moved = move_planar_face(&body, idx, -2.0).expect("inward move");
        close("volume", moved.volume(), 360.0, 1e-6).expect("volume");
        let [_, mx] = moved.bounding_box().expect("bbox");
        close("z max", mx.z, 6.0, 1e-6).expect("zmax");
    }

    /// The index of the bottom (−Z, minimal plane-origin Z) face.
    fn bottom_face_index(body: &Body) -> usize {
        let faces = body.face_bodies();
        let mut best: Option<(usize, f64)> = None;
        for (i, f) in faces.iter().enumerate() {
            if let Some((n, origin)) = face_outward_plane(f) {
                if n.z < -0.9 && best.map(|(_, z)| origin.z < z).unwrap_or(true) {
                    best = Some((i, origin.z));
                }
            }
        }
        best.expect("the box has a bottom face").0
    }

    #[test]
    fn moving_the_top_and_bottom_apart_grows_the_box_both_ways() {
        let body = box_body();
        let top = top_face_index(&body);
        let bottom = bottom_face_index(&body);
        let moved = move_planar_faces(&body, &[(top, 2.0), (bottom, 2.0)]).expect("two moves");
        close("volume", moved.volume(), 720.0, 1e-6).expect("volume");
        let [mn, mx] = moved.bounding_box().expect("bbox");
        close("z min", mn.z, -2.0, 1e-6).expect("zmin");
        close("z max", mx.z, 10.0, 1e-6).expect("zmax");
    }

    #[test]
    fn an_empty_move_selection_is_a_structured_refusal() {
        let body = box_body();
        let err = move_planar_faces(&body, &[]).expect_err("empty selection");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[test]
    fn a_bad_face_index_and_a_non_planar_face_are_structured_refusals() {
        let body = box_body();
        let err = move_planar_face(&body, 999, 1.0).expect_err("out of range");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        // A cylinder's lateral face is not a plane.
        let cyl = Body::cylinder(
            DVec3::ZERO,
            DVec3::Z,
            DVec3::X,
            2.0,
            5.0,
        )
        .expect("cylinder");
        let non_planar = cyl
            .face_bodies()
            .iter()
            .position(|f| face_outward_plane(f).is_none())
            .expect("a non-planar face");
        let err = move_planar_face(&cyl, non_planar, 1.0).expect_err("non-planar");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    fn solidcore_box_body() -> Body {
        Body::solidcore_box(10.0, 6.0, 8.0).expect("solidcore box")
    }

    fn solidcore_face_by_normal(body: &Body, pred: impl Fn(DVec3) -> bool) -> usize {
        (0..body.face_count())
            .find(|&i| {
                body.solidcore_face_plane(i)
                    .is_some_and(|(_, n)| pred(n))
            })
            .expect("the solidcore box has the face")
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn solidcore_move_planar_face_grows_and_shrinks_the_box() {
        let body = solidcore_box_body();
        let top = solidcore_face_by_normal(&body, |n| n.z > 0.9);
        let grown = move_planar_face(&body, top, 2.0).expect("outward move");
        close("outward volume", grown.volume(), 600.0, 1e-6).expect("volume");
        let [_, mx] = grown.bounding_box().expect("bbox");
        close("outward z max", mx.z, 10.0, 1e-6).expect("zmax");
        let shrunk = move_planar_face(&body, top, -2.0).expect("inward move");
        close("inward volume", shrunk.volume(), 360.0, 1e-6).expect("volume");
        let [_, mx] = shrunk.bounding_box().expect("bbox");
        close("inward z max", mx.z, 6.0, 1e-6).expect("zmax");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn solidcore_move_planar_faces_moves_a_pair_both_ways() {
        let body = solidcore_box_body();
        let top = solidcore_face_by_normal(&body, |n| n.z > 0.9);
        let bottom = solidcore_face_by_normal(&body, |n| n.z < -0.9);
        let moved =
            move_planar_faces(&body, &[(top, 2.0), (bottom, 2.0)]).expect("two moves");
        close("volume", moved.volume(), 720.0, 1e-6).expect("volume");
        let [mn, mx] = moved.bounding_box().expect("bbox");
        close("z min", mn.z, -2.0, 1e-6).expect("zmin");
        close("z max", mx.z, 10.0, 1e-6).expect("zmax");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn solidcore_move_face_refusals_are_structured() {
        let body = solidcore_box_body();
        let err = move_planar_face(&body, 999, 1.0).expect_err("out of range");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let err = move_planar_face(&body, 0, 0.0).expect_err("zero delta");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("cylinder");
        let non_planar = (0..cyl.face_count())
            .find(|&i| cyl.solidcore_face_plane(i).is_none())
            .expect("a non-planar face");
        let err = move_planar_face(&cyl, non_planar, 1.0).expect_err("non-planar");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn split_body_by_plane_splits_a_box_on_both_backends() {
        let bodies = [box_body(), solidcore_box_body()];
        for body in bodies {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let parts = split_body_by_plane(&body, DVec3::new(4.0, 0.0, 0.0), DVec3::X)
                .unwrap_or_else(|e| panic!("{backend}: split failed: {e}"));
            close(
                &format!("{backend} negative volume"),
                parts.negative.volume(),
                192.0,
                1e-6,
            )
            .unwrap();
            close(
                &format!("{backend} positive volume"),
                parts.positive.volume(),
                288.0,
                1e-6,
            )
            .unwrap();
            let [_, neg_max] = parts.negative.bounding_box().expect("negative bbox");
            let [pos_min, _] = parts.positive.bounding_box().expect("positive bbox");
            close(&format!("{backend} negative x max"), neg_max.x, 4.0, 1e-6).unwrap();
            close(&format!("{backend} positive x min"), pos_min.x, 4.0, 1e-6).unwrap();
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn split_body_by_plane_refuses_bad_planes_and_misses_on_both_backends() {
        let bodies = [box_body(), solidcore_box_body()];
        for body in bodies {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let err = split_body_by_plane(&body, DVec3::ZERO, DVec3::ZERO)
                .expect_err("zero normal");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = split_body_by_plane(&body, DVec3::new(20.0, 0.0, 0.0), DVec3::X)
                .expect_err("missed plane");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
        let face = Body::planar_rect(
            DVec3::ZERO,
            DVec3::X,
            DVec3::Y,
            0.0,
            10.0,
            0.0,
            10.0,
        )
        .expect("face");
        let err = split_body_by_plane(&face, DVec3::new(5.0, 0.0, 0.0), DVec3::X)
            .expect_err("face is not a solid");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn split_face_by_plane_splits_the_top_face_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let before_faces = body.face_bodies().len();
            let out = split_face_by_plane(&body, &[top], DVec3::new(4.0, 0.0, 0.0), DVec3::X)
                .unwrap_or_else(|e| panic!("{backend}: split face failed: {e}"));
            close(
                &format!("{backend} volume"),
                out.volume(),
                480.0,
                1e-6,
            )
            .unwrap();
            assert_eq!(
                out.face_bodies().len(),
                before_faces + 1,
                "{backend}: the top face becomes two faces"
            );
        }
    }

    #[test]
    fn split_face_by_plane_handles_a_root_location_chain() {
        let body = box_body();
        let top = top_face_index(&body);
        let out = split_face_by_plane(&body, &[top], DVec3::new(4.0, 0.0, 0.0), DVec3::X)
            .expect("split with an identity root location chain");
        close("volume", out.volume(), 480.0, 1e-6).unwrap();
        assert_eq!(out.face_bodies().len(), 7);
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn split_face_by_plane_refuses_a_missed_plane_or_empty_selection() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let err = split_face_by_plane(&body, &[], DVec3::ZERO, DVec3::X)
                .expect_err("empty selection");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = split_face_by_plane(
                &body,
                &[top],
                DVec3::new(20.0, 0.0, 0.0),
                DVec3::X,
            )
            .expect_err("missed plane");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn transform_face_translates_and_rotates_on_both_backends() {
        let sc = solidcore_box_body();
        let sc_top = solidcore_face_by_normal(&sc, |n| n.z > 0.9);
        let moved = transform_face(
            &sc,
            sc_top,
            DVec3::new(0.0, 0.0, 2.0),
            DVec3::ZERO,
            DVec3::Z,
            0.0,
        )
        .expect("solidcore translate");
        close("solidcore translate volume", moved.volume(), 600.0, 1e-6).expect("volume");
        let [_, mx] = moved.bounding_box().expect("bbox");
        close("solidcore translate z max", mx.z, 10.0, 1e-6).expect("zmax");
        // An in-plane translation leaves the planar support unchanged.
        let noop = transform_face(
            &sc,
            sc_top,
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::ZERO,
            DVec3::Z,
            0.0,
        )
        .expect("solidcore in-plane no-op");
        close("solidcore in-plane volume", noop.volume(), 480.0, 1e-6).expect("volume");
        // Rotating the top face 10 deg about the +X axis through (0, 0, 8):
        // the plane becomes z = 8 + y tan(10 deg); the y = 0..6 sweep
        // integrates to 480 + 180 tan(10 deg).
        let rotated = transform_face(
            &sc,
            sc_top,
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 8.0),
            DVec3::X,
            10.0_f64.to_radians(),
        )
        .expect("solidcore rotation");
        let expected = 480.0 + 180.0 * 10.0_f64.to_radians().tan();
        close("solidcore rotated volume", rotated.volume(), expected, 1e-4)
            .expect("rotated volume");

        // OCCT translation-only planar form matches the normal component.
        let oc = box_body();
        let oc_top = top_face_index(&oc);
        let oc_moved = transform_face(
            &oc,
            oc_top,
            DVec3::new(0.0, 0.0, 2.0),
            DVec3::ZERO,
            DVec3::Z,
            0.0,
        )
        .expect("OCCT translate");
        close("OCCT translate volume", oc_moved.volume(), 600.0, 1e-6).expect("volume");
        let oc_noop = transform_face(
            &oc,
            oc_top,
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::ZERO,
            DVec3::Z,
            0.0,
        )
        .expect("OCCT in-plane no-op");
        close("OCCT in-plane volume", oc_noop.volume(), 480.0, 1e-6).expect("volume");
        let oc_rotated = transform_face(
            &oc,
            oc_top,
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 8.0),
            DVec3::X,
            10.0_f64.to_radians(),
        )
        .expect("OCCT rotation");
        close("OCCT rotated volume", oc_rotated.volume(), expected, 1e-4)
            .expect("rotated volume");
        let [_, mx] = oc_rotated.bounding_box().expect("bbox");
        close(
            "OCCT rotated z max",
            mx.z,
            8.0 + 6.0 * 10.0_f64.to_radians().tan(),
            1e-4,
        )
        .expect("rotated zmax");
        // Rotation about the face normal leaves the support plane invariant.
        let oc_spin = transform_face(
            &oc,
            oc_top,
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 8.0),
            DVec3::Z,
            0.3,
        )
        .expect("OCCT support-invariant rotation");
        close("OCCT spin volume", oc_spin.volume(), 480.0, 1e-6).expect("volume");
        let err = transform_face(
            &oc,
            oc_top,
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 8.0),
            DVec3::X,
            std::f64::consts::FRAC_PI_2,
        )
        .expect_err("OCCT edge-on rotation refused");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let err = transform_face(
            &oc,
            oc_top,
            DVec3::ZERO,
            DVec3::ZERO,
            DVec3::Z,
            0.0,
        )
        .expect_err("no motion");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn replace_face_with_plane_moves_a_parallel_plane_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            // A plane normal supplied pointing the opposite way still names
            // the same plane; the face moves outward to z = 10.
            let grown = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 10.0),
                -DVec3::Z,
            )
            .unwrap_or_else(|e| panic!("{backend}: outward replace failed: {e}"));
            close(&format!("{backend} outward volume"), grown.volume(), 600.0, 1e-6)
                .unwrap();
            let [_, mx] = grown.bounding_box().expect("bbox");
            close(&format!("{backend} outward z max"), mx.z, 10.0, 1e-6).unwrap();
            let shrunk = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 6.0),
                DVec3::Z,
            )
            .unwrap_or_else(|e| panic!("{backend}: inward replace failed: {e}"));
            close(&format!("{backend} inward volume"), shrunk.volume(), 360.0, 1e-6)
                .unwrap();
            let [_, mx] = shrunk.bounding_box().expect("bbox");
            close(&format!("{backend} inward z max"), mx.z, 6.0, 1e-6).unwrap();
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn replace_face_with_plane_tilts_the_top_face_on_both_backends() {
        let theta = 10.0_f64.to_radians();
        let normal = DVec3::new(0.0, -theta.sin(), theta.cos());
        let expected = 480.0 + 180.0 * theta.tan();
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let out = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 8.0),
                normal,
            )
            .unwrap_or_else(|e| panic!("{backend}: tilted replace failed: {e}"));
            close(
                &format!("{backend} tilted volume"),
                out.volume(),
                expected,
                1e-4,
            )
            .unwrap();
            let [_, mx] = out.bounding_box().expect("bbox");
            close(
                &format!("{backend} tilted z max"),
                mx.z,
                8.0 + 6.0 * theta.tan(),
                1e-4,
            )
            .unwrap();
            // A tilted plane wholly below the old top (no material added):
            // z = 6 + y tan(theta); volume 10 * integral_0^6 (6 + y tan).
            let cut = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 6.0),
                normal,
            )
            .unwrap_or_else(|e| panic!("{backend}: tilted cut failed: {e}"));
            close(
                &format!("{backend} tilted cut volume"),
                cut.volume(),
                360.0 + 180.0 * theta.tan(),
                1e-4,
            )
            .unwrap();
            let [_, mx] = cut.bounding_box().expect("bbox");
            close(
                &format!("{backend} tilted cut z max"),
                mx.z,
                6.0 + 6.0 * theta.tan(),
                1e-4,
            )
            .unwrap();
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn replace_face_with_plane_refuses_bad_planes_and_bad_faces() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let err = replace_face_with_plane(&body, top, DVec3::ZERO, DVec3::ZERO)
                .expect_err("zero normal");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = replace_face_with_plane(&body, 999, DVec3::ZERO, DVec3::Z)
                .expect_err("bad face index");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 8.0),
                DVec3::Z,
            )
            .expect_err("unchanged plane");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = replace_face_with_plane(
                &body,
                top,
                DVec3::new(0.0, 0.0, 8.0),
                DVec3::X,
            )
            .expect_err("edge-on plane");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let cyl = if body.is_solidcore() {
                Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("solidcore cylinder")
            } else {
                Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 2.0, 5.0)
                    .expect("OCCT cylinder")
            };
            let non_planar = if cyl.is_solidcore() {
                (0..cyl.face_count())
                    .find(|&i| cyl.solidcore_face_plane(i).is_none())
                    .expect("a non-planar face")
            } else {
                cyl.face_bodies()
                    .iter()
                    .position(|f| face_outward_plane(f).is_none())
                    .expect("a non-planar face")
            };
            let err = replace_face_with_plane(&cyl, non_planar, DVec3::ZERO, DVec3::Z)
                .expect_err("non-planar face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn bounding_solid_wraps_the_tight_box_on_both_backends() {
        let origin = DVec3::new(2.0, -1.0, 3.0);
        let size = DVec3::new(4.0, 5.0, 6.0);
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let body = if solidcore {
                Body::solidcore_box_at(origin, size.x, size.y, size.z).expect("solidcore box")
            } else {
                Body::box_axes(origin, DVec3::X, DVec3::Y, size.x, size.y, size.z)
                    .expect("OCCT box")
            };
            let tight = bounding_solid(&body, 0.0)
                .unwrap_or_else(|e| panic!("{backend}: tight bounding failed: {e}"));
            close(
                &format!("{backend} tight volume"),
                tight.volume(),
                120.0,
                1e-4,
            )
            .unwrap();
            let [mn, mx] = tight.bounding_box().expect("bbox");
            assert!(
                mn.distance(origin) < 2e-6 && mx.distance(origin + size) < 2e-6,
                "{backend}: tight bbox {mn:?}..{mx:?}"
            );
            let padded = bounding_solid(&body, 0.5)
                .unwrap_or_else(|e| panic!("{backend}: padded bounding failed: {e}"));
            close(
                &format!("{backend} padded volume"),
                padded.volume(),
                210.0,
                1e-4,
            )
            .unwrap();
            let [mn, mx] = padded.bounding_box().expect("bbox");
            assert!(
                mn.distance(origin - DVec3::splat(0.5)) < 2e-6
                    && mx.distance(origin + size + DVec3::splat(0.5)) < 2e-6,
                "{backend}: padded bbox {mn:?}..{mx:?}"
            );
        }
    }

    #[test]
    fn bounding_solid_refuses_bad_margins_and_zero_extent_at_zero_margin() {
        let body = box_body();
        for bad in [-0.1, f64::NAN, f64::INFINITY] {
            let err = bounding_solid(&body, bad).expect_err("bad margin");
            assert!(matches!(err, GeometryError::Invalid(_)), "margin {bad}: {err:?}");
        }
        let sheet = Body::planar_rect(
            DVec3::ZERO,
            DVec3::X,
            DVec3::Y,
            0.0,
            10.0,
            0.0,
            10.0,
        )
        .expect("sheet");
        let err = bounding_solid(&sheet, 0.0).expect_err("zero-extent sheet");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let padded = bounding_solid(&sheet, 0.5).expect("padded sheet");
        close("padded sheet volume", padded.volume(), 121.0, 1e-4).unwrap();
        let [mn, mx] = padded.bounding_box().expect("bbox");
        assert!(
            mn.distance(DVec3::new(-0.5, -0.5, -0.5)) < 2e-6
                && mx.distance(DVec3::new(10.5, 10.5, 0.5)) < 2e-6,
            "padded sheet bbox {mn:?}..{mx:?}"
        );
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn dome_face_raises_the_box_and_cylinder_tops_on_both_backends() {
        for (body, backend) in [(box_body(), "occt"), (solidcore_box_body(), "solidcore")] {
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let domed = dome_face(&body, top, 2.0, DomeShape::Elliptical)
                .unwrap_or_else(|e| panic!("{backend}: elliptical dome on the box top: {e}"));
            // 10 x 6 x 8 box plus (2/3) * 60 * 2 = 80.
            close(&format!("{backend} box dome volume"), domed.volume(), 560.0, 1e-5)
                .unwrap();
            let [_, mx] = domed.bounding_box().expect("bbox");
            close(&format!("{backend} box dome apex z"), mx.z, 10.0, 1e-5).unwrap();
            assert_eq!(domed.nb_solids(), 1, "{backend}: the dome stays one closed solid");
        }

        for (cyl, backend) in [
            (
                Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 2.0, 5.0).expect("cylinder"),
                "occt",
            ),
            (
                Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("cylinder"),
                "solidcore",
            ),
        ] {
            let cyl_top = if cyl.is_solidcore() {
                solidcore_face_by_normal(&cyl, |n| n.z > 0.9)
            } else {
                let faces = cyl.face_bodies();
                faces
                    .iter()
                    .position(|f| {
                        face_outward_plane(f).is_some_and(|(n, _)| n.z > 0.9)
                    })
                    .expect("cylinder top cap")
            };
            let spherical = dome_face(&cyl, cyl_top, 1.0, DomeShape::Spherical)
                .unwrap_or_else(|e| panic!("{backend}: spherical dome on the cylinder top: {e}"));
            let cap_volume = std::f64::consts::PI * (13.0 / 6.0);
            let want = 20.0 * std::f64::consts::PI + cap_volume;
            close(&format!("{backend} spherical dome volume"), spherical.volume(), want, 1e-4)
                .unwrap();
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn dome_face_refuses_bad_heights_bad_faces_and_non_planar_faces() {
        for (body, backend) in [(box_body(), "occt"), (solidcore_box_body(), "solidcore")] {
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
                let err = dome_face(&body, top, bad, DomeShape::Elliptical)
                    .expect_err("bad height");
                assert!(
                    matches!(err, GeometryError::Invalid(_)),
                    "{backend} height {bad}: {err:?}"
                );
            }
            let err = dome_face(&body, 999, 1.0, DomeShape::Elliptical)
                .expect_err("bad face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = dome_face(&body, top, 1.0, DomeShape::Spherical)
                .expect_err("spherical on a rectangle");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
        for (cyl, backend) in [
            (
                Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 2.0, 5.0).expect("cylinder"),
                "occt",
            ),
            (
                Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("cylinder"),
                "solidcore",
            ),
        ] {
            let side = if cyl.is_solidcore() {
                (0..cyl.face_count())
                    .find(|&i| cyl.solidcore_face_plane(i).is_none())
                    .expect("a curved face")
            } else {
                cyl.face_bodies()
                    .iter()
                    .position(|f| face_outward_plane(f).is_none())
                    .expect("a curved face")
            };
            let err = dome_face(&cyl, side, 1.0, DomeShape::Elliptical)
                .expect_err("curved face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn chamfer_vertex_cuts_a_box_corner_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let vertex_bodies = body.vertex_bodies();
            let corner = vertex_bodies
                .iter()
                .position(|v| {
                    v.bounding_box()
                        .is_some_and(|[lo, hi]| ((lo + hi) * 0.5).distance(DVec3::ZERO) < 1e-6)
                })
                .unwrap_or_else(|| panic!("{backend}: the box has the origin corner"));
            let cut = chamfer_vertex(&body, corner, 1.0)
                .unwrap_or_else(|e| panic!("{backend}: chamfer failed: {e}"));
            let want = 480.0 - 1.0 / 6.0;
            close(&format!("{backend} chamfer volume"), cut.volume(), want, 1e-6).unwrap();
            assert_eq!(cut.nb_solids(), 1, "{backend}: one solid");
            assert_eq!(
                cut.face_bodies().len(),
                7,
                "{backend}: the cut adds the triangular chamfer face"
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn chamfer_vertex_refuses_bad_distances_and_bad_vertices() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let vertex_bodies = body.vertex_bodies();
            let corner = vertex_bodies
                .iter()
                .position(|v| {
                    v.bounding_box()
                        .is_some_and(|[lo, hi]| ((lo + hi) * 0.5).distance(DVec3::ZERO) < 1e-6)
                })
                .expect("origin corner");
            for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
                let err = chamfer_vertex(&body, corner, bad)
                    .expect_err("bad distance must refuse");
                assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            }
            let err = chamfer_vertex(&body, 999, 1.0).expect_err("bad vertex index");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = chamfer_vertex(&body, corner, 11.0).expect_err("too long");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_creates_the_midplane_sheet_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let bottom = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z < -0.9)
            } else {
                bottom_face_index(&body)
            };
            for (a, b, what) in [(top, bottom, "top->bottom"), (bottom, top, "bottom->top")] {
                let sheet = mid_surface_between_faces(&body, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: mid-surface failed: {e}"));
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    60.0,
                    1e-6,
                )
                .unwrap();
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                assert!(
                    mn.distance(DVec3::new(0.0, 0.0, 4.0)) < 1e-6
                        && mx.distance(DVec3::new(10.0, 6.0, 4.0)) < 1e-6,
                    "{backend}/{what}: mid bbox {mn:?}..{mx:?}"
                );
                assert_eq!(sheet.nb_solids(), 0, "{backend}/{what}: sheet body");
            }
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_refuses_bad_pairs() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let side = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.x > 0.9)
            } else {
                body.face_bodies()
                    .iter()
                    .enumerate()
                    .find_map(|(i, f)| {
                        face_outward_plane(f)
                            .filter(|(n, _)| n.x > 0.9)
                            .map(|_| i)
                    })
                    .expect("the OCCT box has a +X face")
            };
            let err = mid_surface_between_faces(&body, top, top)
                .expect_err("same face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = mid_surface_between_faces(&body, top, side)
                .expect_err("non-parallel faces");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = mid_surface_between_faces(&body, 999, top)
                .expect_err("bad face index");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
        let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("cylinder");
        let curved = (0..cyl.face_count())
            .find(|&i| cyl.solidcore_face_plane(i).is_none())
            .expect("a curved face");
        let cap = (0..cyl.face_count())
            .find(|&i| cyl.solidcore_face_plane(i).is_some_and(|(_, n)| n.z > 0.9))
            .expect("a cap");
        let err = mid_surface_between_faces(&cyl, curved, cap)
            .expect_err("curved face");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn align_body_places_the_box_bbox_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let cases = [
                (0, AlignAnchor::Min, 5.0, [5.0, 0.0, 0.0], [15.0, 6.0, 8.0]),
                (1, AlignAnchor::Center, 0.0, [0.0, -3.0, 0.0], [10.0, 3.0, 8.0]),
                (2, AlignAnchor::Max, 10.0, [0.0, 0.0, 2.0], [10.0, 6.0, 10.0]),
            ];
            for (axis, anchor, target, lo, hi) in cases {
                let moved = align_body(&body, axis, anchor, target)
                    .unwrap_or_else(|e| panic!("{backend}: align failed: {e}"));
                close(
                    &format!("{backend} align volume"),
                    moved.volume(),
                    480.0,
                    1e-9,
                )
                .unwrap();
                let [mn, mx] = moved.bounding_box().expect("bbox");
                assert!(
                    mn.distance(DVec3::from_array(lo)) < 1e-6
                        && mx.distance(DVec3::from_array(hi)) < 1e-6,
                    "{backend}/axis {axis}/{anchor:?}: bbox {mn:?}..{mx:?}"
                );
                let [orig_lo, orig_hi] = body.bounding_box().expect("bbox");
                assert!(
                    orig_lo.distance(DVec3::ZERO) < 1e-6
                        && orig_hi.distance(DVec3::new(10.0, 6.0, 8.0)) < 1e-6,
                    "{backend}: input body untouched"
                );
            }
        }
    }

    #[test]
    fn align_body_refuses_bad_axes_and_non_finite_targets() {
        let body = box_body();
        let err = align_body(&body, 3, AlignAnchor::Min, 0.0).expect_err("bad axis");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = align_body(&body, 0, AlignAnchor::Center, bad)
                .expect_err("bad target");
            assert!(matches!(err, GeometryError::Invalid(_)), "target {bad}: {err:?}");
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn trim_sheet_by_plane_keeps_either_side_on_both_backends() {
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let sheet = sheet_rect_body(solidcore);
            close(
                &format!("{backend} source area"),
                sheet.area(),
                100.0,
                1e-6,
            )
            .unwrap();
            for (keep_positive, want_area, want_lo, want_hi) in [
                (true, 60.0, DVec3::new(4.0, 0.0, 0.0), DVec3::new(10.0, 10.0, 0.0)),
                (false, 40.0, DVec3::new(0.0, 0.0, 0.0), DVec3::new(4.0, 10.0, 0.0)),
            ] {
                let trimmed =
                    trim_sheet_by_plane(&sheet, DVec3::new(4.0, 0.0, 0.0), DVec3::X, keep_positive)
                        .unwrap_or_else(|e| {
                            panic!("{backend}/keep_positive={keep_positive}: trim failed: {e}")
                        });
                close(
                    &format!("{backend}/keep_positive={keep_positive} area"),
                    trimmed.area(),
                    want_area,
                    1e-6,
                )
                .unwrap();
                let [mn, mx] = trimmed.bounding_box().expect("bbox");
                assert!(
                    mn.distance(want_lo) < 1e-6 && mx.distance(want_hi) < 1e-6,
                    "{backend}/keep_positive={keep_positive}: bbox {mn:?}..{mx:?}"
                );
                assert_eq!(
                    trimmed.nb_solids(),
                    0,
                    "{backend}: the trimmed result stays a sheet"
                );
                close(
                    &format!("{backend} input area unchanged"),
                    sheet.area(),
                    100.0,
                    1e-9,
                )
                .unwrap();
            }
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn trim_sheet_by_plane_refuses_bad_inputs_and_misses_on_both_backends() {
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let sheet = sheet_rect_body(solidcore);
            let solid = if solidcore { solidcore_box_body() } else { box_body() };
            let err = trim_sheet_by_plane(&solid, DVec3::ZERO, DVec3::X, true)
                .expect_err("a solid is not a sheet");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = trim_sheet_by_plane(&sheet, DVec3::ZERO, DVec3::ZERO, true)
                .expect_err("zero normal");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = trim_sheet_by_plane(&sheet, DVec3::new(f64::NAN, 0.0, 0.0), DVec3::X, true)
                .expect_err("non-finite origin");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            for keep_positive in [true, false] {
                let err = trim_sheet_by_plane(
                    &sheet,
                    DVec3::new(20.0, 0.0, 0.0),
                    DVec3::X,
                    keep_positive,
                )
                .expect_err("missed plane");
                assert!(
                    matches!(err, GeometryError::Invalid(_)),
                    "{backend}/keep_positive={keep_positive} missed plane: {err:?}"
                );
                let err = trim_sheet_by_plane(&sheet, DVec3::new(0.0, 0.0, 1.0), DVec3::Z, keep_positive)
                    .expect_err("parallel plane");
                assert!(
                    matches!(err, GeometryError::Invalid(_)),
                    "{backend}/keep_positive={keep_positive} parallel plane: {err:?}"
                );
            }
        }
    }

    fn square_imprint_segments(z: f64) -> Vec<crate::ProfileSegment> {
        let corners = [
            DVec3::new(2.0, 1.0, z),
            DVec3::new(8.0, 1.0, z),
            DVec3::new(8.0, 5.0, z),
            DVec3::new(2.0, 5.0, z),
        ];
        (0..4)
            .map(|i| crate::ProfileSegment::Line {
                p0: corners[i],
                p1: corners[(i + 1) % 4],
            })
            .collect()
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn imprint_segments_on_face_splits_the_box_top_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let faces_before = body.face_count();
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let segments = square_imprint_segments(12.0);
            let out = imprint_segments_on_face(&body, top, &segments, 1e-6)
                .unwrap_or_else(|e| panic!("{backend}: imprint failed: {e}"));
            close(
                &format!("{backend} imprint volume"),
                out.volume(),
                480.0,
                1e-6,
            )
            .unwrap();
            assert_eq!(out.nb_solids(), 1, "{backend}: one solid");
            assert_eq!(
                out.face_count(),
                faces_before + 1,
                "{backend}: closed loop adds one face (inner + holed outer)"
            );
            let [mn, mx] = out.bounding_box().expect("bbox");
            assert!(
                mn.distance(DVec3::ZERO) < 1e-6
                    && mx.distance(DVec3::new(10.0, 6.0, 8.0)) < 1e-6,
                "{backend}: bbox {mn:?}..{mx:?}"
            );
            assert_eq!(
                body.face_count(),
                faces_before,
                "{backend}: input body stays untouched"
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn imprint_segments_on_face_refuses_bad_faces_curves_and_misses_on_both_backends() {
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let err = imprint_segments_on_face(&body, 999, &square_imprint_segments(12.0), 1e-6)
                .expect_err("bad face index");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = imprint_segments_on_face(&body, top, &[], 1e-6)
                .expect_err("empty curves");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let err = imprint_segments_on_face(&body, top, &square_imprint_segments(12.0), 0.0)
                .expect_err("bad tolerance");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
            let off = vec![crate::ProfileSegment::Line {
                p0: DVec3::new(20.0, 20.0, 12.0),
                p1: DVec3::new(30.0, 25.0, 12.0),
            }];
            assert!(
                imprint_segments_on_face(&body, top, &off, 1e-6).is_err(),
                "{backend}: off-face curve must refuse"
            );
        }
        let cyl = Body::solidcore_cylinder(DVec3::ZERO, 2.0, 5.0).expect("cylinder");
        let side = (0..cyl.face_count())
            .find(|&i| cyl.solidcore_face_plane(i).is_none())
            .expect("a curved face");
        let err = imprint_segments_on_face(&cyl, side, &square_imprint_segments(12.0), 1e-6)
            .expect_err("non-planar face");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        let arc = crate::ProfileSegment::Arc {
            p0: DVec3::new(1.0, 0.0, 12.0),
            p1: DVec3::new(0.0, 1.0, 12.0),
            center: DVec3::new(0.0, 0.0, 12.0),
            normal: DVec3::X,
            x_dir: DVec3::Y,
            y_dir: DVec3::Z,
            radius: 1.0,
            t0: 0.0,
            t1: std::f64::consts::FRAC_PI_2,
        };
        let err = imprint_segments_on_face(&box_body(), top_face_index(&box_body()), &[arc], 1e-6)
            .expect_err("arc plane not parallel to face");
        assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn imprint_circle_on_face_splits_the_box_top_on_both_backends() {
        let tau = std::f64::consts::TAU;
        for body in [box_body(), solidcore_box_body()] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let faces_before = body.face_count();
            let top = if body.is_solidcore() {
                solidcore_face_by_normal(&body, |n| n.z > 0.9)
            } else {
                top_face_index(&body)
            };
            let center = DVec3::new(5.0, 3.0, 12.0);
            let circle = crate::ProfileSegment::Arc {
                p0: center + DVec3::X * 1.5,
                p1: center + DVec3::X * 1.5,
                center,
                normal: DVec3::Z,
                x_dir: DVec3::X,
                y_dir: DVec3::Y,
                radius: 1.5,
                t0: 0.0,
                t1: tau,
            };
            let out = imprint_segments_on_face(&body, top, &[circle], 1e-6)
                .unwrap_or_else(|e| panic!("{backend}: circle imprint failed: {e}"));
            close(
                &format!("{backend} circle imprint volume"),
                out.volume(),
                480.0,
                1e-6,
            )
            .unwrap();
            assert_eq!(
                out.face_count(),
                faces_before + 1,
                "{backend}: circle adds one face"
            );
        }
    }

    fn tube_body(solidcore: bool) -> Body {
        let outer = if solidcore {
            Body::solidcore_cylinder(DVec3::ZERO, 10.0, 20.0).expect("outer cylinder")
        } else {
            Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 10.0, 20.0).expect("outer cylinder")
        };
        let inner = if solidcore {
            Body::solidcore_cylinder(DVec3::new(0.0, 0.0, -5.0), 8.0, 30.0)
                .expect("inner cylinder")
        } else {
            Body::cylinder(
                DVec3::new(0.0, 0.0, -5.0),
                DVec3::Z,
                DVec3::X,
                8.0,
                30.0,
            )
            .expect("inner cylinder")
        };
        outer.boolean(&inner, BoolOp::Cut).expect("tube cut")
    }

    fn cylinder_face_by_radius(body: &Body, radius: f64) -> usize {
        let faces = body.face_bodies();
        (0..faces.len())
            .find(|&i| {
                let info = if body.is_solidcore() {
                    solidcore_cylinder_info(body, i)
                } else {
                    occt_cylinder_info(&faces[i])
                };
                info.is_some_and(|c| (c.radius - radius).abs() < 1e-6)
            })
            .unwrap_or_else(|| {
                panic!(
                    "{}: no cylindrical face with radius {radius}",
                    if body.is_solidcore() { "solidcore" } else { "occt" }
                )
            })
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_tube_mid_sheet_on_both_backends() {
        let tau = std::f64::consts::TAU;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let tube = tube_body(solidcore);
            close(
                &format!("{backend} tube volume"),
                tube.volume(),
                std::f64::consts::PI * (100.0 - 64.0) * 20.0,
                1e-3,
            )
            .unwrap();
            let outer = cylinder_face_by_radius(&tube, 10.0);
            let inner = cylinder_face_by_radius(&tube, 8.0);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&tube, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: mid-surface failed: {e}"));
                assert_eq!(sheet.nb_solids(), 0, "{backend}/{what}: sheet body");
                let want_area = tau * 9.0 * 20.0;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                assert!(
                    (mn.z - 0.0).abs() < 1e-4 && (mx.z - 20.0).abs() < 1e-4,
                    "{backend}/{what}: mid-sheet z {:.4}..{:.4}",
                    mn.z,
                    mx.z
                );
                assert!(
                    (mn.x + 9.0).abs() < 1e-3
                        && (mx.x - 9.0).abs() < 1e-3
                        && (mn.y + 9.0).abs() < 1e-3
                        && (mx.y - 9.0).abs() < 1e-3,
                    "{backend}/{what}: mid-sheet xy {:.4}..{:.4} / {:.4}..{:.4}",
                    mn.x,
                    mx.x,
                    mn.y,
                    mx.y
                );
            }
            let err = mid_surface_between_faces(&tube, outer, outer)
                .expect_err("same cylindrical face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    fn frustum_shell_body(solidcore: bool) -> Body {
        let outer = if solidcore {
            Body::solidcore_cone(DVec3::ZERO, 10.0, 5.0, 20.0).expect("outer frustum")
        } else {
            Body::cone(DVec3::ZERO, DVec3::Z, DVec3::X, 10.0, 5.0, 20.0)
                .expect("outer frustum")
        };
        let inner = if solidcore {
            Body::solidcore_cone(DVec3::ZERO, 8.0, 3.0, 20.0).expect("inner frustum")
        } else {
            Body::cone(DVec3::ZERO, DVec3::Z, DVec3::X, 8.0, 3.0, 20.0)
                .expect("inner frustum")
        };
        outer.boolean(&inner, BoolOp::Cut).expect("frustum shell cut")
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_frustum_mid_sheet_on_both_backends() {
        let pi = std::f64::consts::PI;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let shell = frustum_shell_body(solidcore);
            close(
                &format!("{backend} frustum shell volume"),
                shell.volume(),
                pi * 20.0 / 3.0 * ((100.0 + 50.0 + 25.0) - (64.0 + 24.0 + 9.0)),
                1e-2,
            )
            .unwrap();
            let faces = shell.face_bodies();
            let mut conical: Vec<usize> = if solidcore {
                (0..shell.face_count())
                    .filter(|&i| shell.solidcore_face_plane(i).is_none())
                    .collect()
            } else {
                faces
                    .iter()
                    .enumerate()
                    .filter_map(|(i, face)| {
                        face_outward_plane(face).is_none().then_some(i)
                    })
                    .collect()
            };
            assert_eq!(conical.len(), 2, "{backend}: outer and inner conical faces");
            conical.sort_by(|&a, &b| faces[b].area().total_cmp(&faces[a].area()));
            let (outer, inner) = (conical[0], conical[1]);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&shell, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: mid-surface failed: {e}"));
                assert_eq!(sheet.nb_solids(), 0, "{backend}/{what}: sheet body");
                let want_area = pi * (9.0 + 4.0) * (20.0_f64 * 20.0 + 5.0 * 5.0).sqrt();
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                assert!(
                    (mn.z - 0.0).abs() < 1e-4 && (mx.z - 20.0).abs() < 1e-4,
                    "{backend}/{what}: mid-sheet z {:.4}..{:.4}",
                    mn.z,
                    mx.z
                );
                assert!(
                    (mn.x + 9.0).abs() < 1e-3 && (mx.x - 9.0).abs() < 1e-3,
                    "{backend}/{what}: mid-sheet x {:.4}..{:.4}",
                    mn.x,
                    mx.x
                );
            }
            let err = mid_surface_between_faces(&shell, outer, outer)
                .expect_err("same conical face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    fn sphere_shell_body(solidcore: bool) -> Body {
        let pi = std::f64::consts::PI;
        let segments = [
            crate::ProfileSegment::Arc {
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
            crate::ProfileSegment::Line {
                p0: DVec3::new(-10.0, 0.0, 0.0),
                p1: DVec3::new(-8.0, 0.0, 0.0),
            },
            crate::ProfileSegment::Arc {
                p0: DVec3::new(-8.0, 0.0, 0.0),
                p1: DVec3::new(8.0, 0.0, 0.0),
                center: DVec3::ZERO,
                normal: DVec3::new(0.0, 0.0, -1.0),
                x_dir: DVec3::new(-1.0, 0.0, 0.0),
                y_dir: DVec3::Y,
                radius: 8.0,
                t0: 0.0,
                t1: pi,
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(8.0, 0.0, 0.0),
                p1: DVec3::new(10.0, 0.0, 0.0),
            },
        ];
        if solidcore {
            Body::solidcore_revolve_profile(&segments, DVec3::ZERO, DVec3::X, 2.0 * pi)
                .expect("solidcore sphere shell")
        } else {
            Body::revolve_profile(&segments, DVec3::ZERO, DVec3::X, 360.0)
                .expect("occt sphere shell")
        }
    }

    fn sphere_face_by_radius(body: &Body, radius: f64) -> usize {
        let faces = body.face_bodies();
        (0..faces.len())
            .find(|&i| {
                let info = if body.is_solidcore() {
                    solidcore_sphere_info(body, i)
                } else {
                    occt_sphere_info(&faces[i])
                };
                info.is_some_and(|s| (s.radius - radius).abs() < 1e-6)
            })
            .unwrap_or_else(|| {
                panic!(
                    "{}: no spherical face with radius {radius}",
                    if body.is_solidcore() { "solidcore" } else { "occt" }
                )
            })
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_sphere_mid_sheet_on_both_backends() {
        let pi = std::f64::consts::PI;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let shell = sphere_shell_body(solidcore);
            close(
                &format!("{backend} sphere shell volume"),
                shell.volume(),
                pi * 4.0 / 3.0 * (1000.0 - 512.0),
                1e-2,
            )
            .unwrap();
            let outer = sphere_face_by_radius(&shell, 10.0);
            let inner = sphere_face_by_radius(&shell, 8.0);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&shell, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: mid-surface failed: {e}"));
                assert!(
                    if solidcore {
                        sheet.nb_solids() <= 1
                    } else {
                        sheet.nb_solids() == 0
                    },
                    "{backend}/{what}: sheet body (solidcore closed-sheet census)"
                );
                let want_area = pi * 4.0 * 81.0;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let info = if solidcore {
                    solidcore_sphere_info(&sheet, 0)
                } else {
                    occt_sphere_info(&sheet)
                }
                .unwrap_or_else(|| panic!("{backend}/{what}: mid-sheet is not spherical"));
                assert!(
                    (info.radius - 9.0).abs() < 1e-4 && info.center.length() < 1e-4,
                    "{backend}/{what}: mid-sheet sphere r={} c={:?}",
                    info.radius,
                    info.center
                );
            }
            let err = mid_surface_between_faces(&shell, outer, outer)
                .expect_err("same spherical face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    fn torus_shell_body(solidcore: bool) -> Body {
        let outer = if solidcore {
            Body::solidcore_torus(DVec3::ZERO, 10.0, 3.0).expect("outer torus")
        } else {
            Body::torus(DVec3::ZERO, DVec3::Z, DVec3::X, 10.0, 3.0).expect("outer torus")
        };
        let inner = if solidcore {
            Body::solidcore_torus(DVec3::ZERO, 10.0, 2.0).expect("inner torus")
        } else {
            Body::torus(DVec3::ZERO, DVec3::Z, DVec3::X, 10.0, 2.0).expect("inner torus")
        };
        outer.boolean(&inner, BoolOp::Cut).expect("torus shell cut")
    }

    fn torus_face_by_minor_radius(body: &Body, radius: f64) -> usize {
        let faces = body.face_bodies();
        (0..faces.len())
            .find(|&i| {
                let info = if body.is_solidcore() {
                    solidcore_torus_info(body, i)
                } else {
                    occt_torus_info(&faces[i])
                };
                info.is_some_and(|t| (t.minor_radius - radius).abs() < 1e-6)
            })
            .unwrap_or_else(|| {
                panic!(
                    "{}: no toroidal face with minor radius {radius}",
                    if body.is_solidcore() { "solidcore" } else { "occt" }
                )
            })
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_torus_mid_sheet_on_both_backends() {
        let pi = std::f64::consts::PI;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let shell = torus_shell_body(solidcore);
            close(
                &format!("{backend} torus shell volume"),
                shell.volume(),
                2.0 * pi * pi * 10.0 * (9.0 - 4.0),
                1e-2,
            )
            .unwrap();
            let outer = torus_face_by_minor_radius(&shell, 3.0);
            let inner = torus_face_by_minor_radius(&shell, 2.0);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&shell, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: mid-surface failed: {e}"));
                assert!(
                    if solidcore {
                        sheet.nb_solids() <= 1
                    } else {
                        sheet.nb_solids() == 0
                    },
                    "{backend}/{what}: sheet body (solidcore closed-sheet census)"
                );
                let want_area = 4.0 * pi * pi * 10.0 * 2.5;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let info = if solidcore {
                    solidcore_torus_info(&sheet, 0)
                } else {
                    occt_torus_info(&sheet)
                }
                .unwrap_or_else(|| panic!("{backend}/{what}: mid-sheet is not toroidal"));
                assert!(
                    (info.major_radius - 10.0).abs() < 1e-4
                        && (info.minor_radius - 2.5).abs() < 1e-4
                        && info.center.length() < 1e-4,
                    "{backend}/{what}: mid-sheet torus R={} r={} c={:?}",
                    info.major_radius,
                    info.minor_radius,
                    info.center
                );
            }
            let err = mid_surface_between_faces(&shell, outer, outer)
                .expect_err("same toroidal face");
            assert!(matches!(err, GeometryError::Invalid(_)), "{backend}: {err:?}");
        }
    }

    fn bent_torus_solid(solidcore: bool, major: f64, minor: f64, angle_rad: f64) -> Body {
        let p = DVec3::new(major + minor, 0.0, 0.0);
        let segments = [crate::ProfileSegment::Arc {
            p0: p,
            p1: p,
            center: DVec3::new(major, 0.0, 0.0),
            normal: DVec3::new(0.0, -1.0, 0.0),
            x_dir: DVec3::X,
            y_dir: DVec3::Z,
            radius: minor,
            t0: 0.0,
            t1: std::f64::consts::TAU,
        }];
        if solidcore {
            Body::solidcore_revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad)
                .expect("solidcore bent torus")
        } else {
            Body::revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad.to_degrees())
                .expect("occt bent torus")
        }
    }

    fn bent_pipe_body(solidcore: bool, angle_rad: f64) -> Body {
        let outer = bent_torus_solid(solidcore, 10.0, 3.0, angle_rad);
        let inner = bent_torus_solid(solidcore, 10.0, 2.0, angle_rad);
        outer.boolean(&inner, BoolOp::Cut).expect("bent pipe cut")
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_partial_torus_mid_sheet_on_both_backends() {
        let pi = std::f64::consts::PI;
        let theta = std::f64::consts::FRAC_PI_2;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let pipe = bent_pipe_body(solidcore, theta);
            let want_volume = 2.0 * pi * pi * 10.0 * (9.0 - 4.0) * theta / std::f64::consts::TAU;
            close(
                &format!("{backend} bent pipe volume"),
                pipe.volume(),
                want_volume,
                1e-2,
            )
            .unwrap();
            let outer = torus_face_by_minor_radius(&pipe, 3.0);
            let inner = torus_face_by_minor_radius(&pipe, 2.0);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&pipe, a, b)
                    .unwrap_or_else(|e| panic!("{backend}/{what}: partial torus mid-surface failed: {e}"));
                let want_area = std::f64::consts::TAU * 10.0 * 2.5 * theta;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let info = if solidcore {
                    solidcore_torus_info(&sheet, 0)
                } else {
                    occt_torus_info(&sheet)
                }
                .unwrap_or_else(|| panic!("{backend}/{what}: mid-sheet is not toroidal"));
                assert!(
                    (info.major_radius - 10.0).abs() < 1e-4
                        && (info.minor_radius - 2.5).abs() < 1e-4
                        && info.center.length() < 1e-4,
                    "{backend}/{what}: partial mid-sheet torus R={} r={} c={:?}",
                    info.major_radius,
                    info.minor_radius,
                    info.center
                );
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                // The OCCT (Thrivima) BndLib box of a toroidal arc is
                // CONSERVATIVE by up to the circumscribed-polygon factor
                // (BndLib Compute: 1/cos(pi/8)); the solidcore box is tight.
                let pad = if solidcore { 1e-2 } else { 3.0 };
                assert!(
                    mn.x >= -pad
                        && mn.y >= -pad
                        && (mx.x - 12.5).abs() < pad
                        && (mx.y - 12.5).abs() < pad
                        && (mn.z + 2.5).abs() < 1e-2
                        && (mx.z - 2.5).abs() < 1e-2,
                    "{backend}/{what}: partial mid-sheet bbox {mn:?}..{mx:?}"
                );
            }
        }
    }

    fn partial_annular_sector_body(
        solidcore: bool,
        inner: f64,
        outer: f64,
        height: f64,
        angle_rad: f64,
        offset: DVec3,
        rotation_z: f64,
    ) -> Body {
        let segments = [
            crate::ProfileSegment::Line {
                p0: DVec3::new(inner, 0.0, 0.0),
                p1: DVec3::new(outer, 0.0, 0.0),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(outer, 0.0, 0.0),
                p1: DVec3::new(outer, 0.0, height),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(outer, 0.0, height),
                p1: DVec3::new(inner, 0.0, height),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(inner, 0.0, height),
                p1: DVec3::new(inner, 0.0, 0.0),
            },
        ];
        let body = if solidcore {
            Body::solidcore_revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad)
                .expect("solidcore partial annular sector")
        } else {
            Body::revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad.to_degrees())
                .expect("occt partial annular sector")
        };
        let (s, c) = rotation_z.sin_cos();
        let rot = glam::DMat3::from_cols(
            DVec3::new(c, s, 0.0),
            DVec3::new(-s, c, 0.0),
            DVec3::Z,
        );
        let xf = glam::DAffine3::from_translation(offset) * glam::DAffine3::from_mat3(rot);
        body.apply_transform(xf);
        body
    }

    fn partial_cone_shell_body(
        solidcore: bool,
        bottom_inner: f64,
        bottom_outer: f64,
        top_inner: f64,
        top_outer: f64,
        height: f64,
        angle_rad: f64,
    ) -> Body {
        let segments = [
            crate::ProfileSegment::Line {
                p0: DVec3::new(bottom_inner, 0.0, 0.0),
                p1: DVec3::new(bottom_outer, 0.0, 0.0),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(bottom_outer, 0.0, 0.0),
                p1: DVec3::new(top_outer, 0.0, height),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(top_outer, 0.0, height),
                p1: DVec3::new(top_inner, 0.0, height),
            },
            crate::ProfileSegment::Line {
                p0: DVec3::new(top_inner, 0.0, height),
                p1: DVec3::new(bottom_inner, 0.0, 0.0),
            },
        ];
        if solidcore {
            Body::solidcore_revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad)
                .expect("solidcore partial frustum shell")
        } else {
            Body::revolve_profile(&segments, DVec3::ZERO, DVec3::Z, angle_rad.to_degrees())
                .expect("occt partial frustum shell")
        }
    }

    fn cone_face_by_area(body: &Body, want_area: f64) -> usize {
        let faces = body.face_bodies();
        let mut hits = Vec::new();
        for (i, face) in faces.iter().enumerate() {
            let is_cone = if body.is_solidcore() {
                solidcore_cone_info(body, i).is_some()
            } else {
                occt_cone_info(face).is_some()
            };
            if is_cone && (face.area() - want_area).abs() <= 1e-3 * want_area.max(1.0) {
                hits.push(i);
            }
        }
        assert_eq!(
            hits.len(),
            1,
            "{}: expected one conical face with area {want_area}, found {hits:?}",
            if body.is_solidcore() { "solidcore" } else { "occt" }
        );
        hits[0]
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_partial_cylinder_mid_sheet_on_both_backends() {
        let tau = std::f64::consts::TAU;
        let theta = 2.0 * std::f64::consts::PI / 3.0;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let sector = partial_annular_sector_body(
                solidcore,
                8.0,
                10.0,
                20.0,
                theta,
                DVec3::new(3.0, -2.0, 4.0),
                0.4,
            );
            let want_volume = std::f64::consts::PI * (100.0 - 64.0) * 20.0 * theta / tau;
            close(
                &format!("{backend} partial sector volume"),
                sector.volume(),
                want_volume,
                1e-2,
            )
            .unwrap();
            let outer = cylinder_face_by_radius(&sector, 10.0);
            let inner = cylinder_face_by_radius(&sector, 8.0);
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&sector, a, b)
                    .unwrap_or_else(|e| {
                        panic!("{backend}/{what}: partial cylinder mid-surface failed: {e}")
                    });
                let want_area = 9.0 * 20.0 * theta;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let info = if solidcore {
                    solidcore_cylinder_info(&sheet, 0)
                } else {
                    occt_cylinder_info(&sheet)
                }
                .unwrap_or_else(|| panic!("{backend}/{what}: mid-sheet is not cylindrical"));
                assert!(
                    (info.radius - 9.0).abs() < 1e-4 && info.axis.dot(DVec3::Z).abs() > 1.0 - 1e-6,
                    "{backend}/{what}: partial mid-sheet cylinder r={} axis={:?}",
                    info.radius,
                    info.axis
                );
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                assert!(
                    (mn.z - 4.0).abs() < 1e-3 && (mx.z - 24.0).abs() < 1e-3,
                    "{backend}/{what}: partial mid-sheet z {:.4}..{:.4}",
                    mn.z,
                    mx.z
                );
            }
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn mid_surface_between_faces_extracts_the_partial_cone_mid_sheet_on_both_backends() {
        let tau = std::f64::consts::TAU;
        let theta = 2.0 * std::f64::consts::PI / 3.0;
        for solidcore in [false, true] {
            let backend = if solidcore { "solidcore" } else { "occt" };
            let shell = partial_cone_shell_body(solidcore, 8.0, 10.0, 3.0, 5.0, 20.0, theta);
            let outer = cone_face_by_area(
                &shell,
                full_cone_lateral_area(10.0, 5.0, 20.0) * theta / tau,
            );
            let inner = cone_face_by_area(
                &shell,
                full_cone_lateral_area(8.0, 3.0, 20.0) * theta / tau,
            );
            for (a, b, what) in [(outer, inner, "outer->inner"), (inner, outer, "inner->outer")] {
                let sheet = mid_surface_between_faces(&shell, a, b)
                    .unwrap_or_else(|e| {
                        panic!("{backend}/{what}: partial cone mid-surface failed: {e}")
                    });
                let want_area = full_cone_lateral_area(9.0, 4.0, 20.0) * theta / tau;
                close(
                    &format!("{backend}/{what} area"),
                    sheet.area(),
                    want_area,
                    want_area * 1e-4,
                )
                .unwrap();
                let info = if solidcore {
                    solidcore_cone_info(&sheet, 0)
                } else {
                    occt_cone_info(&sheet)
                }
                .unwrap_or_else(|| panic!("{backend}/{what}: mid-sheet is not conical"));
                assert!(
                    info.axis.dot(DVec3::Z).abs() > 1.0 - 1e-6,
                    "{backend}/{what}: partial mid-sheet cone axis={:?}",
                    info.axis
                );
                let [mn, mx] = sheet.bounding_box().expect("bbox");
                assert!(
                    (mn.z - 0.0).abs() < 1e-3
                        && (mx.z - 20.0).abs() < 1e-3
                        && (mn.x + 4.5).abs() < 1e-2
                        && (mx.x - 9.0).abs() < 1e-2
                        && mn.y.abs() < 1e-2
                        && (mx.y - 9.0).abs() < 1e-2,
                    "{backend}/{what}: partial cone mid-sheet bbox {mn:?}..{mx:?}"
                );
            }
        }
    }
}

