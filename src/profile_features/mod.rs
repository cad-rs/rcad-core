//! Product-layer profile features (extrude / revolve doors).
//!
//! This crate is NOT part of the OCCT parity chain: the profile-segment input
//! model and the convenience doors below are the CadQuery-compatible product
//! surface.  Every geometric step delegates to the OCCT-aligned kernel stack
//! (`BRepPrimAPI_MakeRevol` — the `brep_sweep::BRepPrimAPIMakeRevol` port,
//! the kernel TShape builders); nothing here re-implements a translated OCCT
//! algorithm.

use crate::geom_math::{CurveEval, Surface3};
use glam::DVec3;

/// One segment of a closed planar profile.
#[derive(Debug, Clone)]
pub enum ProfileSegment {
    /// Straight segment from `p0` to `p1`.
    Line { p0: DVec3, p1: DVec3 },
    /// Circular arc from `p0` to `p1`: `point(t) = center + r*(cos t*x_dir +
    /// sin t*y_dir)` for `t` in `[t0, t1]`; `p0 = point(t0)`, `p1 = point(t1)`.
    Arc {
        p0: DVec3,
        p1: DVec3,
        center: DVec3,
        normal: DVec3,
        x_dir: DVec3,
        y_dir: DVec3,
        radius: f64,
        t0: f64,
        t1: f64,
    },
    /// An interpolated B-spline from `p0` to `p1`, carried as the curve itself
    /// (the same curve `Body::spline_edge` builds an edge from); the endpoints
    /// are the curve's default-domain ends.
    Spline {
        curve: crate::geom_math::BSplineCurve3,
    },
}

impl ProfileSegment {
    /// A non-periodic clamped B-spline segment from its defining data.
    /// Validates the degree, the control polygon, the knot vector shape and
    /// the positive weights, so callers outside the kernel-facing layer can
    /// build spline segments without naming kernel curve types.
    pub fn bspline(
        degree: usize,
        control_points: Vec<DVec3>,
        knots: Vec<f64>,
        weights: Vec<f64>,
    ) -> Result<Self, crate::GeometryError> {
        let n = control_points.len();
        if degree == 0 || n <= degree {
            return Err(crate::GeometryError::Invalid(
                "bspline segment needs more control points than its degree".into(),
            ));
        }
        if knots.len() != n + degree + 1
            || knots.iter().any(|k| !k.is_finite())
            || knots.windows(2).any(|w| w[0] > w[1])
        {
            return Err(crate::GeometryError::Invalid(
                "bspline segment has an invalid knot vector".into(),
            ));
        }
        if control_points.iter().any(|p| !p.is_finite()) {
            return Err(crate::GeometryError::Invalid(
                "bspline segment control points must be finite".into(),
            ));
        }
        let weights = if weights.is_empty() {
            vec![1.0; n]
        } else {
            weights
        };
        if weights.len() != n || weights.iter().any(|w| !w.is_finite() || *w <= 0.0) {
            return Err(crate::GeometryError::Invalid(
                "bspline segment weights must be positive and match the control points".into(),
            ));
        }
        Ok(ProfileSegment::Spline {
            curve: crate::geom_math::BSplineCurve3 {
                degree,
                knots,
                control_points,
                weights,
                is_periodic: false,
            },
        })
    }

    pub fn p0(&self) -> DVec3 {
        match self {
            ProfileSegment::Line { p0, .. } => *p0,
            ProfileSegment::Arc { p0, .. } => *p0,
            ProfileSegment::Spline { curve } => curve.point_at(curve.default_domain()[0]),
        }
    }
    pub fn p1(&self) -> DVec3 {
        match self {
            ProfileSegment::Line { p1, .. } => *p1,
            ProfileSegment::Arc { p1, .. } => *p1,
            ProfileSegment::Spline { curve } => curve.point_at(curve.default_domain()[1]),
        }
    }

    /// The segment shifted by `offset`; the arc's parameter range is
    /// unchanged.
    pub fn translated(&self, offset: DVec3) -> Self {
        match self {
            ProfileSegment::Line { p0, p1 } => ProfileSegment::Line {
                p0: *p0 + offset,
                p1: *p1 + offset,
            },
            ProfileSegment::Arc {
                p0,
                p1,
                center,
                normal,
                x_dir,
                y_dir,
                radius,
                t0,
                t1,
            } => ProfileSegment::Arc {
                p0: *p0 + offset,
                p1: *p1 + offset,
                center: *center + offset,
                normal: *normal,
                x_dir: *x_dir,
                y_dir: *y_dir,
                radius: *radius,
                t0: *t0,
                t1: *t1,
            },
            ProfileSegment::Spline { curve } => {
                let mut shifted = curve.clone();
                for c in &mut shifted.control_points {
                    *c += offset;
                }
                ProfileSegment::Spline { curve: shifted }
            }
        }
    }
}

/// Does this world surface answer the lateral wall of one profile segment
/// revolved about the axis? The criteria family is the revolution
/// classifier's (`GeomAdaptorSurfaceOfRevolution::get_type` — the OCCT
/// Adaptor3d_SurfaceOfRevolution::GetType cxx L370-468 translation, the
/// same family the sweep stores on the faces — BRepSweep_Rotation
/// MakeEmptyFace cxx L314-385 and the solidcore sweep's
/// `analytic_revolution` alike): a line parallel to the axis answers the
/// cylinder over its radial distance, a line square to it the plane
/// through it, a line crossing it in the meridian plane the cone over the
/// crossing, a meridian-plane arc centred on the axis the sphere, one
/// centred off it the torus. Everything else (a skew line, a spindle arc,
/// a spline — the general surface of revolution) matches nothing and the
/// caller mints no name. The kernel frames may reverse their axes (both
/// sweeps carry ±axis frames) — every direction test is sign-free. The
/// revolve derived-face naming runs this SAME matcher on both backends:
/// the OCCT faces carry the family as `Surface3`, the solidcore faces as
/// their `SurfaceKind` parameters converted to it (the probe-pinned
/// carrier semantics: the cone's radius lives at the frame origin and
/// grows along its own axis by the semi-angle's tangent; the torus frame
/// origin rides the axis with `major_radius` the offset to the tube).
/// The neutral-vocabulary form (the boundary callers pass the
/// [`crate::geom_value::SurfaceValue`] the occurrence door answers; the
/// math is the kernel form's verbatim).
pub fn revolve_wall_matches_value(
    surface: &crate::geom_value::SurfaceValue,
    segment: &ProfileSegment,
    axis_origin: DVec3,
    axis_dir: DVec3,
) -> bool {
    let height_radius = |p: DVec3, origin: DVec3, axis: DVec3| {
        let v = p - origin;
        let h = v.dot(axis);
        let radial = v - h * axis;
        (h, radial.length())
    };
    let dist_to_axis = |p: DVec3| {
        let v = p - axis_origin;
        let h = v.dot(axis_dir);
        (v - h * axis_dir).length()
    };
    use crate::geom_value::SurfaceValue as S;
    match (surface, segment) {
        (S::Cylinder { origin, axis, radius, .. }, ProfileSegment::Line { p0, p1 }) => {
            let axis_parallel = axis.cross(axis_dir).length_squared() <= 1.0e-12;
            let on_axis = {
                let v = *origin - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            let radius_matches = |q: &DVec3| {
                let (_, radial) = height_radius(*q, *origin, *axis);
                (radial - *radius).abs() <= 1.0e-7 * radius.max(1.0)
            };
            axis_parallel && on_axis && radius_matches(p0) && radius_matches(p1)
        }
        (S::Cone { apex, axis, radius, half_angle_rad, .. }, ProfileSegment::Line { p0, p1 }) => {
            let axis_parallel = axis.cross(axis_dir).length_squared() <= 1.0e-12;
            let on_axis = {
                let v = *apex - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            let radius_at = |q: &DVec3| {
                let (h, _) = height_radius(*q, *apex, *axis);
                radius + h * half_angle_rad.tan()
            };
            axis_parallel
                && on_axis
                && (radius_at(p0) - radius_at(p1)).abs() <= 1.0e-7
                && dist_to_axis(*p0) <= radius_at(p0) + 1.0e-7
                && dist_to_axis(*p1) <= radius_at(p1) + 1.0e-7
        }
        (S::Plane { origin, normal, .. }, ProfileSegment::Line { p0, p1 }) => {
            // The radial segment's wall: the ring plane SQUARE to the axis
            // that carries the segment (the cap planes run ALONG the axis
            // and never pass this test — their normals are square to the
            // axis; the kernel-form arm's criterion verbatim).
            let normal_square = normal.cross(axis_dir).length_squared() <= 1.0e-12;
            let through = |q: &DVec3| {
                (*origin - *q).dot(*normal).abs() <= 1.0e-7 * q.length().max(1.0)
            };
            normal_square && through(p0) && through(p1)
        }
        // The arc meridian's families (the kernel form's Sphere/Torus arms
        // verbatim): an off-axis arc sweeps a torus segment, an
        // axis-centred arc a sphere band.
        (S::Sphere { center, radius }, ProfileSegment::Arc { center: arc_center, radius: arc_radius, .. }) => {
            let center_matches =
                center.distance(*arc_center) <= 1.0e-6 * radius.max(1.0);
            let radius_matches = (*radius - *arc_radius).abs() <= 1.0e-6 * radius.max(1.0);
            center_matches && radius_matches
        }
        (S::Torus { center, axis, major_radius, minor_radius, .. }, ProfileSegment::Arc { center: arc_center, radius: arc_radius, .. }) => {
            let axis_parallel = axis.cross(axis_dir).length_squared() <= 1.0e-12;
            // The stored frame origin rides the REVOLVE axis (the probe:
            // center (0,0,0) with major 10 — the tube centre is major out
            // the frame's 0-degree direction), so the tube centre check is
            // the major radius against the arc centre's own radial
            // distance.
            let on_axis = {
                let v = *center - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            let major_matches = (*major_radius - dist_to_axis(*arc_center)).abs()
                <= 1.0e-6 * major_radius.max(1.0);
            let minor_matches =
                (*minor_radius - *arc_radius).abs() <= 1.0e-6 * minor_radius.max(1.0);
            axis_parallel && on_axis && major_matches && minor_matches
        }
        _ => false,
    }
}

pub fn revolve_wall_matches(
    surface: &Surface3,
    segment: &ProfileSegment,
    axis_origin: DVec3,
    axis_dir: DVec3,
) -> bool {
    // The axial height and cylindrical radius of `p` over the face's own
    // frame (`origin`, `axis`).
    let height_radius = |p: DVec3, origin: DVec3, axis: DVec3| {
        let v = p - origin;
        let h = v.dot(axis);
        let radial = v - h * axis;
        (h, radial.length())
    };
    let dist_to_axis = |p: DVec3| {
        let v = p - axis_origin;
        let h = v.dot(axis_dir);
        (v - h * axis_dir).length()
    };
    match (surface, segment) {
        (Surface3::Cylinder(c), ProfileSegment::Line { p0, p1 }) => {
            let axis_parallel = c.axis.cross(axis_dir).length_squared() <= 1.0e-12;
            let on_axis = {
                let v = c.origin - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            // BOTH ends on the cylinder: a radial segment's start shares
            // the axial-line's cylindrical radius, so one end alone would
            // mis-match the neighbouring wall (the pin caught it).
            let radius_matches = |q: &DVec3| {
                (c.radius - dist_to_axis(*q)).abs() <= 1.0e-6 * c.radius.max(1.0)
            };
            axis_parallel && on_axis && radius_matches(p0) && radius_matches(p1)
        }
        (Surface3::Plane(p), ProfileSegment::Line { p0, p1 }) => {
            // The radial segment's wall: the plane square to the axis that
            // carries the segment (the cap planes run ALONG the axis and
            // never pass this test — their normals are square to the axis).
            let normal_square = p.normal.cross(axis_dir).length_squared() <= 1.0e-12;
            let through = |q: &DVec3| {
                (p.origin - *q).dot(p.normal).abs() <= 1.0e-6 * q.length().max(1.0)
            };
            normal_square && through(p0) && through(p1)
        }
        (Surface3::Cone(c), ProfileSegment::Line { p0, p1 }) => {
            let axis_parallel = c.axis.cross(axis_dir).length_squared() <= 1.0e-12;
            let on_axis = {
                let v = c.apex - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            // The semi-angle over the axis: the segment's slope against it.
            let d = (*p1 - *p0).normalize_or_zero();
            let semi_matches =
                (c.half_angle_rad.abs() - d.dot(axis_dir).abs().acos()).abs() <= 1.0e-6;
            // Both ends on the cone: the carrier's radius at the frame
            // origin grows along its own axis by tan(half) (the probe's
            // sign conventions live in the carrier's own frame).
            let ends_on = |q: &DVec3| {
                let (h, radial) = height_radius(*q, c.apex, c.axis);
                let expected = c.radius + h * c.half_angle_rad.tan();
                (radial - expected).abs() <= 1.0e-6 * radial.max(1.0)
            };
            axis_parallel && on_axis && semi_matches && ends_on(p0) && ends_on(p1)
        }
        (Surface3::Sphere(s), ProfileSegment::Arc { center, radius, .. }) => {
            let center_matches = s.center.distance(*center) <= 1.0e-6 * s.radius.max(1.0);
            let radius_matches = (s.radius - *radius).abs() <= 1.0e-6 * s.radius.max(1.0);
            center_matches && radius_matches
        }
        (Surface3::Torus(t), ProfileSegment::Arc { center, radius, .. }) => {
            let axis_parallel = t.axis.cross(axis_dir).length_squared() <= 1.0e-12;
            // The stored frame origin rides the REVOLVE axis (the probe:
            // center (0,0,0) with major 10 — the tube centre is major out
            // the frame's 0-degree direction), so the tube centre check is
            // the major radius against the arc centre's own radial
            // distance.
            let on_axis = {
                let v = t.center - axis_origin;
                let axial = v.dot(axis_dir);
                (v - axial * axis_dir).length_squared() <= 1.0e-12
            };
            let major_matches = (t.major_radius - dist_to_axis(*center)).abs()
                <= 1.0e-6 * t.major_radius.max(1.0);
            let minor_matches =
                (t.minor_radius - *radius).abs() <= 1.0e-6 * t.minor_radius.max(1.0);
            axis_parallel && on_axis && major_matches && minor_matches
        }
        _ => false,
    }
}

/// The end cap's plane normal: the profile plane's normal carried through
/// the sweep (Rodrigues over the axis — glam's `DQuat::from_axis_angle`).
pub fn revolve_end_plane_normal(
    world_normal: DVec3,
    axis_dir: DVec3,
    angle_rad: f64,
) -> DVec3 {
    glam::DQuat::from_axis_angle(axis_dir, angle_rad) * world_normal
}

/// The same analytic surface, for the boolean name carry: planes agree in
/// normal direction (sign-free) and offset; cylinders in axis, radius and
/// on-axis placement; cones in axis, apex-on-axis placement, reference
/// radius and the signed semi-angle; spheres in centre and radius; tori in
/// axis, on-axis placement and both radii. Non-analytic surfaces never
/// match (their carry rides on the geometric re-mint, not this path).
/// The SAME predicate answers both backends: the OCCT result faces carry
/// the family as `Surface3`, the solidcore result faces through their
/// `SurfaceKind` parameters converted to it (the probe-pinned carrier
/// semantics of [`revolve_wall_matches`]).
pub fn surfaces_equivalent(
    a: Option<&Surface3>,
    b: Option<&Surface3>,
) -> bool {
    match (a, b) {
        (Some(Surface3::Plane(p)), Some(Surface3::Plane(q))) => {
            p.normal.dot(q.normal).abs() >= 1.0 - 1.0e-9
                && (p.origin - q.origin).dot(p.normal).abs()
                    <= 1.0e-7 * p.origin.length().max(1.0)
        }
        (Some(Surface3::Cylinder(c)), Some(Surface3::Cylinder(d))) => {
            let axis_parallel = c.axis.cross(d.axis).length_squared() <= 1.0e-12;
            let radius_matches = (c.radius - d.radius).abs() <= 1.0e-7 * c.radius.max(1.0);
            let to = c.origin - d.origin;
            let on_axis = to - d.axis * to.dot(d.axis);
            axis_parallel && radius_matches && on_axis.length_squared() <= 1.0e-12
        }
        (Some(Surface3::Cone(c)), Some(Surface3::Cone(d))) => {
            let axis_parallel = c.axis.cross(d.axis).length_squared() <= 1.0e-12;
            let radius_matches = (c.radius - d.radius).abs() <= 1.0e-7 * c.radius.max(1.0);
            let semi_matches = (c.half_angle_rad - d.half_angle_rad).abs() <= 1.0e-9;
            let to = c.apex - d.apex;
            let on_axis = to - d.axis * to.dot(d.axis);
            axis_parallel && radius_matches && semi_matches && on_axis.length_squared() <= 1.0e-12
        }
        (Some(Surface3::Sphere(c)), Some(Surface3::Sphere(d))) => {
            c.center.distance(d.center) <= 1.0e-7 * c.radius.max(1.0)
                && (c.radius - d.radius).abs() <= 1.0e-7 * c.radius.max(1.0)
        }
        (Some(Surface3::Torus(c)), Some(Surface3::Torus(d))) => {
            let axis_parallel = c.axis.cross(d.axis).length_squared() <= 1.0e-12;
            let major_matches =
                (c.major_radius - d.major_radius).abs() <= 1.0e-7 * c.major_radius.max(1.0);
            let minor_matches =
                (c.minor_radius - d.minor_radius).abs() <= 1.0e-7 * c.minor_radius.max(1.0);
            let to = c.center - d.center;
            let on_axis = to - d.axis * to.dot(d.axis);
            axis_parallel && major_matches && minor_matches && on_axis.length_squared() <= 1.0e-12
        }
        _ => false,
    }
}
