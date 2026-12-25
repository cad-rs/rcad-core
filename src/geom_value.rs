//! The neutral geometry value vocabulary: self-owned value types the
//! boundary answers analytic surface/curve reads in. NO kernel type appears
//! here — every backend converts its own representation into these (the
//! [`crate::backend::GeometryBackend`] contract); adding kernel #N means
//! one more converter, never a new variant for the caller to learn.
//!
//! World placement: the door hands the value out already placed in the
//! body's world frame (rigid transforms assumed — the CAD convention).
//! Free-form kinds (B-spline / extrusion / revolution / offset / trimmed
//! surfaces and their curve kin) answer [`SurfaceValue::Other`] /
//! [`CurveValue::Other`] until a caller-backed door needs their exact
//! data — the honest coarse form, not an approximation.

use glam::DVec3;

/// The neutral analytic surface value (world-placed).
#[derive(Debug, Clone, PartialEq)]
pub enum SurfaceValue {
    Plane {
        origin: DVec3,
        normal: DVec3,
        /// The U=0 direction of the plane's parameterization.
        x_dir: DVec3,
    },
    Cylinder {
        origin: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        radius: f64,
    },
    Cone {
        /// The reference point on the axis (radius/semi-angle measured
        /// there).
        apex: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        radius: f64,
        half_angle_rad: f64,
    },
    Sphere {
        center: DVec3,
        radius: f64,
    },
    Torus {
        center: DVec3,
        axis: DVec3,
        ref_dir: DVec3,
        major_radius: f64,
        minor_radius: f64,
    },
    /// A non-analytic (or not-yet-carried) surface: the callers that need
    /// its data go through a sampling door, never through a kernel type.
    Other,
}

impl SurfaceValue {
    /// The stable kind name ("plane", "cylinder", "cone", "sphere",
    /// "torus", "other").
    pub fn kind_name(&self) -> &'static str {
        match self {
            SurfaceValue::Plane { .. } => "plane",
            SurfaceValue::Cylinder { .. } => "cylinder",
            SurfaceValue::Cone { .. } => "cone",
            SurfaceValue::Sphere { .. } => "sphere",
            SurfaceValue::Torus { .. } => "torus",
            SurfaceValue::Other => "other",
        }
    }

    /// The same surface in the `world` placement: point carriers transform
    /// as points, direction carriers by the linear part (the rigid
    /// convention — the same mapping the kernel-arm converter applies).
    pub fn placed(&self, world: glam::DAffine3) -> SurfaceValue {
        let p = |v: DVec3| placed_point(world, v);
        let d = |v: DVec3| placed_dir(world, v);
        match self {
            SurfaceValue::Plane { origin, normal, x_dir } => SurfaceValue::Plane {
                origin: p(*origin),
                normal: d(*normal),
                x_dir: d(*x_dir),
            },
            SurfaceValue::Cylinder { origin, axis, ref_dir, radius } => {
                SurfaceValue::Cylinder {
                    origin: p(*origin),
                    axis: d(*axis),
                    ref_dir: d(*ref_dir),
                    radius: *radius,
                }
            }
            SurfaceValue::Cone { apex, axis, ref_dir, radius, half_angle_rad } => {
                SurfaceValue::Cone {
                    apex: p(*apex),
                    axis: d(*axis),
                    ref_dir: d(*ref_dir),
                    radius: *radius,
                    half_angle_rad: *half_angle_rad,
                }
            }
            SurfaceValue::Sphere { center, radius } => SurfaceValue::Sphere {
                center: p(*center),
                radius: *radius,
            },
            SurfaceValue::Torus { center, axis, ref_dir, major_radius, minor_radius } => {
                SurfaceValue::Torus {
                    center: p(*center),
                    axis: d(*axis),
                    ref_dir: d(*ref_dir),
                    major_radius: *major_radius,
                    minor_radius: *minor_radius,
                }
            }
            SurfaceValue::Other => SurfaceValue::Other,
        }
    }
}

/// The neutral analytic curve value (world-placed).
#[derive(Debug, Clone, PartialEq)]
pub enum CurveValue {
    Line {
        origin: DVec3,
        direction: DVec3,
    },
    Circle {
        center: DVec3,
        /// The parameter-zero reference direction (CCW around `normal`
        /// starting at `x_dir`).
        normal: DVec3,
        x_dir: DVec3,
        radius: f64,
    },
    Ellipse {
        center: DVec3,
        normal: DVec3,
        major_dir: DVec3,
        major_radius: f64,
        minor_radius: f64,
    },
    /// A hyperbola: P(u) = center + a*cosh(u)*major_dir + b*sinh(u)*v_dir
    /// with v_dir = normal ^ major_dir (the repo conic frame rule).
    Hyperbola {
        center: DVec3,
        normal: DVec3,
        major_dir: DVec3,
        semi_major: f64,
        semi_minor: f64,
    },
    /// A parabola: P(u) = vertex + (u²/2p)*axis_dir + u*v_dir with
    /// v_dir = normal ^ axis_dir, p = focal_param (2 × focal).
    Parabola {
        vertex: DVec3,
        normal: DVec3,
        axis_dir: DVec3,
        focal_param: f64,
    },
    /// A free-form B-spline curve (kind marker; the pole data rides the
    /// sampling door until a caller needs it).
    Bspline,
    /// A free-form Bezier curve (kind marker).
    Bezier,
    /// A trimmed wrapper over another curve (kind marker).
    Trimmed,
    /// A non-analytic (or not-yet-carried) curve: sampling-door territory.
    Other,
}

impl CurveValue {
    /// The stable kind name (the pick/verify identity strings: "line",
    /// "circle", "ellipse", "bspline", "bezier", "trimmed", "other").
    pub fn kind_name(&self) -> &'static str {
        match self {
            CurveValue::Line { .. } => "line",
            CurveValue::Circle { .. } => "circle",
            CurveValue::Ellipse { .. } => "ellipse",
            CurveValue::Hyperbola { .. } => "hyperbola",
            CurveValue::Parabola { .. } => "parabola",
            CurveValue::Bspline => "bspline",
            CurveValue::Bezier => "bezier",
            CurveValue::Trimmed => "trimmed",
            CurveValue::Other => "other",
        }
    }
}

impl CurveValue {
    /// The parametric point of the analytic curve kinds (the OCCT
    /// ElCLib forms the carriers mirror): a line's P0 + t*D, a circle's
    /// CCW sweep from `x_dir` around `normal`, an ellipse's axis form.
    /// `None` for the free-form kinds (the sampling door's territory).
    pub fn point_at(&self, t: f64) -> Option<DVec3> {
        match self {
            CurveValue::Line { origin, direction } => Some(*origin + *direction * t),
            CurveValue::Circle {
                center,
                normal,
                x_dir,
                radius,
            } => {
                let y_dir = normal.cross(*x_dir);
                Some(
                    *center
                        + *radius * (t.cos() * *x_dir + t.sin() * y_dir),
                )
            }
            CurveValue::Ellipse {
                center,
                normal,
                major_dir,
                major_radius,
                minor_radius,
            } => {
                let y_dir = normal.cross(*major_dir);
                Some(
                    *center
                        + *major_radius * t.cos() * *major_dir
                        + *minor_radius * t.sin() * y_dir,
                )
            }
            CurveValue::Hyperbola { center, normal, major_dir, semi_major, semi_minor } => {
                let v_dir = normal.cross(*major_dir);
                Some(
                    *center
                        + *semi_major * t.cosh() * *major_dir
                        + *semi_minor * t.sinh() * v_dir,
                )
            }
            CurveValue::Parabola { vertex, normal, axis_dir, focal_param } => {
                let v_dir = normal.cross(*axis_dir);
                Some(
                    *vertex
                        + (t * t / (2.0 * *focal_param)) * *axis_dir
                        + t * v_dir,
                )
            }
            CurveValue::Bspline | CurveValue::Bezier | CurveValue::Trimmed
            | CurveValue::Other => None,
        }
    }

    /// The parametric unit tangent of the analytic curve kinds (the
    /// analytic derivative, normalized); `None` for the free-form kinds
    /// (the sampling door's territory).
    pub fn tangent_at(&self, t: f64) -> Option<DVec3> {
        let d = match self {
            CurveValue::Line { direction, .. } => *direction,
            CurveValue::Circle {
                normal,
                x_dir,
                radius,
                ..
            } => {
                let y_dir = normal.cross(*x_dir);
                *radius * (-t.sin() * *x_dir + t.cos() * y_dir)
            }
            CurveValue::Ellipse {
                normal,
                major_dir,
                major_radius,
                minor_radius,
                ..
            } => {
                let y_dir = normal.cross(*major_dir);
                -*major_radius * t.sin() * *major_dir + *minor_radius * t.cos() * y_dir
            }
            CurveValue::Hyperbola {
                normal,
                major_dir,
                semi_major,
                semi_minor,
                ..
            } => {
                let v_dir = normal.cross(*major_dir);
                *semi_major * t.sinh() * *major_dir + *semi_minor * t.cosh() * v_dir
            }
            CurveValue::Parabola {
                normal,
                axis_dir,
                focal_param,
                ..
            } => {
                let v_dir = normal.cross(*axis_dir);
                (t / *focal_param) * *axis_dir + v_dir
            }
            CurveValue::Bspline | CurveValue::Bezier | CurveValue::Trimmed
            | CurveValue::Other => return None,
        };
        (d.length_squared() > 1.0e-24).then(|| d.normalize())
    }

    /// The world-placed curve (points by the affine, directions by the
    /// linear part — the rigid-placement convention; the analytic kinds
    /// carry every frame vector, so the placement is exact).
    pub fn placed(&self, world: glam::DAffine3) -> CurveValue {
        match self {
            CurveValue::Line { origin, direction } => CurveValue::Line {
                origin: placed_point(world, *origin),
                direction: placed_dir(world, *direction),
            },
            CurveValue::Circle {
                center,
                normal,
                x_dir,
                radius,
            } => CurveValue::Circle {
                center: placed_point(world, *center),
                normal: placed_dir(world, *normal).normalize_or_zero(),
                x_dir: placed_dir(world, *x_dir).normalize_or_zero(),
                radius: *radius,
            },
            CurveValue::Ellipse {
                center,
                normal,
                major_dir,
                major_radius,
                minor_radius,
            } => CurveValue::Ellipse {
                center: placed_point(world, *center),
                normal: placed_dir(world, *normal).normalize_or_zero(),
                major_dir: placed_dir(world, *major_dir).normalize_or_zero(),
                major_radius: *major_radius,
                minor_radius: *minor_radius,
            },
            CurveValue::Hyperbola {
                center,
                normal,
                major_dir,
                semi_major,
                semi_minor,
            } => CurveValue::Hyperbola {
                center: placed_point(world, *center),
                normal: placed_dir(world, *normal).normalize_or_zero(),
                major_dir: placed_dir(world, *major_dir).normalize_or_zero(),
                semi_major: *semi_major,
                semi_minor: *semi_minor,
            },
            CurveValue::Parabola {
                vertex,
                normal,
                axis_dir,
                focal_param,
            } => CurveValue::Parabola {
                vertex: placed_point(world, *vertex),
                normal: placed_dir(world, *normal).normalize_or_zero(),
                axis_dir: placed_dir(world, *axis_dir).normalize_or_zero(),
                focal_param: *focal_param,
            },
            CurveValue::Bspline | CurveValue::Bezier | CurveValue::Trimmed
            | CurveValue::Other => self.clone(),
        }
    }
}

/// Transform helpers over a rigid world placement (the CAD convention: the
/// linear part is orthonormal, so directions transform by the linear part).
pub(crate) fn placed_point(world: glam::DAffine3, p: DVec3) -> DVec3 {
    world.transform_point3(p)
}

pub(crate) fn placed_dir(world: glam::DAffine3, d: DVec3) -> DVec3 {
    // glam's transform_vector3 applies the linear part (no translation).
    world.transform_vector3(d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DAffine3, DMat3, DVec3};

    #[test]
    fn placement_helpers_split_point_and_direction() {
        let world = DAffine3::from_mat3_translation(
            DMat3::from_cols(DVec3::X, DVec3::Y, DVec3::Z),
            DVec3::new(10.0, 20.0, 30.0),
        );
        let p = placed_point(world, DVec3::new(1.0, 2.0, 3.0));
        assert_eq!(p, DVec3::new(11.0, 22.0, 33.0));
        let d = placed_dir(world, DVec3::new(1.0, 0.0, 0.0));
        assert_eq!(d, DVec3::X, "directions carry no translation");
    }
}

/// The neutral pairwise surface-equivalence test (the persistent-name
/// matcher's identity semantics, carried over the kernel form verbatim):
/// planes co-normal and co-planar, quadrics co-axial with matching
/// radii/angles — same tolerances, no kernel type in the signature.
pub fn surfaces_equivalent(a: &SurfaceValue, b: &SurfaceValue) -> bool {
    match (a, b) {
        (
            SurfaceValue::Plane { origin, normal, .. },
            SurfaceValue::Plane {
                origin: q_origin,
                normal: q_normal,
                ..
            },
        ) => {
            normal.dot(*q_normal).abs() >= 1.0 - 1.0e-9
                && (origin - *q_origin).dot(*normal).abs()
                    <= 1.0e-7 * origin.length().max(1.0)
        }
        (
            SurfaceValue::Cylinder {
                origin, axis, ref_dir: _, radius,
            },
            SurfaceValue::Cylinder {
                origin: d_origin,
                axis: d_axis,
                ref_dir: _,
                radius: d_radius,
            },
        ) => {
            let axis_parallel = axis.cross(*d_axis).length_squared() <= 1.0e-12;
            let radius_matches = (radius - *d_radius).abs() <= 1.0e-7 * radius.max(1.0);
            let to = *origin - *d_origin;
            let on_axis = to - *d_axis * to.dot(*d_axis);
            axis_parallel && radius_matches && on_axis.length_squared() <= 1.0e-12
        }
        (
            SurfaceValue::Cone {
                apex, axis, radius, half_angle_rad, ..
            },
            SurfaceValue::Cone {
                apex: d_apex,
                axis: d_axis,
                radius: d_radius,
                half_angle_rad: d_half,
                ..
            },
        ) => {
            let axis_parallel = axis.cross(*d_axis).length_squared() <= 1.0e-12;
            let radius_matches = (radius - *d_radius).abs() <= 1.0e-7 * radius.max(1.0);
            let semi_matches = (half_angle_rad - *d_half).abs() <= 1.0e-9;
            let to = *apex - *d_apex;
            let on_axis = to - *d_axis * to.dot(*d_axis);
            axis_parallel && radius_matches && semi_matches && on_axis.length_squared() <= 1.0e-12
        }
        (
            SurfaceValue::Sphere { center, radius },
            SurfaceValue::Sphere {
                center: d_center,
                radius: d_radius,
            },
        ) => {
            center.distance(*d_center) <= 1.0e-7 * radius.max(1.0)
                && (radius - *d_radius).abs() <= 1.0e-7 * radius.max(1.0)
        }
        (
            SurfaceValue::Torus {
                center, axis, major_radius, minor_radius, ..
            },
            SurfaceValue::Torus {
                center: d_center,
                axis: d_axis,
                major_radius: d_major,
                minor_radius: d_minor,
                ..
            },
        ) => {
            let axis_parallel = axis.cross(*d_axis).length_squared() <= 1.0e-12;
            let major_matches =
                (major_radius - *d_major).abs() <= 1.0e-7 * major_radius.max(1.0);
            let minor_matches =
                (minor_radius - *d_minor).abs() <= 1.0e-7 * minor_radius.max(1.0);
            let to = *center - *d_center;
            let on_axis = to - *d_axis * to.dot(*d_axis);
            axis_parallel && major_matches && minor_matches && on_axis.length_squared() <= 1.0e-12
        }
        _ => false,
    }
}

impl SurfaceValue {
    /// The point-to-surface-FORM distance (the pick channel's scoring
    /// form: a plane scores |signed offset|, a cylinder scores
    /// |radial - radius|; the other families answer `None` and the
    /// caller skips them).
    pub fn form_distance(&self, p: DVec3) -> Option<f64> {
        match self {
            SurfaceValue::Plane { origin, normal, .. } => {
                let n = normal.normalize_or_zero();
                Some((p - *origin).dot(n).abs())
            }
            SurfaceValue::Cylinder { origin, axis, radius, .. } => {
                let a = axis.normalize_or_zero();
                let w = p - *origin;
                let axial = w.dot(a);
                let radial = (w - axial * a).length();
                Some((radial - *radius).abs())
            }
            _ => None,
        }
    }

    /// The world-placed cylinder frame (origin, axis, orthogonalized
    /// x, y = axis ^ x, radius) — the on-surface gate's UV frame. `None`
    /// for any non-cylinder.
    pub fn cylinder_frame(
        &self,
    ) -> Option<(DVec3, DVec3, DVec3, DVec3, f64)> {
        match self {
            SurfaceValue::Cylinder { origin, axis, ref_dir, radius } => {
                let axis = axis.normalize_or_zero();
                let x = *ref_dir - axis * ref_dir.dot(axis);
                let x = x.normalize_or_zero();
                let y = axis.cross(x);
                Some((*origin, axis, x, y, *radius))
            }
            _ => None,
        }
    }
}

impl CurveValue {
    /// The point-to-curve-FORM distance with the edge's parameter range
    /// applied in the caller's world placement (the pick channel's edge
    /// scoring: lines as finite segments, circles as full circles; the
    /// other families answer `None` and the caller skips them).
    pub fn form_distance_to(
        &self,
        world: glam::DAffine3,
        range: [f64; 2],
        p: DVec3,
    ) -> Option<f64> {
        match self {
            CurveValue::Line { origin, direction } => {
                // Finite segment: the parameter range picks the endpoints.
                let a = world.transform_point3(*origin + *direction * range[0]);
                let b = world.transform_point3(*origin + *direction * range[1]);
                let ab = b - a;
                let t = ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
                Some((p - (a + ab * t)).length())
            }
            CurveValue::Circle { center, normal, radius, .. } => {
                let c = world.transform_point3(*center);
                let n = world.transform_vector3(*normal).normalize_or_zero();
                let w = p - c;
                let axial = w.dot(n);
                let radial = (w - axial * n).length();
                Some((axial * axial + (radial - *radius) * (radial - *radius)).sqrt())
            }
            _ => None,
        }
    }
}


/// The structured outcome of the curve/plane closest-approach run (the
/// datum resolver's contract: the parallel branch's degenerate forms are
/// DISTINCT answers, not one silent failure).
#[derive(Debug, Clone, PartialEq)]
pub enum CurvePlaneOutcome {
    /// The unique crossing point.
    Meet(DVec3),
    /// The curve lies IN the plane (no unique point).
    ParallelInPlane,
    /// The curve runs parallel and never meets (the gap distance rides
    /// along for the refusal message).
    ParallelNoMeet { gap: f64 },
    /// The extrema search did not converge.
    NoConvergence,
}

/// The neutral 3x3 linear system solve (the OCCT `math_Gauss::Solve` form:
/// a non-singular square system answers its solution vector). `None` when
/// the system is singular (no unique solution) — the caller's structured
/// refusal. Glam's own inverse carries the pivot contract for the 3x3
/// scale; a non-invertible matrix answers `None`.
pub fn solve_3x3(a: glam::DMat3, b: glam::DVec3) -> Option<glam::DVec3> {
    let det = a.determinant();
    if det.abs() < 1.0e-14 {
        return None;
    }
    Some(a.inverse() * b)
}
