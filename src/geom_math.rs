//! The shared geometry-math language: parametric analytic surface and
//! curve carriers with their evaluation traits (the neutral vocabulary the
//! analysis lanes and the naming/matching doors speak).
//!
//! Self-owned (no kernel types): the carriers mirror the OCCT `Geom_*`
//! dataset conventions the product consumes — `SurfaceEval` is the
//! `Geom_Surface::Value/D1/D2` shape, `CurveEval` the `Geom_Curve` one.

use glam::DVec3;
use serde::{Deserialize, Serialize};

/// OCCT `Precision::Confusion()`.
pub const CONFUSION: f64 = 1.0e-7;
/// OCCT `Precision::Infinite()`.
pub const INFINITE_VALUE: f64 = 2.0e100;

/// Normalize a direction (zero vector answers zero).
fn dir_or_zero(v: DVec3) -> DVec3 {
    let n = v.length();
    if n > 0.0 {
        v / n
    } else {
        DVec3::ZERO
    }
}

/// OCCT `gp_Ax2(P, V)` / `gp_Ax3(P, V)` three-branch default X direction
/// (gp_Ax2.cxx L31-70).
fn default_x_dir(axis: DVec3) -> DVec3 {
    let normal = dir_or_zero(axis);
    let (a, b, c) = (normal.x, normal.y, normal.z);
    let (aabs, babs, cabs) = (a.abs(), b.abs(), c.abs());
    let d = if babs <= aabs && babs <= cabs {
        if aabs > cabs {
            DVec3::new(-c, 0.0, a)
        } else {
            DVec3::new(c, 0.0, -a)
        }
    } else if aabs <= babs && aabs <= cabs {
        if babs > cabs {
            DVec3::new(0.0, -c, b)
        } else {
            DVec3::new(0.0, c, -b)
        }
    } else if aabs > babs {
        DVec3::new(-b, a, 0.0)
    } else {
        DVec3::new(b, -a, 0.0)
    };
    dir_or_zero(d)
}

/// `gp_Ax2(P, N, Vx)`: the X direction is `N ^ (Vx ^ N)` (gp_Dir::CrossCrossed).
fn x_dir_from_ref(axis: DVec3, ref_dir: DVec3) -> DVec3 {
    let n = dir_or_zero(axis);
    let v = ref_dir - n * ref_dir.dot(n);
    dir_or_zero(v)
}

// ---------------------------------------------------------------------------
// Surface carriers
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Plane {
    pub origin: DVec3,
    pub normal: DVec3,
    pub u_dir: DVec3,
    pub v_dir: DVec3,
}

impl Plane {
    /// The OCCT `gp_Ax3(P, V)` default frame construction.
    pub fn new(origin: DVec3, normal: DVec3) -> Self {
        let normal = dir_or_zero(normal);
        let u_dir = default_x_dir(normal);
        let v_dir = normal.cross(u_dir);
        Plane {
            origin,
            normal,
            u_dir,
            v_dir,
        }
    }

    pub fn with_axes(origin: DVec3, normal: DVec3, u_dir: DVec3) -> Self {
        let n = dir_or_zero(normal);
        let xd = x_dir_from_ref(n, u_dir);
        let v_dir = n.cross(xd);
        Plane {
            origin,
            normal: n,
            u_dir: xd,
            v_dir,
        }
    }

    pub fn coefficients(&self) -> [f64; 4] {
        let (a, b, c) = (self.normal.x, self.normal.y, self.normal.z);
        let d = -(a * self.origin.x + b * self.origin.y + c * self.origin.z);
        [a, b, c, d]
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct CylindricalSurface {
    pub origin: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    pub ref_dir: DVec3,
    #[serde(default)]
    pub y_dir: Option<DVec3>,
}

impl CylindricalSurface {
    pub fn new(origin: DVec3, axis: DVec3, radius: f64) -> Self {
        Self {
            origin,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            ref_dir: default_x_dir(axis),
            y_dir: None,
        }
    }

    pub fn new_with_ref_dir(origin: DVec3, axis: DVec3, radius: f64, ref_dir: DVec3) -> Self {
        Self {
            origin,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            ref_dir: dir_or_zero(ref_dir),
            y_dir: None,
        }
    }

    pub fn y_axis(&self) -> DVec3 {
        match self.y_dir {
            Some(y) => y,
            None => self.axis.cross(self.ref_dir),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct SphericalSurface {
    pub center: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    pub ref_dir: DVec3,
    #[serde(default)]
    pub y_dir: Option<DVec3>,
}

impl SphericalSurface {
    pub fn new(center: DVec3, axis: DVec3, radius: f64) -> Self {
        Self {
            center,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            ref_dir: default_x_dir(axis),
            y_dir: None,
        }
    }

    pub fn new_with_ref_dir(center: DVec3, axis: DVec3, radius: f64, ref_dir: DVec3) -> Self {
        Self {
            center,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            ref_dir: dir_or_zero(ref_dir),
            y_dir: None,
        }
    }

    pub fn y_axis(&self) -> DVec3 {
        match self.y_dir {
            Some(y) => y,
            None => self.axis.cross(self.ref_dir),
        }
    }

    pub fn ref_dir_perp(&self) -> DVec3 {
        self.y_axis()
    }

    /// Spherical coordinates of a world point: longitude u in (-pi, pi],
    /// latitude v in [-pi/2, pi/2].
    pub fn world_to_uv(&self, p: DVec3) -> glam::DVec2 {
        let r = self.radius;
        if r < 1e-15 {
            return glam::DVec2::ZERO;
        }
        let w = (p - self.center) / r;
        if w.length_squared() < 1e-20 {
            return glam::DVec2::ZERO;
        }
        let w = dir_or_zero(w);
        let v = w.dot(self.axis).clamp(-1.0, 1.0).asin();
        let y_ax = self.y_axis();
        let w_t = w - self.axis * w.dot(self.axis);
        if w_t.length_squared() < 1e-12 {
            return glam::DVec2::new(0.0, v);
        }
        let w_t = dir_or_zero(w_t);
        let u = w_t.dot(y_ax).atan2(w_t.dot(self.ref_dir));
        glam::DVec2::new(u, v)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ConicalSurface {
    pub apex: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    pub half_angle_rad: f64,
    #[serde(default = "default_cone_ref_dir")]
    pub ref_dir: DVec3,
    #[serde(default)]
    pub y_dir: Option<DVec3>,
}

fn default_cone_ref_dir() -> DVec3 {
    DVec3::X
}

impl ConicalSurface {
    pub fn new(apex: DVec3, axis: DVec3, radius: f64, half_angle_rad: f64) -> Self {
        Self {
            apex,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            half_angle_rad,
            ref_dir: default_x_dir(axis),
            y_dir: None,
        }
    }

    pub fn new_with_ref_dir(
        apex: DVec3,
        axis: DVec3,
        radius: f64,
        half_angle_rad: f64,
        ref_dir: DVec3,
    ) -> Self {
        Self {
            apex,
            axis: dir_or_zero(axis),
            radius: radius.abs(),
            half_angle_rad,
            ref_dir: dir_or_zero(ref_dir),
            y_dir: None,
        }
    }

    pub fn y_axis(&self) -> DVec3 {
        match self.y_dir {
            Some(y) => y,
            None => self.axis.cross(self.ref_dir),
        }
    }

    pub fn axis_dir(&self) -> DVec3 {
        self.axis
    }

    pub fn apex_point(&self) -> DVec3 {
        let tan_half = self.half_angle_rad.tan();
        if tan_half.abs() < 1e-12 {
            self.apex
        } else {
            self.apex - self.axis * (self.radius / tan_half)
        }
    }

    pub fn axial_from_slant(&self, slant: f64) -> f64 {
        slant * self.half_angle_rad.cos()
    }

    pub fn slant_from_axial(&self, axial: f64) -> f64 {
        let cos_half = self.half_angle_rad.cos();
        if cos_half.abs() < 1e-12 {
            0.0
        } else {
            axial / cos_half
        }
    }

    pub fn radius_at_slant(&self, slant: f64) -> f64 {
        self.radius + slant * self.half_angle_rad.sin()
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ToroidalSurface {
    pub center: DVec3,
    pub axis: DVec3,
    pub ref_dir: DVec3,
    pub major_radius: f64,
    pub minor_radius: f64,
    #[serde(default)]
    pub y_dir: Option<DVec3>,
}

impl ToroidalSurface {
    pub fn new(center: DVec3, axis: DVec3, major_radius: f64, minor_radius: f64) -> Self {
        Self {
            center,
            axis: dir_or_zero(axis),
            ref_dir: default_x_dir(axis),
            major_radius: major_radius.abs(),
            minor_radius: minor_radius.abs(),
            y_dir: None,
        }
    }

    pub fn y_axis(&self) -> DVec3 {
        match self.y_dir {
            Some(y) => y,
            None => self.axis.cross(self.ref_dir),
        }
    }
}

/// The analytic surface families the product carries.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub enum Surface3 {
    Plane(Plane),
    Cylinder(CylindricalSurface),
    Sphere(SphericalSurface),
    Cone(ConicalSurface),
    Torus(ToroidalSurface),
}

// ---------------------------------------------------------------------------
// Curve carriers
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Line3 {
    pub origin: DVec3,
    pub direction: DVec3,
}

impl Line3 {
    pub fn new(origin: DVec3, direction: DVec3) -> Self {
        Self {
            origin,
            direction: dir_or_zero(direction),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Circle3 {
    pub center: DVec3,
    pub normal: DVec3,
    pub x_dir: DVec3,
    pub y_dir: DVec3,
    pub radius: f64,
}

impl Circle3 {
    /// OCCT `gp_Circ(gp_Ax2(P, N), R)` frame.
    pub fn new(center: DVec3, normal: DVec3, radius: f64) -> Self {
        let n = dir_or_zero(normal);
        let x_dir = default_x_dir(n);
        let y_dir = n.cross(x_dir);
        Self {
            center,
            normal: n,
            x_dir,
            y_dir,
            radius: radius.abs(),
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Ellipse3 {
    pub center: DVec3,
    pub normal: DVec3,
    pub major_dir: DVec3,
    pub major_radius: f64,
    pub minor_radius: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Hyperbola3 {
    pub center: DVec3,
    pub normal: DVec3,
    pub major_dir: DVec3,
    pub semi_major: f64,
    pub semi_minor: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Parabola3 {
    pub vertex: DVec3,
    pub normal: DVec3,
    pub axis_dir: DVec3,
    pub focal_param: f64,
}

/// A non-periodic (or clamped periodic) 3D B-spline curve carrier: the
/// full knot vector with multiplicities expanded, the control polygon and
/// the homogeneous weights (1.0 for non-rational).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BSplineCurve3 {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub control_points: Vec<DVec3>,
    pub weights: Vec<f64>,
    #[serde(default)]
    pub is_periodic: bool,
}

impl BSplineCurve3 {
    /// The parameter range of the clamped form: `[knots[degree],
    /// knots[knots.len()-degree-1]]`.
    pub fn domain(&self) -> [f64; 2] {
        let d = self.degree.min(self.knots.len().saturating_sub(1));
        let n = self.knots.len();
        if n <= d {
            return [0.0, 0.0];
        }
        [self.knots[d], self.knots[n - 1 - d]]
    }

    /// The reversed-parameter curve (same geometric trace, `t -> a + b - t`
    /// over the domain).
    pub fn reversed(&self) -> Self {
        let [a, b] = self.domain();
        let mut knots: Vec<f64> = self
            .knots
            .iter()
            .rev()
            .map(|k| a + b - *k)
            .collect();
        // Keep the flat knot vector monotone (mirror rounding noise).
        knots.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        let mut control_points = self.control_points.clone();
        control_points.reverse();
        let mut weights = self.weights.clone();
        if weights.len() == control_points.len() {
            weights.reverse();
        }
        Self {
            degree: self.degree,
            knots,
            control_points,
            weights,
            is_periodic: self.is_periodic,
        }
    }

    /// Cox-de Boor basis values at `u` (the non-periodic evaluation).
    fn basis(&self, u: f64) -> Vec<f64> {
        let n = self.control_points.len();
        let mut out = vec![0.0; n];
        if n == 0 {
            return out;
        }
        let d = self.degree;
        let knots = &self.knots;
        if knots.len() < n + d + 1 {
            out[0] = 1.0;
            return out;
        }
        // Find the knot span.
        let mut span = d;
        if u >= knots[n] {
            span = n - 1;
        } else if u <= knots[d] {
            span = d;
        } else {
            for i in d..n {
                if u >= knots[i] && u < knots[i + 1] {
                    span = i;
                    break;
                }
            }
        }
        let mut b = vec![0.0; d + 1];
        b[0] = 1.0;
        let mut left = vec![0.0; d + 1];
        let mut right = vec![0.0; d + 1];
        for j in 1..=d {
            left[j] = u - knots[span + 1 - j];
            right[j] = knots[span + j] - u;
            let mut saved = 0.0;
            for r in 0..j {
                let denom = right[r + 1] + left[j - r];
                let temp = if denom.abs() > 1e-300 {
                    b[r] / denom
                } else {
                    0.0
                };
                b[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            b[j] = saved;
        }
        for (i, val) in b.into_iter().enumerate() {
            let idx = span - d + i;
            if idx < n {
                out[idx] = val;
            }
        }
        out
    }

    /// Rational point at `u` (de Boor / basis blend in homogeneous form).
    pub fn point_at(&self, u: f64) -> DVec3 {
        let basis = self.basis(u);
        let mut num = DVec3::ZERO;
        let mut den = 0.0;
        for (i, b) in basis.iter().enumerate() {
            if *b == 0.0 {
                continue;
            }
            let w = self.weights.get(i).copied().unwrap_or(1.0);
            num += self.control_points[i] * (*b * w);
            den += *b * w;
        }
        if den.abs() < 1e-300 {
            self.control_points.first().copied().unwrap_or(DVec3::ZERO)
        } else {
            num / den
        }
    }
}

/// The 3D curve families the product carries.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Curve3 {
    Line(Line3),
    Circle(Circle3),
    Ellipse(Ellipse3),
    BSpline(BSplineCurve3),
    Hyperbola(Hyperbola3),
    Parabola(Parabola3),
}

// ---------------------------------------------------------------------------
// Evaluation traits
// ---------------------------------------------------------------------------

pub trait CurveEval {
    fn point_at(&self, t: f64) -> DVec3;
    fn tangent_at(&self, t: f64) -> DVec3;
    fn default_domain(&self) -> [f64; 2];
    fn is_closed(&self) -> bool {
        false
    }
    fn is_periodic(&self) -> bool {
        false
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        let h = 1e-6;
        let fp2 = self.point_at(t + 2.0 * h);
        let fp1 = self.point_at(t + h);
        let fm1 = self.point_at(t - h);
        let fm2 = self.point_at(t - 2.0 * h);
        (fm2 - 8.0 * fm1 + 8.0 * fp1 - fp2) / (12.0 * h)
    }
    fn derivative2_at(&self, t: f64) -> DVec3 {
        let h = 1e-4;
        let fp2 = self.point_at(t + 2.0 * h);
        let fp1 = self.point_at(t + h);
        let f = self.point_at(t);
        let fm1 = self.point_at(t - h);
        let fm2 = self.point_at(t - 2.0 * h);
        (-fp2 + 16.0 * fp1 - 30.0 * f + 16.0 * fm1 - fm2) / (12.0 * h * h)
    }
    fn curvature_at(&self, t: f64) -> f64 {
        let d1 = self.derivative_at(t);
        let d2 = self.derivative2_at(t);
        let speed = d1.length();
        if speed < 1e-15 {
            return 0.0;
        }
        d1.cross(d2).length() / (speed * speed * speed)
    }
}

pub trait SurfaceEval {
    fn point_at(&self, u: f64, v: f64) -> DVec3;
    fn normal_at(&self, u: f64, v: f64) -> DVec3;
    fn default_domain(&self) -> [f64; 4];
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        let eps = 1e-6;
        let p = self.point_at(u, v);
        let pu = self.point_at(u + eps, v);
        let pv = self.point_at(u, v + eps);
        (p, (pu - p) / eps, (pv - p) / eps)
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        let h = 1e-5;
        let (p, pu, pv) = self.derivatives(u, v);
        let p_up = self.point_at(u + h, v);
        let p_um = self.point_at(u - h, v);
        let p_vp = self.point_at(u, v + h);
        let p_vm = self.point_at(u, v - h);
        let p_pp = self.point_at(u + h, v + h);
        let p_pm = self.point_at(u + h, v - h);
        let p_mp = self.point_at(u - h, v + h);
        let p_mm = self.point_at(u - h, v - h);
        let h2 = h * h;
        let puu = (p_up - 2.0 * p + p_um) / h2;
        let pvv = (p_vp - 2.0 * p + p_vm) / h2;
        let puv = (p_pp - p_pm - p_mp + p_mm) / (4.0 * h2);
        (p, pu, pv, puu, pvv, puv)
    }
    fn is_u_closed(&self) -> bool {
        false
    }
    fn is_v_closed(&self) -> bool {
        false
    }
    fn is_u_periodic(&self) -> bool {
        false
    }
    fn is_v_periodic(&self) -> bool {
        false
    }
    fn u_reversed_parameter(&self, t: f64) -> f64 {
        t
    }
    fn v_reversed_parameter(&self, t: f64) -> f64 {
        t
    }
    fn u_period(&self) -> f64 {
        let d = self.default_domain();
        d[1] - d[0]
    }
    fn v_period(&self) -> f64 {
        let d = self.default_domain();
        d[3] - d[2]
    }
}

// ---------------------------------------------------------------------------
// CurveEval implementations
// ---------------------------------------------------------------------------

impl CurveEval for Line3 {
    fn point_at(&self, t: f64) -> DVec3 {
        self.origin + self.direction * t
    }
    fn tangent_at(&self, _t: f64) -> DVec3 {
        self.direction
    }
    fn derivative_at(&self, _t: f64) -> DVec3 {
        self.direction
    }
    fn derivative2_at(&self, _t: f64) -> DVec3 {
        DVec3::ZERO
    }
    fn curvature_at(&self, _t: f64) -> f64 {
        0.0
    }
    fn default_domain(&self) -> [f64; 2] {
        [-INFINITE_VALUE, INFINITE_VALUE]
    }
}

impl CurveEval for Circle3 {
    fn point_at(&self, t: f64) -> DVec3 {
        self.center + self.radius * (t.cos() * self.x_dir + t.sin() * self.y_dir)
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        dir_or_zero(-t.sin() * self.x_dir + t.cos() * self.y_dir)
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        self.radius * (-t.sin() * self.x_dir + t.cos() * self.y_dir)
    }
    fn derivative2_at(&self, t: f64) -> DVec3 {
        -(self.point_at(t) - self.center)
    }
    fn curvature_at(&self, _t: f64) -> f64 {
        if self.radius.abs() < 1e-300 {
            0.0
        } else {
            1.0 / self.radius
        }
    }
    fn default_domain(&self) -> [f64; 2] {
        [0.0, std::f64::consts::TAU]
    }
    fn is_closed(&self) -> bool {
        true
    }
    fn is_periodic(&self) -> bool {
        true
    }
}

impl CurveEval for Ellipse3 {
    fn point_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        self.center
            + self.major_radius * t.cos() * self.major_dir
            + self.minor_radius * t.sin() * y_ax
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        dir_or_zero(
            -self.major_radius * t.sin() * self.major_dir
                + self.minor_radius * t.cos() * y_ax,
        )
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        -self.major_radius * t.sin() * self.major_dir + self.minor_radius * t.cos() * y_ax
    }
    fn derivative2_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        -self.major_radius * t.cos() * self.major_dir - self.minor_radius * t.sin() * y_ax
    }
    fn default_domain(&self) -> [f64; 2] {
        [0.0, std::f64::consts::TAU]
    }
    fn is_closed(&self) -> bool {
        true
    }
    fn is_periodic(&self) -> bool {
        true
    }
}

impl CurveEval for Hyperbola3 {
    fn point_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        self.center
            + self.semi_major * t.cosh() * self.major_dir
            + self.semi_minor * t.sinh() * y_ax
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        dir_or_zero(
            self.semi_major * t.sinh() * self.major_dir
                + self.semi_minor * t.cosh() * y_ax,
        )
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        self.semi_major * t.sinh() * self.major_dir + self.semi_minor * t.cosh() * y_ax
    }
    fn derivative2_at(&self, t: f64) -> DVec3 {
        let y_ax = dir_or_zero(self.normal.cross(self.major_dir));
        self.semi_major * t.cosh() * self.major_dir + self.semi_minor * t.sinh() * y_ax
    }
    fn default_domain(&self) -> [f64; 2] {
        [-INFINITE_VALUE, INFINITE_VALUE]
    }
}

impl CurveEval for Parabola3 {
    fn point_at(&self, t: f64) -> DVec3 {
        if self.focal_param.abs() <= 1e-12 {
            return self.vertex + self.axis_dir * t;
        }
        let y_ax = dir_or_zero(self.normal.cross(self.axis_dir));
        self.vertex + self.axis_dir * (t * t / (2.0 * self.focal_param)) + y_ax * t
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        if self.focal_param.abs() <= 1e-12 {
            return dir_or_zero(self.axis_dir);
        }
        let y_ax = dir_or_zero(self.normal.cross(self.axis_dir));
        dir_or_zero(self.axis_dir * (t / self.focal_param) + y_ax)
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        if self.focal_param.abs() <= 1e-12 {
            return self.axis_dir;
        }
        let y_ax = dir_or_zero(self.normal.cross(self.axis_dir));
        self.axis_dir * (t / self.focal_param) + y_ax
    }
    fn derivative2_at(&self, _t: f64) -> DVec3 {
        if self.focal_param.abs() <= 1e-12 {
            return DVec3::ZERO;
        }
        self.axis_dir * (1.0 / self.focal_param)
    }
    fn default_domain(&self) -> [f64; 2] {
        [-INFINITE_VALUE, INFINITE_VALUE]
    }
}

impl CurveEval for BSplineCurve3 {
    fn point_at(&self, t: f64) -> DVec3 {
        BSplineCurve3::point_at(self, t)
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        dir_or_zero(self.derivative_at(t))
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        CurveEval::derivative_at(&BorrowedCurve(self), t)
    }
    fn default_domain(&self) -> [f64; 2] {
        self.domain()
    }
    fn is_closed(&self) -> bool {
        self.is_periodic
    }
    fn is_periodic(&self) -> bool {
        self.is_periodic
    }
}

/// A newtype whose `CurveEval` uses the trait's finite-difference defaults
/// over `BSplineCurve3::point_at` (avoiding the name clash between the
/// inherent rational evaluator and the trait method).
struct BorrowedCurve<'a>(&'a BSplineCurve3);

impl CurveEval for BorrowedCurve<'_> {
    fn point_at(&self, t: f64) -> DVec3 {
        BSplineCurve3::point_at(self.0, t)
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        dir_or_zero(self.derivative_at(t))
    }
    fn default_domain(&self) -> [f64; 2] {
        self.0.domain()
    }
}

impl CurveEval for Curve3 {
    fn point_at(&self, t: f64) -> DVec3 {
        match self {
            Curve3::Line(c) => c.point_at(t),
            Curve3::Circle(c) => c.point_at(t),
            Curve3::Ellipse(c) => c.point_at(t),
            Curve3::BSpline(c) => CurveEval::point_at(c, t),
            Curve3::Hyperbola(c) => c.point_at(t),
            Curve3::Parabola(c) => c.point_at(t),
        }
    }
    fn tangent_at(&self, t: f64) -> DVec3 {
        match self {
            Curve3::Line(c) => c.tangent_at(t),
            Curve3::Circle(c) => c.tangent_at(t),
            Curve3::Ellipse(c) => c.tangent_at(t),
            Curve3::BSpline(c) => CurveEval::tangent_at(c, t),
            Curve3::Hyperbola(c) => c.tangent_at(t),
            Curve3::Parabola(c) => c.tangent_at(t),
        }
    }
    fn derivative_at(&self, t: f64) -> DVec3 {
        match self {
            Curve3::Line(c) => c.derivative_at(t),
            Curve3::Circle(c) => c.derivative_at(t),
            Curve3::Ellipse(c) => c.derivative_at(t),
            Curve3::BSpline(c) => CurveEval::derivative_at(c, t),
            Curve3::Hyperbola(c) => c.derivative_at(t),
            Curve3::Parabola(c) => c.derivative_at(t),
        }
    }
    fn derivative2_at(&self, t: f64) -> DVec3 {
        match self {
            Curve3::Line(c) => c.derivative2_at(t),
            Curve3::Circle(c) => c.derivative2_at(t),
            Curve3::Ellipse(c) => c.derivative2_at(t),
            Curve3::BSpline(c) => CurveEval::derivative2_at(c, t),
            Curve3::Hyperbola(c) => c.derivative2_at(t),
            Curve3::Parabola(c) => c.derivative2_at(t),
        }
    }
    fn curvature_at(&self, t: f64) -> f64 {
        match self {
            Curve3::Line(c) => c.curvature_at(t),
            Curve3::Circle(c) => c.curvature_at(t),
            Curve3::Ellipse(c) => CurveEval::curvature_at(c, t),
            Curve3::BSpline(c) => CurveEval::curvature_at(c, t),
            Curve3::Hyperbola(c) => CurveEval::curvature_at(c, t),
            Curve3::Parabola(c) => CurveEval::curvature_at(c, t),
        }
    }
    fn default_domain(&self) -> [f64; 2] {
        match self {
            Curve3::Line(c) => c.default_domain(),
            Curve3::Circle(c) => c.default_domain(),
            Curve3::Ellipse(c) => c.default_domain(),
            Curve3::BSpline(c) => CurveEval::default_domain(c),
            Curve3::Hyperbola(c) => c.default_domain(),
            Curve3::Parabola(c) => c.default_domain(),
        }
    }
    fn is_closed(&self) -> bool {
        match self {
            Curve3::Circle(_) | Curve3::Ellipse(_) => true,
            Curve3::BSpline(c) => c.is_periodic,
            _ => false,
        }
    }
    fn is_periodic(&self) -> bool {
        match self {
            Curve3::Circle(_) | Curve3::Ellipse(_) => true,
            Curve3::BSpline(c) => c.is_periodic,
            _ => false,
        }
    }
}

// ---------------------------------------------------------------------------
// SurfaceEval implementations
// ---------------------------------------------------------------------------

impl SurfaceEval for Plane {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        self.origin + self.u_dir * u + self.v_dir * v
    }
    fn normal_at(&self, _u: f64, _v: f64) -> DVec3 {
        dir_or_zero(self.u_dir.cross(self.v_dir))
    }
    fn default_domain(&self) -> [f64; 4] {
        [
            -INFINITE_VALUE,
            INFINITE_VALUE,
            -INFINITE_VALUE,
            INFINITE_VALUE,
        ]
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        (self.point_at(u, v), self.u_dir, self.v_dir)
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        (
            self.point_at(u, v),
            self.u_dir,
            self.v_dir,
            DVec3::ZERO,
            DVec3::ZERO,
            DVec3::ZERO,
        )
    }
}

impl SurfaceEval for CylindricalSurface {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        self.origin + self.radius * (u.cos() * x + u.sin() * y) + self.axis * v
    }
    fn normal_at(&self, u: f64, _v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        dir_or_zero(u.cos() * x + u.sin() * y)
    }
    fn default_domain(&self) -> [f64; 4] {
        [0.0, std::f64::consts::TAU, -INFINITE_VALUE, INFINITE_VALUE]
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let p = self.origin + self.radius * (cu * x + su * y) + self.axis * v;
        let dpu = self.radius * (-su * x + cu * y);
        (p, dpu, self.axis)
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let p = self.origin + self.radius * (cu * x + su * y) + self.axis * v;
        let dpu = self.radius * (-su * x + cu * y);
        let d2u = -self.radius * (cu * x + su * y);
        (p, dpu, self.axis, d2u, DVec3::ZERO, DVec3::ZERO)
    }
    fn is_u_closed(&self) -> bool {
        true
    }
    fn is_u_periodic(&self) -> bool {
        true
    }
    fn u_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::TAU - t
    }
}

impl SurfaceEval for SphericalSurface {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        let r = self.radius * v.cos();
        let a3 = self.radius * v.sin();
        self.center + (u.cos() * x + u.sin() * y) * r + self.axis * a3
    }
    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        dir_or_zero(self.point_at(u, v) - self.center)
    }
    fn default_domain(&self) -> [f64; 4] {
        [
            0.0,
            std::f64::consts::TAU,
            -std::f64::consts::FRAC_PI_2,
            std::f64::consts::FRAC_PI_2,
        ]
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let radial = cu * x + su * y;
        let p = self.center + self.radius * (cv * radial + sv * self.axis);
        let dpu = self.radius * cv * (-su * x + cu * y);
        let dpv = self.radius * (-sv * radial + cv * self.axis);
        (p, dpu, dpv)
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let radial = cu * x + su * y;
        let p = self.center + self.radius * (cv * radial + sv * self.axis);
        let dpu = self.radius * cv * (-su * x + cu * y);
        let dpv = self.radius * (-sv * radial + cv * self.axis);
        let d2u = self.radius * cv * (-cu * x - su * y);
        let duv = -self.radius * sv * (-su * x + cu * y);
        let d2v = -(p - self.center);
        (p, dpu, dpv, d2u, d2v, duv)
    }
    fn is_u_closed(&self) -> bool {
        true
    }
    fn is_u_periodic(&self) -> bool {
        true
    }
    fn u_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::TAU - t
    }
    fn v_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::PI - t
    }
}

impl SurfaceEval for ConicalSurface {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        let radial = self.radius_at_slant(v);
        let axial = self.axial_from_slant(v);
        self.apex
            + self.axis * axial
            + (u.cos() * x + u.sin() * y) * radial
    }
    fn normal_at(&self, u: f64, _v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        let radial = u.cos() * x + u.sin() * y;
        let half = self.half_angle_rad;
        dir_or_zero(radial * half.cos() - self.axis * half.sin())
    }
    fn default_domain(&self) -> [f64; 4] {
        [0.0, std::f64::consts::TAU, -INFINITE_VALUE, INFINITE_VALUE]
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let radial = self.radius_at_slant(v);
        let axial = self.axial_from_slant(v);
        let half = self.half_angle_rad;
        let r_vec = cu * x + su * y;
        let p = self.apex + self.axis * axial + r_vec * radial;
        let dpu = radial * (-su * x + cu * y);
        let dpv = self.axis * half.cos() + r_vec * half.sin();
        (p, dpu, dpv)
    }
    fn is_u_closed(&self) -> bool {
        true
    }
    fn is_u_periodic(&self) -> bool {
        true
    }
    fn u_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::TAU - t
    }
    fn v_reversed_parameter(&self, t: f64) -> f64 {
        -t
    }
}

impl SurfaceEval for ToroidalSurface {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        let a_r = self.major_radius + self.minor_radius * v.cos();
        let a3 = self.minor_radius * v.sin();
        self.center
            + (u.cos() * x + u.sin() * y) * a_r
            + self.axis * a3
    }
    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        let x = self.ref_dir;
        let y = self.y_axis();
        let radial = dir_or_zero(u.cos() * x + u.sin() * y);
        dir_or_zero(radial * v.cos() + self.axis * v.sin())
    }
    fn default_domain(&self) -> [f64; 4] {
        [0.0, std::f64::consts::TAU, 0.0, std::f64::consts::TAU]
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let r1 = self.minor_radius * cv;
        let r2 = self.minor_radius * sv;
        let rr = self.major_radius + r1;
        let radial = cu * x + su * y;
        let tangent_u = -su * x + cu * y;
        let p = self.center + radial * rr + self.axis * r2;
        let dpu = tangent_u * rr;
        let dpv = radial * (-r2) + self.axis * r1;
        (p, dpu, dpv)
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        let x = self.ref_dir;
        let y = self.y_axis();
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let r1 = self.minor_radius * cv;
        let r2 = self.minor_radius * sv;
        let rr = self.major_radius + r1;
        let radial = cu * x + su * y;
        let tangent_u = -su * x + cu * y;
        let p = self.center + radial * rr + self.axis * r2;
        let dpu = tangent_u * rr;
        let dpv = -radial * r2 + self.axis * r1;
        let d2u = -radial * rr;
        let d2v = -radial * r1 - self.axis * r2;
        let duv = -tangent_u * r2;
        (p, dpu, dpv, d2u, d2v, duv)
    }
    fn is_u_closed(&self) -> bool {
        true
    }
    fn is_u_periodic(&self) -> bool {
        true
    }
    fn is_v_closed(&self) -> bool {
        true
    }
    fn is_v_periodic(&self) -> bool {
        true
    }
    fn u_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::TAU - t
    }
    fn v_reversed_parameter(&self, t: f64) -> f64 {
        std::f64::consts::TAU - t
    }
}

impl SurfaceEval for Surface3 {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        match self {
            Surface3::Plane(s) => s.point_at(u, v),
            Surface3::Cylinder(s) => s.point_at(u, v),
            Surface3::Sphere(s) => s.point_at(u, v),
            Surface3::Cone(s) => s.point_at(u, v),
            Surface3::Torus(s) => s.point_at(u, v),
        }
    }
    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        match self {
            Surface3::Plane(s) => s.normal_at(u, v),
            Surface3::Cylinder(s) => s.normal_at(u, v),
            Surface3::Sphere(s) => s.normal_at(u, v),
            Surface3::Cone(s) => s.normal_at(u, v),
            Surface3::Torus(s) => s.normal_at(u, v),
        }
    }
    fn default_domain(&self) -> [f64; 4] {
        match self {
            Surface3::Plane(s) => s.default_domain(),
            Surface3::Cylinder(s) => s.default_domain(),
            Surface3::Sphere(s) => s.default_domain(),
            Surface3::Cone(s) => s.default_domain(),
            Surface3::Torus(s) => s.default_domain(),
        }
    }
    fn derivatives(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3) {
        match self {
            Surface3::Plane(s) => s.derivatives(u, v),
            Surface3::Cylinder(s) => s.derivatives(u, v),
            Surface3::Sphere(s) => s.derivatives(u, v),
            Surface3::Cone(s) => s.derivatives(u, v),
            Surface3::Torus(s) => s.derivatives(u, v),
        }
    }
    fn derivatives2(&self, u: f64, v: f64) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        match self {
            Surface3::Plane(s) => s.derivatives2(u, v),
            Surface3::Cylinder(s) => s.derivatives2(u, v),
            Surface3::Sphere(s) => s.derivatives2(u, v),
            Surface3::Cone(s) => s.derivatives(u, v).into_six(),
            Surface3::Torus(s) => s.derivatives2(u, v),
        }
    }
    fn is_u_closed(&self) -> bool {
        match self {
            Surface3::Plane(_) => false,
            Surface3::Cylinder(_) | Surface3::Sphere(_) | Surface3::Cone(_) | Surface3::Torus(_) => {
                true
            }
        }
    }
    fn is_v_closed(&self) -> bool {
        matches!(self, Surface3::Torus(_))
    }
    fn is_u_periodic(&self) -> bool {
        self.is_u_closed()
    }
    fn is_v_periodic(&self) -> bool {
        matches!(self, Surface3::Torus(_))
    }
}

trait IntoSix {
    fn into_six(self) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3);
}

impl IntoSix for (DVec3, DVec3, DVec3) {
    fn into_six(self) -> (DVec3, DVec3, DVec3, DVec3, DVec3, DVec3) {
        (self.0, self.1, self.2, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO)
    }
}

// ---------------------------------------------------------------------------
// Differential geometry
// ---------------------------------------------------------------------------

pub fn principal_curvatures(surface: &Surface3, _u: f64, v: f64) -> (f64, f64) {
    match surface {
        Surface3::Plane(_) => (0.0, 0.0),
        Surface3::Cylinder(cyl) => (1.0 / cyl.radius, 0.0),
        Surface3::Sphere(sph) => {
            let k = 1.0 / sph.radius;
            (k, k)
        }
        Surface3::Cone(cone) => {
            let alpha = cone.half_angle_rad;
            let r_at = (v * alpha.sin()).abs();
            if r_at < 1e-12 {
                (f64::INFINITY, 0.0)
            } else {
                (alpha.sin() / r_at, 0.0)
            }
        }
        Surface3::Torus(tor) => {
            let r = tor.minor_radius;
            let big_r = tor.major_radius;
            let cos_v = v.cos();
            let k1 = 1.0 / r;
            let k2 = cos_v / (big_r + r * cos_v);
            if k1.abs() >= k2.abs() {
                (k1, k2)
            } else {
                (k2, k1)
            }
        }
    }
}

pub fn gaussian_curvature(surface: &Surface3, u: f64, v: f64) -> f64 {
    let (k1, k2) = principal_curvatures(surface, u, v);
    k1 * k2
}

pub fn mean_curvature(surface: &Surface3, u: f64, v: f64) -> f64 {
    let (k1, k2) = principal_curvatures(surface, u, v);
    (k1 + k2) * 0.5
}
