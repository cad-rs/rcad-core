//! The neutral curve extrema math: the curve/plane crossing estimate and
//! the curve/curve closest-approach estimate over the analytic
//! [`CurveValue`] carriers.
//!
//! This is the backend-neutral twin of the kernel chain's
//! `ExtremaExtCS` / `Extrema_ExtCC` reads that the datum resolver's
//! two-feature point forms consume: the Thrivima backend arm answers
//! through these functions (the analytic kinds exact, the rest
//! numerically refined over the parameter range).

use glam::DVec3;

use crate::geom_value::{CurvePlaneOutcome, CurveValue};

/// A sub-nanometre parameter gate for the parallel branches (the kernel
/// `1e-7` convergence bound carried over the same units).
const PARALLEL_TOL: f64 = 1.0e-7;

/// The curve/plane outcome over one trimmed curve: a non-parallel curve
/// answers its closest approach to the plane (the unique crossing when
/// one lies in range); the parallel branch distinguishes the in-plane
/// degeneracy from the never-meets gap.
pub fn edge_plane_outcome(
    curve: &CurveValue,
    range: [f64; 2],
    plane_origin: DVec3,
    plane_normal: DVec3,
) -> Option<CurvePlaneOutcome> {
    let n = plane_normal.normalize_or_zero();
    if n.length_squared() < 0.5 {
        return None;
    }
    match curve {
        CurveValue::Line { origin, direction } => {
            let k = n.dot(*origin - plane_origin);
            let dn = n.dot(*direction);
            if dn.abs() <= 1.0e-14 * direction.length().max(1.0) {
                let gap = k.abs();
                return Some(if gap <= PARALLEL_TOL {
                    CurvePlaneOutcome::ParallelInPlane
                } else {
                    CurvePlaneOutcome::ParallelNoMeet { gap }
                });
            }
            let t = (-k / dn).clamp(range[0], range[1]);
            Some(CurvePlaneOutcome::Meet(*origin + *direction * t))
        }
        CurveValue::Circle {
            center,
            normal,
            x_dir,
            radius,
        } => circle_plane(*center, *normal, *x_dir, *radius, range, plane_origin, n),
        _ => numeric_plane(curve, range, plane_origin, n),
    }
}

#[allow(clippy::too_many_arguments)]
fn circle_plane(
    center: DVec3,
    normal: DVec3,
    x_dir: DVec3,
    radius: f64,
    range: [f64; 2],
    plane_origin: DVec3,
    n: DVec3,
) -> Option<CurvePlaneOutcome> {
    let y_dir = normal.cross(x_dir);
    let k = n.dot(center - plane_origin);
    let a = radius * n.dot(x_dir);
    let b = radius * n.dot(y_dir);
    let m = (a * a + b * b).sqrt();
    if m <= 1.0e-14 * radius.max(1.0) {
        return Some(if k.abs() <= PARALLEL_TOL {
            CurvePlaneOutcome::ParallelInPlane
        } else {
            CurvePlaneOutcome::ParallelNoMeet { gap: k.abs() }
        });
    }
    // Signed distance along the circle: f(t) = k + m*cos(t - phi).
    let phi = b.atan2(a);
    let tau = std::f64::consts::TAU;
    let point_at = |t: f64| -> DVec3 {
        center + radius * (t.cos() * x_dir + t.sin() * y_dir)
    };
    let c = -k / m;
    if c.abs() <= 1.0 {
        let d = c.clamp(-1.0, 1.0).acos();
        // Both roots, shifted into the trimmed range by whole turns.
        for base in [phi + d, phi - d] {
            let mut t = base;
            let mut tries = 0;
            while t < range[0] - 1.0e-12 && tries < 16 {
                t += tau;
                tries += 1;
            }
            if t <= range[1] + 1.0e-12 {
                return Some(CurvePlaneOutcome::Meet(point_at(t.clamp(range[0], range[1]))));
            }
        }
    }
    // No in-range crossing: the closest approach on the trimmed arc is one
    // of the arc ends or the extrema of f (t = phi + k*pi).
    let mut best_t = range[0];
    let mut best = f64::INFINITY;
    let mut consider = |t: f64| {
        let v = (k + m * (t - phi).cos()).abs();
        if v < best {
            best = v;
            best_t = t;
        }
    };
    consider(range[0]);
    consider(range[1]);
    for base in [phi, phi + std::f64::consts::PI] {
        let mut t = base;
        let mut tries = 0;
        while t < range[0] && tries < 16 {
            t += tau;
            tries += 1;
        }
        if t <= range[1] {
            consider(t);
        }
    }
    Some(CurvePlaneOutcome::Meet(point_at(best_t)))
}

/// The numeric branch for the remaining analytic kinds: sample, detect
/// the parallel case, bisect a sign change or refine the local minimum.
fn numeric_plane(
    curve: &CurveValue,
    range: [f64; 2],
    plane_origin: DVec3,
    n: DVec3,
) -> Option<CurvePlaneOutcome> {
    let g = |t: f64| -> Option<f64> { curve.point_at(t).map(|p| n.dot(p - plane_origin)) };
    let samples = 64usize;
    let mut ts = Vec::with_capacity(samples + 1);
    let mut gs = Vec::with_capacity(samples + 1);
    for i in 0..=samples {
        let t = range[0] + (range[1] - range[0]) * (i as f64 / samples as f64);
        let v = g(t)?;
        ts.push(t);
        gs.push(v);
    }
    let (mut mn, mut mx) = (f64::INFINITY, f64::NEG_INFINITY);
    for &v in &gs {
        mn = mn.min(v);
        mx = mx.max(v);
    }
    if (mx - mn).abs() <= 1.0e-10 {
        // Constant signed distance: the curve runs parallel to the plane.
        let gap = (0.5 * (mn + mx)).abs();
        return Some(if gap <= PARALLEL_TOL {
            CurvePlaneOutcome::ParallelInPlane
        } else {
            CurvePlaneOutcome::ParallelNoMeet { gap }
        });
    }
    // A sign change brackets a crossing: bisect it.
    for i in 0..samples {
        if gs[i] * gs[i + 1] <= 0.0 {
            let (mut lo, mut hi) = (ts[i], ts[i + 1]);
            let mut f_lo = gs[i];
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                let f_mid = g(mid)?;
                if f_lo * f_mid <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                    f_lo = f_mid;
                }
            }
            let p = curve.point_at(0.5 * (lo + hi))?;
            return Some(CurvePlaneOutcome::Meet(p));
        }
    }
    // No crossing: golden-section the minimum |g| around the best sample.
    let mut best_i = 0usize;
    for i in 1..gs.len() {
        if gs[i].abs() < gs[best_i].abs() {
            best_i = i;
        }
    }
    let lo = if best_i == 0 { ts[0] } else { ts[best_i - 1] };
    let hi = if best_i == samples { ts[samples] } else { ts[best_i + 1] };
    let (t_best, _) = golden_min(lo, hi, 1.0e-12, |t| g(t).map(f64::abs).unwrap_or(f64::INFINITY));
    let p = curve.point_at(t_best)?;
    Some(CurvePlaneOutcome::Meet(p))
}

/// The closest approach between two trimmed curves: the pair of closest
/// points and their distance. Line/line pairs are exact; the rest refine
/// from a sampling seed.
pub fn closest_curves(
    c1: &CurveValue,
    r1: [f64; 2],
    c2: &CurveValue,
    r2: [f64; 2],
) -> Option<(DVec3, DVec3, f64)> {
    match (c1, c2) {
        (
            CurveValue::Line { origin: o1, direction: d1 },
            CurveValue::Line { origin: o2, direction: d2 },
        ) => {
            Some(closest_segment_segment(
                *o1 + *d1 * r1[0],
                *o1 + *d1 * r1[1],
                *o2 + *d2 * r2[0],
                *o2 + *d2 * r2[1],
            ))
        }
        _ => numeric_closest(c1, r1, c2, r2),
    }
}

/// The closest points of two segments (Ericson's clamped form).
fn closest_segment_segment(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> (DVec3, DVec3, f64) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let eps = 1.0e-24;
    let (s, t);
    if a <= eps && e <= eps {
        return (p1, p2, p1.distance(p2));
    }
    if a <= eps {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else if e <= eps {
        t = 0.0;
        s = (-d1.dot(r) / a).clamp(0.0, 1.0);
    } else {
        let b = d1.dot(d2);
        let c = d1.dot(r);
        let denom = a * e - b * b;
        let mut ss = if denom > eps {
            ((b * f - c * e) / denom).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let mut tt = (b * ss + f) / e;
        if tt < 0.0 {
            tt = 0.0;
            ss = (-c / a).clamp(0.0, 1.0);
        } else if tt > 1.0 {
            tt = 1.0;
            ss = ((b - c) / a).clamp(0.0, 1.0);
        }
        s = ss;
        t = tt;
    }
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1, c2, c1.distance(c2))
}

/// Sampling + alternating golden-section refinement for the non-line
/// curve pairs (circle/ellipse rows and their mixes).
fn numeric_closest(
    c1: &CurveValue,
    r1: [f64; 2],
    c2: &CurveValue,
    r2: [f64; 2],
) -> Option<(DVec3, DVec3, f64)> {
    let n = 24usize;
    let mut s_best = 0.0;
    let mut t_best = 0.0;
    let mut d_best = f64::INFINITY;
    for i in 0..=n {
        let s = r1[0] + (r1[1] - r1[0]) * (i as f64 / n as f64);
        let p = c1.point_at(s)?;
        for j in 0..=n {
            let t = r2[0] + (r2[1] - r2[0]) * (j as f64 / n as f64);
            let q = c2.point_at(t)?;
            let d = p.distance_squared(q);
            if d < d_best {
                d_best = d;
                s_best = s;
                t_best = t;
            }
        }
    }
    let ds = (r1[1] - r1[0]) / n as f64;
    let dt = (r2[1] - r2[0]) / n as f64;
    for _ in 0..24 {
        let t = t_best;
        let q = c2.point_at(t)?;
        let (lo, hi) = ((s_best - ds).max(r1[0]), (s_best + ds).min(r1[1]));
        let (s_new, _) = golden_min(lo, hi, 1.0e-13, |s| {
            c1.point_at(s)
                .map(|p| p.distance_squared(q))
                .unwrap_or(f64::INFINITY)
        });
        s_best = s_new;
        let s = s_best;
        let p = c1.point_at(s)?;
        let (lo, hi) = ((t_best - dt).max(r2[0]), (t_best + dt).min(r2[1]));
        let (t_new, _) = golden_min(lo, hi, 1.0e-13, |t| {
            c2.point_at(t)
                .map(|q| p.distance_squared(q))
                .unwrap_or(f64::INFINITY)
        });
        t_best = t_new;
    }
    let p = c1.point_at(s_best)?;
    let q = c2.point_at(t_best)?;
    Some((p, q, p.distance(q)))
}

/// Golden-section minimization on `[lo, hi]` (the unimodal bracket the
/// sampling provides).
fn golden_min(lo: f64, hi: f64, tol: f64, f: impl Fn(f64) -> f64) -> (f64, f64) {
    if !(hi > lo) {
        return (lo, f(lo));
    }
    let inv_phi = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut a = lo;
    let mut b = hi;
    let mut c = b - inv_phi * (b - a);
    let mut d = a + inv_phi * (b - a);
    let mut fc = f(c);
    let mut fd = f(d);
    for _ in 0..200 {
        if (b - a).abs() <= tol * (1.0 + a.abs() + b.abs()) {
            break;
        }
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - inv_phi * (b - a);
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + inv_phi * (b - a);
            fd = f(d);
        }
    }
    let t = 0.5 * (a + b);
    (t, f(t))
}
