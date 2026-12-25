//! Product-layer curve-curve extrema utility (self-invented sampling +
//! finite-difference Newton refinement).
//!
//! NOT OCCT-aligned: this module has no `Extrema_ExtCC` anchor and is a
//! product-side convenience only. It is not part of any parity chain; the
//! product-side conveniences live in rcad-core.

use glam::DVec3;

use crate::geom_math::{Curve3, CurveEval};

/// A single local-minimum pair returned by [`extrema_curve_curve`].
#[derive(Debug, Clone)]
pub struct ExtremaPair {
    /// Parameter on the first curve at the closest approach.
    pub param1: f64,
    /// Parameter on the second curve at the closest approach.
    pub param2: f64,
    /// Point on the first curve.
    pub point1: DVec3,
    /// Point on the second curve.
    pub point2: DVec3,
    /// Euclidean distance at closest approach.
    pub distance: f64,
}

/// Collection of all local minima found between two curves.
#[derive(Debug, Clone)]
pub struct CurveCurveExtrema {
    /// All local minima, sorted by distance ascending.
    pub pairs: Vec<ExtremaPair>,
}

impl CurveCurveExtrema {
    /// Convenience: distance of the global (closest) minimum.
    /// Returns `f64::INFINITY` if no pairs were found.
    pub fn min_distance(&self) -> f64 {
        self.pairs
            .first()
            .map(|p| p.distance)
            .unwrap_or(f64::INFINITY)
    }
}

fn curve_domain(c: &Curve3) -> [f64; 2] {
    match c {
        Curve3::Line(_) => [-1e6, 1e6],
        other => other.default_domain(),
    }
}

#[inline]
fn sq_dist(c1: &Curve3, c2: &Curve3, s: f64, t: f64) -> f64 {
    (c1.point_at(s) - c2.point_at(t)).length_squared()
}

const H_CC: f64 = 1e-6; // finite-difference step

fn gradient(c1: &Curve3, c2: &Curve3, s: f64, t: f64) -> [f64; 2] {
    let p1 = c1.point_at(s);
    let p2 = c2.point_at(t);
    let diff = p1 - p2;
    let d1 = (c1.point_at(s + H_CC) - c1.point_at(s - H_CC)) / (2.0 * H_CC);
    let d2 = (c2.point_at(t + H_CC) - c2.point_at(t - H_CC)) / (2.0 * H_CC);
    [2.0 * diff.dot(d1), -2.0 * diff.dot(d2)]
}

fn hessian_diag(c1: &Curve3, c2: &Curve3, s: f64, t: f64) -> [f64; 2] {
    let d1 = (c1.point_at(s + H_CC) - c1.point_at(s - H_CC)) / (2.0 * H_CC);
    let d2 = (c2.point_at(t + H_CC) - c2.point_at(t - H_CC)) / (2.0 * H_CC);
    [
        2.0 * d1.length_squared().max(1e-30),
        2.0 * d2.length_squared().max(1e-30),
    ]
}

const MAX_ITER_CC: usize = 50;
const GRAD_TOL_CC: f64 = 1e-12;
const PARAM_TOL_CC: f64 = 1e-9;

fn newton_refine_cc(
    c1: &Curve3,
    c2: &Curve3,
    dom1: [f64; 2],
    dom2: [f64; 2],
    s0: f64,
    t0: f64,
) -> (f64, f64) {
    let mut s = s0;
    let mut t = t0;
    for _ in 0..MAX_ITER_CC {
        let g = gradient(c1, c2, s, t);
        if g[0].abs() < GRAD_TOL_CC && g[1].abs() < GRAD_TOL_CC { break; }
        let h = hessian_diag(c1, c2, s, t);
        let ds = -g[0] / h[0];
        let dt = -g[1] / h[1];
        let f0 = sq_dist(c1, c2, s, t);
        let mut alpha = 1.0;
        for _ in 0..8 {
            let ns = (s + alpha * ds).clamp(dom1[0], dom1[1]);
            let nt = (t + alpha * dt).clamp(dom2[0], dom2[1]);
            if sq_dist(c1, c2, ns, nt) < f0 {
                s = ns;
                t = nt;
                break;
            }
            alpha *= 0.5;
        }
        if (ds * alpha).abs() < PARAM_TOL_CC && (dt * alpha).abs() < PARAM_TOL_CC { break; }
    }
    (s, t)
}

/// Find all local minima of the curve-curve distance function.
///
/// `n_samples` controls the coarse grid density used to seed the Newton
/// refinement. A value of 16–32 is sufficient for most analytic curves.
/// For complex B-splines use 64+.
pub fn extrema_curve_curve(c1: &Curve3, c2: &Curve3, n_samples: usize) -> CurveCurveExtrema {
    let dom1 = curve_domain(c1);
    let dom2 = curve_domain(c2);
    let n = n_samples.max(2);

    let ss: Vec<f64> = (0..n)
        .map(|i| dom1[0] + (dom1[1] - dom1[0]) * i as f64 / (n - 1) as f64)
        .collect();
    let tt: Vec<f64> = (0..n)
        .map(|j| dom2[0] + (dom2[1] - dom2[0]) * j as f64 / (n - 1) as f64)
        .collect();

    let mut grid = vec![vec![0.0f64; n]; n];
    for (i, &s) in ss.iter().enumerate() {
        for (j, &t) in tt.iter().enumerate() {
            grid[i][j] = sq_dist(c1, c2, s, t);
        }
    }

    let mut seeds: Vec<(f64, f64)> = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let v = grid[i][j];
            let is_min = (0usize..2)
                .flat_map(|di| (0usize..2).map(move |dj| (di, dj)))
                .all(|(di, dj)| {
                    let ni = i.wrapping_add(di).wrapping_sub(1);
                    let nj = j.wrapping_add(dj).wrapping_sub(1);
                    if ni == i && nj == j { return true; }
                    if ni >= n || nj >= n { return true; }
                    grid[ni][nj] >= v
                });
            if is_min { seeds.push((ss[i], tt[j])); }
        }
    }
    for &s in &[dom1[0], dom1[1]] {
        for &t in &[dom2[0], dom2[1]] {
            seeds.push((s, t));
        }
    }

    let mut pairs: Vec<ExtremaPair> = seeds
        .iter()
        .map(|&(s0, t0)| {
            let (s, t) = newton_refine_cc(c1, c2, dom1, dom2, s0, t0);
            let p1 = c1.point_at(s);
            let p2 = c2.point_at(t);
            ExtremaPair { param1: s, param2: t, point1: p1, point2: p2, distance: (p1 - p2).length() }
        })
        .collect();

    const DEDUP_TOL: f64 = 1e-4;
    pairs.sort_by(|a, b| a.distance.partial_cmp(&b.distance).unwrap_or(std::cmp::Ordering::Equal));
    let mut kept: Vec<ExtremaPair> = Vec::new();
    'outer: for p in pairs {
        for k in &kept {
            if (p.param1 - k.param1).abs() < DEDUP_TOL && (p.param2 - k.param2).abs() < DEDUP_TOL {
                continue 'outer;
            }
        }
        kept.push(p);
    }

    CurveCurveExtrema { pairs: kept }
}

// =============================================================================
// Tests
// =============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom_math::{Circle3, Line3};

    fn line(origin: DVec3, dir: DVec3) -> Curve3 {
        Curve3::Line(Line3 { origin, direction: dir.normalize() })
    }

    fn circle(center: DVec3, normal: DVec3, radius: f64) -> Curve3 {
        Curve3::Circle(Circle3::new(center, normal, radius))
    }

    #[test]
    fn parallel_lines() {
        let c1 = line(DVec3::ZERO, DVec3::X);
        let c2 = line(DVec3::new(0.0, 3.0, 0.0), DVec3::X);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        assert!(!ex.pairs.is_empty());
        let d = ex.min_distance();
        assert!((d - 3.0).abs() < 0.01, "expected 3.0, got {d}");
    }

    #[test]
    fn skew_lines() {
        let c1 = line(DVec3::ZERO, DVec3::X);
        let c2 = line(DVec3::new(0.0, 0.0, 5.0), DVec3::Y);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        let d = ex.min_distance();
        assert!((d - 5.0).abs() < 0.01, "expected 5.0, got {d}");
    }

    #[test]
    fn line_and_circle() {
        let c1 = line(DVec3::new(5.0, 0.0, 0.0), DVec3::Z);
        let c2 = circle(DVec3::ZERO, DVec3::Z, 2.0);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        let d = ex.min_distance();
        assert!((d - 3.0).abs() < 0.05, "expected ~3.0, got {d}");
    }

    #[test]
    fn concentric_circles() {
        let c1 = circle(DVec3::ZERO, DVec3::Z, 2.0);
        let c2 = circle(DVec3::ZERO, DVec3::Z, 5.0);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        let d = ex.min_distance();
        assert!((d - 3.0).abs() < 0.01, "expected 3.0, got {d}");
    }

    #[test]
    fn intersecting_lines_have_zero_distance() {
        let c1 = line(DVec3::ZERO, DVec3::X);
        let c2 = line(DVec3::ZERO, DVec3::Y);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        let d = ex.min_distance();
        assert!(d < 0.01, "crossing lines should have distance ≈ 0, got {d}");
    }

    #[test]
    fn same_circle_has_zero_min_distance() {
        let c = circle(DVec3::ZERO, DVec3::Z, 3.0);
        let ex = extrema_curve_curve(&c, &c, 32);
        let d = ex.min_distance();
        assert!(d < 0.01, "same circle min distance should be 0, got {d}");
    }

    #[test]
    fn extrema_pairs_are_sorted_by_distance() {
        let c1 = line(DVec3::ZERO, DVec3::X);
        let c2 = circle(DVec3::ZERO, DVec3::Z, 3.0);
        let ex = extrema_curve_curve(&c1, &c2, 32);
        let distances: Vec<f64> = ex.pairs.iter().map(|p| p.distance).collect();
        for w in distances.windows(2) {
            assert!(w[0] <= w[1] + 1e-10, "pairs should be sorted ascending by distance");
        }
    }
}
