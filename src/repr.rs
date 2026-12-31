//! The backend dispatch form of a body's geometry — the
//! kernel-replaceability **mechanism** (the semantics live in
//! [`crate::backend`]).
//!
//! One arm per backend. Today: the Thrivima OCCT payload, SolidCore, and the
//! triangle-soup display backend. A new backend adds its arm here and honors
//! the same contract.

use std::sync::MutexGuard;

use crate::Body;

/// The geometry representation a [`Body`](crate::Body) carries.
#[derive(Debug)]
pub enum ShapeRepr {
    /// The OCCT backend over the Thrivima port (the incoming
    /// implementation — the payload is the Thrivima roots; the doors read
    /// through `crate::thrivima_bridge`).
    OcctRust(crate::occt_payload::OcctRustPayload),
    /// The triangle-soup backend: display-level geometry with NO topology
    /// (each triangle is its own face; vertices, edges and booleans do not
    /// exist here). Measures answer the exact triangle integrals; the
    /// topology doors answer empty and the boolean doors refuse.
    Soup(TriangleSoup),
    /// The second backend (SolidCore, the SMLib Rust port): a full B-rep
    /// kernel with its own topology arena (`crate::SolidCoreBrep`).
    SolidCore(crate::SolidCoreBrep),
}

impl ShapeRepr {
    /// The Thrivima payload form, for the Thrivima arm's dispatch sites.
    pub fn as_occt_rust(&self) -> Option<&crate::occt_payload::OcctRustPayload> {
        match self {
            Self::OcctRust(payload) => Some(payload),
            _ => None,
        }
    }

    /// Mutable Thrivima payload form (the transform write-back).
    pub fn as_occt_rust_mut(&mut self) -> Option<&mut crate::occt_payload::OcctRustPayload> {
        match self {
            Self::OcctRust(payload) => Some(payload),
            _ => None,
        }
    }

    /// The soup form, for the soup-backend doors.
    pub fn as_soup(&self) -> Option<&TriangleSoup> {
        match self {
            Self::SolidCore(_) | Self::OcctRust(_) => None,
            Self::Soup(soup) => Some(soup),
        }
    }

    /// Mutable soup form (the transform write-back).
    pub fn as_soup_mut(&mut self) -> Option<&mut TriangleSoup> {
        match self {
            Self::SolidCore(_) | Self::OcctRust(_) => None,
            Self::Soup(soup) => Some(soup),
        }
    }

    /// The SolidCore form, for the solidcore adapter door ([`crate::solidcore`]).
    /// `None` means the body carries another backend's geometry.
    pub fn as_solidcore(&self) -> Option<&crate::SolidCoreBrep> {
        match self {
            Self::SolidCore(brep) => Some(brep),
            _ => None,
        }
    }

    /// Mutable SolidCore form (the transform write-back).
    pub fn as_solidcore_mut(&mut self) -> Option<&mut crate::SolidCoreBrep> {
        match self {
            Self::SolidCore(brep) => Some(brep),
            _ => None,
        }
    }
}

/// The triangle-soup backend payload (f64 nodes per the geometry
/// convention; the GPU upload casts to f32).
#[derive(Debug, Clone)]
pub struct TriangleSoup {
    /// Node positions.
    pub nodes: Vec<glam::DVec3>,
    /// Closed triples of node indices. The integrals assume a consistently
    /// wound, closed soup (an open soup's volume is not defined).
    pub triangles: Vec<[u32; 3]>,
}

impl TriangleSoup {
    fn node(&self, i: u32) -> glam::DVec3 {
        self.nodes[i as usize]
    }

    /// The divergence-theorem signed volume: `Σ dot(v0, cross(v1, v2)) / 6`
    /// over the triangles. Positive for a consistently outward-wound closed
    /// soup.
    pub fn signed_volume(&self) -> f64 {
        let mut v = 0.0;
        for t in &self.triangles {
            let (a, b, c) = (self.node(t[0]), self.node(t[1]), self.node(t[2]));
            v += a.dot(b.cross(c));
        }
        v / 6.0
    }

    /// The triangle area sum (exact for the soup — there is no curved
    /// surface to approximate).
    pub fn area(&self) -> f64 {
        let mut a = 0.0;
        for t in &self.triangles {
            let (p0, p1, p2) = (self.node(t[0]), self.node(t[1]), self.node(t[2]));
            a += 0.5 * (p1 - p0).cross(p2 - p0).length();
        }
        a
    }

    /// The volume-weighted centroid (the tetrahedra fan from the origin).
    /// Answers the origin for an empty soup.
    pub fn centroid(&self) -> glam::DVec3 {
        let mut vol6 = 0.0;
        let mut acc = glam::DVec3::ZERO;
        for t in &self.triangles {
            let (a, b, c) = (self.node(t[0]), self.node(t[1]), self.node(t[2]));
            let w = a.dot(b.cross(c));
            vol6 += w;
            acc += w * (a + b + c);
        }
        if vol6.abs() < 1e-300 {
            glam::DVec3::ZERO
        } else {
            acc / (vol6 * 4.0)
        }
    }

    /// The node min/max corners; `None` for an empty soup.
    pub fn bounds(&self) -> Option<(glam::DVec3, glam::DVec3)> {
        let mut it = self.nodes.iter();
        let first = *it.next()?;
        let (mut mn, mut mx) = (first, first);
        for p in it {
            mn = mn.min(*p);
            mx = mx.max(*p);
        }
        Some((mn, mx))
    }

    /// The second-moment matrix about the ORIGIN and the total (signed)
    /// volume — per tetrahedron `(0, a, b, c)` with `w = det / 6`:
    /// `S = (w / 20) (M Mᵀ + s sᵀ)` with `M = [a b c]`, `s = a + b + c`
    /// (the unit-tetra anchors `∫x² = 1/60`, `∫xy = 1/120` pin the form).
    fn second_moment_origin(&self) -> (glam::DVec3, [[f64; 3]; 3], f64) {
        let mut vol = 0.0;
        let mut moment = glam::DVec3::ZERO;
        let mut s_mat = [[0.0f64; 3]; 3];
        for t in &self.triangles {
            let (a, b, c) = (self.node(t[0]), self.node(t[1]), self.node(t[2]));
            let w = a.dot(b.cross(c)) / 6.0;
            let s = a + b + c;
            vol += w;
            moment += w * s;
            let m = [a, b, c];
            for i in 0..3 {
                for j in 0..3 {
                    let mut mm = 0.0;
                    for k in 0..3 {
                        mm += m[k][i] * m[k][j];
                    }
                    s_mat[i][j] += (w / 20.0) * (mm + s[i] * s[j]);
                }
            }
        }
        // The centroid is Σw·s / (4V) — the volume division is part of the
        // answer (the unit-cube anchor hides a missing division: at V = 1
        // the two forms coincide; at any other scale the parallel-axis
        // shift below amplifies the error into garbage moments).
        let centroid = if vol.abs() < 1e-300 {
            glam::DVec3::ZERO
        } else {
            moment / (4.0 * vol)
        };
        (centroid, s_mat, vol)
    }

    /// The geometric inertia tensor about the centroid at unit density
    /// (the [`backend::InertiaTensor`](crate::backend::InertiaTensor)
    /// vocabulary, mm⁵ — parallel axis over the origin second moments).
    pub fn inertia_about_centroid(&self) -> crate::backend::InertiaTensor {
        let (centroid, mut s, vol) = self.second_moment_origin();
        // Shift to the centroid: S_cent = S - V c cᵀ.
        for i in 0..3 {
            for j in 0..3 {
                s[i][j] -= vol * centroid[i] * centroid[j];
            }
        }
        // I = tr(S) Id - S: the diagonal keeps the trace gap, the
        // off-diagonals negate.
        let trace = s[0][0] + s[1][1] + s[2][2];
        crate::backend::InertiaTensor {
            ixx: trace - s[0][0],
            iyy: trace - s[1][1],
            izz: trace - s[2][2],
            ixy: -s[0][1],
            ixz: -s[0][2],
            iyz: -s[1][2],
        }
    }
}

/// The raw repr lock: the lib.rs dispatch sites match on the arm through it.
pub(crate) fn lock_repr(body: &Body) -> std::sync::MutexGuard<'_, ShapeRepr> {
    body.repr.lock().unwrap_or_else(|p| p.into_inner())
}

/// Eigen-decompose a symmetric 3x3 (row-major) into ascending eigenvalues
/// (Jacobi sweeps — the soup backend's principal moments; exact to f64
/// roundoff for the near-degenerate cases the symmetry flag keys on).
pub(crate) fn eigensym3(m: &[f64; 9]) -> [f64; 3] {
    let mut a = *m;
    let mut v = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for _ in 0..64 {
        // The largest off-diagonal magnitude.
        let (mut p, mut q) = (0usize, 1usize);
        let mut off = 0.0f64;
        for i in 0..3 {
            for j in (i + 1)..3 {
                if a[i * 3 + j].abs() > off {
                    off = a[i * 3 + j].abs();
                    (p, q) = (i, j);
                }
            }
        }
        if off < 1e-300 {
            break;
        }
        let (app, aqq, apq) = (a[p * 3 + p], a[q * 3 + q], a[p * 3 + q]);
        if apq.abs() < f64::EPSILON * (app.abs() + aqq.abs()) {
            break;
        }
        let theta = (aqq - app) / (2.0 * apq);
        let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
        let c = 1.0 / (t * t + 1.0).sqrt();
        let s = t * c;
        for k in 0..3 {
            let (akp, akq) = (a[k * 3 + p], a[k * 3 + q]);
            a[k * 3 + p] = c * akp - s * akq;
            a[k * 3 + q] = s * akp + c * akq;
        }
        for k in 0..3 {
            let (apk, aqk) = (a[p * 3 + k], a[q * 3 + k]);
            a[p * 3 + k] = c * apk - s * aqk;
            a[q * 3 + k] = s * apk + c * aqk;
        }
        for k in 0..3 {
            let (vk, vk2) = (v[k * 3 + p], v[k * 3 + q]);
            v[k * 3 + p] = c * vk - s * vk2;
            v[k * 3 + q] = s * vk + c * vk2;
        }
    }
    let mut e = [a[0], a[4], a[8]];
    e.sort_by(|x, y| x.partial_cmp(y).unwrap());
    let _ = v;
    e
}

/// The poisoned-tolerant lock dereferencing to the soup payload (the
/// soup-backend dispatch sites in lib.rs).
pub(crate) struct SoupGuard<'a> {
    guard: MutexGuard<'a, ShapeRepr>,
}

impl std::ops::Deref for SoupGuard<'_> {
    type Target = TriangleSoup;
    fn deref(&self) -> &Self::Target {
        self.guard
            .as_soup()
            .expect("the soup door on a non-soup body")
    }
}

impl std::ops::DerefMut for SoupGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.guard
            .as_soup_mut()
            .expect("the soup door on a non-soup body")
    }
}

/// The OcctRust guard (the Thrivima payload deref — the backend arm's
/// dispatch sites).
pub(crate) struct OcctRustGuard<'a> {
    guard: MutexGuard<'a, ShapeRepr>,
}

impl std::ops::Deref for OcctRustGuard<'_> {
    type Target = crate::occt_payload::OcctRustPayload;
    fn deref(&self) -> &Self::Target {
        self.guard
            .as_occt_rust()
            .expect("the occt_rust door on a non-OcctRust body")
    }
}

impl std::ops::DerefMut for OcctRustGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.guard
            .as_occt_rust_mut()
            .expect("the occt_rust door on a non-OcctRust body")
    }
}

/// Lock a body's shape for OcctRust-form access (the Thrivima arm's
/// dispatch sites).
pub(crate) fn lock_occt_rust(body: &Body) -> OcctRustGuard<'_> {
    OcctRustGuard {
        guard: body.repr.lock().unwrap_or_else(|p| p.into_inner()),
    }
}

/// Lock a body's shape for soup-form access.
pub(crate) fn lock_soup(body: &Body) -> SoupGuard<'_> {
    SoupGuard {
        guard: body.repr.lock().unwrap_or_else(|p| p.into_inner()),
    }
}

/// The poisoned-tolerant lock dereferencing to the SolidCore payload (the
/// solidcore-arm dispatch sites in lib.rs).
pub(crate) struct SolidCoreGuard<'a> {
    guard: MutexGuard<'a, ShapeRepr>,
}

impl std::ops::Deref for SolidCoreGuard<'_> {
    type Target = crate::SolidCoreBrep;
    fn deref(&self) -> &Self::Target {
        self.guard
            .as_solidcore()
            .expect("the solidcore door on a non-SolidCore body")
    }
}

impl std::ops::DerefMut for SolidCoreGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.guard
            .as_solidcore_mut()
            .expect("the solidcore door on a non-SolidCore body")
    }
}

/// Lock a body's shape for SolidCore-form access.
pub(crate) fn lock_solidcore(body: &Body) -> SolidCoreGuard<'_> {
    SolidCoreGuard {
        guard: body.repr.lock().unwrap_or_else(|p| p.into_inner()),
    }
}
