//! Kernel-neutral subdivision/form data vocabulary.
//!
//! These types ride the feature payloads and the neutral `Body` form doors.
//! The kernel-specific engines (`solidcore` when selected) consume them; the
//! types themselves carry no kernel.

use glam::DVec3;

/// An editable control cage in millimetres: control points plus quad faces
/// (indices into `points`).
#[derive(Clone, Debug, PartialEq)]
pub struct FormCage {
    /// Control points (mm).
    pub points: Vec<DVec3>,
    /// Quad faces (indices into `points`).
    pub faces: Vec<Vec<usize>>,
}

/// The match mode of the form `match` tool.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormMatchMode {
    /// Translate the target so its point centroid meets the reference's.
    Translation,
    /// Scale (per axis) and translate the target so its bounding box meets
    /// the reference's.
    Bbox,
}

/// The cage's edge/face quality summary.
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

/// The cage's topology summary.
#[derive(Clone, Debug, PartialEq)]
pub struct FormCageTopology {
    pub points: usize,
    pub edges: usize,
    pub faces: usize,
    pub euler: i64,
    /// Boundary loops (connected components of boundary edges).
    pub boundary_loops: usize,
    /// Genus of the closed surface; `None` when the surface has a boundary.
    pub genus: Option<i64>,
}

/// The cage's topology/geometry report.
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
