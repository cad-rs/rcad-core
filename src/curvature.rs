//! Kernel-neutral curvature sample vocabulary.
//!
//! The sampling engines (SolidCore when selected, or a future kernel) fill
//! these records; the analysis/consumer layer names only these neutral types.

use glam::DVec3;

/// One sampled curvature point on a face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurvatureSample {
    pub point: DVec3,
    pub normal: DVec3,
    pub gaussian: f64,
    pub mean: f64,
    pub k1: f64,
    pub k2: f64,
}

/// One grid sample with its own UV coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceCurvatureSample {
    pub uv: [f64; 2],
    pub point: DVec3,
    pub normal: DVec3,
    pub gaussian: f64,
    pub mean: f64,
    pub k1: f64,
    pub k2: f64,
}

/// One face's curvature grid.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceCurvatureGrid {
    pub face: usize,
    pub domain: [f64; 4],
    pub n: usize,
    pub samples: Vec<FaceCurvatureSample>,
}
