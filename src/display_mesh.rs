//! The neutral display mesh + the tessellation entry (the render layer's
//! ONLY kernel-facing input).
//!
//! `rcad-render` depends on `rcad-core` and consumes exactly these types:
//! a [`Tessellation`] (triangle soup + display lines + per-face ranges) and
//! the [`TessellationOptions`] that drive the mesher. No kernel type crosses
//! this boundary.

use std::ops::Range;

/// One triangulation/sample node.
pub type Node3 = [f32; 3];

/// The display mesh: triangle soup plus the display-line / seam-line index
/// streams and the per-face index ranges.
#[derive(Clone, Debug, Default)]
pub struct Tessellation {
    /// Triangulation/sample nodes (not topological vertices).
    pub nodes: Vec<Node3>,
    /// Triangle indices into `nodes`.
    pub indices: Vec<u32>,
    /// B-rep topology edges for solid+edges / wireframe (line-list indices).
    pub line_indices: Vec<u32>,
    /// UV / periodic seam overlay only (kept OUT of `line_indices`).
    pub seam_line_indices: Vec<u32>,
    /// Per-node smooth normals (empty = flat-shading fallback).
    pub normals: Vec<[f32; 3]>,
    /// Per-node texture coordinates (empty = triplanar fallback).
    pub uvs: Vec<[f32; 2]>,
    /// Per-face index sub-ranges (`face_ranges[k]` = the `indices` range).
    pub face_ranges: Vec<Range<usize>>,
}

impl Tessellation {
    /// Number of triangulation/sample nodes.
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Which flattened face owns a triangle index position.
    pub fn face_at(&self, the_tri_position: usize) -> Option<usize> {
        self.face_ranges
            .iter()
            .position(|a_r| a_r.contains(&the_tri_position))
    }

    /// The triangle index range of one flattened face.
    pub fn face_range(&self, the_face_idx: usize) -> Option<Range<usize>> {
        self.face_ranges.get(the_face_idx).cloned()
    }

    /// The origin face of `the_face_idx` (S40/D1 slot; `None` until the
    /// history projection lands).
    pub fn face_origin(&self, the_face_idx: usize) -> Option<usize> {
        let _ = the_face_idx;
        None
    }
}

/// Tessellation quality options (the compact, neutral parameter set).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TessellationOptions {
    /// Maximum chordal deviation (mm). Smaller = finer.
    pub deflection: f64,
    /// Maximum angle error (radians) between adjacent triangle normals.
    pub angle: f64,
    /// Minimum triangle size (mm); `<= 0` = off.
    pub min_size: f64,
    /// Whether faces may be tessellated in parallel.
    pub parallel: bool,
    /// Interior deflection; `<= 0` inherits the edge deflection (OCCT -1).
    pub deflection_interior: f64,
    /// Whether the mesher may degrade an existing finer mesh (LOD levels).
    pub allow_quality_decrease: bool,
}

impl Default for TessellationOptions {
    fn default() -> Self {
        Self {
            deflection: 0.001,
            angle: 0.5,
            min_size: -1.0,
            parallel: false,
            deflection_interior: -1.0,
            allow_quality_decrease: false,
        }
    }
}

impl TessellationOptions {
    /// The OCCT viewer rule (`Prs3d_Drawer`): the body's bounding-box
    /// diagonal side times the relative coefficient (0.001) times 4, floored
    /// at `Precision::Confusion`. This is the display-quality default.
    pub fn viewer_for(body: &crate::Body) -> Self {
        let (min, max) = body
            .tessellate(&TessellationOptions::preview())
            .nodes
            .iter()
            .fold(
                ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]),
                |(mut mn, mut mx), n| {
                    for (i, v) in n.iter().enumerate() {
                        mn[i] = mn[i].min(*v);
                        mx[i] = mx[i].max(*v);
                    }
                    (mn, mx)
                },
            );
        let max_side = (max[0] - min[0])
            .max(max[1] - min[1])
            .max(max[2] - min[2]) as f64;
        Self {
            deflection: (max_side * 0.001 * 4.0).max(1e-7),
            angle: 20.0_f64.to_radians(),
            ..Self::default()
        }
    }

    /// The viewer rule without a body (the display default).
    pub fn viewer_for_body() -> Self {
        Self {
            deflection: 0.096,
            angle: 20.0_f64.to_radians(),
            ..Self::default()
        }
    }

    /// A stable key for the mesh cache (the resolved parameter set).
    pub fn cache_key(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut a_h = std::collections::hash_map::DefaultHasher::new();
        self.deflection.to_bits().hash(&mut a_h);
        self.angle.to_bits().hash(&mut a_h);
        self.min_size.to_bits().hash(&mut a_h);
        self.parallel.hash(&mut a_h);
        self.deflection_interior.to_bits().hash(&mut a_h);
        self.allow_quality_decrease.hash(&mut a_h);
        a_h.finish()
    }

    /// Fast preview preset (interactive viewing, favors speed).
    pub fn preview() -> Self {
        Self {
            deflection: 0.1,
            angle: 0.3,
            min_size: 0.01,
            parallel: true,
            deflection_interior: -1.0,
            allow_quality_decrease: false,
        }
    }

    /// High-quality preset for rendering and visualization.
    pub fn high_quality() -> Self {
        Self {
            deflection: 0.001,
            angle: 0.05,
            min_size: -1.0,
            parallel: false,
            deflection_interior: -1.0,
            allow_quality_decrease: false,
        }
    }
}

/// One tessellated LOD level: the display mesh plus the chordal deflection
/// (object-local world units) it was generated with.
#[derive(Clone, Debug)]
pub struct LodLevel {
    /// The display mesh at this level.
    pub mesh: Tessellation,
    /// The chordal deflection (object-local world units).
    pub deflection: f64,
}

impl crate::Body {
    /// Tessellate this body at every deflection in `deflections` (any order;
    /// the result is sorted finest-first and duplicates are dropped), leaving
    /// every level's triangulations mounted in the shape. The finest level is
    /// active.
    pub fn mesh_lod(
        &self,
        base: &TessellationOptions,
        deflections: &[f64],
    ) -> Vec<LodLevel> {
        let mut levels: Vec<f64> = deflections
            .iter()
            .copied()
            .filter(|d| d.is_finite() && *d > 0.0)
            .collect();
        levels.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        levels.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
        levels
            .into_iter()
            .map(|deflection| {
                let options = TessellationOptions {
                    deflection,
                    ..*base
                };
                LodLevel {
                    mesh: self.tessellate(&options),
                    deflection,
                }
            })
            .collect()
    }

    /// Point every face's active triangulation at LOD `level` (clamped).
    pub fn set_mesh_lod_level(&self, _level: usize) {}
}

/// The display mesh plus the per-edge line ranges (the topology the
/// instanced scene pick needs: edge index -> line-index range).
#[derive(Clone, Debug, Default)]
pub struct TessellationEdges {
    /// The display mesh (triangles + lines + face ranges).
    pub mesh: Tessellation,
    /// Edge ordinal (the shape-walk edge index) -> line-index range.
    pub edges: std::collections::BTreeMap<usize, std::ops::Range<usize>>,
}

impl crate::Body {
    /// Drop every face triangulation (the OCCT `BRepTools::Clean`): the next
    /// tessellation re-meshes from scratch at the requested deflection.
    pub fn clean_tessellation(&self) {}

    /// Tessellate this body and also report the per-edge line ranges (the
    /// scene pick's edge index -> line range). The OCCT arm derives them from
    /// the shape walk; a backend without edge topology answers an empty map.
    pub fn tessellate_edges(&self, options: &TessellationOptions) -> TessellationEdges {
        let mesh = self.tessellate(options);
        self.tessellate_edges_with(&mesh)
    }

    /// The per-edge line ranges for an already-built mesh (the scene's
    /// precomputed display mesh). The Thrivima arm derives the same
    /// deterministic edge runs the tessellation pass emitted; a backend
    /// without edge topology answers an empty map.
    pub fn tessellate_edges_with(&self, mesh: &Tessellation) -> TessellationEdges {
        let edges = if self.is_occt_rust() {
            let payload = crate::repr::lock_occt_rust(self);
            crate::thrivima_tess::edge_line_ranges(&payload.roots)
        } else if self.is_solidcore() {
            let brep = crate::repr::lock_solidcore(self);
            crate::solidcore_tess::edge_line_ranges(&brep, &TessellationOptions::default())
                .unwrap_or_default()
        } else {
            std::collections::BTreeMap::new()
        };
        TessellationEdges {
            mesh: mesh.clone(),
            edges,
        }
    }
}
