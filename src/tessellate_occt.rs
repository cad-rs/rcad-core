//! Tessellation entries of the render adapter layer, backed by the
//! Thrivima mesher through `Body::tessellate`.
//!
//! The legacy per-face triangulation pool/cache semantics are gone with
//! the retired rocct kernel; the public types and method names stay for
//! the render layer and its fixtures, and the LOD/cache entries map onto
//! the active backend's tessellation.

use crate::display_mesh::{LodLevel, Tessellation, TessellationOptions};
use crate::Body;

/// The mesh-purpose selector (kept for API compatibility; the active
/// backend tessellates one display mesh regardless of purpose).
pub type PolyMeshPurpose = u32;

pub const POLY_MESH_PURPOSE_NONE: PolyMeshPurpose = 0;
pub const POLY_MESH_PURPOSE_ANY_FALLBACK: PolyMeshPurpose = 0xFFFF;
pub const POLY_MESH_PURPOSE_CALCULATION: PolyMeshPurpose = 1;

/// The OCCT `IMeshTools_Parameters` compatibility shape.
#[derive(Debug, Clone, PartialEq)]
pub struct IMeshToolsParameters {
    pub deflection: f64,
    pub angle: f64,
    pub deflection_interior: f64,
    pub angle_interior: f64,
    pub min_size: f64,
    pub relative: bool,
    pub in_parallel: bool,
    pub control_surface_deflection: f64,
    pub allow_quality_decrease: bool,
}

impl Default for IMeshToolsParameters {
    fn default() -> Self {
        Self {
            deflection: 0.001,
            angle: 0.5,
            deflection_interior: -1.0,
            angle_interior: -1.0,
            min_size: -1.0,
            relative: false,
            in_parallel: false,
            control_surface_deflection: 0.0,
            allow_quality_decrease: false,
        }
    }
}

/// Parameters controlling surface tessellation (the legacy 13-field
/// compatibility layer mapped onto `TessellationOptions`).
#[derive(Debug, Clone)]
pub struct TessellationParams {
    pub chord_tolerance: f64,
    pub angle_tolerance: f64,
    pub min_step: f64,
    pub max_step: f64,
    pub min_triangle_size: f64,
    pub max_triangle_size: f64,
    pub adaptive_refinement: bool,
    pub curvature_sensitive: bool,
    pub max_aspect_ratio: f64,
    pub boundary_preservation: bool,
    pub seam_preservation: bool,
    pub max_depth: usize,
    pub parallel: bool,
}

impl Default for TessellationParams {
    fn default() -> Self {
        Self {
            chord_tolerance: 0.01,
            angle_tolerance: 0.1,
            min_step: 1e-4,
            max_step: 0.5,
            min_triangle_size: 0.0,
            max_triangle_size: f64::MAX,
            adaptive_refinement: true,
            curvature_sensitive: true,
            max_aspect_ratio: 20.0,
            boundary_preservation: true,
            seam_preservation: true,
            max_depth: 8,
            parallel: false,
        }
    }
}

impl TessellationParams {
    pub fn preview() -> Self {
        Self {
            chord_tolerance: 0.1,
            angle_tolerance: 0.3,
            min_step: 1e-3,
            max_step: 1.0,
            min_triangle_size: 0.01,
            max_triangle_size: f64::MAX,
            adaptive_refinement: false,
            curvature_sensitive: false,
            max_aspect_ratio: 30.0,
            boundary_preservation: true,
            seam_preservation: false,
            max_depth: 4,
            parallel: true,
        }
    }

    pub fn standard() -> Self {
        Self::default()
    }

    pub fn high_quality() -> Self {
        Self {
            chord_tolerance: 0.001,
            angle_tolerance: 0.05,
            min_step: 1e-5,
            max_step: 0.2,
            min_triangle_size: 0.0,
            max_triangle_size: f64::MAX,
            adaptive_refinement: true,
            curvature_sensitive: true,
            max_aspect_ratio: 10.0,
            boundary_preservation: true,
            seam_preservation: true,
            max_depth: 12,
            parallel: false,
        }
    }

    pub fn to_mesh_parameters(&self) -> IMeshToolsParameters {
        let mut p = IMeshToolsParameters::default();
        p.deflection = self.chord_tolerance;
        p.angle = self.angle_tolerance;
        p.min_size = if self.min_triangle_size > 0.0 {
            self.min_triangle_size
        } else {
            -1.0
        };
        p.in_parallel = self.parallel;
        p
    }
}

/// Legacy options for `tessellate_with_line_options` (ignored).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TessellateLineOptions {}

/// Edited topology/geometry entities used to drive incremental mesh
/// invalidation (the active backend re-tessellates from scratch).
#[derive(Debug, Clone, Default)]
pub struct EditedModelDelta {
    pub modified_vertices: Vec<usize>,
    pub modified_edges: Vec<usize>,
    pub modified_faces: Vec<usize>,
}

impl EditedModelDelta {
    pub fn is_empty(&self) -> bool {
        self.modified_vertices.is_empty()
            && self.modified_edges.is_empty()
            && self.modified_faces.is_empty()
    }
}

/// Tessellation-cache hit/miss counters (observability compatibility).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MeshCacheStats {
    pub hits: usize,
    pub misses: usize,
    pub reason_first: usize,
    pub reason_deflection_changed: usize,
    pub reason_modified: usize,
}

/// Full observability record of one `tessellate_ex` pass.
#[derive(Debug, Clone)]
pub struct TessellationReport {
    pub mesh: Tessellation,
    pub cache: MeshCacheStats,
    pub faces_total: usize,
    pub faces_without_triangulation: usize,
    pub fan_bridge_faces: usize,
    pub meshing_done: bool,
    pub meshing_status_flags: i32,
    pub meshing_is_modified: bool,
    pub meshing_panicked: bool,
}

pub struct Tessellator;

impl Tessellator {
    /// Tessellate the body with the default options.
    pub fn tessellate(body: &Body) -> Tessellation {
        body.tessellate(&TessellationOptions::default())
    }

    /// Same as [`Self::tessellate`]; `line` is ignored.
    pub fn tessellate_with_line_options(
        body: &Body,
        line: &TessellateLineOptions,
    ) -> Tessellation {
        let _ = line;
        Self::tessellate(body)
    }

    /// Same as [`Self::tessellate`]; purpose is ignored.
    pub fn tessellate_with_purpose(
        body: &Body,
        the_purpose: PolyMeshPurpose,
    ) -> Tessellation {
        let _ = the_purpose;
        Self::tessellate(body)
    }

    /// Tessellate the body with explicit options.
    pub fn tessellate_with_options(
        body: &mut Body,
        options: &TessellationOptions,
    ) -> Tessellation {
        body.tessellate(options)
    }

    /// Like [`Self::tessellate_with_options`]; `line` is ignored.
    pub fn tessellate_with_options_and_line_options(
        body: &mut Body,
        options: &TessellationOptions,
        line: &TessellateLineOptions,
    ) -> Tessellation {
        let _ = line;
        body.tessellate(options)
    }

    /// Tessellate with the full observability record.
    pub fn tessellate_ex(
        body: &mut Body,
        options: &TessellationOptions,
        the_purpose: PolyMeshPurpose,
    ) -> TessellationReport {
        let _ = the_purpose;
        let mesh = body.tessellate(options);
        let faces = body.face_count();
        TessellationReport {
            mesh,
            cache: MeshCacheStats {
                hits: 0,
                misses: faces,
                reason_first: faces,
                reason_deflection_changed: 0,
                reason_modified: 0,
            },
            faces_total: faces,
            faces_without_triangulation: 0,
            fan_bridge_faces: 0,
            meshing_done: true,
            meshing_status_flags: 0,
            meshing_is_modified: false,
            meshing_panicked: false,
        }
    }

    /// Incremental invalidation (the active backend re-tessellates every call).
    pub fn invalidate_cache_for_edits(body: &mut Body, edits: &EditedModelDelta) -> usize {
        let _ = (body, edits);
        0
    }

    /// Invalidate then tessellate.
    pub fn tessellate_after_edits(
        body: &mut Body,
        edits: &EditedModelDelta,
        options: &TessellationOptions,
    ) -> Tessellation {
        Self::invalidate_cache_for_edits(body, edits);
        body.tessellate(options)
    }

    /// Like [`Self::tessellate_after_edits`]; `line` is ignored.
    pub fn tessellate_after_edits_with_line_options(
        body: &mut Body,
        edits: &EditedModelDelta,
        options: &TessellationOptions,
        line: &TessellateLineOptions,
    ) -> Tessellation {
        let _ = line;
        Self::tessellate_after_edits(body, edits, options)
    }

    /// LOD level selection is a no-op on the stateless backend.
    pub fn select_lod_level(body: &mut Body, level: usize) {
        let _ = (body, level);
    }

    /// Tessellate the body at every deflection (sorted finest-first).
    pub fn tessellate_lod(
        body: &mut Body,
        base: &TessellationOptions,
        deflections: &[f64],
    ) -> Vec<LodLevel> {
        let mut levels: Vec<f64> = deflections
            .iter()
            .copied()
            .filter(|d| d.is_finite() && *d > 0.0)
            .collect();
        levels.sort_by(|a, b| a.partial_cmp(b).expect("finite deflections"));
        levels.dedup_by(|a, b| (*a - *b).abs() <= f64::EPSILON * b.abs().max(1.0));
        assert!(
            !levels.is_empty(),
            "LOD needs at least one positive, finite deflection"
        );
        levels
            .into_iter()
            .map(|deflection| LodLevel {
                mesh: body.tessellate(&TessellationOptions {
                    deflection,
                    ..*base
                }),
                deflection,
            })
            .collect()
    }
}

/// The edge ordinal -> line-index range map for an already-built mesh; the
/// active backend's display mesh carries no per-edge line ranges.
pub fn edge_line_ranges(
    _body: &Body,
    _mesh: &Tessellation,
) -> std::collections::BTreeMap<usize, std::ops::Range<usize>> {
    std::collections::BTreeMap::new()
}
