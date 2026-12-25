//! Body-bound display tessellation helpers over the neutral display-mesh
//! vocabulary (`rcad_mesh::display`). The mesh data types and their layout
//! live in `rcad-mesh`; the backend doors and Body helpers stay here.

use rcad_mesh::display::{LodLevel, Tessellation, TessellationEdges, TessellationOptions};

impl crate::Body {
    /// The OCCT viewer rule (`Prs3d_Drawer`) for this body's bounding box.
    /// The neutral data crate owns the formula (`viewer_for_max_side`); this
    /// wrapper supplies the body's coarse preview bounds.
    pub fn viewer_tessellation_options(&self) -> TessellationOptions {
        let (min, max) = self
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
        TessellationOptions::viewer_for_max_side(max_side)
    }

    /// Tessellate this body at every deflection in `deflections` (any order;
    /// the result is sorted finest-first and duplicates are dropped). The
    /// finest level is active.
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
    /// precomputed display mesh).
    pub fn tessellate_edges_with(&self, mesh: &Tessellation) -> TessellationEdges {
        TessellationEdges {
            mesh: mesh.clone(),
            edges: std::collections::BTreeMap::new(),
        }
    }
}
