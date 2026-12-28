//! The neutral occurrence walk door: the element-identity numbering every
//! agent-facing surface uses (picks, persistent names, `FeatureRef`
//! sub-element indices, mate anchors), ported from rcad-document's
//! occurrence module so the boundary owns the walk and the kernel types
//! stay inside.
//!
//! The canonical element numbering carries OCCT `nbshapes` semantics:
//!
//! - identity = (TShape, Location) — orientation-agnostic, matching
//!   `TopTools_ShapeMapHasher::IsEqual` (`S1.IsSame(S2)`);
//! - elements are deduped across the whole result (an edge shared by two
//!   faces is ONE pickable edge), while located instances (the prism cap
//!   pair) are DISTINCT elements;
//! - ordinals follow a deterministic root-container traversal (roots in
//!   pool order, then structural order: compound children, solid shells,
//!   shell faces, face outer-wire then inner wires, wire edges, edge
//!   end vertices).
//!
//! A 40x30x8 prism therefore enumerates 6 faces / 12 edges / 8 vertices —
//! exactly what `nbshapes` reports — over its 5 unique face TShapes.
//!
//! Known boundary: orientation is part of NEITHER identity NOR the anchor
//! math (pre-existing behavior — a Reversed edge anchor keeps the stored
//! tangent sense). The dress-up kernels address unique TShapes, so an
//! edge occurrence whose TShape carries several instances cannot be
//! dressed alone; `FilletFeature`/`ChamferFeature` surface that as
//! `dressup_shared_instance` instead of silently filleting every
//! instance.

use glam::DAffine3;

use crate::Body;

/// The element kinds the occurrence numbering covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElemKind {
    Vertex,
    Edge,
    Face,
}

/// The topology element kinds of a shape-set walk slot (the neutral kind
/// vocabulary over the pool's `TShape` families).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopoKind {
    Vertex,
    Edge,
    Wire,
    Face,
    Shell,
    Solid,
    CompSolid,
    Compound,
}

/// The kind of every live shape-set walk slot, in walk order (the
/// `TopTools_ShapeSet::Add` order; retired slots skipped — nbshapes
/// semantics).
/// One referenced element instance: its flat TShape pool slot plus the
/// accumulated world placement of the container path it was reached
/// through. `world` is the identity for directly-pooled shapes and the
/// composed wrapper transform (`parent_world * child_location`) for
/// located instances.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Occurrence {
    /// The walk-slot ordinal used by the nth-shape lookup doors.
    pub tshape_idx: usize,
    /// The shared TShape identity: two occurrences with the same
    /// `tshape_addr` are located instances of one underlying shape (the
    /// dress-up shared-instance gate's key).
    pub tshape_addr: usize,
    pub world: DAffine3,
}

/// The occurrence tables of one result: per-kind vectors in ordinal
/// order (the numbering every agent-facing surface uses).
#[derive(Debug, Clone, Default)]
pub struct Occurrences {
    pub vertices: Vec<Occurrence>,
    pub edges: Vec<Occurrence>,
    pub faces: Vec<Occurrence>,
}

impl Occurrences {
    /// The `ordinal`-th occurrence of `kind`, if the table carries one.
    pub fn get(&self, kind: ElemKind, ordinal: usize) -> Option<Occurrence> {
        let table = self.table(kind);
        table.get(ordinal).copied()
    }

    /// How many instances of `tshape_idx` the result references (1 =
    /// uniquely addressed; more = the dress-up kernels cannot target this
    /// instance alone).
    pub fn instance_count(&self, kind: ElemKind, tshape_addr: usize) -> usize {
        self.table(kind)
            .iter()
            .filter(|o| o.tshape_addr == tshape_addr)
            .count()
    }

    pub(crate) fn table(&self, kind: ElemKind) -> &Vec<Occurrence> {
        match kind {
            ElemKind::Vertex => &self.vertices,
            ElemKind::Edge => &self.edges,
            ElemKind::Face => &self.faces,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Body;

    /// The nbshapes contract: a 40x30x8 prism enumerates 6 faces / 12
    /// edges / 8 vertices over its unique TShapes (the S4 acceptance
    /// numbers), and the located prism-cap instances are DISTINCT
    /// elements.
    #[test]
    fn prism_occurrence_numbering_matches_nbshapes() {
        let body = Body::box_solid(40.0, 30.0, 8.0).expect("prism");
        let table = body.occurrences().expect("occurrence table");
        assert_eq!(table.faces.len(), 6, "6 faces");
        assert_eq!(table.edges.len(), 12, "12 edges");
        assert_eq!(table.vertices.len(), 8, "8 vertices");
    }

    /// The world placement composes down the container path: every
    /// occurrence of an untransformed prism answers the identity frame.
    #[test]
    fn untransformed_prism_occurrences_carry_identity_world() {
        let body = Body::box_solid(40.0, 30.0, 8.0).expect("prism");
        let table = body.occurrences().expect("occurrence table");
        for o in table.faces.iter().chain(table.edges.iter()) {
            assert_eq!(o.world, DAffine3::IDENTITY, "identity placement");
        }
    }
}

// ---------------------------------------------------------------------------
// The sub-result extraction door: an external reference snapshots a WHOLE
// or per-solid subset of a target result as an independent body.
// ---------------------------------------------------------------------------

/// What part of a target result an external reference snapshots
/// (requirements confirmation 2: partial body / multi-body references).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RefSelection {
    /// The target's whole result shape (the default; never serialized).
    Whole,
    /// Only the listed solids of the target result.
    Solids(Vec<SolidSelector>),
}

impl Default for RefSelection {
    fn default() -> Self {
        Self::Whole
    }
}

impl RefSelection {
    /// Whether this is the default `Whole` selection (serialization skip).
    pub fn is_whole(&self) -> bool {
        matches!(self, Self::Whole)
    }

    /// Index-only solid selection (the stable-name channel unused).
    pub fn solids(indices: &[usize]) -> Self {
        Self::Solids(
            indices
                .iter()
                .map(|&i| SolidSelector {
                    solid_index: i,
                    persistent_name: None,
                })
                .collect(),
        )
    }
}

/// One selected solid of the target result.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SolidSelector {
    /// Position among the target result's solid occurrences in shape-set
    /// walk order — deterministic for a given stored result (the walk IS
    /// the canonical ordinal space every consumer shares).
    pub solid_index: usize,
    /// Decision-4-style stable name channel, for a future body naming
    /// engine; `None` = index-only (accepted in v1).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub persistent_name: Option<String>,
}

/// Why a [`RefSelection`] could not be applied to a target result.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum RefSelectionError {
    /// The target result contains no solids at all.
    #[error("target result has no solids to select from")]
    NoSolids,
    /// A selector points past the target's solid count.
    #[error("solid index {index} out of range (target has {count} solids)")]
    IndexOutOfRange {
        /// The offending selector index.
        index: usize,
        /// Number of solids the target result actually has.
        count: usize,
    },
    /// The same solid is selected twice.
    #[error("duplicate solid index {index} in selection")]
    DuplicateIndex {
        /// The duplicated index.
        index: usize,
    },
    /// The `Solids` selection lists nothing.
    #[error("selection is empty")]
    Empty,
}

/// The relational form: the closest-approach midpoint of one edge
/// occurrence on `body_a` and one on `body_b` (the datum resolver's
/// two-feature form — the curves may live in different pools). Mixed
/// or non-OCCT backends refuse structured.
pub fn edge_edge_closest_bodies(
    body_a: &Body,
    occ_a: Occurrence,
    body_b: &Body,
    occ_b: Occurrence,
) -> crate::Result<Option<glam::DVec3>> {
    if body_a.is_solidcore() || body_b.is_solidcore() {
        return Err(crate::GeometryError::BackendUnsupported(
            "edge_edge_closest: the SolidCore lane has no OCCT-style occurrence read".to_string(),
        ));
    }
    if body_a.is_soup() || body_b.is_soup() {
        return Err(crate::GeometryError::BackendUnsupported(
            "edge_edge_closest: the triangle-soup backend carries no topology".to_string(),
        ));
    }
    if !(body_a.is_occt_rust() && body_b.is_occt_rust()) {
        return Err(crate::GeometryError::BackendUnsupported(
            "edge_edge_closest: mixed backends have no shared curve space".to_string(),
        ));
    }
    let Some((ca, ra)) = body_a.occurrence_edge_curve(occ_a)? else { return Ok(None); };
    let Some((cb, rb)) = body_b.occurrence_edge_curve(occ_b)? else { return Ok(None); };
    let (ca, cb) = (ca.placed(occ_a.world), cb.placed(occ_b.world));
    let Some((p, q, dist)) = crate::curve_extrema::closest_curves(&ca, ra, &cb, rb) else {
        return Ok(None);
    };
    Ok((dist <= 1.0e-6).then(|| (p + q) * 0.5))
}
