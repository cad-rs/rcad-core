//! The topology-reference vocabulary.
//!
//! `TopoEntityRef` is how the document layer (naming), the assembly layer
//! (mate references) and the drawing layer (dimension anchors) name a piece
//! of B-Rep topology. It lives on the core root so all three reach it
//! through `rcad-core` without depending on each other (in particular
//! `rcad-assembly` must not depend on `rcad-document`, or making the assembly
//! model the authority would create a dependency cycle).

use serde::{Deserialize, Serialize};

/// A stable reference to a topological entity in a B-Rep.
///
/// Vertex/Edge/Face indexes follow the OCCURRENCE numbering (OCCT
/// `nbshapes` semantics: identity is (TShape, Location), located instances
/// are distinct elements, shared TShapes are deduped; see
/// [`crate::brep_graph`]). The occurrence walk is construction-deterministic,
/// so the numbering survives recompute on an unchanged structure. `Solid`
/// keeps the flat TShape pool index (solids are not shared instances in
/// practice).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum TopoEntityRef {
    Vertex(usize),
    Edge(usize),
    Face(usize),
    Solid(usize),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_four_kinds_are_distinct() {
        let all = [
            TopoEntityRef::Vertex(0),
            TopoEntityRef::Edge(0),
            TopoEntityRef::Face(0),
            TopoEntityRef::Solid(0),
        ];
        for (i, a) in all.iter().enumerate() {
            for (j, b) in all.iter().enumerate() {
                assert_eq!(a == b, i == j, "{a:?} vs {b:?}");
            }
        }
    }
}
