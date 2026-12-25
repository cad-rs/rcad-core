//! Product-layer graph-topology wrapper for a solid body (the rcad-pro
//! manifold / adjacency capability).
//!
//! `BRepGraph` pre-computes and caches all adjacency relations so that repeated
//! topology queries run in O(1) instead of O(n) shape-tree scans.
//!
//! # What is cached
//!
//! | Query | OCCT equivalent |
//! |---|---|
//! | edge  ?adjacent face indices | `TopExp::MapShapesAndAncestors` |
//! | face  ?edge indices | `TopExp::MapShapes` |
//! | vertex  ?adjacent edge indices | `TopExp::MapShapesAndAncestors` |
//! | vertex  ?adjacent face indices | derived from above |
//! | edge  ?(start_vertex, end_vertex) | `BRep_Tool::Vertices` |
//!
//! # Mutation tracking
//!
//! Each vertex, edge, and face has a corresponding dirty bit.  Algorithms that
//! mutate an entity can set these bits via the `mark_*_modified` methods,
//! and downstream steps can query them to decide what needs re-evaluation.
//! This is a lightweight analogue to OCCT's `BRepCheck_Analyzer` invalidation
//! mechanism and the history-event bus.
//!
//! # Traversal
//!
//! `BRepGraph` provides DFS and BFS iterators over face/edge/vertex connectivity:
//! - [`BRepGraph::dfs_faces`]  ?visits all faces reachable (via shared edges) from a seed face.
//! - [`BRepGraph::bfs_faces`]  ?same graph, breadth-first order.
//! - [`BRepGraph::dfs_edges_from_vertex`]  ?walks edge-adjacency from a seed vertex DFS.
//!
//! # Examples
//!
//! ```rust
//! use rcad_core::brep_graph::BRepGraph;
//! use rcad_core::Body;
//!
//! let body = Body::box_solid(1.0, 1.0, 1.0).unwrap();
//! let graph = BRepGraph::from_body(&body);
//!
//! // O(1) adjacency
//! let adj_faces = graph.edge_adjacent_faces(0);
//! assert_eq!(adj_faces.len(), 2);
//!
//! // Traversal: all 6 faces of a box are connected
//! let visited = graph.bfs_faces(0).collect::<Vec<_>>();
//! assert_eq!(visited.len(), 6);
//!
//! // Manifold / closed inspection
//! assert!(graph.is_manifold());
//! assert!(graph.is_closed());
//! ```

use glam::{DAffine3, DVec3};
use occt_topo::{Shape, ShapeEnum};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};

//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
// BRepGraph
//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

/// Cached graph-topology view of a body's boundary representation.
///
/// Build with [`BRepGraph::from_body`].  The graph is a **snapshot**  ?it does
/// not update automatically when the source body is mutated.  Call
/// `from_body` again to refresh.
#[derive(Debug, Clone)]
pub struct BRepGraph {
    //  € € Counts  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
    pub vertex_count: usize,
    pub edge_count: usize,
    pub face_count: usize,

    //  € € Adjacency tables (indexed by the corresponding entity index)  € € € € € € € € € €
    /// `edge_to_faces[edge_idx]` = list of flat face indices that include this edge
    /// in their outer wire.
    edge_to_faces: Vec<Vec<usize>>,

    /// `face_to_edges[face_idx]` = list of edge indices in the outer wire of that face.
    face_to_edges: Vec<Vec<usize>>,

    /// `vertex_to_edges[vertex_idx]` = list of edge indices where start == vertex_idx
    /// or end == vertex_idx.
    vertex_to_edges: Vec<Vec<usize>>,

    /// `vertex_to_faces[vertex_idx]` = list of flat face indices whose outer wire
    /// references a wire-edge that touches this vertex.
    vertex_to_faces: Vec<Vec<usize>>,

    /// `edge_endpoints[edge_idx]` = (start_vertex_idx, end_vertex_idx).
    edge_endpoints: Vec<(usize, usize)>,

    /// World-placed position of each vertex occurrence (the origin when the
    /// graph was built programmatically without geometry).
    vertex_points: Vec<DVec3>,

    //  € € Dirty / modified bits  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
    /// Dirty flags for vertices (by vertex index).
    vertex_dirty: Vec<bool>,
    /// Dirty flags for edges (by edge index).
    edge_dirty: Vec<bool>,
    /// Dirty flags for faces (by flat face index).
    face_dirty: Vec<bool>,
}

/// Programmatic builder for a [`BRepGraph`] without first materializing a body.
///
/// Analogous to OCCT `BRepGraph_Builder`.
#[derive(Debug, Clone)]
pub struct BRepGraphBuilder {
    vertex_count: usize,
    edge_count: usize,
    face_count: usize,
    edge_to_faces: Vec<Vec<usize>>,
    face_to_edges: Vec<Vec<usize>>,
    edge_endpoints: Vec<(usize, usize)>,
    vertex_dirty: Vec<bool>,
    edge_dirty: Vec<bool>,
    face_dirty: Vec<bool>,
}

/// Non-manifold topology summary derived from edge-face adjacency.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NonManifoldSummary {
    /// Edge indices with exactly one adjacent face.
    pub boundary_edges: Vec<usize>,
    /// Edge indices with zero adjacent faces.
    pub orphan_edges: Vec<usize>,
    /// Edge indices with more than two adjacent faces.
    pub multi_face_edges: Vec<usize>,
    /// Vertex indices touched by at least one multi-face edge.
    pub non_manifold_vertices: Vec<usize>,
}

impl NonManifoldSummary {
    pub fn is_clean(&self) -> bool {
        self.boundary_edges.is_empty()
            && self.orphan_edges.is_empty()
            && self.multi_face_edges.is_empty()
    }
}

/// Categorised repair hints for a non-manifold BRep.
///
/// Each hint describes one problem and suggests a concrete remedy action.
/// Analogous to OCCT `BRepCheck_Analyzer` diagnostic entries.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RepairHint {
    /// Two boundary edges share both endpoints  ?they can be stitched together.
    StitchablePair {
        edge_a: usize,
        edge_b: usize,
        face_a: usize,
        face_b: usize,
    },
    /// A boundary edge has no stitch candidate  ?the hole must be capped.
    UnmatchedBoundaryEdge { edge_idx: usize, face_idx: usize },
    /// An orphan edge is attached to no face  ?it should be removed.
    OrphanEdge { edge_idx: usize },
    /// An edge is shared by more than two faces  ?it must be split into
    /// separate copies, one per face pair.
    MultiManifoldEdge { edge_idx: usize, face_count: usize },
    /// A vertex lies on a multi-face edge  ?it may require duplication when
    /// the surrounding edge is split.
    NonManifoldVertex {
        vertex_idx: usize,
        connected_multi_edges: Vec<usize>,
    },
}

/// Detailed actionable repair hints derived from a `NonManifoldSummary`.
///
/// Build with [`BRepGraph::repair_hints`].
#[derive(Debug, Clone, Default)]
pub struct ManifoldRepairHints {
    pub hints: Vec<RepairHint>,
}

impl ManifoldRepairHints {
    /// Returns `true` when there are no repair items.
    pub fn is_empty(&self) -> bool {
        self.hints.is_empty()
    }

    /// All hints of the `StitchablePair` variant.
    pub fn stitchable_pairs(&self) -> impl Iterator<Item = &RepairHint> {
        self.hints
            .iter()
            .filter(|h| matches!(h, RepairHint::StitchablePair { .. }))
    }

    /// All hints of the `OrphanEdge` variant.
    pub fn orphan_edges(&self) -> impl Iterator<Item = &RepairHint> {
        self.hints
            .iter()
            .filter(|h| matches!(h, RepairHint::OrphanEdge { .. }))
    }
}

/// The OCCURRENCE identity key: (TShape address, composed world placement).
/// OCCT TopTools_ShapeMapHasher.hxx L38-41: IsEqual = `S1.IsSame(S2)` -
/// same TShape pointer AND same Location, orientation-free. The composed
/// location is the parent-first descent product (the OCCT iterator's
/// `cumLoc = true` rule), keyed here by the world affine bits.
type OccKey = (usize, [u64; 12]);

/// The affine world-placement identity key (the location half of the
/// occurrence identity).
fn world_key(world: &DAffine3) -> [u64; 12] {
    let mut out = [0u64; 12];
    for (i, v) in world.to_cols_array().iter().enumerate() {
        out[i] = v.to_bits();
    }
    out
}

fn occ_key(s: &Shape, world: &DAffine3) -> OccKey {
    (s.tshape_addr(), world_key(world))
}

/// The Thrivima occurrence walk and graph accumulator.
///
/// Mirrors `thrivima_occurrences`: a pre-order DFS over the roots, deduped by
/// occurrence identity (TShape + composed world). The first pass assigns
/// vertex/edge/face occurrence indices in encounter order. The second pass
/// links each face occurrence to its boundary edge occurrences and endpoint
/// vertices, then resolves edge endpoints from each edge's vertex children.
struct ThrivimaGraphWalk {
    seen: HashSet<OccKey>,
    face_occ: Vec<(Shape, DAffine3)>,
    edge_occ: Vec<(Shape, DAffine3)>,
    edge_occ_index: HashMap<OccKey, usize>,
    vertex_occ_index: HashMap<OccKey, usize>,
    vertex_points: Vec<DVec3>,
    edge_to_faces: Vec<Vec<usize>>,
    face_to_edges: Vec<Vec<usize>>,
    face_verts: Vec<HashSet<usize>>,
}

fn is_kind(s: &Shape, kind: ShapeEnum) -> bool {
    !s.is_null() && s.shape_type() == kind
}

impl ThrivimaGraphWalk {
    fn new() -> Self {
        Self {
            seen: HashSet::new(),
            face_occ: Vec::new(),
            edge_occ: Vec::new(),
            edge_occ_index: HashMap::new(),
            vertex_occ_index: HashMap::new(),
            vertex_points: Vec::new(),
            edge_to_faces: Vec::new(),
            face_to_edges: Vec::new(),
            face_verts: Vec::new(),
        }
    }

    fn visit(&mut self, s: &Shape, parent_world: DAffine3) {
        if s.is_null() {
            return;
        }
        let world = crate::thrivima_bridge::compose_world(&parent_world, s);
        let key = occ_key(s, &world);
        if !self.seen.insert(key) {
            return;
        }
        match s.shape_type() {
            ShapeEnum::Compound
            | ShapeEnum::CompSolid
            | ShapeEnum::Solid
            | ShapeEnum::Shell
            | ShapeEnum::Wire => {
                for c in crate::thrivima_bridge::shape_children(s) {
                    self.visit(&c, world);
                }
            }
            ShapeEnum::Face => {
                self.face_occ.push((s.clone(), world));
                self.face_to_edges.push(Vec::new());
                self.face_verts.push(HashSet::new());
                for c in crate::thrivima_bridge::shape_children(s) {
                    self.visit(&c, world);
                }
            }
            ShapeEnum::Edge => {
                let ei = self.edge_occ.len();
                self.edge_occ_index.insert(key, ei);
                self.edge_occ.push((s.clone(), world));
                self.edge_to_faces.push(Vec::new());
                for c in crate::thrivima_bridge::shape_children(s) {
                    self.visit(&c, world);
                }
            }
            ShapeEnum::Vertex => {
                let vi = self.vertex_points.len();
                self.vertex_occ_index.insert(key, vi);
                let point = crate::thrivima_bridge::vertex_point_placed(s, world)
                    .unwrap_or(DVec3::ZERO);
                self.vertex_points.push(point);
            }
            _ => {}
        }
    }

    fn ensure_edge(&mut self, s: &Shape, world: DAffine3) -> usize {
        let key = occ_key(s, &world);
        if let Some(&ei) = self.edge_occ_index.get(&key) {
            return ei;
        }
        let ei = self.edge_occ.len();
        self.edge_occ_index.insert(key, ei);
        self.edge_occ.push((s.clone(), world));
        self.edge_to_faces.push(Vec::new());
        ei
    }

    fn ensure_vertex(&mut self, s: &Shape, world: DAffine3) -> usize {
        let key = occ_key(s, &world);
        if let Some(&vi) = self.vertex_occ_index.get(&key) {
            return vi;
        }
        let vi = self.vertex_points.len();
        self.vertex_occ_index.insert(key, vi);
        let point = crate::thrivima_bridge::vertex_point_placed(s, world)
            .unwrap_or(DVec3::ZERO);
        self.vertex_points.push(point);
        vi
    }

    /// Link every face occurrence to its boundary edge occurrences and their
    /// endpoint vertices. A periodic face's seam edge appears twice in its
    /// wire, so it is appended to `edge_to_faces` twice (valence 2); the
    /// reverse `face_to_edges` table is a set.
    fn link_faces(&mut self) {
        let fc = self.face_occ.len();
        for fi in 0..fc {
            let (face, face_world) = self.face_occ[fi].clone();
            for wire in crate::thrivima_bridge::shape_children(&face) {
                if !is_kind(&wire, ShapeEnum::Wire) {
                    continue;
                }
                let wire_world = crate::thrivima_bridge::compose_world(&face_world, &wire);
                for edge in crate::thrivima_bridge::shape_children(&wire) {
                    if !is_kind(&edge, ShapeEnum::Edge) {
                        continue;
                    }
                    let edge_world =
                        crate::thrivima_bridge::compose_world(&wire_world, &edge);
                    let ei = self.ensure_edge(&edge, edge_world);
                    self.edge_to_faces[ei].push(fi);
                    {
                        let fe = &mut self.face_to_edges[fi];
                        if !fe.contains(&ei) {
                            fe.push(ei);
                        }
                    }
                    for v in crate::thrivima_bridge::shape_children(&edge) {
                        if !is_kind(&v, ShapeEnum::Vertex) {
                            continue;
                        }
                        let v_world =
                            crate::thrivima_bridge::compose_world(&edge_world, &v);
                        let vi = self.ensure_vertex(&v, v_world);
                        self.face_verts[fi].insert(vi);
                    }
                }
            }
        }
    }

    /// Resolve an edge occurrence's (start, end) vertex indices from its
    /// vertex children: Forward-oriented child = start, Reversed = end
    /// (the TopExp::Vertices convention). Missing endpoints are `usize::MAX`.
    fn edge_endpoint_pair(&mut self, edge: &Shape, edge_world: DAffine3) -> (usize, usize) {
        let mut forward = None;
        let mut reversed = None;
        let mut children = Vec::new();
        for v in crate::thrivima_bridge::shape_children(edge) {
            if !is_kind(&v, ShapeEnum::Vertex) {
                continue;
            }
            let v_world = crate::thrivima_bridge::compose_world(&edge_world, &v);
            let vi = self.ensure_vertex(&v, v_world);
            children.push(vi);
            match v.orientation() {
                occt_topo::Orientation::Forward => forward = Some(vi),
                occt_topo::Orientation::Reversed => reversed = Some(vi),
                _ => {}
            }
        }
        let start = forward.or_else(|| children.first().copied());
        let end = reversed.or_else(|| {
            children
                .iter()
                .copied()
                .find(|&vi| Some(vi) != start)
                .or(start)
        });
        match (start, end) {
            (Some(a), Some(b)) => (a, b),
            (Some(a), None) => (a, a),
            (None, Some(b)) => (b, b),
            (None, None) => (usize::MAX, usize::MAX),
        }
    }

    fn finish(mut self) -> BRepGraph {
        self.link_faces();
        let ec = self.edge_occ.len();
        let mut edge_endpoints = Vec::with_capacity(ec);
        for ei in 0..ec {
            let (edge, edge_world) = self.edge_occ[ei].clone();
            edge_endpoints.push(self.edge_endpoint_pair(&edge, edge_world));
        }

        let vc = self.vertex_points.len();
        let ec = edge_endpoints.len();
        let fc = self.face_to_edges.len();

        let mut vertex_to_edges = vec![Vec::new(); vc];
        for (ei, &(vs, ve)) in edge_endpoints.iter().enumerate() {
            if vs < vc {
                vertex_to_edges[vs].push(ei);
            }
            if ve < vc && ve != vs {
                vertex_to_edges[ve].push(ei);
            }
        }

        let mut vertex_to_faces = vec![Vec::new(); vc];
        for (fi, verts) in self.face_verts.iter().enumerate() {
            for &vi in verts {
                if vi < vc && !vertex_to_faces[vi].contains(&fi) {
                    vertex_to_faces[vi].push(fi);
                }
            }
        }

        BRepGraph {
            vertex_count: vc,
            edge_count: ec,
            face_count: fc,
            edge_to_faces: self.edge_to_faces,
            face_to_edges: self.face_to_edges,
            vertex_to_edges,
            vertex_to_faces,
            edge_endpoints,
            vertex_points: self.vertex_points,
            vertex_dirty: vec![false; vc],
            edge_dirty: vec![false; ec],
            face_dirty: vec![false; fc],
        }
    }
}

impl BRepGraph {
    //  € € Construction  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// Build a `BRepGraph` from `body`.
    ///
    /// Iterates all topology entities once (O(V + E + F + wire_edges)) to
    /// populate the adjacency tables.  Subsequent adjacency queries are O(1).
    ///
    /// The flat edge/face index spaces are OCCURRENCE-keyed: one index per
    /// (TShape, composed world placement) instance reached through the
    /// container descent, in encounter order — the OCCT
    /// `TopExp::MapShapesAndAncestors` map form (TopExp.cxx L80-114, keyed
    /// by TopTools_ShapeMapHasher = TShape + Location,
    /// TopTools_ShapeMapHasher.hxx L38-41). One edge TShape legitimately
    /// occurring at two locations (the OCCT `BRepSweep_Trsf` prism form)
    /// therefore yields two rows, each with its true face references.
    ///
    /// A body on a non-Thrivima backend carries no walkable shape tree and
    /// answers an empty graph (the existing fallback contract).
    pub fn from_body(body: &crate::Body) -> Self {
        if !body.is_occt_rust() {
            return Self::empty();
        }
        let roots = body.thrivima_roots();
        let mut walk = ThrivimaGraphWalk::new();
        for root in &roots {
            walk.visit(root, DAffine3::IDENTITY);
        }
        walk.finish()
    }

    /// The empty graph (zero counts, empty tables).
    fn empty() -> Self {
        BRepGraph {
            vertex_count: 0,
            edge_count: 0,
            face_count: 0,
            edge_to_faces: Vec::new(),
            face_to_edges: Vec::new(),
            vertex_to_edges: Vec::new(),
            vertex_to_faces: Vec::new(),
            edge_endpoints: Vec::new(),
            vertex_points: Vec::new(),
            vertex_dirty: Vec::new(),
            edge_dirty: Vec::new(),
            face_dirty: Vec::new(),
        }
    }

    /// Start building a graph programmatically.
    ///
    /// The caller provides the intended vertex/edge/face counts up front, then
    /// fills edge endpoints and edge/face incidence through the returned
    /// [`BRepGraphBuilder`].
    pub fn builder(vertex_count: usize, edge_count: usize, face_count: usize) -> BRepGraphBuilder {
        BRepGraphBuilder::new(vertex_count, edge_count, face_count)
    }

    //  € € O(1) adjacency queries  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// The point of the vertex occurrence at `vertex_idx` (the graph's vertex
    /// numbering); the origin when the entry is absent.
    fn vertex_point_of(&self, vertex_idx: usize) -> DVec3 {
        self.vertex_points
            .get(vertex_idx)
            .copied()
            .unwrap_or(DVec3::ZERO)
    }

    /// Faces that share `edge_idx` in their wire.  Expected length 2 for a
    /// manifold edge, 1 for a boundary edge, 0 if the index is out of range.
    #[inline]
    pub fn edge_adjacent_faces(&self, edge_idx: usize) -> &[usize] {
        self.edge_to_faces
            .get(edge_idx)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// Edge indices in the outer (+inner) wires of `face_idx`.
    #[inline]
    pub fn face_edges(&self, face_idx: usize) -> &[usize] {
        self.face_to_edges
            .get(face_idx)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// Edge indices incident to `vertex_idx`.
    #[inline]
    pub fn vertex_adjacent_edges(&self, vertex_idx: usize) -> &[usize] {
        self.vertex_to_edges
            .get(vertex_idx)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// Face indices adjacent to `vertex_idx` (faces whose wire touches it).
    #[inline]
    pub fn vertex_adjacent_faces(&self, vertex_idx: usize) -> &[usize] {
        self.vertex_to_faces
            .get(vertex_idx)
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// (start_vertex, end_vertex) for `edge_idx`.
    #[inline]
    pub fn edge_endpoints(&self, edge_idx: usize) -> Option<(usize, usize)> {
        self.edge_endpoints.get(edge_idx).copied()
    }

    //  € € Manifold / closed inspection  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// Returns `true` if every edge OCCURRENCE (TShape + Location, the
    /// TopTools_ShapeMapHasher identity) is shared by exactly 2 face
    /// occurrences (no boundary or non-manifold edges).
    ///
    /// Analogous to the `BRepCheck_Analyzer` manifold reading of the shape:
    /// `TopExp::MapShapesAndAncestors` (TopExp.cxx L80-114) keys per
    /// occurrence, so a prism's plate-outline edge TShape at its two
    /// locations is two independently-valenced rows.
    pub fn is_manifold(&self) -> bool {
        self.edge_to_faces.iter().all(|adj| adj.len() == 2)
    }

    /// Returns `true` if no edge has fewer than 2 adjacent faces (i.e., no
    /// boundary / free edges exist).
    pub fn is_closed(&self) -> bool {
        self.edge_to_faces.iter().all(|adj| adj.len() >= 2)
    }

    /// Returns edge indices where the number of adjacent faces is not exactly 2.
    ///
    /// - `adj.len() == 1`  ?free (boundary) edge
    /// - `adj.len() > 2` ?non-manifold edge
    /// - `adj.len() == 0`  ?orphan edge (not used in any face wire)
    pub fn non_manifold_edges(&self) -> Vec<usize> {
        self.edge_to_faces
            .iter()
            .enumerate()
            .filter(|(_, adj)| adj.len() != 2)
            .map(|(ei, _)| ei)
            .collect()
    }

    /// Edge indices with exactly one adjacent face.
    pub fn boundary_edges(&self) -> Vec<usize> {
        self.edge_to_faces
            .iter()
            .enumerate()
            .filter(|(_, adj)| adj.len() == 1)
            .map(|(ei, _)| ei)
            .collect()
    }

    /// Edge indices with zero adjacent faces.
    pub fn orphan_edges(&self) -> Vec<usize> {
        self.edge_to_faces
            .iter()
            .enumerate()
            .filter(|(_, adj)| adj.is_empty())
            .map(|(ei, _)| ei)
            .collect()
    }

    /// Edge indices with more than two adjacent faces.
    pub fn multi_face_edges(&self) -> Vec<usize> {
        self.edge_to_faces
            .iter()
            .enumerate()
            .filter(|(_, adj)| adj.len() > 2)
            .map(|(ei, _)| ei)
            .collect()
    }

    /// Vertex indices touched by multi-face edges (>2 adjacent faces).
    pub fn non_manifold_vertices(&self) -> Vec<usize> {
        let mut verts = HashSet::new();
        for ei in self.multi_face_edges() {
            if let Some((vs, ve)) = self.edge_endpoints(ei) {
                verts.insert(vs);
                verts.insert(ve);
            }
        }
        let mut out: Vec<usize> = verts.into_iter().collect();
        out.sort_unstable();
        out
    }

    /// Combined non-manifold summary report.
    pub fn non_manifold_summary(&self) -> NonManifoldSummary {
        NonManifoldSummary {
            boundary_edges: self.boundary_edges(),
            orphan_edges: self.orphan_edges(),
            multi_face_edges: self.multi_face_edges(),
            non_manifold_vertices: self.non_manifold_vertices(),
        }
    }

    /// The number of faces sharing `edge_idx` (the edge "valence").
    ///
    /// - 0  ?orphan edge
    /// - 1  ?boundary / free edge
    /// - 2  ?manifold edge (expected)
    /// - >2  ?non-manifold / T-junction edge
    #[inline]
    pub fn edge_valence(&self, edge_idx: usize) -> usize {
        self.edge_to_faces
            .get(edge_idx)
            .map(|v| v.len())
            .unwrap_or(0)
    }

    /// The number of edges incident to `vertex_idx` (vertex degree).
    #[inline]
    pub fn vertex_degree(&self, vertex_idx: usize) -> usize {
        self.vertex_to_edges
            .get(vertex_idx)
            .map(|v| v.len())
            .unwrap_or(0)
    }

    /// Generate actionable [`ManifoldRepairHints`] for this graph (the
    /// graph alone — the caller-held brep param retired: nothing in the
    /// hint walk read it).
    ///
    /// The algorithm classifies each problem edge and groups compatible
    /// boundary edges as stitchable pairs (same orientation length within 1e-6).
    ///
    /// Analogous to OCCT `BRepCheck_Analyzer` hint emission.
    pub fn repair_hints(&self) -> ManifoldRepairHints {
        let mut hints = Vec::new();

        //  € € Multi-face (non-manifold) edges  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
        let multi = self.multi_face_edges();
        for ei in &multi {
            hints.push(RepairHint::MultiManifoldEdge {
                edge_idx: *ei,
                face_count: self.edge_valence(*ei),
            });
        }

        //  € € Non-manifold vertices  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
        for vi in self.non_manifold_vertices() {
            let connected: Vec<usize> = self
                .vertex_adjacent_edges(vi)
                .iter()
                .copied()
                .filter(|&ei| self.edge_valence(ei) > 2)
                .collect();
            if !connected.is_empty() {
                hints.push(RepairHint::NonManifoldVertex {
                    vertex_idx: vi,
                    connected_multi_edges: connected,
                });
            }
        }

        //  € € Orphan edges  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
        for ei in self.orphan_edges() {
            hints.push(RepairHint::OrphanEdge { edge_idx: ei });
        }

        //  € € Boundary edges: find stitchable pairs  € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
        let boundary = self.boundary_edges();
        let mut paired: HashSet<usize> = HashSet::new();

        for i in 0..boundary.len() {
            let ei = boundary[i];
            if paired.contains(&ei) {
                continue;
            }
            let face_i = self.edge_adjacent_faces(ei).first().copied().unwrap_or(0);
            let (va, vb) = match self.edge_endpoints(ei) {
                Some(ep) => ep,
                None => continue,
            };
            let pa = self.vertex_point_of(va);
            let pb = self.vertex_point_of(vb);
            let len_i = (pb - pa).length();

            let mut matched = false;
            for &ej in boundary.iter().skip(i + 1) {
                if paired.contains(&ej) {
                    continue;
                }
                let (vc2, vd) = match self.edge_endpoints(ej) {
                    Some(ep) => ep,
                    None => continue,
                };
                let pc = self.vertex_point_of(vc2);
                let pd = self.vertex_point_of(vd);
                let len_j = (pd - pc).length();

                // Stitchable if both endpoints are coincident (within 1e-6),
                // possibly with reversed orientation.
                let direct = (pa - pc).length() < 1e-6 && (pb - pd).length() < 1e-6;
                let reverse = (pa - pd).length() < 1e-6 && (pb - pc).length() < 1e-6;
                let same_len = (len_i - len_j).abs() < 1e-6;

                if same_len && (direct || reverse) {
                    let face_j = self.edge_adjacent_faces(ej).first().copied().unwrap_or(0);
                    hints.push(RepairHint::StitchablePair {
                        edge_a: ei,
                        edge_b: ej,
                        face_a: face_i,
                        face_b: face_j,
                    });
                    paired.insert(ei);
                    paired.insert(ej);
                    matched = true;
                    break;
                }
            }
            if !matched {
                hints.push(RepairHint::UnmatchedBoundaryEdge {
                    edge_idx: ei,
                    face_idx: face_i,
                });
            }
        }

        ManifoldRepairHints { hints }
    }

    /// Returns vertex indices that are referenced by a number of edges other
    /// than the expected valence.  For a closed manifold each vertex has
    /// valence  ?2 (connected by at least 2 edges).
    pub fn low_valence_vertices(&self) -> Vec<usize> {
        self.vertex_to_edges
            .iter()
            .enumerate()
            .filter(|(_, adj)| adj.len() < 2)
            .map(|(vi, _)| vi)
            .collect()
    }

    //  € € Dirty / modification tracking  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// Mark vertex `vertex_idx` as having been modified.
    pub fn mark_vertex_modified(&mut self, vertex_idx: usize) {
        if let Some(d) = self.vertex_dirty.get_mut(vertex_idx) {
            *d = true;
        }
    }

    /// Mark edge `edge_idx` as having been modified.
    pub fn mark_edge_modified(&mut self, edge_idx: usize) {
        if let Some(d) = self.edge_dirty.get_mut(edge_idx) {
            *d = true;
        }
    }

    /// Mark face `face_idx` (flat index) as having been modified.
    pub fn mark_face_modified(&mut self, face_idx: usize) {
        if let Some(d) = self.face_dirty.get_mut(face_idx) {
            *d = true;
        }
    }

    /// Clear all dirty flags.
    pub fn clear_dirty(&mut self) {
        self.vertex_dirty.iter_mut().for_each(|d| *d = false);
        self.edge_dirty.iter_mut().for_each(|d| *d = false);
        self.face_dirty.iter_mut().for_each(|d| *d = false);
    }

    /// All vertex indices currently marked dirty.
    pub fn modified_vertices(&self) -> Vec<usize> {
        self.vertex_dirty
            .iter()
            .enumerate()
            .filter(|(_, d)| **d)
            .map(|(vi, _)| vi)
            .collect()
    }

    /// All edge indices currently marked dirty.
    pub fn modified_edges(&self) -> Vec<usize> {
        self.edge_dirty
            .iter()
            .enumerate()
            .filter(|(_, d)| **d)
            .map(|(ei, _)| ei)
            .collect()
    }

    /// All face indices (flat) currently marked dirty.
    pub fn modified_faces(&self) -> Vec<usize> {
        self.face_dirty
            .iter()
            .enumerate()
            .filter(|(_, d)| **d)
            .map(|(fi, _)| fi)
            .collect()
    }

    /// Returns `true` if any entity is dirty.
    pub fn has_modifications(&self) -> bool {
        self.vertex_dirty.iter().any(|&d| d)
            || self.edge_dirty.iter().any(|&d| d)
            || self.face_dirty.iter().any(|&d| d)
    }

    //  € € Accessor methods for checkpoint/rollback (used by rcad-advanced-modeling)  €

    /// Get a reference to the edge-to-faces adjacency table.
    pub fn edge_to_faces_table(&self) -> &[Vec<usize>] {
        &self.edge_to_faces
    }

    /// Get a reference to the face-to-edges adjacency table.
    pub fn face_to_edges_table(&self) -> &[Vec<usize>] {
        &self.face_to_edges
    }

    /// Get a reference to the vertex-to-edges adjacency table.
    pub fn vertex_to_edges_table(&self) -> &[Vec<usize>] {
        &self.vertex_to_edges
    }

    /// Get a reference to the vertex-to-faces adjacency table.
    pub fn vertex_to_faces_table(&self) -> &[Vec<usize>] {
        &self.vertex_to_faces
    }

    /// Get a reference to the edge endpoints table.
    pub fn edge_endpoints_table(&self) -> &[(usize, usize)] {
        &self.edge_endpoints
    }

    /// Get a reference to the vertex dirty flags.
    pub fn vertex_dirty_flags(&self) -> &[bool] {
        &self.vertex_dirty
    }

    /// Get a reference to the edge dirty flags.
    pub fn edge_dirty_flags(&self) -> &[bool] {
        &self.edge_dirty
    }

    /// Get a reference to the face dirty flags.
    pub fn face_dirty_flags(&self) -> &[bool] {
        &self.face_dirty
    }

    //  € € Graph traversal  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// Depth-first traversal of faces, starting from `seed_face_idx`.
    ///
    /// Faces are considered adjacent when they share at least one edge.
    /// Returns a `DfsFaces` iterator that yields flat face indices in DFS
    /// discovery order.
    ///
    /// Analogous to `BRepTools_WireExplorer` / `TopExp_Explorer` over `TopAbs_FACE`.
    pub fn dfs_faces(&self, seed_face_idx: usize) -> DfsFaces<'_> {
        DfsFaces::new(self, seed_face_idx)
    }

    /// Breadth-first traversal of faces, starting from `seed_face_idx`.
    ///
    /// Returns a `BfsFaces` iterator that yields flat face indices in BFS
    /// discovery order.
    pub fn bfs_faces(&self, seed_face_idx: usize) -> BfsFaces<'_> {
        BfsFaces::new(self, seed_face_idx)
    }

    /// Depth-first traversal of edges, starting from `seed_vertex_idx`.
    ///
    /// Visits each edge reachable by following edge-adjacency from the seed
    /// vertex.  Yields edge indices in DFS discovery order.
    pub fn dfs_edges_from_vertex(&self, seed_vertex_idx: usize) -> DfsEdgesFromVertex<'_> {
        DfsEdgesFromVertex::new(self, seed_vertex_idx)
    }
}

impl BRepGraphBuilder {
    /// Create an empty builder with pre-sized incidence tables.
    pub fn new(vertex_count: usize, edge_count: usize, face_count: usize) -> Self {
        Self {
            vertex_count,
            edge_count,
            face_count,
            edge_to_faces: vec![Vec::new(); edge_count],
            face_to_edges: vec![Vec::new(); face_count],
            edge_endpoints: vec![(0, 0); edge_count],
            vertex_dirty: vec![false; vertex_count],
            edge_dirty: vec![false; edge_count],
            face_dirty: vec![false; face_count],
        }
    }

    /// Set the start/end vertices of an edge.
    pub fn set_edge_endpoints(
        &mut self,
        edge_idx: usize,
        start_vertex: usize,
        end_vertex: usize,
    ) -> &mut Self {
        if let Some(slot) = self.edge_endpoints.get_mut(edge_idx) {
            *slot = (start_vertex, end_vertex);
        }
        self
    }

    /// Add an edge ace incidence entry.
    pub fn add_edge_face(&mut self, edge_idx: usize, face_idx: usize) -> &mut Self {
        if let Some(adj) = self.edge_to_faces.get_mut(edge_idx)
            && !adj.contains(&face_idx)
        {
            adj.push(face_idx);
        }
        self
    }

    /// Add a face dge incidence entry.
    pub fn add_face_edge(&mut self, face_idx: usize, edge_idx: usize) -> &mut Self {
        if let Some(adj) = self.face_to_edges.get_mut(face_idx)
            && !adj.contains(&edge_idx)
        {
            adj.push(edge_idx);
        }
        self
    }

    /// Mark a vertex dirty in the initial graph state.
    pub fn mark_vertex_modified(&mut self, vertex_idx: usize) -> &mut Self {
        if let Some(dirty) = self.vertex_dirty.get_mut(vertex_idx) {
            *dirty = true;
        }
        self
    }

    /// Mark an edge dirty in the initial graph state.
    pub fn mark_edge_modified(&mut self, edge_idx: usize) -> &mut Self {
        if let Some(dirty) = self.edge_dirty.get_mut(edge_idx) {
            *dirty = true;
        }
        self
    }

    /// Mark a face dirty in the initial graph state.
    pub fn mark_face_modified(&mut self, face_idx: usize) -> &mut Self {
        if let Some(dirty) = self.face_dirty.get_mut(face_idx) {
            *dirty = true;
        }
        self
    }

    /// Build the graph, deriving vertex incidence from edge endpoints and
    /// face-edge incidence, and validating internal consistency.
    pub fn build(self) -> Result<BRepGraph, Vec<String>> {
        let graph = self.build_unchecked();
        let errors = graph.validate_invariants();
        if errors.is_empty() {
            Ok(graph)
        } else {
            Err(errors)
        }
    }

    /// Build the graph without validation.
    pub fn build_unchecked(self) -> BRepGraph {
        let mut vertex_to_edges = vec![Vec::new(); self.vertex_count];
        for (edge_idx, &(start_vertex, end_vertex)) in self.edge_endpoints.iter().enumerate() {
            if start_vertex < self.vertex_count {
                vertex_to_edges[start_vertex].push(edge_idx);
            }
            if end_vertex < self.vertex_count && end_vertex != start_vertex {
                vertex_to_edges[end_vertex].push(edge_idx);
            }
        }

        let mut vertex_to_faces = vec![Vec::new(); self.vertex_count];
        for (face_idx, edges) in self.face_to_edges.iter().enumerate() {
            let mut vertices_on_face = HashSet::new();
            for &edge_idx in edges {
                if let Some(&(start_vertex, end_vertex)) = self.edge_endpoints.get(edge_idx) {
                    if start_vertex < self.vertex_count {
                        vertices_on_face.insert(start_vertex);
                    }
                    if end_vertex < self.vertex_count {
                        vertices_on_face.insert(end_vertex);
                    }
                }
            }
            for vertex_idx in vertices_on_face {
                vertex_to_faces[vertex_idx].push(face_idx);
            }
        }

        BRepGraph {
            vertex_count: self.vertex_count,
            edge_count: self.edge_count,
            face_count: self.face_count,
            edge_to_faces: self.edge_to_faces,
            face_to_edges: self.face_to_edges,
            vertex_to_edges,
            vertex_to_faces,
            edge_endpoints: self.edge_endpoints,
            vertex_points: vec![DVec3::ZERO; self.vertex_count],
            vertex_dirty: self.vertex_dirty,
            edge_dirty: self.edge_dirty,
            face_dirty: self.face_dirty,
        }
    }
}


//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
// Iterators
//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

/// DFS iterator over faces reachable from a seed face via shared edges.
pub struct DfsFaces<'g> {
    graph: &'g BRepGraph,
    stack: Vec<usize>,
    visited: HashSet<usize>,
}

impl<'g> DfsFaces<'g> {
    fn new(graph: &'g BRepGraph, seed: usize) -> Self {
        let mut visited = HashSet::new();
        let mut stack = Vec::new();
        if seed < graph.face_count {
            stack.push(seed);
            visited.insert(seed);
        }
        DfsFaces {
            graph,
            stack,
            visited,
        }
    }
}

impl Iterator for DfsFaces<'_> {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        let fi = self.stack.pop()?;
        // Push unvisited neighbors: faces reachable via edges of `fi`.
        for &ei in self.graph.face_edges(fi) {
            for &adj_fi in self.graph.edge_adjacent_faces(ei) {
                if self.visited.insert(adj_fi) {
                    self.stack.push(adj_fi);
                }
            }
        }
        Some(fi)
    }
}

/// BFS iterator over faces reachable from a seed face via shared edges.
pub struct BfsFaces<'g> {
    graph: &'g BRepGraph,
    queue: VecDeque<usize>,
    visited: HashSet<usize>,
}

impl<'g> BfsFaces<'g> {
    fn new(graph: &'g BRepGraph, seed: usize) -> Self {
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        if seed < graph.face_count {
            queue.push_back(seed);
            visited.insert(seed);
        }
        BfsFaces {
            graph,
            queue,
            visited,
        }
    }
}

impl Iterator for BfsFaces<'_> {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        let fi = self.queue.pop_front()?;
        for &ei in self.graph.face_edges(fi) {
            for &adj_fi in self.graph.edge_adjacent_faces(ei) {
                if self.visited.insert(adj_fi) {
                    self.queue.push_back(adj_fi);
                }
            }
        }
        Some(fi)
    }
}

/// DFS iterator over edges reachable from a seed vertex via edge-vertex adjacency.
pub struct DfsEdgesFromVertex<'g> {
    graph: &'g BRepGraph,
    edge_stack: Vec<usize>,
    vertex_stack: Vec<usize>,
    visited_edges: HashSet<usize>,
    visited_verts: HashSet<usize>,
}

impl<'g> DfsEdgesFromVertex<'g> {
    fn new(graph: &'g BRepGraph, seed_vertex: usize) -> Self {
        let mut visited_verts = HashSet::new();
        let mut vertex_stack = Vec::new();
        if seed_vertex < graph.vertex_count {
            vertex_stack.push(seed_vertex);
            visited_verts.insert(seed_vertex);
        }
        DfsEdgesFromVertex {
            graph,
            edge_stack: Vec::new(),
            vertex_stack,
            visited_edges: HashSet::new(),
            visited_verts,
        }
    }
}

impl Iterator for DfsEdgesFromVertex<'_> {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        // Expand vertices on the vertex stack into unvisited edges.
        while let Some(vi) = self.vertex_stack.pop() {
            for &ei in self.graph.vertex_adjacent_edges(vi) {
                if self.visited_edges.insert(ei) {
                    self.edge_stack.push(ei);
                }
            }
        }
        let ei = self.edge_stack.pop()?;
        // Push far-end vertex.
        if let Some((vs, ve)) = self.graph.edge_endpoints(ei) {
            for &vn in &[vs, ve] {
                if self.visited_verts.insert(vn) {
                    self.vertex_stack.push(vn);
                }
            }
        }
        // Drain new vertices immediately.
        while let Some(vi) = self.vertex_stack.pop() {
            for &nei in self.graph.vertex_adjacent_edges(vi) {
                if self.visited_edges.insert(nei) {
                    self.edge_stack.push(nei);
                }
            }
        }
        Some(ei)
    }
}

//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
// Checkpoint Data (for external checkpoint/rollback implementations)
//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

/// Public checkpoint data for external checkpoint/rollback implementations.
///
/// This is a public data structure that can be used by external crates
/// (like `rcad-advanced-modeling`) to implement checkpoint and rollback functionality.
///
/// Use [`BRepGraph::checkpoint_data`] to create and [`BRepGraph::restore_from_data`]
/// to restore.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BRepGraphCheckpointData {
    pub vertex_count: usize,
    pub edge_count: usize,
    pub face_count: usize,
    pub edge_to_faces: Vec<Vec<usize>>,
    pub face_to_edges: Vec<Vec<usize>>,
    pub vertex_to_edges: Vec<Vec<usize>>,
    pub vertex_to_faces: Vec<Vec<usize>>,
    pub edge_endpoints: Vec<(usize, usize)>,
    pub vertex_dirty: Vec<bool>,
    pub edge_dirty: Vec<bool>,
    pub face_dirty: Vec<bool>,
}

impl BRepGraph {
    //  € € Checkpoint data methods (for external checkpoint/rollback implementations)  € €

    /// Create a public checkpoint data snapshot.
    ///
    /// This returns a [`BRepGraphCheckpointData`] that can be used by external crates
    /// to implement checkpoint and rollback functionality.
    pub fn checkpoint_data(&self) -> BRepGraphCheckpointData {
        BRepGraphCheckpointData {
            vertex_count: self.vertex_count,
            edge_count: self.edge_count,
            face_count: self.face_count,
            edge_to_faces: self.edge_to_faces.clone(),
            face_to_edges: self.face_to_edges.clone(),
            vertex_to_edges: self.vertex_to_edges.clone(),
            vertex_to_faces: self.vertex_to_faces.clone(),
            edge_endpoints: self.edge_endpoints.clone(),
            vertex_dirty: self.vertex_dirty.clone(),
            edge_dirty: self.edge_dirty.clone(),
            face_dirty: self.face_dirty.clone(),
        }
    }

    /// Restore the graph from public checkpoint data.
    ///
    /// After this call the graph's adjacency tables, counts, and dirty flags
    /// are exactly as they were when the checkpoint data was created.
    pub fn restore_from_data(&mut self, data: &BRepGraphCheckpointData) {
        self.vertex_count = data.vertex_count;
        self.edge_count = data.edge_count;
        self.face_count = data.face_count;
        self.edge_to_faces = data.edge_to_faces.clone();
        self.face_to_edges = data.face_to_edges.clone();
        self.vertex_to_edges = data.vertex_to_edges.clone();
        self.vertex_to_faces = data.vertex_to_faces.clone();
        self.edge_endpoints = data.edge_endpoints.clone();
        self.vertex_dirty = data.vertex_dirty.clone();
        self.edge_dirty = data.edge_dirty.clone();
        self.face_dirty = data.face_dirty.clone();
    }

    //  € € Invariant validation  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €

    /// Validate internal topology invariants and return a list of error strings.
    ///
    /// An empty list means the graph is consistent.  Checks include:
    /// - Table lengths match the declared counts.
    /// - Every (start, end) vertex index in `edge_endpoints` is in bounds.
    /// - Every face index referenced by `edge_to_faces` is in bounds.
    /// - Every edge index referenced by `face_to_edges` is in bounds.
    ///
    /// Analogous to `BRepGraph_Validate` in OCCT 8.0.
    pub fn validate_invariants(&self) -> Vec<String> {
        let mut errors: Vec<String> = Vec::new();

        if self.edge_to_faces.len() != self.edge_count {
            errors.push(format!(
                "edge_to_faces length {}  ?edge_count {}",
                self.edge_to_faces.len(),
                self.edge_count
            ));
        }
        if self.face_to_edges.len() != self.face_count {
            errors.push(format!(
                "face_to_edges length {}  ?face_count {}",
                self.face_to_edges.len(),
                self.face_count
            ));
        }
        if self.vertex_to_edges.len() != self.vertex_count {
            errors.push(format!(
                "vertex_to_edges length {}  ?vertex_count {}",
                self.vertex_to_edges.len(),
                self.vertex_count
            ));
        }
        if self.vertex_to_faces.len() != self.vertex_count {
            errors.push(format!(
                "vertex_to_faces length {}  ?vertex_count {}",
                self.vertex_to_faces.len(),
                self.vertex_count
            ));
        }
        if self.edge_endpoints.len() != self.edge_count {
            errors.push(format!(
                "edge_endpoints length {}  ?edge_count {}",
                self.edge_endpoints.len(),
                self.edge_count
            ));
        }
        if self.vertex_dirty.len() != self.vertex_count {
            errors.push(format!(
                "vertex_dirty length {}  ?vertex_count {}",
                self.vertex_dirty.len(),
                self.vertex_count
            ));
        }
        if self.edge_dirty.len() != self.edge_count {
            errors.push(format!(
                "edge_dirty length {}  ?edge_count {}",
                self.edge_dirty.len(),
                self.edge_count
            ));
        }
        if self.face_dirty.len() != self.face_count {
            errors.push(format!(
                "face_dirty length {}  ?face_count {}",
                self.face_dirty.len(),
                self.face_count
            ));
        }

        // Check edge_endpoints vertex indices are in bounds.
        for (ei, &(vs, ve)) in self.edge_endpoints.iter().enumerate() {
            if vs >= self.vertex_count {
                errors.push(format!(
                    "edge {} start vertex {} out of range (vertex_count={})",
                    ei, vs, self.vertex_count
                ));
            }
            if ve >= self.vertex_count {
                errors.push(format!(
                    "edge {} end vertex {} out of range (vertex_count={})",
                    ei, ve, self.vertex_count
                ));
            }
        }

        // Check face indices referenced by edge_to_faces are in bounds.
        for (ei, faces) in self.edge_to_faces.iter().enumerate() {
            for &fi in faces {
                if fi >= self.face_count {
                    errors.push(format!(
                        "edge {} references face {} out of range (face_count={})",
                        ei, fi, self.face_count
                    ));
                }
            }
        }

        // Check edge indices referenced by face_to_edges are in bounds.
        for (fi, edges) in self.face_to_edges.iter().enumerate() {
            for &ei in edges {
                if ei >= self.edge_count {
                    errors.push(format!(
                        "face {} references edge {} out of range (edge_count={})",
                        fi, ei, self.edge_count
                    ));
                }
            }
        }

        errors
    }
}

//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €
// Tests
//  € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € € €


#[cfg(test)]
mod tests {
    use super::*;

    fn box_graph() -> BRepGraph {
        let body = crate::Body::box_solid(10.0, 6.0, 8.0).expect("thrivima box");
        BRepGraph::from_body(&body)
    }

    // Construction & counts

    #[test]
    fn box_from_body_is_closed_manifold_with_expected_counts() {
        let g = box_graph();
        assert_eq!(g.vertex_count, 8, "box: 8 vertices");
        assert_eq!(g.edge_count, 12, "box: 12 edges");
        assert_eq!(g.face_count, 6, "box: 6 faces");

        for ei in 0..g.edge_count {
            assert_eq!(
                g.edge_adjacent_faces(ei).len(),
                2,
                "edge {ei}: expected 2 adjacent faces"
            );
            assert_eq!(g.edge_valence(ei), 2, "edge {ei}: expected valence 2");
        }
        for fi in 0..g.face_count {
            let edges = g.face_edges(fi);
            assert_eq!(edges.len(), 4, "face {fi}: expected 4 edges, got {edges:?}");
        }
        for vi in 0..g.vertex_count {
            assert_eq!(
                g.vertex_adjacent_edges(vi).len(),
                3,
                "vertex {vi}: expected 3 adjacent edges"
            );
            assert_eq!(
                g.vertex_adjacent_faces(vi).len(),
                3,
                "vertex {vi}: expected 3 adjacent faces"
            );
            assert_eq!(g.vertex_degree(vi), 3, "vertex {vi}: degree 3");
        }

        assert!(g.is_manifold(), "unit box should be manifold");
        assert!(g.is_closed(), "unit box should be closed");
        assert!(g.non_manifold_edges().is_empty());
        assert!(g.low_valence_vertices().is_empty());
        assert!(g.non_manifold_summary().is_clean());
        assert!(g.repair_hints().is_empty());
        assert!(g.validate_invariants().is_empty());
        assert!(g.vertex_points.iter().all(|p| p.is_finite()));
    }

    #[test]
    fn non_thrivima_body_yields_empty_graph() {
        let body = crate::Body::from_triangle_soup(
            &[DVec3::ZERO, DVec3::X, DVec3::Y],
            &[[0, 1, 2]],
        )
        .expect("soup body");
        let g = BRepGraph::from_body(&body);
        assert_eq!(g.vertex_count, 0);
        assert_eq!(g.edge_count, 0);
        assert_eq!(g.face_count, 0);
        assert!(g.edge_adjacent_faces(0).is_empty());
        assert!(!g.has_modifications());
        assert!(g.validate_invariants().is_empty());
    }

    // Traversal

    #[test]
    fn box_traversals_visit_every_face_and_edge() {
        let g = box_graph();
        let mut visited: Vec<usize> = g.bfs_faces(0).collect();
        visited.sort_unstable();
        assert_eq!(visited, (0..6).collect::<Vec<_>>(), "BFS visits all 6 faces");

        let mut visited: Vec<usize> = g.dfs_faces(0).collect();
        visited.sort_unstable();
        assert_eq!(visited, (0..6).collect::<Vec<_>>(), "DFS visits all 6 faces");

        let mut edges: Vec<usize> = g.dfs_edges_from_vertex(0).collect();
        edges.sort_unstable();
        assert_eq!(edges, (0..12).collect::<Vec<_>>(), "DFS edges from a vertex");
    }

    // Dirty tracking & checkpoint data

    #[test]
    fn dirty_marking_and_checkpoint_restore() {
        let mut g = box_graph();
        assert!(!g.has_modifications());
        let cp = g.checkpoint_data();

        g.mark_vertex_modified(0);
        g.mark_edge_modified(3);
        g.mark_face_modified(5);
        g.mark_vertex_modified(9999);
        assert!(g.has_modifications());
        assert_eq!(g.modified_vertices(), vec![0]);
        assert_eq!(g.modified_edges(), vec![3]);
        assert_eq!(g.modified_faces(), vec![5]);

        g.restore_from_data(&cp);
        assert!(!g.has_modifications());
        assert!(g.modified_vertices().is_empty());
        assert!(g.modified_edges().is_empty());
        assert!(g.modified_faces().is_empty());
        assert_eq!(cp.edge_to_faces, g.edge_to_faces_table());
        assert_eq!(cp.face_to_edges, g.face_to_edges_table());
        assert_eq!(cp.edge_endpoints, g.edge_endpoints_table());
    }

    // Builder / programmatic API

    #[test]
    fn builder_constructs_and_validates_graph() {
        let mut builder = BRepGraph::builder(2, 1, 1);
        builder
            .set_edge_endpoints(0, 0, 1)
            .add_edge_face(0, 0)
            .add_face_edge(0, 0)
            .mark_face_modified(0);

        let built = builder.build().expect("builder output should validate");
        assert_eq!(built.vertex_count, 2);
        assert_eq!(built.edge_count, 1);
        assert_eq!(built.face_count, 1);
        assert_eq!(built.edge_endpoints(0), Some((0, 1)));
        assert_eq!(built.edge_adjacent_faces(0), &[0]);
        assert_eq!(built.face_edges(0), &[0]);
        assert_eq!(built.vertex_adjacent_edges(0), &[0]);
        assert_eq!(built.vertex_adjacent_edges(1), &[0]);
        assert_eq!(built.vertex_adjacent_faces(0), &[0]);
        assert_eq!(built.vertex_adjacent_faces(1), &[0]);
        assert!(built.modified_faces().contains(&0));
    }

    #[test]
    fn builder_reports_invalid_indices() {
        let mut builder = BRepGraph::builder(2, 1, 1);
        builder
            .set_edge_endpoints(0, 0, 7)
            .add_edge_face(0, 0)
            .add_face_edge(0, 0);

        let errors = builder
            .build()
            .expect_err("out-of-range endpoint should fail validation");
        assert!(
            errors
                .iter()
                .any(|error| error.contains("end vertex 7 out of range")),
            "expected endpoint validation error, got {errors:?}"
        );
    }
}
