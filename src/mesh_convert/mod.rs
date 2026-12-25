//! The surface-mesh converters and the mesh geometry query (形态 A 的 mesh
//! 拆分, 2026-12-11): the B-类 converters that produce [`rcad_mesh::Mesh`]
//! payloads live here so the data-model crate stays kernel-free. The neutral
//! vocabulary ([`rcad_mesh::Mesh`], element types, the re_contract payload)
//! stays in rcad-mesh.

pub mod brep_to_mesh;
pub mod query;

pub use brep_to_mesh::{mesh_from_triangles, surface_mesh};
pub use query::{MeshQuery, MeshRayHit};
