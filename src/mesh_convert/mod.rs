//! Triangle-mesh geometry queries (the neutral ray/nearest surface over a
//! triangle set; no FEA mesh model crosses this boundary).

pub mod query;

pub use query::{MeshQuery, MeshRayHit};
