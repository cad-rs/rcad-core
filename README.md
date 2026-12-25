# rcad-core

The geometry boundary of RCAD: the neutral `Body` / `GeometryError` facade over
the OCCT (Thrivima-Labs/OCCT-Rust `occt-*`), SolidCore, and triangle-soup
backends.

`rcad-core` owns the N-kernel plugin contract (`GeometryBackend` trait and the
`Body::with_backend` dispatch seam), the neutral geometry/topology vocabulary,
native geometry math, display tessellation helpers, and the backend payloads.

## Standalone build

`rcad-core` has no sibling-crate path dependencies: it is the geometry
boundary only (geometry/topology, backends, and neutral display
triangulation in `rcad_core::display_mesh`). The FEA mesh data model and
reverse-engineering contract live in `rcad-mesh`; the geometry-to-FEA mesh
bridge lives in `rcad-io`; STEP exchange lives in `rcad-io-step`.

Build/test standalone or from the `rcad` workspace:

```text
cargo check -p rcad-core --tests
cargo test -p rcad-core --lib
```
