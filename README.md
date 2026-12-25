# rcad-core

The geometry boundary of RCAD: the neutral `Body` / `GeometryError` facade over
the OCCT (Thrivima-Labs/OCCT-Rust `occt-*`), SolidCore, and triangle-soup
backends.

`rcad-core` owns the N-kernel plugin contract (`GeometryBackend` trait and the
`Body::with_backend` dispatch seam), the neutral geometry/topology vocabulary,
native geometry math, display tessellation helpers, and the backend payloads.

## Dependencies inside the rcad workspace

The crate is consumed as a git submodule at `rcad/libs/rcad-core`. Until
`rcad-mesh` and `rcad-io-step` are split into their own repositories, the
manifest resolves them as sibling paths (`../rcad-mesh`, `../rcad-io-step`),
so the working tree expects the `rcad` workspace layout:

```
rcad/
├── libs/
│   ├── rcad-core/      (this repository, submodule)
│   ├── rcad-mesh/
│   └── rcad-io-step/
```

Build/test from the containing `rcad` workspace:
`cargo check -p rcad-core --tests` and `cargo test -p rcad-core --lib`.
