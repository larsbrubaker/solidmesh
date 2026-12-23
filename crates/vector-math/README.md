# solidmesh-math

Deterministic `f64` vectors, matrices, quaternions, planes, rays, bounds, a BVH and colours, the math under the solidmesh mesh kernel.

The mesh BVH uses [TinyBVH Rust](https://github.com/larsbrubaker/tinybvh-rust) in double precision. `bvh::build_bounds` returns its native box hierarchy. The existing flat and owned item interfaces expose TinyBVH's spatial grouping, so node numbering and traversal order can differ from earlier releases.

Most users depend on [`solidmesh`](https://crates.io/crates/solidmesh), which re-exports this crate as `solidmesh::math`.

It is one of the four crates of [solidmesh](https://github.com/larsbrubaker/solidmesh): pure,
deterministic Rust that builds for `wasm32-unknown-unknown`. The
[repository README](https://github.com/larsbrubaker/solidmesh#readme) says what the library does,
shows the live demo and lists the crates; the API is documented on
[docs.rs](https://docs.rs/solidmesh-math).

License: BSD-2-Clause.
