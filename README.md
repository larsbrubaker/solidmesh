# solidmesh

[![crates.io](https://img.shields.io/crates/v/solidmesh.svg)](https://crates.io/crates/solidmesh)
[![docs.rs](https://docs.rs/solidmesh/badge.svg)](https://docs.rs/solidmesh)
[![License: BSD-2-Clause](https://img.shields.io/crates/l/solidmesh.svg)](LICENSE)
[![Live Demo](https://img.shields.io/badge/demo-live-brightgreen)](https://larsbrubaker.github.io/solidmesh/)

**Solid modeling on triangle meshes, in pure Rust: booleans, fillets and chamfers, repair, and
implicit (SDF) operations that keep closed solids closed.**

[![Live WASM demo](README_HERO.png)](https://larsbrubaker.github.io/solidmesh/)

<p align="center"><a href="https://larsbrubaker.github.io/solidmesh/"><b>▶ Try the live demo</b></a></p>

solidmesh is the geometry kernel behind MatterCAD, moved out of the application into its own
library so that others can use it and build on it. It works on the meshes real pipelines contain
(STL and 3MF downloads, scans, triangle soup) as well as on clean modeled parts, builds for
`wasm32-unknown-unknown`, contains no C or C++, and gives the same answer on every platform.

> Part of the [rust-apps](https://github.com/larsbrubaker/rust-apps) suite — a collection of Rust graphics and geometry libraries by Lars Brubaker.

## Status

**0.2.0 is on crates.io.** The four crates moved in from the MatterCAD workspace with their
history, and MatterCAD depends on them by path, from a solidmesh checkout beside its own. Fillets
and chamfers are one call, `solidmesh::bevel_part`, whose request carries the constructions it
may take (`BevelRouting`; the default is MatterCAD's) and whose outcome reports refusals as codes
for the caller to word. The documented API on docs.rs is the semver promise; the `solidmesh`
crate also has modules hidden from its docs (the constructions and the readings MatterCAD builds
on), which may change in any release.

## Crates

| Crate | Links | Import as | Folder | What it holds |
|---|---|---|---|---|
| [`solidmesh`](https://crates.io/crates/solidmesh) | [docs](https://docs.rs/solidmesh) | `solidmesh` | `crates/geometry-processing` | Fillets and chamfers on mesh edges, corners and outlines, and picking what to round; re-exports the other three as `solidmesh::math`, `solidmesh::clipper` and `solidmesh::mesh` |
| [`solidmesh-mesh`](https://crates.io/crates/solidmesh-mesh) | [docs](https://docs.rs/solidmesh-mesh) | `solidmesh_mesh` | `crates/polygon-mesh` | The triangle mesh; welding, winding, measures; booleans on [manifold-rust](https://github.com/larsbrubaker/manifold-rust); repair; graded surface remeshing for analysis; SDF and implicit meshing; convex hull and Minkowski sums; extrusion and revolution of 2D outlines; slicing; ray tracing; STL; finding sharp edge chains, flat faces, holes and cylinders to measure |
| [`solidmesh-clipper`](https://crates.io/crates/solidmesh-clipper) | [docs](https://docs.rs/solidmesh-clipper) | `solidmesh_clipper` | `crates/clipper-library` | A Clipper 6.4.2 port (integer polygon booleans, offsets, simplification) and the polygon helpers on clipper2-rust's types that the kernel slices, extrudes and revolves with |
| [`solidmesh-math`](https://crates.io/crates/solidmesh-math) | [docs](https://docs.rs/solidmesh-math) | `solidmesh_math` | `crates/vector-math` | Vectors, matrices, quaternions, planes, rays and bounds in `f64` and `f32`; a BVH; colours, rectangles and the progress reporter the kernel shares with its callers |

The folders keep the names MatterCAD has always used, so the history follows the files.

The development branch uses [TinyBVH Rust](https://github.com/larsbrubaker/tinybvh-rust)
for spatial hierarchies. Scene and remeshing trees use double precision. The geometry
queries in `g3` use compact, outward-rounded float boxes with double-precision
triangle tests to stay within the mesh reducer’s memory budget. Both math and mesh
pin the same Git revision until the crate is published. Existing scene and mesh queries keep their public types.
Tree shape, primitive order and the selected face on an exact tie may change.

## Using it

`solidmesh` is the one dependency:

```toml
[dependencies]
solidmesh = "0.2"
```

```rust
use std::sync::Arc;

use solidmesh::mesh::solids::platonic_solids::create_cube;
use solidmesh::mesh::CancelToken;
use solidmesh::{bevel_part, pick, BevelPartRequest, BevelSelectionKind, FaceGroup, FeatureEdgeSet};

// A 20 mm cube and its sharp edges, read at a 20 degree bend threshold.
let cube = Arc::new(create_cube(20.0, 20.0, 20.0));
let edges = FeatureEdgeSet::create_with_angle(&cube, 20.0);

// Pick one edge and round it with a 3 mm fillet of 8 segments.
let picked = pick::group_from_edge(
    &edges,
    0,
    BevelSelectionKind::Edge,
    FaceGroup::DEFAULT_CURVE_TOLERANCE_DEGREES,
)?;
let request = BevelPartRequest::new(Some(cube), vec![picked], 3.0, 8, true, 20.0);
let outcome = bevel_part(request, &CancelToken::new(), None)?;

// One row per pick: built, or refused with a code and the largest size that fits.
let rounded = outcome.mesh; // None when nothing built
```

`solidmesh::pick` turns a click on a part into a pick (an edge, its tangent chain, a face's rim or
a corner); `solidmesh::path` rounds the corners of 2D contours. Booleans, outlines, implicit
surfaces and STL are in `solidmesh::mesh`. The [demo's bindings](demo/wasm/src) use only this
documented API, and are a worked example of each.

## Demo

The [live demo](https://larsbrubaker.github.io/solidmesh/) runs the library itself in the browser,
compiled to WebAssembly: fillets and chamfers through their one entry point,
`solidmesh::bevel_part` (pick edge chains, single edges, face rims or corners on a part, set
one radius for them all, and see the part rounded in one call; a pick that does not fit is refused
with the size that would), booleans (including inside-out and self-intersecting operands), outlines
extruded with bevels or revolved, smooth implicit blends meshed by marching cubes or dual
contouring, Minkowski sums and convex hulls, mesh repair, a part to measure and download as STL,
and a physically based path traced view of a part (the library's path tracer, with material and
light presets, at up to a million triangles). Each page shows the operation's time and the result's triangle
count, volume and area.

It lives in `demo/`: `demo/wasm` is the bindings crate (a workspace member, never published), the
pages are TypeScript built with [Bun](https://bun.sh), and `.github/workflows/deploy-demo.yml`
publishes it to GitHub Pages on every push to `main`. To run it locally, from `demo/`:

```
bun install
bun run build:wasm     # wasm-pack build into demo/public/pkg
bun run dev            # http://localhost:3030
```

With the dev server running, `bun run capture:thumbs` renders the page thumbnails and
`bun run capture:hero` screenshots the home page into `README_HERO.png`, both through a headless
Edge or Chrome (`demo/capture-thumbs.ts` says how).

## Design rules

- **Pure, safe Rust.** No C or C++, no `-sys` crates, no native build scripts; every library
  crate builds for `wasm32-unknown-unknown`.
- **Deterministic.** `f64` geometry in a stable operation order, never `mul_add`; explicit
  tie-breaks wherever order reaches a result.
- **Closed in, closed out.** An operation on a closed solid returns a closed solid or a typed
  refusal that says why, with the largest size that would have worked where there is one.
- **Errors are values.** Library code returns `Result`s and never panics on input.

## Building

The crates depend on three sibling libraries by path, so check them out beside this repository:

```
<any folder>/
  solidmesh/       github.com/larsbrubaker/solidmesh
  manifold-rust/   github.com/larsbrubaker/manifold-rust
  clipper2-rust/   github.com/larsbrubaker/clipper2-rust
  tess2-rust/      github.com/larsbrubaker/tess2-rust
```

`rust-toolchain.toml` pins the Rust version (rustup installs it on first use). From
`solidmesh/`:

```
cargo fmt --check
cargo clippy --workspace --all-targets -- -D warnings
cargo nextest run --workspace     # or: cargo test --workspace
```

The tests include the repository gates (file headers and size, Markdown placement, permissive
licenses and pure-Rust dependencies, the browser-safe clock); CI runs the same commands plus a
`wasm32-unknown-unknown` build of every library crate.

The `solidcore_cases` test replays solidcore's user-reported fillet and chamfer recipes against
the bevel and holds each one's outcome (pass, known-failing with its reason, unported);
`scripts/sync_solidcore_cases.sh` brings those cases up to a newer solidcore commit and lists
what changed.

## Mesh topology and formal verification

Use `Mesh::is_2_manifold()` when each used vertex must have a single connected
fan of consistently oriented triangles. For example, two tetrahedra sharing
only one vertex index pass the two older checks and fail this one.

| Method | What it checks | Empty mesh |
| --- | --- | --- |
| `is_manifold()` | Exactly two face-edge occurrences per undirected edge | Pass |
| `is_closed_consistently_wound()` | One traversal each way and distinct corners | Fail |
| `is_2_manifold()` | In-bounds distinct corners and a single directed cycle of neighbors at every used vertex | Pass |

These are index-based checks. Separate shells and unused vertices are fine.
Coincident positions with different indices remain distinct. Self-intersections,
triangle area and outward orientation require geometric checks.

The `verus` CI job runs on pushes to main and pull requests to main. On Linux
or macOS with rustup, run the same checks from the repository root.

```bash
bash verification/check.sh --install-toolchain  # first run
bash verification/check.sh                      # subsequent runs
```

The script checks the pinned download's SHA-256 digest and runs Verus with
`--no-cheating`. Ordinary Cargo builds have no verifier dependency. The
[proof root](verification/verify.rs) reads the production [edge graph](crates/polygon-mesh/src/adjacency.rs)
and [strict classifier](crates/polygon-mesh/src/strict.rs). Normals are modeled
as three floats and never inspected.

* The batch graph proof covers signed endpoint packing, three occurrences
  per face, sorting, compressed face ranges, valid row queries and the
  two-occurrences check. Its signed 32-bit offsets support at most
  715,827,882 faces. Both constructors check the limit before allocating.
* The per-vertex face lists used by Ungroup and T-junction repair include
  exactly the incident faces in source order, once per matching corner.
  This requires valid vertex indices and at most i32::MAX faces.
* [Ungroup](crates/polygon-mesh/src/components.rs) walks one component at
  a time. Verus proves termination, exact reachability through shared vertex
  IDs, and one visit per face across the seed scan. Tests cover discovery
  order, mesh reconstruction and cancellation. The geometric sliver filter
  is outside the proof.
* The [incremental builder](crates/polygon-mesh/src/mesh_edge_graph_steps.rs)
  verifies each stage from filling the slots through sorting short runs,
  resumable merging and writing the graph. Every unfinished call decreases
  a nonnegative rank, including with a zero budget. The answer is delivered
  once. [Graph uniqueness](verification/graph_unique.rs) establishes that
  the edge endpoints, row offsets and face occurrences match the batch
  builder exactly, including duplicate slots. The work budget is approximate
  and does not bound wall-clock time.
* The strict check sorts the three directed neighbor links contributed by
  each face. Verus checks the decision against the vertex-link predicate.
  A reported failing fan identifies an in-range vertex that fails that predicate.
  The [coverage proof](verification/coverage.rs) establishes that the first
  return at the full degree visits every link once and that every edge has
  a unique opposite traversal.

Surface and point bevels check the stored triangles for finite, nonzero
area and strict connectivity. Rounding can make adjacent points coincide
or leave a straight triangle along a seam. Before publishing, the builder
can contract those zero-length edges or split the adjacent triangle at
the middle point. It checks the repaired result again and remaps blend
faces. The geometric tests and repair are runtime checks. The proof of
the classifier alone cannot rule out geometric self-intersections.

The [edit proofs](verification/edits.rs) check the production
[selection, compaction and reversal code](crates/polygon-mesh/src/topology_edits.rs).

* Given the keep mask from plane splitting or degenerate-face removal, every
  surviving face appears exactly once, in order, with its original source ID.
  Removing triangles can open a closed surface.
* On in-range inputs, vertex compaction removes precisely the unused entries.
  It preserves the position at every corner and whether any two corners
  share an index, even when distinct vertices have identical positions.
* Winding reversal reverses each directed neighbor link, preserves the
  undirected edges, and restores all indices when applied twice.
* [Vertex fan connectivity](verification/fans.rs) is equivalent to the
  strict classifier’s cycle condition for valid triangles with unique,
  balanced links. Any two-coloring of neighbors that agrees along every
  link must be constant around the vertex. A shorter cycle would separate
  the visited neighbors from the rest. The [edit proof](verification/isomorphism.rs)
  transfers this condition in both directions. Reversing all faces or
  compacting in-range indices preserves the exact strict classification,
  including rejection of pinched vertices.

Selection uses signed 32-bit source IDs and compaction uses signed 32-bit
vertex IDs. The wrappers reject counts above `i32::MAX` for those inputs.
Area thresholds, plane intersections, normal calculation and texture
interpolation remain outside these index proofs.

[Appending meshes](crates/polygon-mesh/src/append.rs) with `copy_faces`
keeps both vertex arrays in order, preserves the original faces and shifts
each copied corner into a disjoint range. Out-of-range source corners and
unrepresentable combined counts are rejected before mutation. Invalid
texture keys cannot overwrite earlier faces. For an in-range destination,
[the closure proof](verification/append_closed.rs) shows that two closed
inputs stay closed, even at coincident positions. Either input can also
have no faces, with the result closed unless both are empty. The
[strict preservation proof](verification/isomorphism.rs) also shows that
copying between strict meshes preserves one fan per used vertex. The transformed
`copy_all_faces` path creates separate vertices per face and is outside
this closure guarantee.

[Interior splits and flips](crates/polygon-mesh/src/g3/edge_patch.rs) reject
a doubled triangle before allocating a vertex or changing any adjacency.
With valid incident faces and a fresh split vertex, distinct opposite tips
are necessary and sufficient to avoid duplicate new spokes in a split or a
self-edge in a flip. The [patch proof](verification/patch.rs) transfers
connectivity across a replacement with the same directed boundary. The
[interior edit proofs](verification/interior.rs) apply it to the production
triangle constructors. Starting from a strict mesh, a split with an unused
vertex ID or a flip to an absent diagonal preserves the strict classifier
for the whole output. Inserting an unused vertex into a single triangle
and retaining all three child triangles also preserves strictness. This assumes opposite incident orientations, distinct
tips, all other triangles retained and the live face list reflecting those
edits. Face ordering and cyclic corner rotations are arbitrary. Dynamic
allocation, edge tables, refcounts and geometry remain outside the proof.

[Dynamic mesh collapse](crates/polygon-mesh/src/g3/collapse_topology.rs)
checks every incident edge against the kept vertex’s block and both overflow
slices. Given valid incidence lists, the scan rejects exactly the unexpected
shared neighbors and returns the matching opposite edges on success. Local
proofs cover the opposite-face test for tetrahedra, seam classification and
refusal, first-slot replacement, sorted endpoints and promotion of the second
face on deletion.

The [contraction proof](verification/contraction.rs) covers the complete
strict classification after an interior collapse of arbitrary degree.
The two incident triangles must have distinct opposite vertices. With
complete incident lists the production neighbor guard rules out duplicate
links. The two old cycles join into one through their common neighbors.
The theorem assumes the live face list removes precisely the incident
pair and relabels the removed vertex on all surviving triangles. It leaves
edge table maintenance, geometric error and texture interpolation unchecked.

[Subdivision](crates/polygon-mesh/src/subdivision.rs) pairs each crossing
vertex with its plane in forward or reverse traversal order. Adjacent fan
triangles cancel their common spoke before any area filtering. Emitted
triangles come from consecutive ring corners with the same parent ID.
For a complete list of strict crossings, consecutive ranks skip no cut.
If the ring has no strict straddles and on-plane points stay on or below
later planes, discarding the below-plane run creates no straddling chord.
These are discrete guarantees. Floating-point classification, completeness
of the computed crossing list, degenerate filtering and welding are outside
this argument, so the defensive interpolation remains in place.

The [attribute helpers](crates/polygon-mesh/src/attributes.rs) preserve
vertex/UV pairs on reversal and restore each distinct corner key to its
original UV under any permutation. Repeated keys use the first match.
Copies use the source row when painted and white for missing rows,
preserving deliberately transparent paint. Verus also checks the number
and identity of parent entries appended for each split. Image lookups
and barycentric interpolation remain covered by tests.

[T-junction repair](crates/polygon-mesh/src/junction.rs) takes each
source face at most once per pass. On a shared split chain, opposite faces
walk every nondegenerate replacement segment in opposite directions.
The checks cover distinct in-range child indices and lookup in the
original and pending vertex arrays. Discovery, projection, area thresholds
and whether the bounded passes find every junction remain geometric tests.

The [winding check](crates/polygon-mesh/src/winding.rs) accepts exactly
nonempty face lists with no self edges, no duplicate directed edges and a
reverse for every directed edge. The edit proofs show its answer stays the
same under both compaction of in-range inputs and whole-mesh reversal,
including when the original answer was false.

For axis-aligned rectangular prisms, [simultaneous bevels](crates/geometry-processing/src/bevel/part/surface_part_builder/prism.rs)
construct all twelve equal chamfers at once, with each corner at the
intersection of three cutting planes. Parallel cuts that consume a full
side share the tangent station. The default keeps MatterCAD’s crest and
size-search behavior for two opposing edges. SolidCraft callers can use
`bevel_part_with_tangent_limit` to stop at tangency instead. In that mode,
oversized pairs offer the exact half-width
after constructing and checking that fit. The [index proofs](crates/geometry-processing/src/bevel/part/surface_part_builder/prism_strip.rs)
check the ideal half-setback coordinates, bounds, distinct corners and
opposing wall and cap seams. The production path checks the rounded
coordinates for outward faces and the output for strict manifoldness.
The tangent-limit path also handles three equal rounds at a box corner,
straight cuts across changing wall depths, circular cuts at knife edges,
rounded notches, smooth extrusion rims and circular bosses on rectangular
slabs. For an inclined boss, the rolling ball’s center follows the
intersection of the offset plane and offset cylinder. The builder checks
the slab, cap, wall facets and selected seams before replacing the surface.
Other shapes and selections continue through the general construction.
Verus checks the corner grid and the indices joining adjacent rings.
Floating-point fit and tangency are tested numerically.

Use `bevel_part_with_options` to select the geometry and intersection
policy independently. `BevelGeometry::Fitted` enables the fitted profiles
and corner patches, with a straight sweep after a refusal. `SweepFirst`
tries the sweep first. `BevelIntersection::AllowCrest` retains the crest and
size search on opposing cuts. `StopAtTangency` enforces the half-span
limit even with `BevelGeometry::Legacy`. The two existing entry points
keep their original pairings.

Use `bevel_part` when regenerating saved MatterCAD operations. Switching
an existing operation to the tangent-limit entry point can change the
surface, the reported fit and the progress sequence. For example, two
3 mm rounds on opposite edges of a 4 mm rib can form a crest in
MatterCAD. The tangent-limit entry point refuses that pair and offers
2 mm. It also keeps short edges on clean, consistently wound solids
so a distant bevel preserves detail on a lofted wall.

The [direct edits](crates/geometry-processing/src/direct_edit.rs) include
lofting corresponding XY polygons, sweeping a connected planar region
with its holes and offsetting a single planar face or circular boss
with a tangent round. Loft sections need corresponding vertices and
clearance between side strips. Face offsets require clearance from
other features. These operations do not perform a general collision
search. [Verus](crates/geometry-processing/src/sweep_indices.rs)
checks paired cap indices and the winding of the sweep wall triangles.

For sampled curves, `extrude_sampled_contours` preserves the supplied
stations when the triangulation permits it. The SolidCraft runner uses
this entry point and checks volume convergence across three resolutions.
It also checks that the patterned sockets have separate, complete inward
cylindrical walls. That case stays partly graded because the source
CAD face count cannot be recovered from triangles.

For extrusion, bevel, sweep and revolve, the [cap check](crates/polygon-mesh/src/cap_boundary.rs)
accepts exactly the directed boundary left by the triangles. It rejects
self edges, duplicate directed edges and requests that cancel one another.
The diagonal flip preserves the four outer edges and total signed area in
mathematical integers. These proofs do not establish that a triangulation
covers a polygon geometrically or that a fallback fan is valid. The render
cache also uses the verified index decoder before installing any corners.

The [welding code](crates/polygon-mesh/src/weld.rs) assigns a unique
index per position key and retains exactly the triangles with three distinct
keys, in source order. Its input must have in-range indices and a deterministic
key function. Separate bit-level proofs cover 32- and 64-bit signed zero,
infinities, NaNs and finite values. Extracting the coordinate bits, deciding
when to weld, and installing the result are outside this proof. Welding
can intentionally change connectivity. Face colors are remapped by source
index, with the uncolored fallback for missing entries.

The [MeshGL64 boundary](crates/polygon-mesh/src/kernel_indices.rs)
checks complete property rows and triangles, direct property merges,
bounded run ranges and lossless conversion of valid triangle indices.
Malformed geometry returns a kernel error. Invalid run ranges cannot wrap
into another face's color or image. The proofs cover these index operations,
leaving the kernel itself and the texture sampling code outside their scope.

For [vertex grouping](crates/polygon-mesh/src/union_find.rs), the proofs
track each original vertex's representative and each root's exact population.
Both parent walks terminate because stored sizes strictly increase on every
non-root edge. Compression preserves membership. Union changes only the
two named sets, keeps the larger root (first on ties), and cannot overflow
the population count. Numbering gives one dense ID per root in root order.
[Distance welding](crates/polygon-mesh/src/merge_faces.rs) maps the corners
through these IDs and preserves the source ID of each surviving triangle.
The proofs assume a deterministic area test and in-range input corners.
Box queries, averaging and normal calculation are tested separately.

[Polygon fans and index lists](crates/polygon-mesh/src/triangles.rs)
preserve corner order. Explicit polygons retain the first occurrence of
each vertex ID. A fan appends exactly one triangle per corner after the
first two and leaves earlier faces intact. Appending a new vertex block
checks that the combined count fits a signed 32-bit index. Flat index
lists round-trip complete triples and drop a trailing partial triple.
The normal callback requires valid positions for the emitted corners.

[Clipper 6 edge selection](crates/clipper-library/src/clipper6/contribution.rs)
uses the subject and clip fill rules independently. A closed edge contributes
exactly when the Boolean answer changes across it. The proofs also cover
open subject lines and signed winding transitions. They assume unit crossing
directions for closed edges, representable counts and normalized even-odd
parity. The sweep's geometric ordering remains outside the proof.

[Clipper 6 output rings](crates/clipper-library/src/clipper6/ring.rs) exchange
successors and bypass removed points while preserving reciprocal links on
the remaining linked nodes. Given a simple ring with reciprocal links,
counting returns its exact length and reversal swaps each pair of links,
preserving payloads and unrelated nodes. Both walks are bounded by the
arena size. The proof assumes valid splice inputs and leaves the choice
of which polygons to join to the clipping engine.

The proofs rely on Verus, its solver and standard-library contracts, including
tuple sorting and hash table operations. They assume successful allocation.
Geometric repair decisions and Boolean operations are outside this proof.

## License

BSD-2-Clause ([LICENSE](LICENSE)). Third-party code the crates adapt is listed, by the crate
that carries it, in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
