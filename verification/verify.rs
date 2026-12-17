//! Standalone Verus root for the production triangle topology modules.
//! Normals are uninterpreted by these algorithms. Use three f32 components
//! for the external vector type without loading serde or geometry code.
#![feature(proc_macro_hygiene)]
extern crate self as solidmesh_math;
pub type Vector3Float = [f32; 3];

#[path = "../crates/polygon-mesh/src/adjacency.rs"]
mod adjacency;
mod coverage;
mod edits;
mod incidence;
#[path = "../crates/polygon-mesh/src/kernel_indices.rs"]
mod kernel_indices;
#[path = "../crates/polygon-mesh/src/merge_pass.rs"]
mod merge_pass;
#[path = "../crates/polygon-mesh/src/strict.rs"]
mod strict;
#[path = "../crates/polygon-mesh/src/topology_edits.rs"]
mod topology_edits;
#[path = "../crates/polygon-mesh/src/triangles.rs"]
mod triangles;
#[path = "../crates/polygon-mesh/src/union_find.rs"]
mod union_find;
#[path = "../crates/polygon-mesh/src/vertex_rows.rs"]
mod vertex_rows;
#[path = "../crates/polygon-mesh/src/weld.rs"]
mod weld;
#[path = "../crates/polygon-mesh/src/winding.rs"]
mod winding;

use adjacency::*;
use vstd::prelude::*;
verus! {
fn graph_contract(faces: &[Face])
    requires faces.len() <= MAX_FACES,
{
    let g = build(faces);
    assert(graph_of(g, faces@));
    let ok = two_per_edge(&g);
    assert(ok == (forall|r: int| 0 <= r < g.edge_vertex0@.len() ==>
        (#[trigger] g.face_starts@[r]) + 2 == g.face_starts@[r + 1]));
}

// Equality of the packed sort key is exactly undirected edge identity,
// including signed indices passed to the adjacency-only queries.
fn same_edge(a: i32, b: i32, c: i32, d: i32) {
    let x = edge_key(a, b);
    let y = edge_key(c, d);
    assert((x == y) ==> ((a == c && b == d) || (a == d && b == c)));
    if (a == c && b == d) || (a == d && b == c) {
        assert(low(x) == low(y) && high(x) == high(y));
        assert(x == y) by(bit_vector)
            requires ((x >> 32) as i32) == ((y >> 32) as i32),
                     ((x & 0xFFFF_FFFFu64) as i32) == ((y & 0xFFFF_FFFFu64) as i32);
    }
}
}

verus! {
fn kernel_roundtrip(f: &[Face], count:usize, p:usize)
    requires f.len() <= usize::MAX/3, p < 3*f.len(),
        topology_edits::bounded(f@[p as int/3],count as int),
{
    let indices = kernel_indices::encode(f);
    let id = kernel_indices::decode(indices[p],count);
    assert(id == Some(strict::corner(f@[p as int/3],p as int%3).0));
}

fn reject_alias(i:u64, count:usize)
    requires i > i32::MAX || i >= count,
{
    let id = kernel_indices::decode(i,count);
    assert(id.is_none());
}
}
