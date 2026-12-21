//! Standalone Verus root for the production triangle topology modules.
//! Normals are uninterpreted by these algorithms. Use three f32 components
//! for the external vector type without loading serde or geometry code.
#![feature(proc_macro_hygiene)]
extern crate self as solidmesh_math;
pub type Vector3Float = [f32; 3];

#[path = "../crates/polygon-mesh/src/adjacency.rs"]
mod adjacency;
#[path = "../crates/polygon-mesh/src/append.rs"]
mod append;
mod append_closed;
#[path = "../crates/polygon-mesh/src/attributes.rs"]
mod attributes;
#[path = "../crates/polygon-mesh/src/junction.rs"]
mod junction;
#[path = "../crates/polygon-mesh/src/components.rs"]
mod components;
#[path = "../crates/clipper-library/src/clipper6/contribution.rs"]
mod contribution;
#[path = "../crates/clipper-library/src/clipper6/ring.rs"]
mod ring;
#[path = "../crates/polygon-mesh/src/g3/collapse_topology.rs"]
mod collapse_topology;
#[path = "../crates/polygon-mesh/src/g3/edge_patch.rs"]
mod edge_patch;
mod coverage;
mod fans;
mod patch;
mod interior;
mod contraction;
mod isomorphism;
mod edits;
mod incidence;
mod graph_unique;
#[path = "../crates/polygon-mesh/src/kernel_indices.rs"]
mod kernel_indices;
#[path = "../crates/polygon-mesh/src/merge_faces.rs"]
mod merge_faces;
#[path = "../crates/polygon-mesh/src/merge_pass.rs"]
mod merge_pass;
#[path = "../crates/polygon-mesh/src/graph_runs.rs"]
mod graph_runs;
#[path = "../crates/polygon-mesh/src/mesh_edge_graph_steps.rs"]
mod mesh_edge_graph_steps;
#[path = "../crates/polygon-mesh/src/strict.rs"]
mod strict;
#[path = "../crates/polygon-mesh/src/subdivision.rs"]
mod subdivision;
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

verus! {
// Exercise the same increasing seed scan as Ungroup. Every completed
// component is disjoint from prior output, and none can be missed.
fn partition(faces: &[Face], n:usize)
    requires faces.len()<=i32::MAX, vertex_rows::valid(faces@,n as int)
{
    let rows=vertex_rows::build(faces,n);
    let mut seen=std::collections::HashSet::<i32>::new();
    let mut stack=Vec::new();
    let mut ids=Vec::new();
    let mut i=0usize;
    while i<faces.len()
        invariant components::index(faces@,rows@), faces.len()<=i32::MAX, i<=faces.len(),
            vstd::std_specs::hash::hash_set_inv(&seen), components::closed(faces@,seen@),
            stack.len()==0,
            forall|j:i32| 0<=j<i ==> #[trigger] seen@.contains(j),
        decreases faces.len()-i
    {
        let seed=i as i32;
        if !seen.contains(&seed) {
            let ghost prior=seen@;
            ids.clear();
            components::walk(faces,&rows,seed,&mut seen,&mut stack,&mut ids);
            assert(ids@.no_duplicates());
            assert forall|b:i32| #[trigger] ids@.contains(b) implies !prior.contains(b)
                && components::reaches(faces@,seed,b) by {
                let k=choose|k:int| 0<=k<ids.len() && ids@[k]==b;
            }
            assert(components::reaches(faces@,seed,seed));
            assert(ids@.contains(seed));
        }
        i+=1;
    }
    assert forall|j:i32| #[trigger] seen@.contains(j)==(0<=j<faces.len()) by {}
}
}

#[path = "../crates/polygon-mesh/src/cap_boundary.rs"]
mod cap_boundary;

#[path = "../crates/geometry-processing/src/bevel/part/surface_part_builder/prism_strip.rs"]
mod prism_strip;

#[path = "../crates/geometry-processing/src/sweep_indices.rs"]
mod sweep_indices;
