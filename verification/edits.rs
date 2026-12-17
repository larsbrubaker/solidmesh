//! Consequences for adjacency and the directed links used by the strict
//! classifier. Quantifying over arbitrary corners also covers shared edges.
use crate::adjacency::{incidence, Face};
use crate::strict::{corner, valid};
use crate::topology_edits::*;
use vstd::prelude::*;

verus! {
fn survivors(f: &[Face], mask: &[bool], n: int)
    requires f.len() == mask.len(), f.len() <= i32::MAX,
        forall|i:int| 0 <= i < f.len() ==> valid(#[trigger] f@[i], n),
{
    let (out, ids) = select_checked(f, mask);
    assert(selected(f@, mask@, f.len() as int, out@, ids@));
    assert forall|i:int| 0 <= i < out.len() implies valid(#[trigger] out@[i], n) by {
        assert(0 <= ids@[i] < f.len());
    }
}

proof fn winding(t: Face, c: int, n: int)
    requires 0 <= c < 3,
    ensures
        reverse(reverse(t)) == t,
        valid(t, n) == valid(reverse(t), n),
        incidence(t, c) == incidence(reverse(t), if c == 2 { 2 } else { 1 - c }),
        corner(reverse(t), 2-c) == (corner(t,c).0, corner(t,c).2, corner(t,c).1),
{}

fn reverse_twice(f: &mut [Face])
    ensures final(f)@ == old(f)@,
{
    reverse_all(f);
    reverse_all(f);
    assert(f@ =~= old(f)@);
}

proof fn compact_corner<T>(f: Seq<Face>, v: Seq<T>, out: Seq<T>, g: Seq<Face>, m: Seq<i32>, i: int, c: int)
    requires compacted(f,v,out,g,m), 0 <= i < f.len(), 0 <= c < 3, bounded(f[i], v.len() as int),
    ensures ({
        let a = corner(f[i], c);
        let b = corner(g[i], c);
        &&& b == (m[a.0 as int], m[a.1 as int], m[a.2 as int])
        &&& 0 <= b.0 < out.len()
        &&& out[b.0 as int] == v[a.0 as int]
        &&& used(f, f.len() as int, a.0 as int)
    }),
{
    assert(g[i] == renamed(f[i], m));
    assert(used(f, f.len() as int, corner(f[i], c).0 as int));
}

proof fn same_vertex<T>(f: Seq<Face>, v: Seq<T>, out: Seq<T>, g: Seq<Face>, m: Seq<i32>,
    i: int, c: int, j: int, d: int)
    requires compacted(f,v,out,g,m), 0 <= i < f.len(), 0 <= j < f.len(),
        0 <= c < 3, 0 <= d < 3, bounded(f[i], v.len() as int), bounded(f[j], v.len() as int),
    ensures (corner(f[i],c).0 == corner(f[j],d).0) == (corner(g[i],c).0 == corner(g[j],d).0),
{
    compact_corner(f,v,out,g,m,i,c);
    compact_corner(f,v,out,g,m,j,d);
}
}

verus! {
fn compact_contract<T: Copy>(f: &[Face], v: &[T])
    requires v.len() <= i32::MAX, forall|i:int| 0 <= i < f.len() ==> bounded(#[trigger] f@[i], v.len() as int),
{
    let (out, g) = compact(f,v);
    assert(compact_result(f@,v@,out@,g@));
    let ghost m = choose|m: Seq<i32>| compacted(f@,v@,out@,g@,m);
    assert(g.len() == f.len());
    assert forall|i:int, j:int, c:int, d:int| #![trigger corner(g@[i],c), corner(g@[j],d)]
        0 <= i < f.len() && 0 <= j < f.len() && 0 <= c < 3 && 0 <= d < 3 implies
        (corner(f@[i],c).0 == corner(f@[j],d).0) == (corner(g@[i],c).0 == corner(g@[j],d).0) by {
        same_vertex(f@,v@,out@,g@,m,i,c,j,d);
    }
    assert forall|i:int,j:int| 0 <= i < 3*f.len() && 0 <= j < 3*f.len() implies
        #[trigger] relation(f@,i,j) == relation(g@,slot(i,false),slot(j,false)) by {
        endpoints(f@,i);
        endpoints(f@,j);
        endpoints(g@,i);
        endpoints(g@,j);
    }
    proof { equivalent(f@,g@,false); }
    assert(closed(f@) == closed(g@));
}
}

use crate::winding::{check, closed, edge, paired, seen, simple};
verus! {
// Reversing a triangle exchanges its first two edge slots and leaves
// the closing edge in place. Compaction keeps all slots in place.
spec fn slot(i: int, flip: bool) -> int {
    if !flip || i%3 == 2 { i } else { 3*(i/3) + 1 - i%3 }
}

proof fn inverse(i: int, n: int, flip: bool)
    requires 0 <= i < 3*n,
    ensures 0 <= slot(i,flip) < 3*n, slot(slot(i,flip),flip) == i,
        slot(i,flip)/3 == i/3,
{}

proof fn endpoints(f: Seq<Face>, i:int)
    requires 0 <= i < 3*f.len(),
    ensures edge(f,i).0 == corner(f[i/3], i%3).0,
        edge(f,i).1 == corner(f[i/3], (i+1)%3).0,
{}

spec fn relation(f: Seq<Face>, i: int, j: int) -> (bool,bool) {
    (edge(f,i) == edge(f,j), edge(f,i) == (edge(f,j).1,edge(f,j).0))
}

spec fn matches_edges(f: Seq<Face>, g: Seq<Face>, flip: bool) -> bool {
    f.len() == g.len() && forall|i:int,j:int| 0 <= i < 3*f.len() && 0 <= j < 3*f.len() ==>
        #[trigger] relation(f,i,j) == relation(g,slot(i,flip),slot(j,flip))
}

proof fn transfer(f: Seq<Face>, g: Seq<Face>, flip: bool)
    requires matches_edges(f,g,flip), closed(f),
    ensures closed(g),
{
    let n = 3*f.len() as int;
    assert forall|i:int| 0 <= i < n implies (#[trigger] edge(g,i)).0 != edge(g,i).1 by {
        inverse(i,f.len() as int,flip);
        let a = slot(i,flip);
        assert(!relation(f,a,a).1);
    }
    assert forall|i:int,j:int| #![trigger edge(g,i),edge(g,j)]
        0 <= i < j < n implies edge(g,i) != edge(g,j) by {
        inverse(i,f.len() as int,flip);
        inverse(j,f.len() as int,flip);
        let a = slot(i,flip);
        let b = slot(j,flip);
        assert(!relation(f,a,b).0);
    }
    assert(simple(g,n));
    assert forall|i:int| 0 <= i < n implies seen(g,n,((#[trigger] edge(g,i)).1,edge(g,i).0)) by {
        inverse(i,f.len() as int,flip);
        let a = slot(i,flip);
        let e = (edge(f,a).1, edge(f,a).0);
        assert(seen(f,n,e));
        let b = choose|b:int| 0 <= b < n && #[trigger] edge(f,b) == e;
        inverse(b,f.len() as int,flip);
        assert(relation(f,b,a).1);
        assert(edge(g,slot(b,flip)) == (edge(g,i).1,edge(g,i).0));
    }
    assert(paired(g,n));
}

proof fn equivalent(f: Seq<Face>, g: Seq<Face>, flip: bool)
    requires matches_edges(f,g,flip),
    ensures closed(f) == closed(g),
{
    assert forall|i:int,j:int| 0 <= i < 3*g.len() && 0 <= j < 3*g.len() implies
        #[trigger] relation(g,i,j) == relation(f,slot(i,flip),slot(j,flip)) by {
        inverse(i,f.len() as int,flip);
        inverse(j,f.len() as int,flip);
    }
    if closed(f) { transfer(f,g,flip); }
    if closed(g) { transfer(g,f,flip); }
}

proof fn reversed_edge(f: Seq<Face>, g: Seq<Face>, i:int)
    requires f.len() == g.len(), 0 <= i < 3*f.len(), g[i/3] == reverse(f[i/3]),
    ensures edge(g,slot(i,true)) == (edge(f,i).1,edge(f,i).0),
{
    inverse(i,f.len() as int,true);
}

fn reverse_winding(f: &mut [Face])
    requires old(f)@.len() <= usize::MAX / 3,
    ensures closed(old(f)@) == closed(final(f)@),
{
    let before = check(f);
    reverse_all(f);
    assert forall|i:int,j:int| 0 <= i < 3*f.len() && 0 <= j < 3*f.len() implies
        #[trigger] relation(old(f)@,i,j) == relation(f@,slot(i,true),slot(j,true)) by {
        reversed_edge(old(f)@,f@,i);
        reversed_edge(old(f)@,f@,j);
    }
    proof { equivalent(old(f)@,f@,true); }
    let after = check(f);
    assert(before == after);
}
}

// A concrete, deterministic key function discharges the generic callback
// contract. In the mesh wrapper the three values come from f32::to_bits.
use crate::weld;
verus! {
fn weld_colors(src: &[(u32,u32,u32)], input: &[Face], colors: &[u32], fallback: u32)
    requires input.len() <= crate::adjacency::MAX_FACES,
        forall|i:int| 0 <= i < input.len() ==> bounded(#[trigger] input@[i],src.len() as int),
{
    let f = |p:(u32,u32,u32)| -> (r:(u32,u32,u32))
        ensures r == (weld::canonical32(p.0),weld::canonical32(p.1),weld::canonical32(p.2))
    { (weld::key32(p.0),weld::key32(p.1),weld::key32(p.2)) };
    assert(weld::deterministic(f));
    let (v, out, ids) = weld::weld(src,input,f);
    let mapped = weld::remap(colors,&ids,fallback);
    assert(mapped.len() == out.len());
    assert forall|i:int| 0 <= i < out.len() implies
        valid(#[trigger] out@[i],v.len() as int)
        && mapped@[i] == (if ids@[i] < colors.len() {colors@[ids@[i] as int]} else {fallback}) by {
        assert(0 <= ids@[i] < input.len());
    }
}
}
