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
}
}
