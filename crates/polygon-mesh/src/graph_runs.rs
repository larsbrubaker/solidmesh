//! In-place construction of the initial sorted runs for MeshEdgeGraphSteps.
use crate::adjacency::{self, Face, MeshEdgeGraph, Slot};
#[cfg(verus_keep_ghost)]
use crate::adjacency::{prefix, sorted, uses, MAX_FACES};
#[cfg(verus_keep_ghost)]
use crate::merge_pass::*;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires start<=end<=old(s).len(),
    ensures final(s).len()==old(s).len(),
        ordered(final(s)@,start as int,end as int),
        final(s)@.to_multiset()==old(s)@.to_multiset(),
        forall|i:int| 0<=i<start ==> #[trigger] final(s)@[i]==old(s)@[i],
))]
fn sort(s: &mut [Slot], start: usize, end: usize) {
    crate::adjacency::sort_slots(window(s, start, end));
    #[cfg(verus_keep_ghost)]
    proof! {
        let a=start as int; let b=end as int;
        let before=old(s)@; let after=s@;
        assert forall|i:int,j:int| #![trigger after[i],after[j]] a<=i<j<b implies le(after[i],after[j]) by {
            let r=after.skip(a).take(b-a); assert(r[i-a]==after[i] && r[j-a]==after[j]);
        }
        parts(before,a); parts(after,a);
        parts(before.skip(a),b-a); parts(after.skip(a),b-a);
        assert(before.take(a) =~= after.take(a));
        assert(before.skip(a).skip(b-a) =~= after.skip(a).skip(b-a));
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(w =>
    requires start<=end<=old(s).len(),
    ensures w@==old(s)@.skip(start as int).take(end-start),
        final(w).len()==w.len() ==> (final(s)@.skip(start as int).take(end-start)==final(w)@ &&
        final(s).len()==old(s).len() &&
        (forall|i:int| 0<=i<old(s).len() && !(start<=i<end) ==> #[trigger] final(s)@[i]==old(s)@[i])),
))]
fn window(s: &mut [Slot], start: usize, end: usize) -> &mut [Slot] {
    let (_, tail) = s.split_at_mut(start);
    let (run, _) = tail.split_at_mut(end - start);
    run
}

#[cfg(verus_keep_ghost)]
verus! {
proof fn parts(s:Seq<Slot>,i:int)
    requires 0<=i<=s.len(),
    ensures s.to_multiset()==s.take(i).to_multiset().add(s.skip(i).to_multiset()),
{
    assert(s =~= s.take(i)+s.skip(i));
    vstd::seq_lib::lemma_multiset_commutative(s.take(i),s.skip(i));
}
}

#[cfg_attr(verus_keep_ghost, verus_verify)]
pub(crate) const RUN: usize = 768;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn filled(f:Seq<Face>, s:Seq<Slot>, k:int) -> bool {
    &&& 0<=k<=f.len()
    &&& s.len()==3*k
    &&& forall|i:int| 0<=i<s.len() ==> #[trigger] s[i]==uses(f)[i]
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires f.len()<=MAX_FACES,filled(f@,old(s)@,start as int),start<=end<=f.len(),
    ensures filled(f@,final(s)@,end as int),
        end==f.len() ==> final(s)@==uses(f@),
))]
pub(crate) fn fill(f: &[Face], s: &mut Vec<Slot>, start: usize, end: usize) {
    let mut i = start;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant i<=end<=f.len()<=MAX_FACES,filled(f@,s@,i as int),
        decreases end-i
    ))]
    while i < end {
        adjacency::add_face(s, &f[i], i);
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { if end==f.len() { assert(s@ =~= uses(f@)); } }
}

#[cfg_attr(verus_keep_ghost,verus_spec(end =>
    requires start<=old(s).len(),start%RUN==0,runs(old(s)@,RUN as int,0,start as int),
    ensures final(s).len()==old(s).len(),
        start<=end<=final(s).len(), end<=start+RUN, end<final(s).len() ==> end>start && end%RUN==0,
        runs(final(s)@,RUN as int,0,end as int),
        final(s)@.to_multiset()==old(s)@.to_multiset(),
))]
pub(crate) fn sort_run(s: &mut [Slot], start: usize) -> usize {
    let end = adjacency::budget_end(start, RUN, s.len());
    sort(s, start, end);
    #[cfg(verus_keep_ghost)]
    proof! { extend(old(s)@,s@,RUN as int,0,start as int,end as int); }
    end
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires start<=end<=s.len()<=i32::MAX, sorted(s@), prefix(*old(g),s@,start as int),
    ensures prefix(*final(g),s@,end as int),
))]
pub(crate) fn walk(g: &mut MeshEdgeGraph, s: &[Slot], start: usize, end: usize) {
    let mut i = start;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant i<=end<=s.len()<=i32::MAX,sorted(s@),prefix(*g,s@,i as int),
        decreases end-i
    ))]
    while i < end {
        adjacency::append_slot(g, s, i);
        i += 1;
    }
}
