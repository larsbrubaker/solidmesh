//! Closed winding is a directed edge test. It deliberately permits
//! disconnected vertex fans and uses only indices, including signed IDs.
use crate::adjacency::Face;
use std::collections::HashSet;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

type Edge = (i32, i32);

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn edge(f: Seq<Face>, i: int) -> Edge {
    let c = crate::strict::corner(f[i / 3], i % 3);
    (c.0, c.1)
}

pub(crate) open spec fn seen(f: Seq<Face>, n: int, e: Edge) -> bool {
    exists|i: int| 0 <= i < n && #[trigger] edge(f,i) == e
}

pub(crate) open spec fn simple(f: Seq<Face>, n: int) -> bool {
    &&& forall|i: int| 0 <= i < n ==> (#[trigger] edge(f,i)).0 != edge(f,i).1
    &&& forall|i: int, j: int| #![trigger edge(f,i), edge(f,j)]
        0 <= i < j < n ==> edge(f,i) != edge(f,j)
}

pub(crate) open spec fn paired(f: Seq<Face>, n: int) -> bool {
    forall|i: int| 0 <= i < n ==> seen(f, 3*f.len() as int, ((#[trigger] edge(f,i)).1, edge(f,i).0))
}

pub(crate) open spec fn closed(f: Seq<Face>) -> bool {
    f.len() > 0 && simple(f, 3*f.len() as int) && paired(f, 3*f.len() as int)
}

proof fn extend(f: Seq<Face>, n:int, e: Edge)
    ensures seen(f,n+1,e) == (seen(f,n,e) || (n >= 0 && edge(f,n) == e)),
{
    if seen(f,n+1,e) {
        let j = choose|j:int| 0 <= j < n+1 && #[trigger] edge(f,j) == e;
        if j < n { assert(seen(f,n,e)); }
    }
    if seen(f,n,e) {
        let j = choose|j:int| 0 <= j < n && #[trigger] edge(f,j) == e;
        assert(j < n+1);
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(e =>
    requires i < 3 * f.len(),
    ensures e == edge(f@,i as int),
))]
fn at(f: &[Face], i: usize) -> Edge {
    let t = f[i / 3];
    match i % 3 {
        0 => (t.v0, t.v1),
        1 => (t.v1, t.v2),
        _ => (t.v2, t.v0),
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires f.len() <= usize::MAX / 3,
    ensures ok == closed(f@),
))]
pub(crate) fn check(f: &[Face]) -> bool {
    if f.is_empty() {
        return false;
    }
    let n = 3 * f.len();
    let mut h = HashSet::new();
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant vstd::std_specs::hash::hash_set_inv(&h), i <= n == 3 * f.len(), n > 0, simple(f@,i as int),
            forall|e: Edge| #[trigger] h@.contains(e) == seen(f@,i as int,e),
        decreases n - i
    ))]
    while i < n {
        let e = at(f, i);
        if e.0 == e.1 {
            return false;
        }
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(h@.contains(e) == seen(f@,i as int,e));
            assert forall|x:Edge| #[trigger] h@.insert(e).contains(x) == seen(f@,i+1,x) by {
                extend(f@,i as int,x);
            }
        }
        if !h.insert(e) {
            #[cfg(verus_keep_ghost)]
            proof! {
                assert(seen(f@,i as int,e));
                let j = choose|j:int| 0 <= j < i && #[trigger] edge(f@,j) == e;
                assert(!simple(f@,n as int));
            }
            return false;
        }
        i += 1;
    }
    i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant vstd::std_specs::hash::hash_set_inv(&h), i <= n == 3 * f.len(), n > 0, simple(f@,n as int), paired(f@, i as int),
            forall|e: Edge| #[trigger] h@.contains(e) == seen(f@,n as int,e),
        decreases n - i
    ))]
    while i < n {
        let (a, b) = at(f, i);
        #[cfg(verus_keep_ghost)]
        proof! { assert(h@.contains((b,a)) == seen(f@,n as int,(b,a))); }
        if !h.contains(&(b, a)) {
            return false;
        }
        i += 1;
    }
    true
}
