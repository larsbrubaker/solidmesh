//! Compare triangulated cap edges with the requested rim, using vertex IDs only.
use std::collections::HashSet;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

type Face = [i32; 3];
type Edge = (i32, i32);

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn edge(f: Seq<Face>, i: int) -> Edge {
    let t = f[i / 3];
    (t[i % 3], t[(i+1) % 3])
}

pub(crate) open spec fn seen(f: Seq<Face>, n: int, e: Edge) -> bool {
    exists|i: int| 0 <= i < n && #[trigger] edge(f,i) == e
}

pub(crate) open spec fn simple(f: Seq<Face>, n: int) -> bool {
    &&& forall|i: int| 0 <= i < n ==> (#[trigger] edge(f,i)).0 != edge(f,i).1
    &&& forall|i: int, j: int| #![trigger edge(f,i), edge(f,j)]
        0 <= i < j < n ==> edge(f,i) != edge(f,j)
}

pub(crate) open spec fn rim(f: Seq<Face>, b: Seq<Edge>, n:int) -> bool {
    &&& forall|i:int| 0 <= i < n ==> (
        seen(f,3*f.len() as int,#[trigger] b[i]) && !seen(f,3*f.len() as int,(b[i].1,b[i].0)))
    &&& forall|i:int,j:int| #![trigger b[i],b[j]] 0 <= i < j < n ==> b[i] != b[j]
}

pub(crate) open spec fn covered(f: Seq<Face>, b: Seq<Edge>, n:int) -> bool {
    forall|i:int| 0 <= i < n ==> (b.contains(#[trigger] edge(f,i))
        || seen(f,3*f.len() as int,(edge(f,i).1,edge(f,i).0)))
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
    (t[i % 3], t[(i % 3 + 1) % 3])
}

/// Each requested edge occurs once, never in reverse. All other edges occur
/// once each way. A self edge means that a triangle repeats a corner.
#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires f.len() <= usize::MAX / 3,
    ensures ok == (simple(f@,3*f.len() as int) && rim(f@,b@,b.len() as int) && covered(f@,b@,3*f.len() as int)),
))]
pub(crate) fn walks_exactly(f: &[Face], b: &[Edge]) -> bool {
    let n = 3 * f.len();
    let mut h = HashSet::new();
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant vstd::std_specs::hash::hash_set_inv(&h), i <= n == 3 * f.len(), simple(f@,i as int),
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
    let mut requested = HashSet::new();
    let mut j = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant vstd::std_specs::hash::hash_set_inv(&h), vstd::std_specs::hash::hash_set_inv(&requested),
            n == 3 * f.len(), simple(f@,n as int), j <= b.len(), rim(f@,b@,j as int),
            forall|e: Edge| #[trigger] h@.contains(e) == seen(f@,n as int,e),
            forall|e: Edge| #[trigger] requested@.contains(e) == b@.take(j as int).contains(e),
        decreases b.len() - j
    ))]
    while j < b.len() {
        let e = b[j];
        if !h.contains(&e) || h.contains(&(e.1, e.0)) {
            return false;
        }
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(b@.take(j+1) =~= b@.take(j as int).push(e));
            assert(requested@.contains(e) == b@.take(j as int).contains(e));
            assert forall|x:Edge| #[trigger] requested@.insert(e).contains(x) == b@.take(j+1).contains(x) by {
                if b@.take(j+1).contains(x) {
                    let k = choose|k:int| 0 <= k < j+1 && #[trigger] b@.take(j+1)[k] == x;
                    if k < j { assert(b@.take(j as int)[k] == x); }
                }
                if b@.take(j as int).contains(x) {
                    let k = choose|k:int| 0 <= k < j && #[trigger] b@.take(j as int)[k] == x;
                    assert(b@.take(j+1)[k] == x);
                }
                assert(b@.take(j+1)[j as int] == e);
            }
        }
        if !requested.insert(e) {
            #[cfg(verus_keep_ghost)]
            proof! {
                let k = choose|k:int| 0 <= k < j && #[trigger] b@.take(j as int)[k] == e;
                assert(b@[k] == b@[j as int]);
                assert(!rim(f@,b@,b.len() as int));
            }
            return false;
        }
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|k:int| 0 <= k < j implies #[trigger] b@[k] != e by {
                assert(b@.take(j as int)[k] == b@[k]);
                assert(b@.take(j as int).contains(b@[k]));
                assert(!b@.take(j as int).contains(e));
            }
        }
        j += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(b@.take(j as int) =~= b@); }
    i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant vstd::std_specs::hash::hash_set_inv(&h), vstd::std_specs::hash::hash_set_inv(&requested),
            i <= n == 3*f.len(), simple(f@,n as int), rim(f@,b@,b.len() as int), covered(f@,b@,i as int),
            forall|e: Edge| #[trigger] h@.contains(e) == seen(f@,n as int,e),
            forall|e: Edge| #[trigger] requested@.contains(e) == b@.contains(e),
        decreases n - i
    ))]
    while i < n {
        let e = at(f, i);
        if !h.contains(&(e.1, e.0)) && !requested.contains(&e) {
            return false;
        }
        i += 1;
    }
    true
}

type Point = (i64, i64);

#[cfg(verus_keep_ghost)]
verus! {
// Signed double area in mathematical integers.
pub(crate) open spec fn area(a:Point, b:Point, c:Point) -> int {
    a.0 * b.1 - b.0 * a.1 + b.0 * c.1 - c.0 * b.1 + c.0 * a.1 - a.0 * c.1
}
}

/// Replace (m,x,y) and (y,x,r) across their shared diagonal. The four
/// exterior edges m->x->r->y->m survive, and r->m cancels m->r.
#[cfg_attr(verus_keep_ghost, verus_spec(t =>
    ensures
        t.0[0] == m, t.0[1] == x, t.0[2] == r,
        t.1[0] == y, t.1[1] == m, t.1[2] == r,
        area(t.0[0], t.0[1], t.0[2]) + area(t.1[0], t.1[1], t.1[2])
            == area(m,x,y) + area(y,x,r),
))]
pub(crate) fn flip(m: Point, x: Point, y: Point, r: Point) -> ([Point; 3], [Point; 3]) {
    #[cfg(verus_keep_ghost)]
    proof! {
        assert(area(m,x,r) + area(y,m,r) == area(m,x,y) + area(y,x,r));
    }
    ([m, x, r], [y, m, r])
}

#[cfg(test)]
mod tests;
