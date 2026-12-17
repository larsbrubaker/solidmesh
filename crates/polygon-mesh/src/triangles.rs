//! Triangle list interchange and fan generation. The normal function
//! belongs to geometry. Only the corner order is relevant here.
use crate::adjacency::Face;
use solidmesh_math::Vector3Float;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn triple(t:Face) -> (i32,i32,i32) {
    (t.v0,t.v1,t.v2)
}

pub(crate) open spec fn flat(f:Seq<Face>) -> Seq<i32> {
    Seq::new(3*f.len(),|i:int| crate::strict::corner(f[i/3],i%3).0)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(ids =>
    requires faces.len() <= usize::MAX / 3,
    ensures ids@ == flat(faces@),
))]
pub(crate) fn flatten(faces: &[Face]) -> Vec<i32> {
    let mut ids = Vec::with_capacity(3 * faces.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= faces.len() <= usize::MAX / 3, ids@.len() == 3*i,
            forall|j:int| 0 <= j < ids@.len() ==> #[trigger] ids@[j] == flat(faces@)[j],
        decreases faces.len()-i
    ))]
    while i < faces.len() {
        ids.push(faces[i].v0);
        ids.push(faces[i].v1);
        ids.push(faces[i].v2);
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(ids@ =~= flat(faces@)); }
    ids
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires forall|j:int| 0 <= j < ids.len()/3 ==> #[trigger] normal.requires((ids@[3*j],ids@[3*j+1],ids@[3*j+2])),
    ensures final(out)@.len() == ids.len()/3,
        forall|j:int| 0 <= j < 3*final(out)@.len() ==> #[trigger] flat(final(out)@)[j] == ids@[j],
))]
pub(crate) fn replace<F: Fn(i32, i32, i32) -> Vector3Float>(
    out: &mut Vec<Face>,
    ids: &[i32],
    normal: F,
) {
    out.clear();
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i == out@.len() <= ids.len()/3,
            forall|j:int| 0 <= j < ids.len()/3 ==> #[trigger] normal.requires((ids@[3*j],ids@[3*j+1],ids@[3*j+2])),
            forall|j:int| 0 <= j < i ==> triple(#[trigger] out@[j]) == (ids@[3*j],ids@[3*j+1],ids@[3*j+2]),
        decreases ids.len()/3 - i
    ))]
    while i < ids.len() / 3 {
        let v0 = ids[3 * i];
        let v1 = ids[3 * i + 1];
        let v2 = ids[3 * i + 2];
        out.push(Face {
            v0,
            v1,
            v2,
            normal: normal(v0, v1, v2),
        });
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        assert forall|j:int| 0 <= j < 3*out@.len() implies #[trigger] flat(out@)[j] == ids@[j] by {
            let t=out@[j/3];
            assert(triple(t) == (ids@[3*(j/3)],ids@[3*(j/3)+1],ids@[3*(j/3)+2]));
        }
    }
}

/// An explicit polygon, or a contiguous block of newly appended vertices.
#[cfg_attr(verus_keep_ghost, verus_verify)]
pub(crate) enum Corners<'a> {
    Polygon(&'a [i32]),
    Block(usize, usize),
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn indices(c:Corners) -> Seq<i32> {
    match c {
        Corners::Polygon(s) => s@,
        Corners::Block(first,n) => Seq::new(n as nat, |i:int| (first+i) as i32),
    }
}

pub(crate) open spec fn fits(c:Corners) -> bool {
    match c {
        Corners::Polygon(_) => true,
        Corners::Block(first,n) => first + n <= i32::MAX,
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(v =>
    requires fits(*c), i < indices(*c).len(),
    ensures v == indices(*c)[i as int],
))]
fn vertex(c: &Corners<'_>, i: usize) -> i32 {
    match c {
        Corners::Polygon(ids) => ids[i],
        Corners::Block(first, _) => (*first + i) as i32,
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires fits(c), forall|j:int| 2 <= j < indices(c).len() ==> #[trigger] normal.requires((indices(c)[0],indices(c)[j-1],indices(c)[j])),
    ensures final(out)@.len() == old(out)@.len() + if indices(c).len() < 3 {0int} else {indices(c).len()-2},
        forall|i:int| 0 <= i < old(out)@.len() ==> #[trigger] final(out)@[i] == old(out)@[i],
        forall|i:int| old(out)@.len() <= i < final(out)@.len() ==>
            triple(#[trigger] final(out)@[i]) == (indices(c)[0],indices(c)[i-old(out)@.len()+1],indices(c)[i-old(out)@.len()+2]),
))]
pub(crate) fn fan<F: Fn(i32, i32, i32) -> Vector3Float>(
    out: &mut Vec<Face>,
    c: Corners<'_>,
    normal: F,
) {
    let n = match &c {
        Corners::Polygon(ids) => ids.len(),
        Corners::Block(_, n) => *n,
    };
    if n < 3 {
        return;
    }
    let v0 = vertex(&c, 0);
    let mut k = 2;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant fits(c), 2 <= k <= n == indices(c).len(), v0 == indices(c)[0],
            forall|j:int| 2 <= j < indices(c).len() ==> #[trigger] normal.requires((indices(c)[0],indices(c)[j-1],indices(c)[j])),
            out@.len() == old(out)@.len() + k - 2,
            forall|i:int| 0 <= i < old(out)@.len() ==> #[trigger] out@[i] == old(out)@[i],
            forall|i:int| old(out)@.len() <= i < out@.len() ==>
                triple(#[trigger] out@[i]) == (indices(c)[0],indices(c)[i-old(out)@.len()+1],indices(c)[i-old(out)@.len()+2]),
        decreases n-k
    ))]
    while k < n {
        let v1 = vertex(&c, k - 1);
        let v2 = vertex(&c, k);
        out.push(Face {
            v0,
            v1,
            v2,
            normal: normal(v0, v1, v2),
        });
        k += 1;
    }
}

#[cfg(verus_keep_ghost)]
verus! {
proof fn push_contains(s:Seq<i32>, v:i32, x:i32)
    ensures s.push(v).contains(x) == (s.contains(x) || x == v),
{
    let t=s.push(v);
    if t.contains(x) {
        let j = choose|j:int| 0 <= j < t.len() && t[j] == x;
        if j < s.len() { assert(s[j] == x); }
    }
    if s.contains(x) {
        let j = choose|j:int| 0 <= j < s.len() && s[j] == x;
        assert(t[j] == x);
    }
    assert(t[s.len() as int] == v);
}

pub(crate) open spec fn first_occurrences(s:Seq<i32>, n:nat) -> Seq<i32>
    decreases n,
{
    if n == 0 { Seq::empty() }
    else {
        let prior = first_occurrences(s,(n-1) as nat);
        if s.take((n-1) as int).contains(s[n-1]) { prior } else { prior.push(s[n-1]) }
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(out =>
    ensures out@ == first_occurrences(s@,s.len() as nat), out@.no_duplicates(),
        forall|x:i32| #[trigger] out@.contains(x) == s@.contains(x),
))]
pub(crate) fn distinct(s: &[i32]) -> Vec<i32> {
    let mut out = Vec::with_capacity(s.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= s.len(), out@ == first_occurrences(s@,i as nat), out@.no_duplicates(),
            forall|x:i32| #[trigger] out@.contains(x) == s@.take(i as int).contains(x),
        decreases s.len()-i
    ))]
    while i < s.len() {
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(s@.take(i+1) =~= s@.take(i as int).push(s@[i as int]));
            let v = s@[i as int];
            let next = if out@.contains(v) {out@} else {out@.push(v)};
            assert(out@.contains(v) == s@.take(i as int).contains(v));
            assert forall|x:i32| #[trigger] next.contains(x) == s@.take(i+1).contains(x) by {
                push_contains(out@,v,x);
                push_contains(s@.take(i as int),v,x);
            }
        }
        if !out.contains(&s[i]) {
            out.push(s[i]);
        }
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(s@.take(i as int) =~= s@); }
    out
}
