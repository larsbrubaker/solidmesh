//! At vertex v, triangle (v, a, b) contributes a directed link a -> b.
//! One directed cycle on the distinct neighbors rules out open edges,
//! inconsistent winding, duplicate directed edges, and pinched vertices.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::{prelude::*, relations::*, seq_lib::*};

pub(crate) type Link = (i32, i32, i32);

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn le(x: Link, y: Link) -> bool {
    x.0 < y.0 || (x.0 == y.0 && (x.1 < y.1 || (x.1 == y.1 && x.2 <= y.2)))
}

pub(crate) open spec fn ordered(s: Seq<Link>) -> bool {
    forall|i: int, j: int| #![trigger s[i], s[j]] 0 <= i < j < s.len() ==> le(s[i], s[j])
}

pub(crate) open spec fn corner(f: Face, k: int) -> Link {
    if k == 0 { (f.v0, f.v1, f.v2) }
    else if k == 1 { (f.v1, f.v2, f.v0) }
    else { (f.v2, f.v0, f.v1) }
}

pub(crate) open spec fn links(f: Seq<Face>) -> Seq<Link> {
    Seq::new(3 * f.len(), |p: int| corner(f[p / 3], p % 3))
}

pub(crate) open spec fn valid(f: Face, n: int) -> bool {
    0 <= f.v0 < n && 0 <= f.v1 < n && 0 <= f.v2 < n
    && f.v0 != f.v1 && f.v1 != f.v2 && f.v2 != f.v0
}

pub(crate) open spec fn valid_faces(f: Seq<Face>, n: int) -> bool {
    forall|i: int| 0 <= i < f.len() ==> valid(#[trigger] f[i], n)
}

pub(crate) open spec fn canonical(f: Seq<Face>) -> Seq<Link> {
    links(f).sort_by(|x: Link, y: Link| le(x, y))
}

proof fn canonical_order(f: Seq<Face>, s: Seq<Link>)
    requires ordered(s), s.to_multiset() == links(f).to_multiset(),
    ensures s == canonical(f),
{
    assert(total_ordering(|x: Link, y: Link| le(x, y)));
    links(f).lemma_sort_by_ensures(|x: Link, y: Link| le(x, y));
    assert(sorted_by(s,|x: Link, y: Link| le(x, y)));
    lemma_sorted_unique(s, canonical(f),|x: Link, y: Link| le(x, y));
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    ensures final(s)@.len() == old(s)@.len(), ordered(final(s)@), final(s)@.to_multiset() == old(s)@.to_multiset(),
))]
fn sort_links(s: &mut [Link]) {
    s.sort_unstable();
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires faces.len() <= usize::MAX / 3,
    ensures result.is_some() == valid_faces(faces@, n as int),
        result matches Some(s) ==> s@ == canonical(faces@) && ordered(s@) && s@.len() == 3 * faces@.len(),
))]
fn build_links(faces: &[Face], n: usize) -> Option<Vec<Link>> {
    let mut s = Vec::with_capacity(3 * faces.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant
            i <= faces.len(), s@.len() == 3 * i,
            forall|j: int| 0 <= j < i ==> valid(#[trigger] faces@[j], n as int),
            forall|p: int| 0 <= p < s@.len() ==> #[trigger] s@[p] == links(faces@)[p],
        decreases faces.len() - i
    ))]
    while i < faces.len() {
        let f = &faces[i];
        let (a, b, c) = (f.v0, f.v1, f.v2);
        if a < 0
            || b < 0
            || c < 0
            || a as usize >= n
            || b as usize >= n
            || c as usize >= n
            || a == b
            || b == c
            || c == a
        {
            return None;
        }
        s.push((a, b, c));
        s.push((b, c, a));
        s.push((c, a, b));
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(s@ =~= links(faces@)); }
    sort_links(&mut s);
    #[cfg(verus_keep_ghost)]
    proof! { canonical_order(faces@, s@); }
    Some(s)
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn boundary(s: Seq<Link>, a: int) -> bool {
    0 <= a <= s.len() && (a == 0 || a == s.len() || s[a - 1].0 < s[a].0)
}

pub(crate) open spec fn group(s: Seq<Link>, a: int, b: int) -> bool {
    boundary(s, a) && a < b && boundary(s, b)
    && forall|i: int| 0 <= i < s.len() ==> ((#[trigger] s[i]).0 == s[a].0 <==> a <= i < b)
}

pub(crate) open spec fn unique(s: Seq<Link>, a: int, b: int) -> bool {
    forall|i: int, j: int| #![trigger s[i], s[j]] a <= i < j < b ==> s[i].1 < s[j].1
}

pub(crate) open spec fn found(s: Seq<Link>, a: int, b: int, y: i32, i: int) -> bool {
    a <= i < b && s[i].1 == y
}

pub(crate) open spec fn lookup(s: Seq<Link>, a: int, b: int, y: i32) -> int {
    if exists|i: int| found(s, a, b, y, i) {
        choose|i: int| found(s, a, b, y, i)
    } else { -1 }
}

// An absent successor stays absent, so a broken walk cannot close.
pub(crate) open spec fn at(s: Seq<Link>, a: int, b: int, k: nat) -> int
    decreases k,
{
    if k == 0 { a } else {
        let p = at(s, a, b, (k - 1) as nat);
        if a <= p < b { lookup(s, a, b, s[p].2) } else { -1 }
    }
}

pub(crate) open spec fn cycle(s: Seq<Link>, a: int, b: int) -> bool {
    at(s, a, b, (b - a) as nat) == a &&
    forall|k: nat| 0 < k < b - a ==> #[trigger] at(s, a, b, k) != a
}

proof fn delimit(s: Seq<Link>, a: int, b: int)
    requires ordered(s), boundary(s, a), a < b <= s.len(),
        s[b - 1].0 == s[a].0, b == s.len() || s[b].0 != s[a].0,
    ensures group(s, a, b),
{
    assert forall|j: int| 0 <= j < s.len() implies ((#[trigger] s[j]).0 == s[a].0 <==> a <= j < b) by {
        if j < a { assert(s[j].0 <= s[a - 1].0); }
        if j >= b { assert(s[j].0 >= s[b].0); }
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(b =>
    requires ordered(s@), boundary(s@, a as int), a < s.len(),
    ensures group(s@, a as int, b as int),
))]
fn group_end(s: &[Link], a: usize) -> usize {
    let mut b = a + 1;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant a < b <= s.len(), s@[b - 1].0 == s@[a as int].0,
        decreases s.len() - b
    ))]
    while b < s.len() && s[b].0 == s[a].0 {
        b += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { delimit(s@, a as int, b as int); }
    b
}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires ordered(s@), group(s@, a as int, b as int),
    ensures ok == unique(s@, a as int, b as int),
))]
fn distinct(s: &[Link], a: usize, b: usize) -> bool {
    let mut p = a + 1;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant a < p <= b <= s.len(), ordered(s@), group(s@, a as int, b as int),
            unique(s@, a as int, p as int),
        decreases b - p
    ))]
    while p < b {
        if s[p - 1].1 == s[p].1 {
            return false;
        }
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(s@[p - 1].1 < s@[p as int].1);
            assert forall|j: int| a <= j < p implies (#[trigger] s@[j]).1 < s@[p as int].1 by {
                assert(s@[j].1 <= s@[p - 1].1);
            }
        }
        p += 1;
    }
    true
}

#[cfg_attr(verus_keep_ghost, verus_spec(p =>
    requires a < b <= s.len(), unique(s@, a as int, b as int),
    ensures (p matches Some(i) ==> (a <= i < b && i == lookup(s@, a as int, b as int, y))),
            (p.is_none() ==> lookup(s@, a as int, b as int, y) == -1),
))]
fn find(s: &[Link], a: usize, b: usize, y: i32) -> Option<usize> {
    let mut lo = a;
    let mut hi = b;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant a <= lo <= hi <= b <= s.len(), unique(s@, a as int, b as int),
            forall|i: int| found(s@, a as int, b as int, y, i) ==> lo <= i < hi,
        decreases hi - lo
    ))]
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if s[mid].1 == y {
            #[cfg(verus_keep_ghost)]
            proof! {
                assert(found(s@, a as int, b as int, y, mid as int));
                let j = lookup(s@, a as int, b as int, y);
                assert(found(s@, a as int, b as int, y, j));
                assert(s@[j].1 == s@[mid as int].1);
            }
            return Some(mid);
        }
        if s[mid].1 < y {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    None
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) proof fn missing(s: Seq<Link>, a: int, b: int, k: nat, n: nat)
    requires a >= 0, k <= n, at(s, a, b, k) == -1,
    ensures at(s, a, b, n) == -1,
    decreases n - k,
{
    if k < n {
        missing(s, a, b, k, (n - 1) as nat);
    }
}
}

/// A first return after exactly the group size visits every outgoing
/// edge once. Binary search uses no vertex-sized table on sparse inputs.
#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires group(s@, a as int, b as int), unique(s@, a as int, b as int),
    ensures ok == cycle(s@, a as int, b as int),
))]
fn one_cycle(s: &[Link], a: usize, b: usize) -> bool {
    let mut p = a;
    let mut k = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant a <= p < b <= s.len(), k < b - a, unique(s@, a as int, b as int),
            p == at(s@, a as int, b as int, k as nat),
            forall|j: nat| 0 < j <= k ==> #[trigger] at(s@, a as int, b as int, j) != a,
        decreases b - a - k
    ))]
    loop {
        let next = find(s, a, b, s[p].2);
        k += 1;
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(at(s@, a as int, b as int, k as nat) ==
                lookup(s@, a as int, b as int, s@[p as int].2));
        }
        match next {
            Some(i) => p = i,
            None => {
                #[cfg(verus_keep_ghost)]
                proof! { missing(s@, a as int, b as int, k as nat, (b - a) as nat); }
                return false;
            }
        }
        if p == a || k == b - a {
            return p == a && k == b - a;
        }
    }
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn checked(s: Seq<Link>, end: int) -> bool {
    forall|a: int, b: int| #[trigger] group(s, a, b) && b <= end ==>
        unique(s, a, b) && cycle(s, a, b)
}

proof fn advance(s: Seq<Link>, a: int, b: int)
    requires checked(s, a), group(s, a, b), unique(s, a, b), cycle(s, a, b),
    ensures checked(s, b),
{
    assert forall|i: int, j: int| #[trigger] group(s, i, j) && j <= b implies
        unique(s, i, j) && cycle(s, i, j) by {
        if j > a {
            assert(s[j - 1].0 == s[a].0);
            assert(s[j - 1].0 == s[i].0);
            assert(i == a && j == b);
        }
    }
}

pub(crate) open spec fn strict(f: Seq<Face>, n: int) -> bool {
    valid_faces(f, n) && checked(canonical(f), 3 * f.len() as int)
}

// A failed fan identifies an actual source vertex even after sorting.
// The bevel diagnostic uses that ID to look up its position.
proof fn valid_center(f:Seq<Face>,n:int,i:int)
    requires valid_faces(f,n),0<=i<canonical(f).len(),
    ensures 0<=canonical(f)[i].0<n,
{
    let s=canonical(f);
    let t=links(f);
    let x=s[i];
    assert(total_ordering(|x:Link,y:Link|le(x,y)));
    t.lemma_sort_by_ensures(|x:Link,y:Link|le(x,y));
    assert(s.contains(x));
    to_multiset_contains(s,x);
    to_multiset_contains(t,x);
    assert(t.contains(x));
    let j=choose|j:int|0<=j<t.len() && #[trigger] t[j]==x;
    assert(valid(f[j/3],n));
}

}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires faces.len() <= usize::MAX / 3,
    ensures ok.is_ok() == strict(faces@, n as int),
        (ok == Err(None)) == !valid_faces(faces@,n as int),
        ok matches Err(Some(v)) ==> 0<=v<n,
        ok matches Err(Some(v)) ==> exists|a:int,b:int| #![trigger group(canonical(faces@),a,b)] {
            let s=canonical(faces@);
            group(s,a,b) && s[a].0==v && (!unique(s,a,b) || !cycle(s,a,b))
        },
))]
pub(crate) fn diagnose(faces: &[Face], n: usize) -> Result<(), Option<i32>> {
    let s = match build_links(faces, n) {
        Some(s) => s,
        None => return Err(None),
    };
    let mut a = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant ordered(s@), boundary(s@, a as int), checked(s@, a as int),
            valid_faces(faces@, n as int), s@ == canonical(faces@), s@.len() == 3 * faces@.len(),
        decreases s.len() - a
    ))]
    while a < s.len() {
        let b = group_end(&s, a);
        if !distinct(&s, a, b) || !one_cycle(&s, a, b) {
            #[cfg(verus_keep_ghost)]
            proof! { assert(!checked(s@, s@.len() as int)); valid_center(faces@,n as int,a as int); }
            return Err(Some(s[a].0));
        }
        #[cfg(verus_keep_ghost)]
        proof! { advance(s@, a as int, b as int); }
        a = b;
    }
    Ok(())
}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires faces.len() <= usize::MAX / 3,
    ensures ok == strict(faces@, n as int),
))]
pub(crate) fn classify(faces: &[Face], n: usize) -> bool {
    diagnose(faces, n).is_ok()
}
