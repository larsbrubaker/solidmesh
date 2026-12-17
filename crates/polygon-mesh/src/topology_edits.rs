//! Stable face selection and vertex renumbering. Source IDs accompany
//! surviving faces so that colors and textures follow their geometry.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn selected(f: Seq<Face>, keep: Seq<bool>, n: int, out: Seq<Face>, ids: Seq<i32>) -> bool {
    &&& out.len() == ids.len() <= n
    &&& forall|j: int| 0 <= j < ids.len() ==> (
        0 <= #[trigger] ids[j] < n && keep[ids[j] as int] && out[j] == f[ids[j] as int])
    &&& forall|j: int, k: int| #![trigger ids[j], ids[k]] 0 <= j < k < ids.len() ==> ids[j] < ids[k]
    &&& forall|i: int| 0 <= i < n && #[trigger] keep[i] ==> ids.contains(i as i32)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires f.len() == keep.len(), f.len() <= i32::MAX,
    ensures selected(f@, keep@, f.len() as int, result.0@, result.1@),
))]
pub(crate) fn select_checked(f: &[Face], keep: &[bool]) -> (Vec<Face>, Vec<i32>) {
    let mut out = Vec::new();
    let mut ids = Vec::with_capacity(f.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= f.len() == keep.len(), f.len() <= i32::MAX,
            selected(f@, keep@, i as int, out@, ids@),
        decreases f.len() - i
    ))]
    while i < f.len() {
        if keep[i] {
            #[cfg(verus_keep_ghost)]
            proof! {
                let next = ids@.push(i as i32);
                assert forall|a: int| 0 <= a <= i && #[trigger] keep@[a] implies next.contains(a as i32) by {
                    if a < i {
                        assert(ids@.contains(a as i32));
                        let j = choose|j: int| 0 <= j < ids@.len() && ids@[j] == a as i32;
                        assert(next[j] == a as i32);
                    } else {
                        assert(next[ids@.len() as int] == a as i32);
                    }
                }
            }
            out.push(f[i]);
            ids.push(i as i32);
        }
        i += 1;
    }
    (out, ids)
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn bounded(f: Face, n: int) -> bool {
    0 <= f.v0 < n && 0 <= f.v1 < n && 0 <= f.v2 < n
}

pub(crate) open spec fn used(f: Seq<Face>, n: int, x: int) -> bool {
    exists|i: int| 0 <= i < n && (#[trigger] f[i].v0 == x || f[i].v1 == x || f[i].v2 == x)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires forall|i: int| 0 <= i < f.len() ==> bounded(#[trigger] f@[i], n as int),
    ensures result@.len() == n,
        forall|x: int| 0 <= x < n ==> #[trigger] result@[x] == used(f@, f.len() as int, x),
))]
fn mark(f: &[Face], n: usize) -> Vec<bool> {
    let mut flags = vec![false; n];
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= f.len(), flags@.len() == n,
            forall|j: int| 0 <= j < f.len() ==> bounded(#[trigger] f@[j], n as int),
            forall|x: int| 0 <= x < n ==> #[trigger] flags@[x] == used(f@, i as int, x),
        decreases f.len() - i
    ))]
    while i < f.len() {
        let t = f[i];
        flags[t.v0 as usize] = true;
        flags[t.v1 as usize] = true;
        flags[t.v2 as usize] = true;
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|x:int| 0 <= x < n implies #[trigger] flags@[x] == used(f@, i + 1, x) by {
                if used(f@, i + 1, x) {
                    let j = choose|j:int| 0 <= j <= i && (#[trigger] f@[j].v0 == x || f@[j].v1 == x || f@[j].v2 == x);
                    if j < i { assert(used(f@, i as int, x)); }
                }
                if used(f@, i as int, x) {
                    let j = choose|j:int| 0 <= j < i && (#[trigger] f@[j].v0 == x || f@[j].v1 == x || f@[j].v2 == x);
                    assert(j < i + 1);
                }
            }
        }
        i += 1;
    }
    flags
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn dense<T>(v: Seq<T>, keep: Seq<bool>, out: Seq<T>, m: Seq<i32>) -> bool {
    &&& out.len() <= m.len() <= v.len()
    &&& forall|x: int| 0 <= x < m.len() ==> (if keep[x] {
        0 <= #[trigger] m[x] < out.len() && out[m[x] as int] == v[x]
    } else { m[x] == -1 })
    &&& forall|x: int, y: int| #![trigger m[x], m[y]] 0 <= x < y < m.len() && keep[x] && keep[y] ==> m[x] < m[y]
    &&& forall|j: int| 0 <= j < out.len() ==> #[trigger] m.contains(j as i32)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires v.len() == keep.len(), v.len() <= i32::MAX,
    ensures dense(v@, keep@, result.0@, result.1@), result.1@.len() == v.len(),
))]
fn gather<T: Copy>(v: &[T], keep: &[bool]) -> (Vec<T>, Vec<i32>) {
    let mut out = Vec::new();
    let mut m = Vec::with_capacity(v.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i == m@.len() <= v.len() == keep.len(), v.len() <= i32::MAX,
            dense(v@, keep@, out@, m@),
        decreases v.len() - i
    ))]
    while i < v.len() {
        let id = if keep[i] { out.len() as i32 } else { -1 };
        #[cfg(verus_keep_ghost)]
        proof! {
            let next = m@.push(id);
            assert forall|j: int| 0 <= j < out.len() implies #[trigger] next.contains(j as i32) by {
                assert(m@.contains(j as i32));
                let x = choose|x:int| 0 <= x < m@.len() && m@[x] == j as i32;
                assert(next[x] == j);
            }
            assert(next[i as int] == id);
        }
        m.push(id);
        if keep[i] {
            out.push(v[i]);
        }
        i += 1;
    }
    (out, m)
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn renamed(t: Face, m: Seq<i32>) -> Face {
    Face { v0: m[t.v0 as int], v1: m[t.v1 as int], v2: m[t.v2 as int], normal: t.normal }
}

pub(crate) open spec fn compact_result<T>(f: Seq<Face>, v: Seq<T>, out: Seq<T>, g: Seq<Face>) -> bool {
    exists|m: Seq<i32>| #[trigger] compacted(f,v,out,g,m)
}

pub(crate) open spec fn compacted<T>(f: Seq<Face>, v: Seq<T>, out: Seq<T>, g: Seq<Face>, m: Seq<i32>) -> bool {
    &&& m.len() == v.len()
    &&& dense(v, Seq::new(v.len(), |x:int| used(f, f.len() as int, x)), out, m)
    &&& g.len() == f.len()
    &&& forall|i: int| 0 <= i < g.len() ==> (
        #[trigger] g[i] == renamed(f[i], m) && bounded(g[i], out.len() as int)
        && (crate::strict::valid(g[i], out.len() as int) == crate::strict::valid(f[i], v.len() as int)))
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires v.len() <= i32::MAX, forall|i:int| 0 <= i < f.len() ==> bounded(#[trigger] f@[i], v.len() as int),
    ensures compact_result(f@, v@, result.0@, result.1@),
))]
pub(crate) fn compact<T: Copy>(f: &[Face], v: &[T]) -> (Vec<T>, Vec<Face>) {
    let flags = mark(f, v.len());
    let (vertices, m) = gather(v, &flags);
    let mut faces = Vec::with_capacity(f.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i == faces@.len() <= f.len(), m@.len() == flags@.len() == v.len(),
            dense(v@, flags@, vertices@, m@),
            forall|x: int| 0 <= x < v.len() ==> #[trigger] flags@[x] == used(f@, f.len() as int, x),
            forall|j:int| 0 <= j < f.len() ==> bounded(#[trigger] f@[j], v.len() as int),
            forall|j:int| 0 <= j < i ==> (#[trigger] faces@[j] == renamed(f@[j], m@)
                && bounded(faces@[j], vertices@.len() as int)
                && (crate::strict::valid(faces@[j], vertices@.len() as int) == crate::strict::valid(f@[j], v.len() as int))),
        decreases f.len() - i
    ))]
    while i < f.len() {
        let t = f[i];
        #[cfg(verus_keep_ghost)]
        proof! {
            assert(flags@[t.v0 as int]);
            assert(flags@[t.v1 as int]);
            assert(flags@[t.v2 as int]);
        }
        faces.push(Face {
            v0: m[t.v0 as usize],
            v1: m[t.v1 as usize],
            v2: m[t.v2 as usize],
            normal: t.normal,
        });
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        assert(flags@ =~= Seq::new(v@.len(), |x:int| used(f@, f.len() as int, x)));
        assert(compacted(f@, v@, vertices@, faces@, m@));
        assert(compact_result(f@, v@, vertices@, faces@));
    }
    (vertices, faces)
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn reverse(t: Face) -> Face {
    Face { v0: t.v2, v1: t.v1, v2: t.v0, normal: t.normal }
}
}

/// Negating normals and moving UVs are separate from index topology.
#[cfg_attr(verus_keep_ghost, verus_spec(
    ensures *final(t) == reverse(*old(t)),
))]
pub(crate) fn reverse_indices(t: &mut Face) {
    std::mem::swap(&mut t.v0, &mut t.v2);
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    ensures final(f)@.len() == old(f)@.len(),
        forall|i:int| 0 <= i < old(f)@.len() ==> #[trigger] final(f)@[i] == reverse(old(f)@[i]),
))]
pub(crate) fn reverse_all(f: &mut [Face]) {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= f.len() == old(f)@.len(),
            forall|j:int| 0 <= j < f.len() ==> #[trigger] f@[j] == (if j < i { reverse(old(f)@[j]) } else { old(f)@[j] }),
        decreases f.len() - i
    ))]
    while i < f.len() {
        reverse_indices(&mut f[i]);
        i += 1;
    }
}

pub(crate) fn select(f: &[Face], keep: &[bool]) -> (Vec<Face>, Vec<i32>) {
    assert_eq!(f.len(), keep.len());
    assert!(
        i32::try_from(f.len()).is_ok(),
        "too many faces for signed source IDs"
    );
    select_checked(f, keep)
}
