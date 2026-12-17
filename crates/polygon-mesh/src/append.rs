//! Disjoint mesh concatenation for Mesh::copy_faces. Validate local IDs
//! before applying the offset so an invalid corner cannot join two shells.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn local(f:Seq<Face>, n:int) -> bool {
    forall|i:int| 0 <= i < f.len() ==> crate::topology_edits::bounded(#[trigger] f[i],n)
}

pub(crate) open spec fn shifted(t:Face, s:Face, base:int) -> bool {
    t.v0 == base+s.v0 && t.v1 == base+s.v1 && t.v2 == base+s.v2 && t.normal == s.normal
}

pub(crate) open spec fn joined(a:Seq<Face>, b:Seq<Face>, out:Seq<Face>, base:int, n:int) -> bool {
    &&& out.len() == a.len()+b.len()
    &&& forall|i:int| 0 <= i < a.len() ==> #[trigger] out[i] == a[i]
    &&& forall|i:int| 0 <= i < b.len() ==> {
        let t = #[trigger] out[a.len()+i];
        shifted(t,b[i],base) && base <= t.v0 < base+n &&
            base <= t.v1 < base+n && base <= t.v2 < base+n
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    ensures ok == local(src@,n as int),
))]
fn valid(src: &[Face], n: usize) -> bool {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= src.len(),
            forall|j:int| 0 <= j < i ==> crate::topology_edits::bounded(#[trigger] src@[j], n as int),
        decreases src.len()-i
    ))]
    while i < src.len() {
        let t = src[i];
        if t.v0 < 0
            || t.v1 < 0
            || t.v2 < 0
            || t.v0 as usize >= n
            || t.v1 as usize >= n
            || t.v2 as usize >= n
        {
            return false;
        }
        i += 1;
    }
    true
}

#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    ensures
        ok == (old(vertices).len()+v.len() <= i32::MAX &&
            old(faces).len()+src.len() <= i32::MAX && local(src@,v.len() as int)),
        !ok ==> final(vertices)@ == old(vertices)@ && final(faces)@ == old(faces)@,
        ok ==> final(vertices)@ == old(vertices)@ + v@ &&
            joined(old(faces)@,src@,final(faces)@,old(vertices).len() as int,v.len() as int),
))]
pub(crate) fn append<T: Copy>(
    vertices: &mut Vec<T>,
    faces: &mut Vec<Face>,
    v: &[T],
    src: &[Face],
) -> bool {
    if vertices.len().saturating_add(v.len()) > i32::MAX as usize
        || faces.len().saturating_add(src.len()) > i32::MAX as usize
        || !valid(src, v.len())
    {
        return false;
    }
    let base = vertices.len() as i32;
    vertices.reserve(v.len());
    faces.reserve(src.len());
    let mut j = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant j <= v.len(), base == old(vertices).len(), base+v.len() <= i32::MAX,
            vertices@ == old(vertices)@ + v@.take(j as int),
        decreases v.len()-j
    ))]
    while j < v.len() {
        #[cfg(verus_keep_ghost)]
        proof! { assert(vertices@.push(v@[j as int]) =~= old(vertices)@ + v@.take(j+1)); }
        vertices.push(v[j]);
        j += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(v@.take(j as int) =~= v@); }
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= src.len(), old(faces).len()+src.len() <= i32::MAX,
            base == old(vertices).len(), base+v.len() <= i32::MAX,
            local(src@,v.len() as int), vertices@ == old(vertices)@ + v@,
            joined(old(faces)@,src@.take(i as int),faces@,base as int,v.len() as int),
        decreases src.len()-i
    ))]
    while i < src.len() {
        let t = src[i];
        faces.push(Face {
            v0: t.v0 + base,
            v1: t.v1 + base,
            v2: t.v2 + base,
            normal: t.normal,
        });
        i += 1;
    }
    true
}

/// Ignore stale texture IDs, including negative sentinels.
#[cfg_attr(verus_keep_ghost,verus_spec(id =>
    requires start+n<=i32::MAX,
    ensures id.is_some() == (0<=key<n),
        id matches Some(x) ==> start<=x<start+n && x==start+key,
))]
pub(crate) fn texture(start: usize, n: usize, key: i32) -> Option<i32> {
    if key < 0 || key as usize >= n {
        None
    } else {
        Some(start as i32 + key)
    }
}
