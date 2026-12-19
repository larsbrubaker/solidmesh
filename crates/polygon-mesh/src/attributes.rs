//! Attribute transport for mesh copies, mirror and exact-corner restoration.
//! The caller retains image ownership and computes position keys.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

type Key = (u32, u32, u32);

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.0==uv.2, r.1==uv.1, r.2==uv.0,
))]
pub(crate) fn flip<T: Copy>(uv: (T, T, T)) -> (T, T, T) {
    (uv.2, uv.1, uv.0)
}

#[cfg(verus_keep_ghost)]
verus! {
fn mirror<T:Copy>(f:crate::adjacency::Face,uv:(T,T,T)){
    let v=flip(uv);
    let mut g=f;
    crate::topology_edits::reverse_indices(&mut g);
    assert((g.v0,v.0)==(f.v2,uv.2));
    assert((g.v1,v.1)==(f.v1,uv.1));
    assert((g.v2,v.2)==(f.v0,uv.0));
    let original=flip(v);
    assert(original==uv);
}
}

// First match wins even when a triangle has repeated corner positions.
#[cfg_attr(verus_keep_ghost,verus_spec(v =>
    ensures v == (if p==keys[0] {uv[0]} else if p==keys[1] {uv[1]} else if p==keys[2] {uv[2]} else {uv[0]}),
))]
pub(crate) fn restore<T: Copy>(keys: [Key; 3], uv: [T; 3], p: Key) -> T {
    if p == keys[0] {
        uv[0]
    } else if p == keys[1] {
        uv[1]
    } else if p == keys[2] {
        uv[2]
    } else {
        uv[0]
    }
}

#[cfg(verus_keep_ghost)]
verus! {
fn permutation<T:Copy>(keys:[Key;3],uv:[T;3],i:usize)
    requires i<3, keys[0]!=keys[1],keys[1]!=keys[2],keys[0]!=keys[2],
{
    let v=restore(keys,uv,keys[i]);
    assert(v==uv[i as int]);
}

pub(crate) open spec fn parent(ids:Option<&[usize]>,i:int)->int {
    match ids {Some(s)=>s[i] as int,None=>i}
}

pub(crate) open spec fn paint<T>(src:Seq<T>,ids:Option<&[usize]>,i:int,blank:T)->T{
    let j=parent(ids,i);
    if j<src.len() {src[j]} else {blank}
}
}

// A transformed copy can collapse triangles. Use the source map in that
// case and the identity mapping for direct copies. Fill only the new slice.
#[cfg_attr(verus_keep_ghost,verus_spec(
    requires ids matches Some(s) ==> s.len()==old(dst).len(),
    ensures final(dst).len()==old(dst).len(),
        forall|i:int| 0<=i<final(dst).len() ==> #[trigger] final(dst)@[i]==paint(src@,ids,i,blank),
))]
pub(crate) fn fill<T: Copy>(dst: &mut [T], src: &[T], ids: Option<&[usize]>, blank: T) {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant i<=dst.len()==old(dst).len(),
            ids matches Some(s) ==> s.len()==dst.len(),
            forall|j:int| 0<=j<i ==> #[trigger] dst@[j]==paint(src@,ids,j,blank),
        decreases dst.len()-i
    ))]
    while i < dst.len() {
        let index = match ids {
            Some(s) => s[i],
            None => i,
        };
        dst[i] = if index < src.len() { src[index] } else { blank };
        i += 1;
    }
}

// Every emitted child gets exactly one row. A discarded parent emits
// zero rows, so it cannot shift the next face's color or texture.
#[cfg_attr(verus_keep_ghost,verus_spec(
    requires old(ids).len()+count<=usize::MAX,
    ensures final(ids).len()==old(ids).len()+count,
        forall|i:int| 0<=i<old(ids).len() ==> #[trigger] final(ids)@[i]==old(ids)@[i],
        forall|i:int| old(ids).len()<=i<final(ids).len() ==> #[trigger] final(ids)@[i]==parent,
))]
pub(crate) fn children<T: Copy>(ids: &mut Vec<T>, parent: T, count: usize) {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant i<=count, ids.len()==old(ids).len()+i,old(ids).len()+count<=usize::MAX,
            forall|k:int| 0<=k<old(ids).len() ==> #[trigger] ids@[k]==old(ids)@[k],
            forall|k:int| old(ids).len()<=k<ids.len() ==> #[trigger] ids@[k]==parent,
        decreases count-i
    ))]
    while i < count {
        ids.push(parent);
        i += 1;
    }
}
