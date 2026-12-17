//! Position welding keeps the first position under each key. A collapsed
//! triangle still contributes its vertices, but no face or face attributes.
use crate::adjacency::Face;
use std::collections::HashMap;
#[cfg(verus_keep_ghost)]
use vstd::{prelude::*, std_specs::hash::hash_map_inv};

type Key = (u32, u32, u32);

#[cfg(verus_keep_ghost)]
verus! {
#[verifier::prophetic]
pub(crate) open spec fn key<T,F:Fn(T)->Key>(f:F,t:T) -> Key { choose|k:Key| f.ensures((t,),k) }

#[verifier::prophetic]
pub(crate) open spec fn deterministic<T,F:Fn(T)->Key>(f:F) -> bool {
    &&& forall|t:T| #[trigger] f.requires((t,))
    &&& forall|t:T,k:Key| #[trigger] f.ensures((t,),k) ==> k == key(f,t)
}

#[verifier::prophetic]
pub(crate) open spec fn indexed<T,F:Fn(T)->Key>(f:F, v:Seq<T>, m: Map<Key,i32>) -> bool {
    &&& forall|k:Key| #[trigger] m.contains_key(k) ==> 0 <= m[k] < v.len() && key(f,v[m[k] as int]) == k
    &&& forall|i:int| 0 <= i < v.len() ==> m.contains_key(key(f,#[trigger] v[i])) && m[key(f,v[i])] == i
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(id =>
    requires deterministic(*f), hash_map_inv(old(m)), indexed(*f,old(v)@,old(m)@), old(v)@.len() < i32::MAX,
    ensures hash_map_inv(final(m)), indexed(*f,final(v)@,final(m)@),
        0 <= id < final(v)@.len() <= old(v)@.len() + 1,
        key(*f,final(v)@[id as int]) == key(*f,p),
        final(m)@ == old(m)@.insert(key(*f,p),id),
        final(v)@ == if old(m)@.contains_key(key(*f,p)) { old(v)@ } else { old(v)@.push(p) },
        forall|i:int| 0 <= i < old(v)@.len() ==> #[trigger] final(v)@[i] == old(v)@[i],
))]
fn intern<T: Copy, F: Fn(T) -> Key>(f: &F, p: T, v: &mut Vec<T>, m: &mut HashMap<Key, i32>) -> i32 {
    let k = f(p);
    let next = v.len() as i32;
    let id = *m.entry(k).or_insert(next);
    if id == next {
        v.push(p);
    }
    id
}

#[cfg_attr(verus_keep_ghost, verus_spec(out =>
    ensures out@.len() == ids.len(),
        forall|i:int| 0 <= i < ids.len() ==> #[trigger] out@[i] ==
            (if 0 <= ids@[i] < old_values.len() {old_values@[ids@[i] as int]} else {fallback}),
))]
pub(crate) fn remap<T: Copy>(old_values: &[T], ids: &[i32], fallback: T) -> Vec<T> {
    let mut out = Vec::with_capacity(ids.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i == out@.len() <= ids.len(),
            forall|j:int| 0 <= j < i ==> #[trigger] out@[j] ==
                (if 0 <= ids@[j] < old_values.len() {old_values@[ids@[j] as int]} else {fallback}),
        decreases ids.len()-i
    ))]
    while i < ids.len() {
        let id = ids[i];
        out.push(if id >= 0 && (id as usize) < old_values.len() {
            old_values[id as usize]
        } else {
            fallback
        });
        i += 1;
    }
    out
}

#[cfg(verus_keep_ghost)]
verus! {
#[verifier::prophetic]
pub(crate) open spec fn keys<T,F:Fn(T)->Key>(f:F, v:Seq<T>, t:Face) -> (Key,Key,Key) {
    (key(f,v[t.v0 as int]),key(f,v[t.v1 as int]),key(f,v[t.v2 as int]))
}

pub(crate) open spec fn distinct(k:(Key,Key,Key)) -> bool {
    k.0 != k.1 && k.1 != k.2 && k.2 != k.0
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires deterministic(*f), hash_map_inv(old(m)), indexed(*f,old(v)@,old(m)@),
        old(v)@.len() + 3 <= i32::MAX, crate::topology_edits::bounded(t,src.len() as int),
    ensures hash_map_inv(final(m)), indexed(*f,final(v)@,final(m)@),
        old(v)@.len() <= final(v)@.len() <= old(v)@.len() + 3,
        forall|i:int| 0 <= i < old(v)@.len() ==> #[trigger] final(v)@[i] == old(v)@[i],
        result.is_some() == distinct(keys(*f,src@,t)),
        result matches Some(r) ==> crate::strict::valid(r,final(v)@.len() as int)
            && keys(*f,final(v)@,r) == keys(*f,src@,t),
))]
fn triangle<T: Copy, F: Fn(T) -> Key>(
    f: &F,
    src: &[T],
    t: Face,
    v: &mut Vec<T>,
    m: &mut HashMap<Key, i32>,
) -> Option<Face> {
    let a = intern(f, src[t.v0 as usize], v, m);
    let b = intern(f, src[t.v1 as usize], v, m);
    let c = intern(f, src[t.v2 as usize], v, m);
    if a == b || b == c || c == a {
        None
    } else {
        Some(Face {
            v0: a,
            v1: b,
            v2: c,
            normal: t.normal,
        })
    }
}

#[cfg(verus_keep_ghost)]
verus! {
#[verifier::prophetic]
pub(crate) open spec fn survivors<T,F:Fn(T)->Key>(f:F, src:Seq<T>, input:Seq<Face>, n:int, v:Seq<T>, out:Seq<Face>, ids:Seq<i32>) -> bool {
    &&& out.len() == ids.len() <= n
    &&& forall|j:int| 0 <= j < ids.len() ==> (
        0 <= #[trigger] ids[j] < n && crate::strict::valid(out[j],v.len() as int)
        && keys(f,v,out[j]) == keys(f,src,input[ids[j] as int])
        && distinct(keys(f,src,input[ids[j] as int])))
    &&& forall|j:int,k:int| #![trigger ids[j],ids[k]] 0 <= j < k < ids.len() ==> ids[j] < ids[k]
    &&& forall|i:int| 0 <= i < n && distinct(keys(f,src,#[trigger] input[i])) ==> ids.contains(i as i32)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires deterministic(f), input.len() <= crate::adjacency::MAX_FACES,
        forall|i:int| 0 <= i < input.len() ==> crate::topology_edits::bounded(#[trigger] input@[i],src.len() as int),
    ensures survivors(f,src@,input@,input.len() as int,result.0@,result.1@,result.2@),
        result.0@.len() <= 3 * input.len(),
        forall|i:int,j:int| #![trigger result.0@[i],result.0@[j]]
            0 <= i < j < result.0@.len() ==> key(f,result.0@[i]) != key(f,result.0@[j]),
))]
pub(crate) fn weld<T: Copy, F: Fn(T) -> Key>(
    src: &[T],
    input: &[Face],
    f: F,
) -> (Vec<T>, Vec<Face>, Vec<i32>) {
    let mut v = Vec::new();
    let mut m = HashMap::new();
    let mut out = Vec::new();
    let mut ids = Vec::with_capacity(input.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant deterministic(f), hash_map_inv(&m), indexed(f,v@,m@),
            i <= input.len() <= crate::adjacency::MAX_FACES, v@.len() <= 3*i,
            forall|j:int| 0 <= j < input.len() ==> crate::topology_edits::bounded(#[trigger] input@[j],src.len() as int),
            survivors(f,src@,input@,i as int,v@,out@,ids@),
        decreases input.len()-i
    ))]
    while i < input.len() {
        let result = triangle(&f, src, input[i], &mut v, &mut m);
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|j:int| 0 <= j < ids@.len() implies (
                crate::strict::valid(out@[j],v@.len() as int)
                && keys(f,v@,out@[j]) == keys(f,src@,input@[#[trigger] ids@[j] as int])) by {
                let t = out@[j];
                assert(0 <= ids@[j] < i);
                assert(0 <= t.v0 < v@.len() && 0 <= t.v1 < v@.len() && 0 <= t.v2 < v@.len());
            }
        }
        if let Some(t) = result {
            #[cfg(verus_keep_ghost)]
            proof! {
                let next = ids@.push(i as i32);
                assert forall|a:int| 0 <= a <= i && distinct(keys(f,src@,#[trigger] input@[a]))
                    implies next.contains(a as i32) by {
                    if a < i {
                        assert(ids@.contains(a as i32));
                        let j = choose|j:int| 0 <= j < ids@.len() && ids@[j] == a as i32;
                        assert(next[j] == a as i32);
                    } else {
                        assert(next[ids@.len() as int] == a as i32);
                    }
                }
            }
            out.push(t);
            ids.push(i as i32);
        }
        i += 1;
    }
    (v, out, ids)
}

// Ignore the sign of zero and canonicalize all NaNs. The signless
// encoding is greater than positive infinity exactly for NaNs.
#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn canonical32(bits: u32) -> u32 {
    if bits == 0 || bits == 0x80000000 { 0u32 }
    else if (bits & 0x7f800000u32) == 0x7f800000u32 && (bits & 0x007fffffu32) != 0 { 0x7fc00000u32 }
    else { bits }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(k => ensures k == canonical32(bits),))]
pub(crate) fn key32(bits: u32) -> u32 {
    let magnitude = bits & 0x7fff_ffff;
    #[cfg(verus_keep_ghost)]
    proof! {
        assert((magnitude == 0) == (bits == 0 || bits == 0x80000000)) by(bit_vector)
            requires magnitude == bits & 0x7fffffffu32;
        assert((magnitude > 0x7f800000u32) == ((bits & 0x7f800000u32) == 0x7f800000u32 && (bits & 0x007fffffu32) != 0)) by(bit_vector)
            requires magnitude == bits & 0x7fffffffu32;
    }
    if magnitude == 0 {
        0
    } else if magnitude > 0x7f80_0000 {
        0x7fc0_0000
    } else {
        bits
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(k =>
    ensures k == if bits == 0 || bits == 0x8000000000000000 { 0u64 }
        else if (bits & 0x7ff0000000000000u64) == 0x7ff0000000000000u64 && (bits & 0x000fffffffffffffu64) != 0 { 0x7ff8000000000000u64 }
        else { bits },
))]
pub(crate) fn key64(bits: u64) -> u64 {
    let magnitude = bits & 0x7fff_ffff_ffff_ffff;
    #[cfg(verus_keep_ghost)]
    proof! {
        assert((magnitude == 0) == (bits == 0 || bits == 0x8000000000000000)) by(bit_vector)
            requires magnitude == bits & 0x7fffffffffffffffu64;
        assert((magnitude > 0x7ff0000000000000u64) == ((bits & 0x7ff0000000000000u64) == 0x7ff0000000000000u64 && (bits & 0x000fffffffffffffu64) != 0)) by(bit_vector)
            requires magnitude == bits & 0x7fffffffffffffffu64;
    }
    if magnitude == 0 {
        0
    } else if magnitude > 0x7ff0_0000_0000_0000 {
        0x7ff8_0000_0000_0000
    } else {
        bits
    }
}
