//! Index conversion at the MeshGL64 boundary. Kernel buffers use u64,
//! while SolidMesh references vertices by signed 32-bit indices.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires faces.len() <= usize::MAX / 3,
    ensures result@.len() == 3*faces.len(),
        forall|i:int| 0 <= i < result@.len() ==> #[trigger] result@[i] ==
            crate::strict::corner(faces@[i/3], i%3).0 as u64,
))]
pub(crate) fn encode(faces: &[Face]) -> Vec<u64> {
    let mut out = Vec::with_capacity(3 * faces.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= faces.len() <= usize::MAX / 3, out@.len() == 3*i,
            forall|j:int| 0 <= j < out@.len() ==> #[trigger] out@[j] ==
                crate::strict::corner(faces@[j/3], j%3).0 as u64,
        decreases faces.len()-i
    ))]
    while i < faces.len() {
        let t = faces[i];
        out.push(t.v0 as u64);
        out.push(t.v1 as u64);
        out.push(t.v2 as u64);
        i += 1;
    }
    out
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    ensures result.is_some() == (x < count && x <= i32::MAX),
        result matches Some(i) ==> 0 <= i < count && i == x,
))]
pub(crate) fn decode(x: u64, count: usize) -> Option<i32> {
    if x >= count as u64 || x > i32::MAX as u64 {
        None
    } else {
        Some(x as i32)
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    requires min >= 3,
    ensures result.is_some() == (min <= stride <= usize::MAX && properties % (stride as usize) == 0 && corners % 3 == 0),
        result matches Some(n) ==> n == stride && min <= n && properties % n == 0 && corners % 3 == 0,
))]
pub(crate) fn layout(stride: u64, min: usize, properties: usize, corners: usize) -> Option<usize> {
    if stride < min as u64 || stride > usize::MAX as u64 {
        return None;
    }
    let n = stride as usize;
    if !properties.is_multiple_of(n) || !corners.is_multiple_of(3) {
        None
    } else {
        Some(n)
    }
}

// The final run may omit the sentinel. An invalid table must never
// select faces belonging to another run by wrapping a large offset.
#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    ensures result.is_some() == (i < runs.len() && runs@[i as int] % 3 == 0
        && runs@[i as int] <= 3*count
        && (i+1 < runs.len() ==> runs@[i as int] <= runs@[i+1] <= 3*count && runs@[i+1] % 3 == 0)),
        result matches Some((a,b)) ==> i < runs.len() && a <= b <= count
        && 3*a == runs@[i as int]
        && (if i+1 < runs.len() { 3*b == runs@[i+1] } else { b == count }),
))]
pub(crate) fn span(runs: &[u64], i: usize, count: usize) -> Option<(usize, usize)> {
    if i >= runs.len() {
        return None;
    }
    let start = runs[i];
    if !start.is_multiple_of(3) || start / 3 > count as u64 {
        return None;
    }
    let a = (start / 3) as usize;
    if i + 1 == runs.len() {
        return Some((a, count));
    }
    let end = runs[i + 1];
    if end < start || !end.is_multiple_of(3) || end / 3 > count as u64 {
        return None;
    }
    Some((a, (end / 3) as usize))
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn in_range(a:Seq<u64>, n:int, count:int) -> bool {
    forall|i:int| 0 <= i < n ==> #[trigger] a[i] < count
}

pub(crate) open spec fn mapped(from:Seq<u64>,to:Seq<u64>,n:int,m:Seq<usize>) -> bool {
    &&& forall|j:int| 0 <= j < m.len() ==> #[trigger] m[j] < m.len()
    &&& forall|j:int| 0 <= j < m.len() && #[trigger] m[j] != j ==>
        exists|i:int| 0 <= i < n && #[trigger] from[i] == j && to[i] == m[j]
    &&& forall|i:int| 0 <= i < n && (forall|k:int| i < k < n ==> #[trigger] from[k] != from[i])
        ==> m[#[trigger] from[i] as int] == to[i]
}
}

// Merge pairs name property vertices directly. They are not transitive.
// A later assignment of the same property replaces the earlier assignment.
#[cfg_attr(verus_keep_ghost, verus_spec(result =>
    ensures result.is_some() == (from.len() == to.len() && in_range(from@,from.len() as int,count as int)
        && in_range(to@,to.len() as int,count as int)),
        result matches Some(m) ==> m@.len() == count && mapped(from@,to@,from.len() as int,m@),
))]
pub(crate) fn positions(count: usize, from: &[u64], to: &[u64]) -> Option<Vec<usize>> {
    if from.len() != to.len() {
        return None;
    }
    let mut m = Vec::with_capacity(count);
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant m@.len() <= count, forall|j:int| 0 <= j < m@.len() ==> #[trigger] m@[j] == j,
        decreases count-m@.len()
    ))]
    while m.len() < count {
        m.push(m.len());
    }
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= from.len() == to.len(), m@.len() == count,
            mapped(from@,to@,i as int,m@),
            in_range(from@,i as int,count as int), in_range(to@,i as int,count as int),
        decreases from.len()-i
    ))]
    while i < from.len() {
        let a = from[i];
        let b = to[i];
        if a >= count as u64 || b >= count as u64 {
            return None;
        }
        m[a as usize] = b as usize;
        i += 1;
    }
    Some(m)
}
