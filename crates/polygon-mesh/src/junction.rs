//! Topology of an edge split in T-junction repair. The caller discovers
//! and sorts the points and applies the floating-point area threshold.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn directed(f:Face,a:i32,b:i32,c:i32)->bool {
    (f.v0,f.v1,f.v2)==(a,b,c) || (f.v1,f.v2,f.v0)==(a,b,c) || (f.v2,f.v0,f.v1)==(a,b,c)
}

pub(crate) open spec fn incident(f:Face,a:i32,b:i32)->bool {
    &&& a!=b && f.v0!=f.v1 && f.v1!=f.v2 && f.v2!=f.v0
    &&& (a==f.v0 || a==f.v1 || a==f.v2)
    &&& (b==f.v0 || b==f.v1 || b==f.v2)
}
}

// Return the unchanged tip and whether to reverse each link in the chain.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.is_some()==incident(f,a,b),
        r matches Some((tip,rev)) ==> tip!=a && tip!=b &&
            (if rev {directed(f,b,a,tip)} else {directed(f,a,b,tip)}),
))]
pub(crate) fn frame(f: Face, a: i32, b: i32) -> Option<(i32, bool)> {
    let (x, y, z) = (f.v0, f.v1, f.v2);
    if a == b || x == y || y == z || z == x {
        return None;
    }
    let (next, prev) = if a == x {
        (y, z)
    } else if a == y {
        (z, x)
    } else if a == z {
        (x, y)
    } else {
        return None;
    };
    if b == next {
        Some((prev, false))
    } else if b == prev {
        Some((next, true))
    } else {
        None
    }
}

// Give a projected vertex its final ID immediately. It is the next slot in
// the suffix that will be appended when this repair pass commits.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.is_some()==(base+pending<i32::MAX),
        r matches Some(i) ==> i==base+pending && base<=i<i32::MAX,
))]
pub(crate) fn projected(base: usize, pending: usize) -> Option<i32> {
    let i = base.saturating_add(pending);
    if i < i32::MAX as usize {
        Some(i as i32)
    } else {
        None
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(p =>
    requires 0<=id<original.len()+pending.len(),
    ensures p==(original@+pending@)[id as int],
))]
pub(crate) fn position<T: Copy>(original: &[T], pending: &[T], id: i32) -> T {
    let i = id as usize;
    if i < original.len() {
        original[i]
    } else {
        pending[i - original.len()]
    }
}

// An edge candidate is valid only when the tip and both endpoints
// name three distinct vertices in the assembled mesh.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires i+1<s.len(), 0<=tip<n, 0<=s@[i as int]<n, 0<=s@[i+1]<n,
    ensures r.is_some()==(s@[i as int]!=s@[i+1] && tip!=s@[i as int] && tip!=s@[i+1]),
        r matches Some((a,b,c)) ==> 0<=a<n && 0<=b<n && 0<=c<n &&
            a!=b && b!=c && c!=a && (a,b,c)==crate::subdivision::oriented(s@[i as int],s@[i+1],tip,reverse),
))]
pub(crate) fn child(
    s: &[i32],
    i: usize,
    tip: i32,
    reverse: bool,
    n: usize,
) -> Option<(i32, i32, i32)> {
    let (a, b, c) = crate::subdivision::link(s, i, tip, reverse);
    assert!(
        (a as usize) < n && (b as usize) < n && (c as usize) < n,
        "invalid T-junction vertex"
    );
    if a == b || b == c || c == a {
        None
    } else {
        Some((a, b, c))
    }
}

// Mark each source at most once per pass. Another edge of the same
// triangle can be processed against its children on a later pass.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires i<old(keep).len(),
    ensures r==old(keep)@[i as int],final(keep)@==old(keep)@.update(i as int,false),
))]
pub(crate) fn take(keep: &mut [bool], i: usize) -> bool {
    let available = keep[i];
    keep[i] = false;
    available
}

#[cfg(verus_keep_ghost)]
verus! {
fn split_pair(f:Face,g:Face,a:i32,b:i32,x:i32,y:i32,s:&[i32],i:usize,n:usize)
    requires incident(f,a,b), incident(g,a,b), directed(f,a,b,x), directed(g,b,a,y),
        0<=x<n, 0<=y<n, 0<=s@[i as int]<n, 0<=s@[i+1]<n,
        s@[i as int]!=s@[i+1], s@[i as int]!=x, s@[i+1]!=x, s@[i as int]!=y, s@[i+1]!=y,
        s.len()>=3, s@[0]==a, s@.last()==b, i+1<s.len(),
{
    let (tip,rev)=frame(f,a,b).unwrap();
    let (other,back)=frame(g,a,b).unwrap();
    let p=child(s,i,tip,rev,n).unwrap();
    let q=child(s,i,other,back,n).unwrap();
    assert(p==(s@[i as int],s@[i+1],x));
    assert(q==(p.1,p.0,y));
}

fn once(keep:&mut [bool],i:usize)
    requires i<old(keep).len(),
{
    let _=take(keep,i);
    let second=take(keep,i);
    assert(!second);
}
}
