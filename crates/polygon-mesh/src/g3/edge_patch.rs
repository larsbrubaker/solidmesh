//! The two triangles incident to an interior edge must have different
//! opposite vertices before an edit can join them or add two spokes.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r==(c!=d),
))]
pub(super) fn distinct_tips(c: i32, d: i32) -> bool {
    c != d
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.0==[c,d,b], r.1==[d,c,a],
))]
pub(super) fn flipped(a: i32, b: i32, c: i32, d: i32) -> ([i32; 3], [i32; 3]) {
    ([c, d, b], [d, c, a])
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.0==[x,b,c], r.1==[x,d,b],
))]
pub(super) fn children(b: i32, c: i32, d: i32, x: i32) -> ([i32; 3], [i32; 3]) {
    ([x, b, c], [x, d, b])
}

#[cfg(verus_keep_ghost)]
verus! {
spec fn triangle(t:[i32;3])->bool{
    t[0]!=t[1] && t[1]!=t[2] && t[2]!=t[0]
}

fn interior(a:i32,b:i32,c:i32,d:i32,x:i32)
    requires triangle([a,b,c]),triangle([b,a,d]),x!=a,x!=b,x!=c,x!=d,
{
    let ok=distinct_tips(c,d);
    let (p,q)=flipped(a,b,c,d);
    assert(ok==(triangle(p) && triangle(q)));
    let (u,v)=children(b,c,d,x);
    assert(triangle(u) && triangle(v));
    // Both spokes have x at one end. Compare their unordered endpoints.
    assert(ok==(!(u[0]==v[0] && u[2]==v[1]) && !(u[0]==v[1] && u[2]==v[0])));
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r[0]==[t[0],t[1],x], r[1]==[t[1],t[2],x], r[2]==[t[2],t[0],x],
))]
pub(super) fn inset(t: [i32; 3], x: i32) -> [[i32; 3]; 3] {
    [[t[0], t[1], x], [t[1], t[2], x], [t[2], t[0], x]]
}
