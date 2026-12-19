//! Local topology operations shared by collapse, split and flip.
//! A negative slot denotes a miss. Face removal uses DMesh3's -1 sentinel.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {pub(super) open spec fn bounded(v:i32,limit:int)->bool{0<=v<limit}}
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 ensures r==(if old(t)[0]==x {0}else if old(t)[1]==x {1}else if old(t)[2]==x {2}else{-1}),
 forall|j:int| 0<=j<3 ==> #[trigger] final(t)[j]==(if j==r {y}else{old(t)[j]}),
 forall|i:int,j:int| 0<=i<j<3 && old(t)[i]!=old(t)[j] && old(t)[i]!=y && old(t)[j]!=y ==>
    final(t)[i]!=final(t)[j],
 forall|j:int,limit:int| 0<=j<3 && bounded(old(t)[j],limit) && bounded(y,limit) ==> #[trigger] bounded(final(t)[j],limit),
))]
pub(super) fn replace_slot(t: &mut [i32; 3], x: i32, y: i32) -> i32 {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
 invariant i<=3,*t==*old(t),forall|j:int|0<=j<i ==> t[j]!=x,
 decreases 3-i
 ))]
    while i < 3 {
        if t[i] == x {
            t[i] = y;
            return i as i32;
        }
        i += 1;
    }
    -1
}

#[cfg_attr(verus_keep_ghost,verus_spec(
 ensures final(e)[0]<=final(e)[1],
 (final(e)[0]==a && final(e)[1]==b)||(final(e)[0]==b && final(e)[1]==a),
 final(e)[2]==old(e)[2],final(e)[3]==old(e)[3],
))]
pub(super) fn endpoints(e: &mut [i32; 4], a: i32, b: i32) {
    if a <= b {
        e[0] = a;
        e[1] = b;
    } else {
        e[0] = b;
        e[1] = a;
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 ensures r==(if old(e)[0]==x {0}else if old(e)[1]==x {1}else{-1}),
 final(e)[2]==old(e)[2],final(e)[3]==old(e)[3],
 r<0 ==> *final(e)==*old(e),
 r>=0 ==> final(e)[0]<=final(e)[1] &&
 ((final(e)[0]==y && final(e)[1]==old(e)[1-r])||(final(e)[1]==y && final(e)[0]==old(e)[1-r])),
))]
pub(super) fn replace_endpoint(e: &mut [i32; 4], x: i32, y: i32) -> i32 {
    let (a, b) = (e[0], e[1]);
    if a == x {
        endpoints(e, b, y);
        0
    } else if b == x {
        endpoints(e, a, y);
        1
    } else {
        -1
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 ensures r==(if old(e)[2]==x {0}else if old(e)[3]==x {1}else{-1}),
 final(e)[0]==old(e)[0],final(e)[1]==old(e)[1],
 final(e)[2]==(if r!=0 {old(e)[2]}else if y == -1 {old(e)[3]}else{y}),
 final(e)[3]==(if r==1 || (r==0 && y == -1){y}else{old(e)[3]}),
))]
pub(super) fn replace_face(e: &mut [i32; 4], x: i32, y: i32) -> i32 {
    if e[2] == x {
        if y == -1 {
            e[2] = e[3];
            e[3] = y;
        } else {
            e[2] = y;
        }
        0
    } else if e[3] == x {
        e[3] = y;
        1
    } else {
        -1
    }
}

#[cfg(verus_keep_ghost)]
verus! {
pub(super) open spec fn valid(es:Seq<[i32;4]>,ids:Seq<i32>)->bool{
 forall|j:int|0<=j<ids.len() ==> 0<=#[trigger] ids[j]<es.len()
}
pub(super) open spec fn other(e:[i32;4],a:i32)->i32{
 if e[0]==a{e[1]}else if e[1]==a{e[0]}else{-1i32}
}
pub(super) open spec fn adjacent(es:Seq<[i32;4]>,ids:Seq<i32>,b:i32,x:i32)->bool{
 exists|j:int| 0<=j<ids.len() && other(es[#[trigger] ids[j] as int],b)==x
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(r => ensures r==other(e,a)))]
pub(super) fn opposite(e: [i32; 4], a: i32) -> i32 {
    if e[0] == a {
        e[1]
    } else if e[1] == a {
        e[0]
    } else {
        -1
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 requires valid(es@,ids@),
 ensures r==adjacent(es@,ids@,b,x),
))]
fn contains(es: &[[i32; 4]], ids: &[i32], b: i32, x: i32) -> bool {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
 invariant i<=ids.len(),valid(es@,ids@),
 forall|j:int|0<=j<i ==> other(es@[#[trigger] ids@[j] as int],b)!=x,
 decreases ids.len()-i
 ))]
    while i < ids.len() {
        if opposite(es[ids[i] as usize], b) == x {
            return true;
        }
        i += 1;
    }
    false
}

// Keep the fixed block and both halves of the overflow deque borrowed.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 requires valid(es@,parts.0@),valid(es@,parts.1@),valid(es@,parts.2@),
 ensures r==(x==b || x==c || x==d || !(adjacent(es@,parts.0@,b,x) ||
 adjacent(es@,parts.1@,b,x) || adjacent(es@,parts.2@,b,x))),
))]
pub(super) fn allowed(
    es: &[[i32; 4]],
    parts: (&[i32], &[i32], &[i32]),
    b: i32,
    c: i32,
    d: i32,
    x: i32,
) -> bool {
    x == b
        || x == c
        || x == d
        || !(contains(es, parts.0, b, x)
            || contains(es, parts.1, b, x)
            || contains(es, parts.2, b, x))
}

#[cfg(verus_keep_ghost)]
verus! {
pub(super) open spec fn last_match(es:Seq<[i32;4]>,ids:Seq<i32>,n:int,a:i32,x:i32,id:i32)->bool{
    if id == -1 {
        forall|j:int|0<=j<n ==> other(es[#[trigger] ids[j] as int],a)!=x
    }else{
        exists|j:int|0<=j<n && #[trigger] ids[j]==id && other(es[id as int],a)==x &&
            forall|k:int|j<k<n ==> other(es[#[trigger] ids[k] as int],a)!=x
    }
}
pub(super) open spec fn permitted(es:Seq<[i32;4]>,id:i32,parts:(&[i32],&[i32],&[i32]),v:[i32;4])->bool{
 let x=other(es[id as int],v[0]);
 x==v[1] || x==v[2] || x==v[3] || !(adjacent(es,parts.0@,v[1],x) ||
 adjacent(es,parts.1@,v[1],x) || adjacent(es,parts.2@,v[1],x))
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
 requires valid(es@,ids@),valid(es@,parts.0@),valid(es@,parts.1@),valid(es@,parts.2@),
 ensures r.is_some() ==> last_match(es@,ids@,ids.len() as int,v[0],v[2],r.unwrap().0),
 r.is_some() && v[2]!=v[3] ==> last_match(es@,ids@,ids.len() as int,v[0],v[3],r.unwrap().1),
 r.is_some()==(forall|j:int|0<=j<ids.len() ==> permitted(es@,#[trigger] ids@[j],parts,v)),
))]
pub(super) fn shared_edges(
    es: &[[i32; 4]],
    ids: &[i32],
    parts: (&[i32], &[i32], &[i32]),
    v: [i32; 4],
) -> Option<(i32, i32)> {
    let mut ac = -1;
    let mut ad = -1;
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
 invariant i<=ids.len(),valid(es@,ids@),valid(es@,parts.0@),valid(es@,parts.1@),valid(es@,parts.2@),
 last_match(es@,ids@,i as int,v[0],v[2],ac),
 v[2]!=v[3] ==> last_match(es@,ids@,i as int,v[0],v[3],ad),
 forall|j:int|0<=j<i ==> permitted(es@,#[trigger] ids@[j],parts,v),
 decreases ids.len()-i
 ))]
    while i < ids.len() {
        let id = ids[i];
        let x = opposite(es[id as usize], v[0]);
        if !allowed(es, parts, v[1], v[2], v[3], x) {
            return None;
        }
        if x == v[2] {
            ac = id;
        } else if x == v[3] {
            ad = id;
        }
        i += 1;
    }
    Some((ac, ad))
}

// For the two faces incident on cd, relabeling a to b would make
// coincident triangles if their opposite vertices are a and b.
#[cfg(verus_keep_ghost)]
verus! {
pub(super) open spec fn has(t:[i32;3],x:i32)->bool{
 exists|i:int| 0<=i<3 && t[i]==x
}
}
#[cfg_attr(verus_keep_ghost,verus_spec(r=>ensures r==has(t,x)))]
pub(super) fn has_vertex(t: [i32; 3], x: i32) -> bool {
    t[0] == x || t[1] == x || t[2] == x
}

#[cfg_attr(verus_keep_ghost,verus_spec(r=>ensures
 r==((has(t,a)&&has(u,b))||(has(t,b)&&has(u,a))),
 r && a!=b && !has(t,b) ==> has(t,a) && has(u,b),
))]
pub(super) fn closes_tetrahedron(t: [i32; 3], u: [i32; 3], a: i32, b: i32) -> bool {
    (has_vertex(t, a) && has_vertex(u, b)) || (has_vertex(t, b) && has_vertex(u, a))
}

// The reducer stores free, sliding and pinned as 0, 1 and 2.
#[cfg_attr(verus_keep_ghost,verus_spec(r=>ensures
 (r==0)==(count==0), (r==1)==(count==2 && !boundary),
 (r==2)==(count>0 && (count!=2 || boundary)),
))]
pub(super) fn seam_kind(count: u32, boundary: bool) -> u8 {
    if count == 0 {
        0
    } else if count == 2 && !boundary {
        1
    } else {
        2
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(r=>ensures
 !r==(a==0 || b==0 || (seam && (a!=2 || b!=2))),
))]
pub(super) fn refuses_seam(a: u8, b: u8, seam: bool) -> bool {
    (a == 2 && b == 2) || (a != 0 && b != 0 && !seam)
}
