//! Directed triangle fans shared by plane cutting and T-junction repair.
//! A fan has a tip and a chain. Consecutive links share a spoke with
//! opposite orientations. Geometric area tests decide which links survive.
use crate::adjacency::Face;
use solidmesh_math::Vector3Float;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

type Triangle = (i32, i32, i32);

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn oriented(a:i32, b:i32, tip:i32, reverse:bool) -> Triangle {
    if reverse { (b,a,tip) } else { (a,b,tip) }
}

#[verifier::opaque]
pub(crate) open spec fn piece(t:Face,s:Seq<i32>) -> bool {
    exists|k:int| 1<=k<s.len()-1 && crate::triangles::triple(t)==(s[0],#[trigger] s[k],s[k+1])
}

proof fn piece_at(t:Face,s:Seq<i32>,k:int)
    requires 1<=k<s.len()-1, crate::triangles::triple(t)==(s[0],s[k],s[k+1]),
    ensures piece(t,s),
{ reveal(piece); }

// Adjacent fan triangles cancel the internal spoke. The first and last
// spokes terminate on the original endpoints, including a one-link chain.
proof fn boundary(s:Seq<i32>, tip:i32, rev:bool, i:int)
    requires 0 <= i, i+1 < s.len(),
    ensures ({
        let t = oriented(s[i],s[i+1],tip,rev);
        let first = oriented(s[0],s[1],tip,rev);
        let last = oriented(s[s.len()-2],s[s.len()-1],tip,rev);
        &&& (if rev {first.1} else {first.0}) == s[0]
        &&& (if rev {last.0} else {last.1}) == s[s.len()-1]
        &&& (i+2 < s.len() ==> {
            let u = oriented(s[i+1],s[i+2],tip,rev);
            if rev { (t.2,t.0) == (u.2,u.1) } else { (t.1,t.2) == (u.0,u.2) }
        })
        &&& oriented(s[i],s[i+1],tip,!rev) == (t.1,t.0,t.2)
    }),
{}
}

#[cfg_attr(verus_keep_ghost,verus_spec(t =>
    requires i+1 < chain.len(),
    ensures t == oriented(chain@[i as int],chain@[i+1],tip,reverse),
))]
pub(crate) fn link(chain: &[i32], i: usize, tip: i32, reverse: bool) -> Triangle {
    let a = chain[i];
    let b = chain[i + 1];
    if reverse {
        (b, a, tip)
    } else {
        (a, b, tip)
    }
}

// Keep the child and its parent in lockstep, even when a caller discards
// some candidates. The caller supplies a normal or recomputes it later.
#[cfg_attr(verus_keep_ghost,verus_spec(
    requires old(faces).len()==old(ids).len(),
    ensures final(faces)@ == old(faces)@.push(Face{v0:t.0,v1:t.1,v2:t.2,normal}),
        final(ids)@ == old(ids)@.push(parent), final(faces).len()==final(ids).len(),
))]
pub(crate) fn record(
    faces: &mut Vec<Face>,
    ids: &mut Vec<i32>,
    parent: i32,
    t: Triangle,
    normal: Vector3Float,
) {
    faces.push(Face {
        v0: t.0,
        v1: t.1,
        v2: t.2,
        normal,
    });
    ids.push(parent);
}

// Plane cutting keeps the tip first in every face. A cyclic rotation
// preserves the original order of corners and their texture coordinates.
#[cfg_attr(verus_keep_ghost,verus_spec(
    requires old(faces).len()==old(ids).len(),
        forall|k:int| 1<=k<ring.len()-1 ==> #[trigger] accept.requires((ring@[0],ring@[k],ring@[k+1])),
    ensures final(faces).len()==final(ids).len(),
        final(faces).len()>=old(faces).len(),
        final(faces).len()<=old(faces).len()+ring.len(),
        forall|j:int| 0<=j<old(faces).len() ==> #[trigger] final(faces)@[j]==old(faces)@[j],
        forall|j:int| 0<=j<old(ids).len() ==> #[trigger] final(ids)@[j]==old(ids)@[j],
        forall|j:int| old(ids).len()<=j<final(ids).len() ==> #[trigger] final(ids)@[j]==parent,
        forall|j:int| old(faces).len()<=j<final(faces).len() ==> piece(#[trigger] final(faces)@[j],ring@),
))]
pub(crate) fn cut_fan<F: Fn(i32, i32, i32) -> Option<Vector3Float>>(
    ring: &[i32],
    faces: &mut Vec<Face>,
    ids: &mut Vec<i32>,
    parent: i32,
    accept: F,
) {
    if ring.len() < 3 {
        return;
    }
    let mut i = 1;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant 1<=i<ring.len(), old(faces).len()==old(ids).len(),
            old(faces).len()<=faces.len()==ids.len()<=old(faces).len()+i-1,
            forall|k:int| 1<=k<ring.len()-1 ==> #[trigger] accept.requires((ring@[0],ring@[k],ring@[k+1])),
            forall|j:int| 0<=j<old(faces).len() ==> #[trigger] faces@[j]==old(faces)@[j],
        forall|j:int| 0<=j<old(ids).len() ==> #[trigger] ids@[j]==old(ids)@[j],
        forall|j:int| old(ids).len()<=j<ids.len() ==> #[trigger] ids@[j]==parent,
        forall|j:int| old(faces).len()<=j<faces.len() ==> piece(#[trigger] faces@[j],ring@),
        decreases ring.len()-i
    ))]
    while i + 1 < ring.len() {
        let (a, b, tip) = link(ring, i, ring[0], false);
        if tip != a && a != b && b != tip {
            if let Some(normal) = accept(tip, a, b) {
                record(faces, ids, parent, (tip, a, b), normal);
                #[cfg(verus_keep_ghost)]
                proof! {
                    piece_at(faces@[faces.len()-1],ring@,i as int);
                }
            }
        }
        i += 1;
    }
}

// The intersection points are stored in ascending plane order. Descending
// edges read that block backwards without changing the vertex/plane pairing.
#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn slot(n:int,i:int,descending:bool) -> int {
    if descending {n-1-i} else {i}
}

proof fn opposite_walks(n:int,i:int,j:int,d:bool)
    requires 0 <= i < n, 0 <= j < n,
    ensures slot(n,i,d) == slot(n,n-1-i,!d),
        slot(n,slot(n,i,d),d) == i,
        (slot(n,i,d)==slot(n,j,d)) == (i==j),
        i<j ==> (if d {slot(n,i,d)>slot(n,j,d)} else {slot(n,i,d)<slot(n,j,d)}),
{}

// With a crossing inserted at each strictly interior cut, consecutive
// entries in the ordered walk cannot skip a cut. Endpoints have ranks
// -1 and n, and crossings have ranks 0..n-1.
proof fn no_straddle(n:int,i:int,k:int,d:bool)
    requires 0 <= i <= n, 0 <= k < n,
    ensures !(slot(n,i-1,d) < k < slot(n,i,d)),
        !(slot(n,i,d) < k < slot(n,i-1,d)),
{}
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires old(ring).len()==old(offsets).len(), cuts.len()<=end<=i32::MAX,
        forall|j:int| 0<=j<cuts.len() ==> #[trigger] cuts@[j]<planes.len(),
    ensures final(ring).len()==final(offsets).len()==old(ring).len()+cuts.len(),
        forall|j:int| 0<=j<old(ring).len() ==> #[trigger] final(ring)@[j]==old(ring)@[j],
        forall|j:int| 0<=j<old(offsets).len() ==> #[trigger] final(offsets)@[j]==old(offsets)@[j],
        forall|j:int| 0<=j<cuts.len() ==> #[trigger] final(ring)@[old(ring).len()+j]==end-cuts.len()+slot(cuts.len() as int,j,descending),
        forall|j:int| 0<=j<cuts.len() ==> #[trigger] final(offsets)@[old(offsets).len()+j]==planes@[cuts@[slot(cuts.len() as int,j,descending)] as int],
))]
pub(crate) fn crossings(
    ring: &mut Vec<i32>,
    offsets: &mut Vec<f64>,
    cuts: &[usize],
    planes: &[f64],
    end: usize,
    descending: bool,
) {
    let n = cuts.len();
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant old(ring).len()==old(offsets).len(), i<=n==cuts.len()<=end<=i32::MAX,
            forall|j:int| 0<=j<cuts.len() ==> #[trigger] cuts@[j]<planes.len(),
            ring.len()==offsets.len()==old(ring).len()+i,
            forall|j:int| 0<=j<old(ring).len() ==> #[trigger] ring@[j]==old(ring)@[j],
            forall|j:int| 0<=j<old(offsets).len() ==> #[trigger] offsets@[j]==old(offsets)@[j],
            forall|j:int| 0<=j<i ==> #[trigger] ring@[old(ring).len()+j]==end-n+slot(n as int,j,descending),
            forall|j:int| 0<=j<i ==> #[trigger] offsets@[old(offsets).len()+j]==planes@[cuts@[slot(n as int,j,descending)] as int],
        decreases n-i
    ))]
    while i < n {
        let j = if descending { n - 1 - i } else { i };
        ring.push((end - n + j) as i32);
        offsets.push(planes[cuts[j]]);
        i += 1;
    }
}

// A vertex exactly on the plane goes to both pieces. Only a strict
// straddle could require the defensive interpolation in split_on_planes.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    ensures r.0==(side<=0), r.1==(side>=0),
        r.2==((side<0 && next>0)||(side>0 && next<0)),
))]
pub(crate) fn route(side: i32, next: i32) -> (bool, bool, bool) {
    (
        side <= 0,
        side >= 0,
        (side < 0 && next > 0) || (side > 0 && next < 0),
    )
}

#[cfg(verus_keep_ghost)]
verus! {
// Linearize the cyclic walk from one surviving vertex to the next.
// Either the pair was adjacent before, or every intermediate vertex
// was below the old cut. In the latter case both ends of the new
// chord must have been ON that cut. They cannot straddle a later one.
spec fn straddles(x:int,y:int)->bool { x<0 && y>0 || x>0 && y<0 }

proof fn retained_pair(old_side:Seq<int>, later:Seq<int>)
    requires
        2<=old_side.len()==later.len(),
        old_side[0]>=0, old_side.last()>=0,
        forall|i:int| 0<i<old_side.len()-1 ==> #[trigger] old_side[i]<0,
        forall|i:int| 0<=i<old_side.len()-1 ==> !straddles(#[trigger] old_side[i],old_side[i+1]),
        forall|i:int| 0<=i<later.len()-1 ==> !straddles(#[trigger] later[i],later[i+1]),
        forall|i:int| 0<=i<later.len() && #[trigger] old_side[i]==0 ==> later[i]<=0,
    ensures !straddles(later[0],later.last()),
        old_side.len()>2 ==> old_side[0]==0 && old_side.last()==0,
{
    if old_side.len()>2 {
        let k=old_side.len()-2;
        assert(old_side[1]<0 && old_side[k]<0);
        assert(!straddles(old_side[k],old_side[k+1]));
    }
}
}

// Single-plane clipping stores the three rotated original corners first,
// then the intersections. A two-edge cut leaves a quad and a triangle.
// The diagonal in the quad cancels, as does the seam when both halves stay.
#[cfg_attr(verus_keep_ghost,verus_spec(t =>
    requires 0<=b<=i32::MAX-4,
    ensures t[0]==(b,(b+1) as i32,(b+3) as i32), t[1]==(b,(b+3) as i32,(b+4) as i32), t[2]==((b+3) as i32,(b+2) as i32,(b+4) as i32),
        t[0].2==t[1].1 && t[0].0==t[1].0,
        t[1].1==t[2].0 && t[1].2==t[2].2,
))]
pub(crate) fn two_edges(b: i32) -> [Triangle; 3] {
    [(b, b + 1, b + 3), (b, b + 3, b + 4), (b + 3, b + 2, b + 4)]
}

#[cfg_attr(verus_keep_ghost,verus_spec(t =>
    requires 0<=b<=i32::MAX-3,
    ensures t[0]==(b,(b+3) as i32,(b+2) as i32), t[1]==((b+3) as i32,(b+1) as i32,(b+2) as i32),
        t[0].1==t[1].0 && t[0].2==t[1].2,
))]
pub(crate) fn one_edge(b: i32) -> [Triangle; 2] {
    [(b, b + 3, b + 2), (b + 3, b + 1, b + 2)]
}
