//! Distance welding relabels corners before applying the area threshold.
//! Keep source IDs in lockstep with the faces for color and texture lookup.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use crate::topology_edits::{bounded, renamed};
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn distinct(t:Face)->bool {
    t.v0!=t.v1 && t.v1!=t.v2 && t.v0!=t.v2
}

#[verifier::prophetic]
pub(crate) open spec fn keep<F:Fn(i32,i32,i32)->bool>(accept:F,t:Face)->bool {
    distinct(t) && accept.ensures((t.v0,t.v1,t.v2),true)
}

#[verifier::prophetic]
pub(crate) open spec fn ready<F:Fn(i32,i32,i32)->bool>(accept:F,fs:Seq<Face>,m:Seq<i32>)->bool {
    forall|i:int| 0<=i<fs.len() ==> {
        let f=#[trigger] fs[i];
        let t=renamed(f,m);
        let args=(t.v0,t.v1,t.v2);
        bounded(f,m.len() as int) && (distinct(t) ==> (accept.requires(args)
            && !(accept.ensures(args,true) && accept.ensures(args,false))))
    }
}

#[verifier::prophetic]
pub(crate) open spec fn survivors<F:Fn(i32,i32,i32)->bool>(accept:F,fs:Seq<Face>,m:Seq<i32>,n:int,out:Seq<Face>,ids:Seq<i32>)->bool {
    &&& out.len()==ids.len()<=n
    &&& forall|j:int| 0<=j<ids.len() ==> 0<=(#[trigger] ids[j])<n &&
        out[j]==renamed(fs[ids[j] as int],m) && keep(accept,out[j])
    &&& forall|j:int,k:int| #![trigger ids[j],ids[k]] 0<=j<k<ids.len() ==> ids[j]<ids[k]
    &&& forall|i:int| 0<=i<n && keep(accept,renamed(#[trigger] fs[i],m)) ==> ids.contains(i as i32)
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(result =>
    requires fs.len()<=i32::MAX, ready(accept,fs@,m@),
    ensures survivors(accept,fs@,m@,fs.len() as int,result.0@,result.1@),
))]
pub(crate) fn filter<F: Fn(i32, i32, i32) -> bool>(
    fs: &[Face],
    m: &[i32],
    accept: F,
) -> (Vec<Face>, Vec<i32>) {
    assert!(fs.len() <= i32::MAX as usize);
    let mut faces = Vec::new();
    let mut ids = Vec::with_capacity(fs.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant i<=fs.len()<=i32::MAX, ready(accept,fs@,m@),
            survivors(accept,fs@,m@,i as int,faces@,ids@),
        decreases fs.len()-i
    ))]
    while i < fs.len() {
        let f = fs[i];
        let a = m[f.v0 as usize];
        let b = m[f.v1 as usize];
        let c = m[f.v2 as usize];
        if a != b && a != c && b != c && accept(a, b, c) {
            #[cfg(verus_keep_ghost)]
            proof! {
                assert forall|j:int| 0<=j<=i && keep(accept,renamed(#[trigger] fs@[j],m@))
                    implies ids@.push(i as i32).contains(j as i32) by {
                    crate::vertex_rows::pushed(ids@,i as i32,j as i32);
                }
            }
            faces.push(Face {
                v0: a,
                v1: b,
                v2: c,
                normal: f.normal,
            });
            ids.push(i as i32);
        }
        i += 1;
    }
    (faces, ids)
}
