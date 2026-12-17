//! Ordered vertex incidence. Repeated corners contribute repeated face IDs.
use crate::adjacency::Face;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

/// The faces that use one vertex.
#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct VertexFaceList {
    pub(crate) faces: Vec<i32>,
}

impl VertexFaceList {
    /// The indices of all the faces that share this vertex.
    pub fn faces(&self) -> &[i32] {
        &self.faces
    }
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn add(row:Seq<i32>,v:int,corner:i32,i:i32)->Seq<i32>{
    if v==corner { row.push(i) } else { row }
}

pub(crate) open spec fn row(fs:Seq<Face>,v:int,n:int)->Seq<i32>
    decreases n
{
    if n<=0 {Seq::empty()} else {
        let f=fs[n-1];
        let i=(n-1) as i32;
        add(add(add(row(fs,v,n-1),v,f.v0,i),v,f.v1,i),v,f.v2,i)
    }
}

pub(crate) open spec fn valid(fs:Seq<Face>,n:int)->bool{
    forall|i:int| 0<=i<fs.len()==> {
        let f=#[trigger] fs[i];
        0<=f.v0<n && 0<=f.v1<n && 0<=f.v2<n
    }
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires 0<=v<old(rows).len(),
    ensures final(rows).len()==old(rows).len(),
        forall|j:int| 0<=j<old(rows).len() ==> (#[trigger] final(rows)@[j]).faces@
            == add(old(rows)@[j].faces@,j,v,i),
))]
fn append(rows: &mut [VertexFaceList], v: i32, i: i32) {
    rows[v as usize].faces.push(i);
}

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires fs.len()<=i32::MAX, valid(fs@,n as int),
    ensures r.len()==n, forall|j:int| 0<=j<n ==> (#[trigger] r@[j]).faces@==row(fs@,j,fs.len() as int),
))]
pub(crate) fn build(fs: &[Face], n: usize) -> Vec<VertexFaceList> {
    assert!(fs.len() <= i32::MAX as usize);
    let mut rows = Vec::with_capacity(n);
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant rows.len()<=n,
            forall|j:int| 0<=j<rows.len() ==> (#[trigger] rows@[j]).faces@==Seq::<i32>::empty(),
        decreases n-rows.len()
    ))]
    while rows.len() < n {
        rows.push(VertexFaceList { faces: Vec::new() });
    }
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant rows.len()==n, valid(fs@,n as int), i<=fs.len()<=i32::MAX,
            forall|j:int| 0<=j<n ==> (#[trigger] rows@[j]).faces@==row(fs@,j,i as int),
        decreases fs.len()-i
    ))]
    while i < fs.len() {
        let f = &fs[i];
        append(&mut rows, f.v0, i as i32);
        append(&mut rows, f.v1, i as i32);
        append(&mut rows, f.v2, i as i32);
        i += 1;
    }
    rows
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn incident(f:Face,v:int)->bool {
    f.v0==v || f.v1==v || f.v2==v
}

pub(crate) proof fn pushed(a:Seq<i32>,k:i32,i:i32)
    ensures a.push(k).contains(i)==(a.contains(i)||k==i)
{
    let b=a.push(k);
    if b.contains(i) {
        let j=choose|j:int| 0<=j<b.len() && b[j]==i;
        if j<a.len() {assert(a[j]==i);}
    }
    if a.contains(i) {
        let j=choose|j:int| 0<=j<a.len() && a[j]==i;
        assert(b[j]==i);
    }
    assert(b[a.len() as int]==k);
}

// A lookup gives both directions of incidence, including an empty row.
pub(crate) proof fn membership(fs:Seq<Face>,v:int,n:int,i:i32)
    requires 0<=n<=fs.len(), n<=i32::MAX,
    ensures row(fs,v,n).contains(i) == (0<=i<n && incident(fs[i as int],v)),
    decreases n
{
    if n>0 {
        membership(fs,v,n-1,i);
        let f=fs[n-1];
        let k=(n-1) as i32;
        let a=row(fs,v,n-1);
        let b=add(a,v,f.v0,k);
        let c=add(b,v,f.v1,k);
        pushed(a,k,i); pushed(b,k,i); pushed(c,k,i);
        assert(b.contains(i)==(a.contains(i)||(v==f.v0 && i==k)));
        assert(c.contains(i)==(b.contains(i)||(v==f.v1 && i==k)));
        assert(row(fs,v,n).contains(i)==(c.contains(i)||(v==f.v2 && i==k)));
    }
}
}
