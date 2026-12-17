//! MatterCAD Ungroup groups triangles by shared vertex ID. The stack
//! controls depth-first expansion, while output follows discovery order.
use crate::adjacency::Face;
use crate::vertex_rows::VertexFaceList;
use std::collections::HashSet;
#[cfg(verus_keep_ghost)]
use vstd::{prelude::*, std_specs::hash::hash_set_inv};

#[cfg(verus_keep_ghost)]
verus! {
use crate::vertex_rows::{incident,valid,row,membership};

pub(crate) open spec fn index(fs:Seq<Face>,rows:Seq<VertexFaceList>)->bool {
    &&& fs.len()<=i32::MAX
    &&& valid(fs,rows.len() as int)
    &&& forall|v:int| 0<=v<rows.len() ==> (#[trigger] rows[v]).faces@==row(fs,v,fs.len() as int)
}

pub(crate) open spec fn corner(f:Face,c:int)->int {
    if c==0 {f.v0 as int} else if c==1 {f.v1 as int} else {f.v2 as int}
}

pub(crate) open spec fn covered(fs:Seq<Face>,s:Set<i32>,v:int)->bool {
    forall|b:i32| 0<=b<fs.len() && #[trigger] incident(fs[b as int],v) ==> s.contains(b)
}

pub(crate) open spec fn complete(fs:Seq<Face>,s:Set<i32>,a:i32)->bool {
    forall|c:int| 0<=c<3 ==> covered(fs,s,#[trigger] corner(fs[a as int],c))
}

pub(crate) open spec fn closed(fs:Seq<Face>,s:Set<i32>)->bool {
    forall|a:i32| #[trigger] s.contains(a) ==> 0<=a<fs.len() && complete(fs,s,a)
}

// The component of a is the smallest set containing a and closed under
// following any of its three corners to any other incident face.
pub(crate) open spec fn reaches(fs:Seq<Face>,a:i32,b:i32)->bool {
    forall|s:Set<i32>| #[trigger] closed(fs,s) && s.contains(a) ==> s.contains(b)
}

pub(crate) open spec fn record(prior:Set<i32>,s:Set<i32>,out:Seq<i32>)->bool {
    &&& forall|x:i32| #[trigger] s.contains(x) == (prior.contains(x)||out.contains(x))
    &&& forall|i:int| 0<=i<out.len() ==> !prior.contains(#[trigger] out[i])
    &&& out.no_duplicates()
}

pub(crate) open spec fn work(fs:Seq<Face>,seed:i32,prior:Set<i32>,s:Set<i32>,todo:Seq<i32>,out:Seq<i32>)->bool {
    &&& record(prior,s,out)
    &&& s.contains(seed)
    &&& forall|a:i32| #[trigger] s.contains(a) ==> 0<=a<fs.len() && (prior.contains(a)||reaches(fs,seed,a))
    &&& forall|i:int| 0<=i<todo.len() ==> out.contains(#[trigger] todo[i])
}

// All discovered faces except the one being scanned and the pending
// stack have had all three rows exhausted. -1 means no current face.
pub(crate) open spec fn processed(fs:Seq<Face>,s:Set<i32>,todo:Seq<i32>,focus:i32)->bool {
    forall|a:i32| #[trigger] s.contains(a) && a!=focus && !todo.contains(a) ==> complete(fs,s,a)
}

proof fn extend(fs:Seq<Face>,seed:i32,prior:Set<i32>,s:Set<i32>,todo:Seq<i32>,out:Seq<i32>,a:i32,c:int,b:i32)
    requires work(fs,seed,prior,s,todo,out), processed(fs,s,todo,a),
        out.contains(a), 0<=a<fs.len(), 0<=c<3, 0<=b<fs.len(), !s.contains(b),
        incident(fs[b as int],corner(fs[a as int],c)),
    ensures work(fs,seed,prior,s.insert(b),todo.push(b),out.push(b)),
        processed(fs,s.insert(b),todo.push(b),a),
{
    let k=choose|i:int| 0<=i<out.len() && out[i]==a;
    assert(!prior.contains(a));
    assert(s.contains(a));
    assert(reaches(fs,seed,a));
    assert forall|d:Set<i32>| #[trigger] closed(fs,d) && d.contains(seed) implies d.contains(b) by {
        assert(d.contains(a));
        assert(complete(fs,d,a));
        assert(covered(fs,d,corner(fs[a as int],c)));
    }
    assert(!out.contains(b));
    assert forall|i:int| 0<=i<todo.push(b).len() implies out.push(b).contains(#[trigger] todo.push(b)[i]) by {
        crate::vertex_rows::pushed(out,b,todo.push(b)[i]);
    }
    assert(out.push(b).no_duplicates());
    assert forall|x:i32| #[trigger] s.insert(b).contains(x) == (prior.contains(x)||out.push(b).contains(x)) by {
        crate::vertex_rows::pushed(out,b,x);
    }
    assert forall|x:i32| #[trigger] s.insert(b).contains(x) && x!=a && !todo.push(b).contains(x)
        implies complete(fs,s.insert(b),x) by {
        crate::vertex_rows::pushed(todo,b,x);
        assert(complete(fs,s,x));
    }
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires index(fs@,rows@), hash_set_inv(old(seen)), closed(fs@,old(seen)@),
        0<=seed<fs.len(), !old(seen)@.contains(seed),
        old(todo).len()==0, old(out).len()==0,
    ensures hash_set_inv(final(seen)), closed(fs@,final(seen)@),
        record(old(seen)@,final(seen)@,final(out)@), final(todo).len()==0,
        forall|b:i32| #[trigger] final(out)@.contains(b) == reaches(fs@,seed,b),
))]
pub(crate) fn walk(
    fs: &[Face],
    rows: &[VertexFaceList],
    seed: i32,
    seen: &mut HashSet<i32>,
    todo: &mut Vec<i32>,
    out: &mut Vec<i32>,
) {
    // The caller starts at the first unseen face. This is also the
    // first unseen ID in the first corner row (rows are in face order).
    seen.insert(seed);
    todo.push(seed);
    out.push(seed);
    #[cfg(verus_keep_ghost)]
    proof! {
        assert(todo@[0]==seed);
        assert(todo@.contains(seed));
        assert(out@[0]==seed);
        assert(out@.contains(seed));
        assert(record(old(seen)@,seen@,out@));
        assert forall|x:i32| #[trigger] seen@.contains(x) && x != -1 && !todo@.contains(x)
            implies complete(fs@,seen@,x) by {
            assert(complete(fs@,old(seen)@,x));
        }
    }
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant index(fs@,rows@), hash_set_inv(seen), closed(fs@,old(seen)@),
            0<=seed<fs.len(), !old(seen)@.contains(seed),
            work(fs@,seed,old(seen)@,seen@,todo@,out@),
            processed(fs@,seen@,todo@,-1i32),
            out.len()<=usize::MAX,
        decreases usize::MAX-out.len(),todo.len()
    ))]
    while !todo.is_empty() {
        // Each new ID grows output and stack together. If no IDs are
        // discovered, this pop strictly decreases the pending work.
        let a = todo[todo.len() - 1];
        #[cfg(verus_keep_ghost)]
        proof! {
            let t=todo@.drop_last();
            assert(t.push(a)==todo@);
            assert forall|x:i32| #[trigger] seen@.contains(x) && x!=a && !t.contains(x)
                implies complete(fs@,seen@,x) by {
                crate::vertex_rows::pushed(t,a,x);
            }
            assert(out@.contains(a));
            assert(seen@.contains(a));
        }
        todo.pop();
        let f = fs[a as usize];
        #[cfg(verus_keep_ghost)]
        let base = out.len();
        #[cfg(verus_keep_ghost)]
        let pending = todo.len();
        let mut c = 0usize;
        #[cfg_attr(verus_keep_ghost,verus_spec(
            invariant index(fs@,rows@), hash_set_inv(seen),
                work(fs@,seed,old(seen)@,seen@,todo@,out@),
                processed(fs@,seen@,todo@,a), out@.contains(a), 0<=a<fs.len(), f==fs@[a as int],
                c<=3, forall|d:int| 0<=d<c ==> covered(fs@,seen@,#[trigger] corner(f,d)),
                out.len()>=base, out.len()-base==todo.len()-pending,
            decreases 3-c
        ))]
        while c < 3 {
            let v = match c {
                0 => f.v0,
                1 => f.v1,
                _ => f.v2,
            };
            let ids = &rows[v as usize].faces;
            let mut i = 0;
            #[cfg_attr(verus_keep_ghost,verus_spec(
                invariant index(fs@,rows@), hash_set_inv(seen),
                    work(fs@,seed,old(seen)@,seen@,todo@,out@),
                    processed(fs@,seen@,todo@,a), out@.contains(a), 0<=a<fs.len(), f==fs@[a as int],
                    out.len()>=base, out.len()-base==todo.len()-pending,
                    c<3, v==corner(f,c as int),
                    forall|d:int| 0<=d<c ==> covered(fs@,seen@,#[trigger] corner(f,d)),
                    ids@==row(fs@,v as int,fs.len() as int), i<=ids.len(),
                    forall|j:int| 0<=j<i ==> seen@.contains(#[trigger] ids@[j]),
                decreases ids.len()-i
            ))]
            while i < ids.len() {
                let b = ids[i];
                #[cfg(verus_keep_ghost)]
                proof! {
                    membership(fs@,v as int,fs.len() as int,b);
                    assert(ids@.contains(b));
                    if !seen@.contains(b) {
                        crate::vertex_rows::pushed(out@,b,a);
                        extend(fs@,seed,old(seen)@,seen@,todo@,out@,a,c as int,b);
                    }
                }
                if seen.insert(b) {
                    todo.push(b);
                    out.push(b);
                }
                i += 1;
            }
            #[cfg(verus_keep_ghost)]
            proof! {
                assert forall|b:i32| 0<=b<fs.len() && #[trigger] incident(fs@[b as int],v as int)
                    implies seen@.contains(b) by {
                    membership(fs@,v as int,fs.len() as int,b);
                    let k=choose|k:int| 0<=k<ids.len() && ids@[k]==b;
                }
            }
            c += 1;
        }
    }

    #[cfg(verus_keep_ghost)]
    proof! {
        assert(closed(fs@,seen@));
        // Both sets are closed. Incidence is symmetric, so removing
        // already completed components leaves another closed set.
        let rest=seen@.difference(old(seen)@);
        assert forall|x:i32| #[trigger] rest.contains(x) implies 0<=x<fs.len() && complete(fs@,rest,x) by {
            assert forall|c:int| 0<=c<3 implies covered(fs@,rest,#[trigger] corner(fs@[x as int],c)) by {
                let v=corner(fs@[x as int],c);
                assert(complete(fs@,seen@,x));
                assert(covered(fs@,seen@,v));
                assert(incident(fs@[x as int],v));
                assert forall|b:i32| 0<=b<fs.len() && #[trigger] incident(fs@[b as int],v) implies rest.contains(b) by {
                    if old(seen)@.contains(b) {
                        assert(complete(fs@,old(seen)@,b));
                        let k=if fs@[b as int].v0==v {0int} else if fs@[b as int].v1==v {1int} else {2int};
                        assert(corner(fs@[b as int],k)==v);
                        assert(covered(fs@,old(seen)@,v));
                    }
                }
            }
        }
        assert(closed(fs@,rest));
        assert forall|b:i32| #[trigger] out@.contains(b) == reaches(fs@,seed,b) by {
            if out@.contains(b) {
                let i=choose|i:int| 0<=i<out.len() && out@[i]==b;
                assert(!old(seen)@.contains(b));
                assert(seen@.contains(b));
            } else if reaches(fs@,seed,b) {
                assert(rest.contains(b));
                assert(seen@.contains(b));
            }
        }
    }
}
