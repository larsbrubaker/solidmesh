//! Both builders establish graph_of. Show that this determines every
//! array, including the terminal offset and duplicate face occurrences.
use crate::adjacency::*;
use crate::merge_pass::le;
use vstd::{prelude::*,seq_lib::*};

verus! {
spec fn layout(g:MeshEdgeGraph,s:Seq<Slot>)->bool {
    &&& rows(g,s,s.len() as int)
    &&& g.face_starts@.len()==g.edge_vertex0@.len()+1
    &&& g.face_starts@[g.edge_vertex0@.len() as int]==s.len()
}

proof fn same_start(g:MeshEdgeGraph,h:MeshEdgeGraph,s:Seq<Slot>,i:int)
    requires layout(g,s),layout(h,s),0<=i<=g.edge_vertex0@.len(), i<=h.edge_vertex0@.len(),
    ensures g.face_starts@[i]==h.face_starts@[i],
    decreases i,
{
    if i>0 {
        same_start(g,h,s,i-1);
        let n=s.len() as int;
        let a=g.face_starts@[i-1] as int;
        let b=g.face_starts@[i] as int;
        let c=h.face_starts@[i] as int;
        assert(row(g,s,n,i-1) && row(h,s,n,i-1));
        if b<c {
            assert(row(g,s,n,i));
            assert(s[b-1].0==s[a].0 && s[b].0==s[a].0);
        }
        if c<b {
            assert(row(h,s,n,i));
            assert(s[c-1].0==s[a].0 && s[c].0==s[a].0);
        }
    }
}

proof fn same_layout(g:MeshEdgeGraph,h:MeshEdgeGraph,s:Seq<Slot>)
    requires layout(g,s),layout(h,s),
    ensures g.face_starts@==h.face_starts@,g.edge_vertex0@==h.edge_vertex0@,
        g.edge_vertex1@==h.edge_vertex1@,g.face_indices@==h.face_indices@,
{
    let a=g.edge_vertex0@.len() as int;
    let b=h.edge_vertex0@.len() as int;
    if a<b {same_start(g,h,s,a);assert(row(h,s,s.len() as int,a));}
    if b<a {same_start(g,h,s,b);assert(row(g,s,s.len() as int,b));}
    assert(a==b);
    assert forall|i:int| 0<=i<=a implies #[trigger] g.face_starts@[i]==h.face_starts@[i] by {
        same_start(g,h,s,i);
    }
    assert(g.face_starts@ =~= h.face_starts@);
    assert forall|i:int| 0<=i<a implies #[trigger] g.edge_vertex0@[i]==h.edge_vertex0@[i] by {
        assert(row(g,s,s.len() as int,i) && row(h,s,s.len() as int,i));
    }
    assert forall|i:int| 0<=i<a implies #[trigger] g.edge_vertex1@[i]==h.edge_vertex1@[i] by {
        assert(row(g,s,s.len() as int,i) && row(h,s,s.len() as int,i));
    }
    assert(g.edge_vertex0@ =~= h.edge_vertex0@);
    assert(g.edge_vertex1@ =~= h.edge_vertex1@);
    assert(g.face_indices@ =~= h.face_indices@);
}

pub(crate) proof fn unique(g:MeshEdgeGraph,h:MeshEdgeGraph,f:Seq<Face>)
    requires graph_of(g,f), graph_of(h,f),
    ensures g.face_starts@==h.face_starts@,g.edge_vertex0@==h.edge_vertex0@,
        g.edge_vertex1@==h.edge_vertex1@,g.face_indices@==h.face_indices@,
{
    let s=choose|s:Seq<Slot>| #[trigger] sorted(s) && s.len()==3*f.len()
        && s.to_multiset()==uses(f).to_multiset() && rows(g,s,s.len() as int);
    let t=choose|t:Seq<Slot>| #[trigger] sorted(t) && t.len()==3*f.len()
        && t.to_multiset()==uses(f).to_multiset() && rows(h,t,t.len() as int);
    assert(vstd::relations::total_ordering(|a:Slot,b:Slot| le(a,b)));
    assert(vstd::relations::sorted_by(s,|a:Slot,b:Slot| le(a,b)));
    assert(vstd::relations::sorted_by(t,|a:Slot,b:Slot| le(a,b)));
    lemma_sorted_unique(s,t,|a:Slot,b:Slot| le(a,b));
    same_layout(g,h,s);
}
}
