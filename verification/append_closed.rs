//! Joining separate index spaces cannot introduce an unpaired edge or
//! duplicate a directed edge, even on coincident shells.
use crate::adjacency::Face;
use crate::append::{joined,local};
use crate::winding::{closed,edge,seen,simple,paired};
use vstd::prelude::*;

verus! {
proof fn locate(a:Seq<Face>, b:Seq<Face>, o:Seq<Face>, base:int, n:int, i:int)
    requires local(a,base), joined(a,b,o,base,n), 0 <= i < 3*o.len(),
    ensures ({
        let k = i - 3*a.len();
        if k < 0 {
            edge(o,i) == edge(a,i) && edge(o,i).0 < base
        } else {
            base <= edge(o,i).0 && edge(o,i).0 == base + edge(b,k).0 &&
                edge(o,i).1 == base + edge(b,k).1
        }
    }),
{
    if i < 3*a.len() {
        assert(o[i/3] == a[i/3]);
    } else {
        let k = i - 3*a.len();
        assert(i/3 == a.len()+k/3);
        assert(i%3 == k%3);
        assert(crate::append::shifted(o[a.len()+k/3],b[k/3],base));
    }
}

proof fn opposite(f:Seq<Face>, i:int) -> (j:int)
    requires closed(f), 0 <= i < 3*f.len(),
    ensures 0 <= j < 3*f.len(), edge(f,j) == (edge(f,i).1,edge(f,i).0),
{
    let e = (edge(f,i).1,edge(f,i).0);
    assert(seen(f,3*f.len() as int,e));
    choose|j:int| 0 <= j < 3*f.len() && #[trigger] edge(f,j) == e
}

proof fn preserve(a:Seq<Face>, b:Seq<Face>, o:Seq<Face>, base:int, n:int)
    requires local(a,base), joined(a,b,o,base,n),
        a.len()==0 || closed(a), b.len()==0 || closed(b),
    ensures closed(o) == (a.len()+b.len()>0),
{
    let m = 3*o.len() as int;
    let p = 3*a.len() as int;
    assert forall|i:int| 0 <= i < m implies (#[trigger] edge(o,i)).0 != edge(o,i).1 by {
        locate(a,b,o,base,n,i);
        if i < p { assert(edge(a,i).0 != edge(a,i).1); }
        else { assert(edge(b,i-p).0 != edge(b,i-p).1); }
    }
    assert forall|i:int,j:int| #![trigger edge(o,i),edge(o,j)]
        0 <= i < j < m implies edge(o,i) != edge(o,j) by {
        locate(a,b,o,base,n,i);
        locate(a,b,o,base,n,j);
        if j < p { assert(edge(a,i) != edge(a,j)); }
        if i >= p { assert(edge(b,i-p) != edge(b,j-p)); }
    }
    assert(simple(o,m));
    assert forall|i:int| 0 <= i < m implies seen(o,m,((#[trigger] edge(o,i)).1,edge(o,i).0)) by {
        locate(a,b,o,base,n,i);
        let j = if i < p { opposite(a,i) } else { p + opposite(b,i-p) };
        locate(a,b,o,base,n,j);
        assert(edge(o,j) == (edge(o,i).1,edge(o,i).0));
    }
    assert(paired(o,m));
}
}
