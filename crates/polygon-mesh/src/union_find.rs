//! Disjoint sets for vertex merging. Sizes strictly increase along every
//! non-root parent edge, including shortcuts created by path compression.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

/// Disjoint sets with path compression and union by size.
#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Debug, Clone)]
pub struct UnionFind {
    parent: Vec<usize>,
    size: Vec<usize>,
}

#[cfg(verus_keep_ghost)]
verus! {
// A label sequence records the representative of every original vertex.
// It is a proof witness only. Roots store the exact population of their
// label. A non-root keeps the size it had when linked into a larger set.
spec fn count(l: Seq<usize>, r: int, n: nat) -> nat
    decreases n,
{
    if n == 0 { 0 } else {
        count(l,r,(n-1) as nat) + if l[n-1] == r { 1nat } else { 0nat }
    }
}

spec fn identity(n: nat) -> Seq<usize> {
    Seq::new(n, |i:int| i as usize)
}

proof fn singles(n:nat, r:int, k:nat)
    requires 0 <= r < n <= usize::MAX, k <= n,
    ensures count(identity(n),r,k) == if r < k { 1nat } else { 0nat },
    decreases k,
{
    if k > 0 { singles(n,r,(k-1) as nat); assert(identity(n)[k-1] == k-1); }
}

spec fn shape(u:UnionFind) -> bool {
    let p = u.parent@;
    let s = u.size@;
    &&& s.len() == p.len() <= usize::MAX
    &&& forall|i:int| #![trigger p[i]] #![trigger s[i]] 0 <= i < p.len() ==> (
        p[i] < p.len() && 1 <= s[i] <= p.len()
        && (p[i] != i ==> s[i] < s[p[i] as int]))
}

#[verifier::opaque]
spec fn at(u:UnionFind,l:Seq<usize>,i:int) -> bool {
    let p = u.parent@;
    let s = u.size@;
    &&& l[i] == l[p[i] as int]
    &&& l[i] < p.len() && p[l[i] as int] == l[i]
    &&& (p[i] == i ==> l[i] == i && s[i] == count(l,i,l.len()))
    &&& (p[i] != i ==> s[i] < s[l[i] as int])
}

spec fn represents(u:UnionFind,l:Seq<usize>) -> bool {
    shape(u) && l.len() == u.parent@.len()
        && forall|i:int| 0 <= i < l.len() ==> #[trigger] at(u,l,i)
}

proof fn along(u:UnionFind,l:Seq<usize>,i:int)
    requires represents(u,l), 0 <= i < l.len(),
    ensures l[i] == l[u.parent@[i] as int], u.parent@[i] == i ==> l[i] == i,
{
    reveal(at);
    assert(at(u,l,i));
}

spec fn valid(u:UnionFind) -> bool {
    shape(u) && exists|l:Seq<usize>| #[trigger] represents(u,l)
}
}

/// `n` singleton sets.
#[cfg_attr(verus_keep_ghost, verus_spec(u =>
        ensures valid(u), u.parent@.len() == n, represents(u,identity(n as nat)),
    ))]
fn singleton(n: usize) -> UnionFind {
    let mut parent = Vec::with_capacity(n);
    #[cfg_attr(verus_keep_ghost, verus_spec(
            invariant parent@.len() <= n,
                forall|i:int| 0 <= i < parent@.len() ==> #[trigger] parent@[i] == i,
            decreases n-parent@.len()
        ))]
    while parent.len() < n {
        parent.push(parent.len());
    }
    let u = UnionFind {
        parent,
        size: vec![1; n],
    };
    #[cfg(verus_keep_ghost)]
    proof! {
        reveal(at);
        assert forall|i:int| 0 <= i < n implies #[trigger] count(identity(n as nat),i,n as nat) == 1 by {
            singles(n as nat,i,n as nat);
        }
        assert(represents(u,identity(n as nat)));
    }
    u
}

/// The representative of `i`'s set.
#[cfg_attr(verus_keep_ghost, verus_spec(r =>
        requires valid(*old(u)), i < old(u).parent@.len(),
        ensures valid(*final(u)), final(u).size@ == old(u).size@,
            final(u).parent@.len() == old(u).parent@.len(),
            r < final(u).parent@.len(), final(u).parent@[r as int] == r,
            forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> represents(*final(u),l) && l[i as int] == r,
    ))]
fn find(u: &mut UnionFind, i: usize) -> usize {
    let mut root = i;
    #[cfg_attr(verus_keep_ghost, verus_spec(
            invariant valid(*u), *u == *old(u), u.size@[root as int] <= u.size@.len(), root < u.parent@.len(), i < u.parent@.len(),
                forall|l:Seq<usize>| #[trigger] represents(*u,l) ==> l[i as int] == l[root as int],
            decreases u.size@.len() - u.size@[root as int]
        ))]
    while u.parent[root] != root {
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|l:Seq<usize>| #[trigger] represents(*u,l) implies l[i as int] == l[u.parent@[root as int] as int] by {
                along(*u,l,root as int);
            }
        }
        root = u.parent[root];
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        assert forall|l:Seq<usize>| #[trigger] represents(*u,l) implies l[i as int] == root by {
            along(*u,l,root as int);
        }
    }
    let mut node = i;
    #[cfg_attr(verus_keep_ghost, verus_spec(
            invariant valid(*old(u)), shape(*u), u.size@ == old(u).size@, u.parent@.len() == old(u).parent@.len(),
                root < u.parent@.len(), u.parent@[root as int] == root, node < u.parent@.len(), u.size@[node as int] <= u.size@.len(), i < u.parent@.len(),
                forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> represents(*u,l) && l[i as int] == root && l[node as int] == root,
            decreases u.size@.len() - u.size@[node as int]
        ))]
    while u.parent[node] != root {
        #[cfg(verus_keep_ghost)]
        proof! {
            let l = choose|l:Seq<usize>| #[trigger] represents(*old(u),l);
            assert(represents(*u,l));
            assert(exists|l:Seq<usize>| #[trigger] represents(*u,l) && l[node as int] == root);
        }
        let next = shortcut(u, node, root);
        node = next;
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        let l = choose|l:Seq<usize>| #[trigger] represents(*old(u),l);
        assert(represents(*u,l));
    }
    root
}

#[cfg_attr(verus_keep_ghost, verus_spec(next =>
    requires shape(*old(u)), node < old(u).parent@.len(), root < old(u).parent@.len(),
        old(u).parent@[root as int] == root, old(u).parent@[node as int] != root,
        exists|l:Seq<usize>| #[trigger] represents(*old(u),l) && l[node as int] == root,
    ensures shape(*final(u)), final(u).size@ == old(u).size@,
        final(u).parent@.len() == old(u).parent@.len(), final(u).parent@[root as int] == root,
        next < final(u).parent@.len(), final(u).size@[next as int] > old(u).size@[node as int],
        forall|l:Seq<usize>| #[trigger] represents(*old(u),l) && l[node as int] == root ==> represents(*final(u),l) && l[next as int] == root,
))]
fn shortcut(u: &mut UnionFind, node: usize, root: usize) -> usize {
    #[cfg(verus_keep_ghost)]
    proof! {
        reveal(at);
        let l = choose|l:Seq<usize>| #[trigger] represents(*old(u),l) && l[node as int] == root;
        assert(at(*old(u),l,node as int));
        assert(node != root);
        assert(u.parent@[node as int] != node);
        assert(u.size@[node as int] < u.size@[root as int]);
    }
    let next = u.parent[node];
    u.parent[node] = root;
    #[cfg(verus_keep_ghost)]
    proof! {
        assert forall|l:Seq<usize>| #[trigger] represents(*old(u),l) && l[node as int] == root
            implies represents(*u,l) && l[next as int] == root by {
            assert(at(*old(u),l,node as int));
            assert(at(*old(u),l,root as int));
            assert forall|j:int| 0 <= j < l.len() implies #[trigger] at(*u,l,j) by {
                assert(at(*old(u),l,j));
            }
        }
    }
    next
}

#[cfg(verus_keep_ghost)]
verus! {
spec fn joined(l:Seq<usize>,lose:usize,win:usize) -> Seq<usize> {
    Seq::new(l.len(),|i:int| if l[i] == lose { win } else { l[i] })
}

// The winning population is the sum of two disjoint populations and
// cannot exceed the original vertex count, so the addition fits usize.
proof fn recount(l:Seq<usize>,lose:usize,win:usize,r:int,k:nat)
    requires lose != win, k <= l.len(),
    ensures count(joined(l,lose,win),r,k) <= k,
        count(joined(l,lose,win),r,k) ==
            (if r == win { count(l,win as int,k) + count(l,lose as int,k) }
             else if r == lose { 0nat } else { count(l,r,k) }),
    decreases k,
{
    if k > 0 {
        recount(l,lose,win,r,(k-1) as nat);
        assert(joined(l,lose,win)[k-1] == if l[k-1] == lose {win} else {l[k-1]});
    }
}

proof fn sum_fits(u:UnionFind,l:Seq<usize>,lose:usize,win:usize)
    requires represents(u,l), lose < l.len(), win < l.len(), lose != win,
        u.parent@[lose as int] == lose, u.parent@[win as int] == win,
    ensures u.size@[lose as int] + u.size@[win as int] <= l.len(),
{
    reveal(at);
    assert(at(u,l,lose as int));
    assert(at(u,l,win as int));
    recount(l,lose,win,win as int,l.len());
}

proof fn link_model(u:UnionFind,v:UnionFind,l:Seq<usize>,lose:usize,win:usize)
    requires represents(u,l), lose < l.len(), win < l.len(), lose != win,
        u.parent@[lose as int] == lose, u.parent@[win as int] == win,
        v.parent@ == u.parent@.update(lose as int,win),
        v.size@ == u.size@.update(win as int,(u.size@[lose as int] + u.size@[win as int]) as usize),
        u.size@[lose as int] + u.size@[win as int] <= usize::MAX,
    ensures represents(v,joined(l,lose,win)),
{
    reveal(at);
    sum_fits(u,l,lose,win);
    assert(at(u,l,lose as int));
    assert(at(u,l,win as int));
    assert(shape(v));
    let next=joined(l,lose,win);
    assert forall|i:int| 0 <= i < l.len() implies #[trigger] at(v,next,i) by {
        assert(at(u,l,i));
        assert(next[i] == if l[i] == lose {win} else {l[i]});
        if v.parent@[i] == i {
            recount(l,lose,win,i,l.len());
        }
    }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires valid(*old(u)), lose < old(u).parent@.len(), win < old(u).parent@.len(), lose != win,
        old(u).parent@[lose as int] == lose, old(u).parent@[win as int] == win,
    ensures valid(*final(u)), final(u).parent@.len() == old(u).parent@.len(),
        forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> represents(*final(u),joined(l,lose,win)),
))]
fn link(u: &mut UnionFind, lose: usize, win: usize) {
    #[cfg(verus_keep_ghost)]
    proof! {
        let l=choose|l:Seq<usize>| #[trigger] represents(*old(u),l);
        sum_fits(*old(u),l,lose,win);
    }
    u.parent[lose] = win;
    let combined = u.size[win] + u.size[lose];
    u.size[win] = combined;
    #[cfg(verus_keep_ghost)]
    proof! {
        assert forall|l:Seq<usize>| #[trigger] represents(*old(u),l) implies represents(*u,joined(l,lose,win)) by {
            link_model(*old(u),*u,l,lose,win);
        }
        let l=choose|l:Seq<usize>| #[trigger] represents(*old(u),l);
        assert(represents(*u,joined(l,lose,win)));
    }
}

#[cfg(verus_keep_ghost)]
verus! {
spec fn merged(u:UnionFind,l:Seq<usize>,a:usize,b:usize) -> Seq<usize> {
    let x = l[a as int];
    let y = l[b as int];
    if x == y { l }
    else if u.size@[x as int] < u.size@[y as int] { joined(l,x,y) }
    else { joined(l,y,x) }
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires valid(*old(u)), a < old(u).parent@.len(), b < old(u).parent@.len(),
    ensures valid(*final(u)), final(u).parent@.len() == old(u).parent@.len(),
        forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> represents(*final(u),merged(*old(u),l,a,b)),
))]
fn union(u: &mut UnionFind, a: usize, b: usize) {
    let x = find(u, a);
    let y = find(u, b);
    if x == y {
        return;
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        let l=choose|l:Seq<usize>| #[trigger] represents(*old(u),l);
        assert(represents(*u,l));
        assert(l[a as int] == x);
        reveal(at);
        assert(at(*u,l,a as int));
    }
    if u.size[x] < u.size[y] {
        link(u, x, y);
    } else {
        link(u, y, x);
    }
}

impl UnionFind {
    /// `n` singleton sets.
    pub fn new(n: usize) -> Self {
        singleton(n)
    }

    /// The representative of `i`'s set.
    pub fn find(&mut self, i: usize) -> usize {
        find(self, i)
    }

    /// Merges the sets of `a` and `b`. The larger root wins, `a`'s on a tie.
    pub fn union(&mut self, a: usize, b: usize) {
        union(self, a, b);
    }
}

// Number roots in original vertex order, then replace the non-root
// entries by their representative's number. The result is a direct map
// from each original vertex to the averaged vertex that replaces it.
#[cfg(verus_keep_ghost)]
verus! {
spec fn numbered(l:Seq<usize>,ids:Seq<i32>,n:int)->bool {
    &&& 0<=n<=ids.len()<=l.len()
    &&& forall|i:int| 0<=i<ids.len() && l[i]==i ==> 0<=(#[trigger] ids[i])<n
    &&& forall|i:int,j:int| #![trigger ids[i],ids[j]]
        0<=i<j<ids.len() && l[i]==i && l[j]==j ==> ids[i]<ids[j]
    &&& forall|k:int| 0<=k<n ==> #[trigger] root_id(l,ids,k)
}
spec fn root_id(l:Seq<usize>,ids:Seq<i32>,k:int)->bool {
    exists|i:int| 0<=i<ids.len() && l[i]==i && #[trigger] ids[i]==k
}
spec fn mapped(l:Seq<usize>,m:Seq<i32>,n:int,j:int)->bool {
    forall|k:int| 0<=k<j ==> 0<=(#[trigger] m[k])<n && l[k]<m.len() && l[l[k] as int]==l[k] && m[k]==m[l[k] as int]
}

proof fn assign(l:Seq<usize>,m:Seq<i32>,n:int,j:int,r:int)
    requires numbered(l,m,n), mapped(l,m,n,j), 0<=j<m.len(), 0<=r<m.len(), l[j]==r, l[r]==r,
    ensures numbered(l,m.update(j,m[r]),n), mapped(l,m.update(j,m[r]),n,j+1)
{
    let t=m.update(j,m[r]);
    assert forall|i:int| 0<=i<m.len() && l[i]==i implies #[trigger] t[i]==m[i] by {}
    assert forall|k:int| 0<=k<n implies #[trigger] root_id(l,t,k) by {
        assert(root_id(l,m,k));
        let i=choose|i:int| 0<=i<m.len() && l[i]==i && #[trigger] m[i]==k;
        assert(t[i]==k);
    }
    assert forall|k:int| 0<=k<=j implies 0<=(#[trigger] t[k])<n && l[k]<m.len() && l[l[k] as int]==l[k] && t[k]==t[l[k] as int] by {
        if k<j { assert(m[k]==m[l[k] as int]); }
    }
}

}

#[cfg_attr(verus_keep_ghost,verus_spec(result =>
    requires valid(*old(u)), old(u).parent@.len()<=i32::MAX,
    ensures result.0@.len()==old(u).parent@.len(),
        forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> (
            numbered(l,result.0@,result.1 as int) &&
            forall|i:int| 0<=i<l.len() ==> 0<=(#[trigger] result.0@[i])<result.1
                && result.0@[i]==result.0@[l[i] as int]),
))]
fn number(u: &mut UnionFind) -> (Vec<i32>, usize) {
    let len = u.parent.len();
    assert!(len <= i32::MAX as usize);
    let mut ids = Vec::with_capacity(len);
    let mut n = 0usize;
    let mut i = 0usize;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant *u==*old(u),valid(*u), u.parent@.len()==len<=i32::MAX, ids@.len()==i<=len, n<=i,
            forall|l:Seq<usize>| #[trigger] represents(*u,l) ==> numbered(l,ids@,n as int),
        decreases len-i
    ))]
    while i < len {
        let root = u.parent[i] == i;
        let id = if root { n as i32 } else { -1 };
        #[cfg(verus_keep_ghost)]
        proof! {
            let t=ids@.push(id);
            assert forall|l:Seq<usize>| #[trigger] represents(*u,l) implies
                numbered(l,t,n+(if root {1int} else {0int})) by {
                reveal(at);
                assert(at(*u,l,i as int));
                assert(at(*u,l,l[i as int] as int));
                assert(root==(l[i as int]==i));
                assert forall|k:int| 0<=k<n implies #[trigger] root_id(l,t,k) by {
                    assert(root_id(l,ids@,k));
                    let j=choose|j:int| 0<=j<ids.len() && l[j]==j && #[trigger] ids@[j]==k;
                    assert(t[j]==k);
                }
                if root {assert(t[i as int]==n);}
            }
        }
        ids.push(id);
        if root {
            n += 1;
        }
        i += 1;
    }
    let mut j = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant valid(*u), u.parent@.len()==len<=i32::MAX, ids@.len()==len, j<=len,
            forall|l:Seq<usize>| #[trigger] represents(*old(u),l) ==> represents(*u,l) && numbered(l,ids@,n as int)
                && mapped(l,ids@,n as int,j as int),
        decreases len-j
    ))]
    while j < len {
        let root = find(u, j);
        let id = ids[root];
        #[cfg(verus_keep_ghost)]
        proof! {
            let t=ids@.update(j as int,id);
            assert forall|l:Seq<usize>| #[trigger] represents(*old(u),l) implies numbered(l,t,n as int)
                && mapped(l,t,n as int,j+1) by {
                assert(represents(*u,l));
                assert(l[j as int]==root);
                along(*u,l,root as int);
                assert(l[root as int]==root);
                assign(l,ids@,n as int,j as int,root as int);
            }
        }
        ids[j] = id;
        j += 1;
    }
    (ids, n)
}

#[cfg(verus_keep_ghost)]
verus! {
// Numbering introduces no additional welds and never splits a group.
// Every output ID is occupied, so each average has a nonzero divisor.
fn check_numbering(u:&mut UnionFind,a:usize,b:usize)
    requires valid(*old(u)), old(u).parent@.len()<=i32::MAX,
        a<old(u).parent@.len(), b<old(u).parent@.len(),
{
    let ghost l=choose|l:Seq<usize>| #[trigger] represents(*u,l);
    let (ids,n)=number(u);
    let ghost x=l[a as int] as int;
    let ghost y=l[b as int] as int;
    reveal(at);
    assert(at(*old(u),l,a as int));
    assert(at(*old(u),l,b as int));
    assert(at(*old(u),l,x));
    assert(at(*old(u),l,y));
    assert(l[x]==x && l[y]==y);
    assert((ids@[a as int]==ids@[b as int])==(x==y));
    assert forall|k:int| 0<=k<n implies #[trigger] ids@.contains(k as i32) by {
        assert(root_id(l,ids@,k));
        let i=choose|i:int| 0<=i<ids.len() && l[i]==i && #[trigger] ids@[i]==k;
    }
}
}

impl UnionFind {
    pub(crate) fn into_vertex_ids(mut self) -> (Vec<i32>, usize) {
        number(&mut self)
    }
}
