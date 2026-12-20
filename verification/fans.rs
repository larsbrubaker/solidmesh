//! A vertex fan admits no cut: any coloring constant along every link
//! is constant on all neighbors. This formulation survives reordering,
//! relabeling and reversal without choosing a preferred starting neighbor.
use crate::strict::*;
use crate::coverage::*;
use vstd::{prelude::*,set_lib::*};

verus! {
pub(crate) open spec fn uncut(s:Seq<Link>,v:i32,p:spec_fn(i32)->bool)->bool {
    forall|i:int| 0<=i<s.len() && (#[trigger] s[i]).0==v ==>
        p(s[i].1)==p(s[i].2)
}

pub(crate) open spec fn connected(s:Seq<Link>,v:i32)->bool {
    forall|p:spec_fn(i32)->bool| #[trigger] uncut(s,v,p) ==>
        forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len()
          && s[i].0==v && s[j].0==v ==> p(s[i].1)==p(s[j].1)
}

proof fn same_color(s:Seq<Link>,a:int,b:int,p:spec_fn(i32)->bool,k:nat)
    requires group(s,a,b),unique(s,a,b),cycle(s,a,b),k<b-a,uncut(s,s[a].0,p),
    ensures p(s[at(s,a,b,k)].1)==p(s[a].1),
    decreases k,
{
    if k>0 {
        let h=(k-1) as nat;
        same_color(s,a,b,p,h);
        in_range(s,a,b,h);
        successor(s,a,b,h);
        assert(s[at(s,a,b,h)].0==s[a].0);
    }
}

proof fn color_at(s:Seq<Link>,a:int,b:int,p:spec_fn(i32)->bool,i:int)
    requires group(s,a,b),unique(s,a,b),cycle(s,a,b),a<=i<b,uncut(s,s[a].0,p),
    ensures p(s[i].1)==p(s[a].1),
{
    covers_group(s,a,b);
    lemma_int_range(0,b-a);
    lemma_int_range(a,b);
    let steps=set_int_range(0,b-a);
    let f=|k:int|at(s,a,b,k as nat);
    assert(steps.map(f).contains(i));
    let k=choose|k:int|steps.contains(k) && f(k)==i;
    same_color(s,a,b,p,k as nat);
}

proof fn expand(s:Seq<Link>,a:int,b:int)->(r:(int,int))
    requires ordered(s),0<=a<b<=s.len(),s[a].0==s[b-1].0,
    ensures group(s,r.0,r.1),r.0<=a<b<=r.1,
    decreases a+s.len()-b,
{
    if a>0 && s[a-1].0==s[a].0 {return expand(s,a-1,b);}
    if b<s.len() && s[b].0==s[a].0 {return expand(s,a,b+1);}
    assert forall|j:int|0<=j<s.len() implies ((#[trigger] s[j]).0==s[a].0 <==> a<=j<b) by {
        if j<a {assert(s[j].0<=s[a-1].0);}
        if j>=b {assert(s[j].0>=s[b].0);}
        if a<=j<b {assert(s[a].0<=s[j].0<=s[b-1].0);}
    }
    (a,b)
}

pub(crate) open spec fn balanced(s:Seq<Link>,i:int)->bool {
    &&& exists|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[i].0 && s[j].1==s[i].2
    &&& exists|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[i].0 && s[j].2==s[i].1
}

pub(crate) open spec fn fans(s:Seq<Link>)->bool {
    &&& forall|i:int|0<=i<s.len() ==> #[trigger] balanced(s,i)
    &&& forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len() &&
        s[i].0==s[j].0 && (s[i].1==s[j].1 || s[i].2==s[j].2) ==> i==j
    &&& forall|v:i32| #[trigger] connected(s,v)
}

pub(crate) proof fn from_checked(s:Seq<Link>)
    requires ordered(s),checked(s,s.len() as int),
    ensures fans(s),
{
    assert forall|i:int|0<=i<s.len() implies #[trigger] balanced(s,i) by {
        let (a,b)=expand(s,i,i+1);
        opposite(s,a,b,i);
        covers_group(s,a,b);
        lemma_int_range(0,b-a);
        lemma_int_range(a,b);
        let steps=set_int_range(0,b-a);
        let f=|k:int|at(s,a,b,k as nat);
        assert(steps.map(f).contains(i));
        let k=choose|k:int|steps.contains(k) && f(k)==i;
        successor(s,a,b,k as nat);
        in_range(s,a,b,(k+1) as nat);
        assert(s[f(k+1)].0==s[i].0);
    }
    assert forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len() &&
        s[i].0==s[j].0 && (s[i].1==s[j].1 || s[i].2==s[j].2) implies i==j by {
        let (a,b)=expand(s,i,i+1);
        assert(balanced(s,i));
        let k=choose|k:int|0<=k<s.len() && (#[trigger] s[k]).0==s[i].0 && s[k].1==s[i].2;
        opposite(s,a,b,k);
    }
    assert forall|v:i32| #[trigger] connected(s,v) by {
        assert forall|p:spec_fn(i32)->bool| #[trigger] uncut(s,v,p) implies
            forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len()
            && s[i].0==v && s[j].0==v ==> p(s[i].1)==p(s[j].1) by {
            assert forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len()
                && s[i].0==v && s[j].0==v implies p(s[i].1)==p(s[j].1) by {
                let (a,b)=expand(s,i,i+1);
                color_at(s,a,b,p,i);
                color_at(s,a,b,p,j);
            }
        }
    }
}

// Every walk stays in the group. Equal destinations force equal
// predecessors, so the first repeated row must be the start.
proof fn walk(s:Seq<Link>,a:int,b:int,k:nat)
    requires group(s,a,b),fans(s),
    ensures a<=at(s,a,b,k)<b,a<=at(s,a,b,k+1)<b,
        s[at(s,a,b,k)].2==s[at(s,a,b,k+1)].1,
    decreases k,
{
    if k>0 {walk(s,a,b,(k-1) as nat);}
    let i=at(s,a,b,k);
    assert(balanced(s,i));
    let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[i].0 && s[j].1==s[i].2;
    assert(found(s,a,b,s[i].2,j));
    assert(found(s,a,b,s[i].2,lookup(s,a,b,s[i].2)));
}

proof fn rewind(s:Seq<Link>,a:int,b:int,i:nat,j:nat)
    requires group(s,a,b),fans(s),i<j,at(s,a,b,i)==at(s,a,b,j),
    ensures at(s,a,b,(j-i) as nat)==a,
    decreases i,
{
    if i>0 {
        walk(s,a,b,(i-1) as nat);
        walk(s,a,b,(j-1) as nat);
        rewind(s,a,b,(i-1) as nat,(j-1) as nat);
    }
}

proof fn no_short_return(s:Seq<Link>,a:int,b:int,n:nat)
    requires group(s,a,b),fans(s),0<n,at(s,a,b,n)==a,
    ensures n>=b-a,
{
    let steps=set_int_range(0,n as int);
    let rows=set_int_range(a,b);
    lemma_int_range(0,n as int);
    lemma_int_range(a,b);
    let f=|k:int|at(s,a,b,k as nat);
    let visited=steps.map(f);
    assert(steps.contains(0));
    assert(visited.contains(f(0)));
    let p=|x:i32| visited.map(|j:int|s[j].1).contains(x);
    assert forall|i:int| 0<=i<s.len() && (#[trigger] s[i]).0==s[a].0 implies
        p(s[i].1)==p(s[i].2) by {
        if p(s[i].1) {
            let j=choose|j:int| visited.contains(j) && (#[trigger] s[j]).1==s[i].1;
            let k=choose|k:int| steps.contains(k) && f(k)==j;
            walk(s,a,b,k as nat);
            assert(j==i);
            assert(visited.contains(f(k+1))) by {
                if k+1==n {assert(f(k+1)==f(0));}else{assert(steps.contains(k+1));}
            }
            assert(s[f(k+1)].1==s[i].2);
        }
        if p(s[i].2) {
            let j=choose|j:int| visited.contains(j) && (#[trigger] s[j]).1==s[i].2;
            let k=choose|k:int| steps.contains(k) && f(k)==j;
            let m=if k==0 {n-1}else{k-1};
            walk(s,a,b,m as nat);
            assert(f(m+1)==j);
            assert(f(m)==i);
            assert(steps.contains(m));
            assert(visited.contains(i));
        }
    }
    assert(uncut(s,s[a].0,p));
    assert(connected(s,s[a].0));
    assert(visited.contains(f(0)));
    assert(p(s[a].1));
    assert forall|i:int| #[trigger] rows.contains(i) implies visited.contains(i) by {
        assert(p(s[i].1));
        let j=choose|j:int| visited.contains(j) && (#[trigger] s[j]).1==s[i].1;
        let k=choose|k:int| steps.contains(k) && f(k)==j;
        walk(s,a,b,k as nat);
        assert(i==j);
    }
    assert(rows.subset_of(visited));
    lemma_len_subset(rows,visited);
    lemma_map_size_bound(steps,visited,f);
}

proof fn returns(s:Seq<Link>,a:int,b:int)
    requires group(s,a,b),fans(s),
    ensures cycle(s,a,b),
{
    let n=b-a;
    let steps=set_int_range(0,n+1);
    let rows=set_int_range(a,b);
    lemma_int_range(0,n+1);
    lemma_int_range(a,b);
    let f=|k:int|at(s,a,b,k as nat);
    assert forall|k:nat|0<k<n implies #[trigger] at(s,a,b,k)!=a by {
        if at(s,a,b,k)==a {no_short_return(s,a,b,k);}
    }
    if f(n)!=a {
        assert forall|i:int,j:int|steps.contains(i) && steps.contains(j) && f(i)==f(j)
            implies i==j by {
            if i!=j {
                let (l,h)=if i<j {(i,j)}else{(j,i)};
                rewind(s,a,b,l as nat,h as nat);
                assert(h-l<n);
            }
        }
        lemma_map_size(steps,steps.map(f),f);
        assert forall|i:int|#[trigger] steps.contains(i) implies rows.contains(f(i)) by {
            walk(s,a,b,i as nat);
        }
        assert(steps.map(f).subset_of(rows));
        lemma_len_subset(steps.map(f),rows);
    }
}

pub(crate) proof fn to_checked(s:Seq<Link>)
    requires ordered(s),fans(s),
    ensures checked(s,s.len() as int),
{
    assert forall|a:int,b:int|#[trigger] group(s,a,b) && b<=s.len()
        implies unique(s,a,b) && cycle(s,a,b) by {
        returns(s,a,b);
        assert forall|i:int,j:int| #![trigger s[i],s[j]] a<=i<j<b implies s[i].1<s[j].1 by {
            assert(s[i].0==s[j].0);
        }
    }
}
}

use crate::adjacency::Face;
use vstd::{relations::*,seq_lib::to_multiset_contains};
verus! {
// A surjection between equal-length index ranges cannot repeat a row.
// Use this to transfer uniqueness across sorting, including multiplicities.
proof fn injective(n:int,h:spec_fn(int)->int,g:spec_fn(int)->int)
    requires 0<=n,forall|i:int|0<=i<n ==> 0<=#[trigger] h(i)<n,
        forall|j:int|0<=j<n ==> 0<=#[trigger] g(j)<n && h(g(j))==j,
    ensures forall|i:int,j:int|0<=i<n && 0<=j<n && #[trigger] h(i)==#[trigger] h(j) ==> i==j,
{
    let rows=set_int_range(0,n);
    lemma_int_range(0,n);
    assert forall|i:int,j:int|0<=i<n && 0<=j<n && #[trigger] h(i)==#[trigger] h(j) implies i==j by {
        if i!=j {
            let rest=rows.remove(i);
            assert forall|k:int|#[trigger] rows.contains(k) implies rest.map(h).contains(k) by {
                assert(0<=h(k)<n);
                let t=g(k);
                if t==i {assert(rest.contains(j));}else{assert(rest.contains(t));}
            }
            assert(rows.subset_of(rest.map(h)));
            lemma_map_size_bound(rest,rest.map(h),h);
            lemma_len_subset(rows,rest.map(h));
        }
    }
}

pub(crate) open spec fn row(s:Seq<Link>,x:Link)->int {
    choose|i:int|0<=i<s.len() && #[trigger] s[i]==x
}

pub(crate) proof fn reorder(s:Seq<Link>,t:Seq<Link>)
    requires fans(s),s.len()==t.len(),forall|x:Link|s.contains(x)==t.contains(x),
    ensures fans(t),
{
    let h=|i:int|row(s,t[i]);
    assert forall|i:int|0<=i<t.len() implies 0<=#[trigger] h(i)<s.len() && s[h(i)]==t[i] by {
        assert(t.contains(t[i]));
        assert(s.contains(t[i]));
    }
    let g=|i:int|row(t,s[i]);
    assert forall|j:int|0<=j<s.len() implies 0<=#[trigger] g(j)<s.len() && h(g(j))==j by {
        assert(s.contains(s[j]));
        assert(t.contains(s[j]));
        let i=row(t,s[j]);
        assert(t[i]==s[j]);
        assert(h(i)==j);
    }
    injective(s.len() as int,h,g);
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {
        assert(s[h(i)]==t[i] && s[h(j)]==t[j]);
    }
    assert forall|i:int|0<=i<t.len() implies #[trigger] balanced(t,i) by {
        assert(balanced(s,h(i)));
        let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[h(i)].0 && s[j].1==s[h(i)].2;
        let k=choose|k:int|0<=k<s.len() && (#[trigger] s[k]).0==s[h(i)].0 && s[k].2==s[h(i)].1;
        assert(t.contains(s[j]) && t.contains(s[k]));
        assert(t[row(t,s[j])]==s[j] && t[row(t,s[k])]==s[k]);
    }
    assert forall|v:i32| #[trigger] connected(t,v) by {
        assert(connected(s,v));
        assert forall|p:spec_fn(i32)->bool| #[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            assert forall|k:int|0<=k<s.len() && (#[trigger] s[k]).0==v implies
                p(s[k].1)==p(s[k].2) by {
                assert(t.contains(s[k]));
                assert(t[row(t,s[k])]==s[k]);
            }
            assert(uncut(s,v,p));
            assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
                && t[i].0==v && t[j].0==v implies p(t[i].1)==p(t[j].1) by {
                assert(s[h(i)]==t[i] && s[h(j)]==t[j]);
            }
        }
    }
}

pub(crate) proof fn characterization(f:Seq<Face>,n:int)
    ensures strict(f,n)==(valid_faces(f,n) && fans(links(f))),
{
    let s=links(f);
    let t=canonical(f);
    assert(total_ordering(|x:Link,y:Link|le(x,y)));
    s.lemma_sort_by_ensures(|x:Link,y:Link|le(x,y));
    broadcast use vstd::seq_lib::group_to_multiset_ensures;
    assert(t.to_multiset().len()==t.len());
    assert(s.to_multiset().len()==s.len());
    assert forall|x:Link|s.contains(x)==t.contains(x) by {
        to_multiset_contains(s,x);
        to_multiset_contains(t,x);
    }
    assert(sorted_by(t,|x:Link,y:Link|le(x,y)));
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<j<t.len() implies le(t[i],t[j]) by { assert((|x:Link,y:Link|le(x,y))(t[i],t[j])); }
    if checked(t,t.len() as int) {from_checked(t);reorder(t,s);}
    if fans(s) {reorder(s,t);to_checked(t);}
}
}
