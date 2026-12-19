//! A resumable merge of edge slots. The output consists of completed
//! double-width runs and one prefix of the current pair of input runs.
use crate::adjacency::{budget_end, Slot};
#[cfg(verus_keep_ghost)]
use vstd::{prelude::*, seq_lib::*};

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy)]
pub(crate) struct MergePass {
    pub(crate) width: usize,
    pub(crate) start: usize,
    pub(crate) left: usize,
    pub(crate) right: usize,
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn end(a:int,w:int,n:int) -> int {
    if a+w < n { a+w } else { n }
}

pub(crate) open spec fn le(a:Slot,b:Slot) -> bool { a.0 < b.0 || (a.0==b.0 && a.1<=b.1) }

pub(crate) open spec fn ordered(s:Seq<Slot>,a:int,b:int) -> bool {
    forall|i:int,j:int| #![trigger s[i],s[j]] a <= i < j < b ==> le(s[i],s[j])
}

pub(crate) open spec fn runs(s:Seq<Slot>,w:int,a:int,b:int) -> bool
    decreases b-a,
{
    if a>=b || w<=0 { true } else {
        let mid=end(a,w,b);
        ordered(s,a,mid) && runs(s,w,mid,b)
    }
}

// Extend a prefix consisting of whole runs by a final, possibly short run.
pub(crate) proof fn extend(s:Seq<Slot>,t:Seq<Slot>,w:int,a:int,b:int,c:int)
    requires 0 < w, 0 <= a <= b <= c <= b+w, b <= s.len(), c<=t.len(),
        runs(s,w,a,b), ordered(t,b,c), (b-a)%w==0,
        forall|i:int| 0 <= i < b ==> #[trigger] t[i]==s[i],
    ensures runs(t,w,a,c),
    decreases b-a,
{
    reveal_with_fuel(runs,2);
    if a<b {
        assert(w <= b-a) by {
            if b-a < w { vstd::arithmetic::div_mod::lemma_small_mod((b-a) as nat,w as nat); }
        }
        assert((b-a-w)%w==0) by {
            vstd::arithmetic::div_mod::lemma_mod_sub_multiples_vanish(b-a,w);
        }
        assert(ordered(t,a,a+w));
        extend(s,t,w,a+w,b,c);
    }
}

pub(crate) open spec fn consumed(s:Seq<Slot>,l:int,mid:int,r:int) -> Seq<Slot> {
    s.take(l) + s.subrange(mid,r)
}

proof fn consume(s:Seq<Slot>,t:Seq<Slot>,l:int,mid:int,r:int,left:bool)
    requires 0 <= l <= mid <= r <= s.len(), if left {l<mid} else {r<s.len()},
        t.to_multiset()==consumed(s,l,mid,r).to_multiset(),
    ensures t.push(if left {s[l]} else {s[r]}).to_multiset() ==
        consumed(s,if left {l+1} else {l},mid,if left {r} else {r+1}).to_multiset(),
{
    broadcast use vstd::multiset::group_multiset_axioms;
    let x=if left {s[l]} else {s[r]};
    let a=s.take(l);
    let b=s.subrange(mid,r);
    to_multiset_build(t,x);
    lemma_multiset_commutative(a,b);
    if left {
        assert(s.take(l+1) =~= a.push(x));
        to_multiset_build(a,x);
        lemma_multiset_commutative(a.push(x),b);
        assert((a.push(x)+b).to_multiset() =~= t.push(x).to_multiset());
    } else {
        assert(s.subrange(mid,r+1) =~= b.push(x));
        assert(a+b.push(x) =~= (a+b).push(x));
        to_multiset_build(a+b,x);
    }
}
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) closed spec fn state(s:Seq<Slot>,t:Seq<Slot>,p:MergePass) -> bool {
    let n=s.len() as int;
    let a=p.start as int;
    let w=p.width as int;
    let l=p.left as int;
    let r=p.right as int;
    let m=end(a,w,n);
    let b=end(a,2*w,n);
    &&& 0<w<=n
    &&& a<=l<=m<=r<=b<=n
    &&& a<n ==> (a%(2*w)==0 && t.len()<b)
    &&& t.len()==l+r-m
    &&& t.to_multiset()==consumed(s,l,m,r).to_multiset()
    &&& runs(s,w,a,n) && runs(t,2*w,0,a)
    &&& ordered(t,a,t.len() as int)
    &&& forall|i:int,j:int| #![trigger t[i],s[j]]
        a<=i<t.len() && (l<=j<m || r<=j<b) ==> le(t[i],s[j])
}

proof fn advance(s:Seq<Slot>,t:Seq<Slot>,p:MergePass,left:bool)
    requires state(s,t,p), p.start<s.len(), s.len() <= usize::MAX,
        left == (p.left<end(p.start as int,p.width as int,s.len() as int) &&
            (p.right>=end(p.start as int,2*p.width,s.len() as int) || le(s[p.left as int],s[p.right as int]))),
    ensures ({
        let a=p.start as int;
        let w=p.width as int;
        let n=s.len() as int;
        let l=if left {p.left+1} else {p.left as int};
        let r=if left {p.right as int} else {p.right+1};
        let m=end(a,w,n);
        let b=end(a,2*w,n);
        let next=t.push(if left {s[p.left as int]} else {s[p.right as int]});
        &&& l <= m && r <= b
        &&& (if l == m && r == b {
            state(s,next,MergePass{width:p.width,start:b as usize,left:b as usize,right:end(b,w,n) as usize})
        } else {
            state(s,next,MergePass{width:p.width,start:p.start,left:l as usize,right:r as usize})
        })
    }),
{
    reveal_with_fuel(runs,3);
    let n=s.len() as int;
    let a=p.start as int;
    let w=p.width as int;
    let l=p.left as int;
    let r=p.right as int;
    let m=end(a,w,n);
    let b=end(a,2*w,n);
    let x=if left {s[l]} else {s[r]};
    let next=t.push(x);
    let ll=if left {l+1} else {l};
    let rr=if left {r} else {r+1};
    assert(end(m,w,n)==b);
    assert(ordered(s,a,m) && ordered(s,m,b));
    consume(s,t,l,m,r,left);
    assert(ordered(next,a,next.len() as int));
    assert forall|i:int,j:int| #![trigger next[i],s[j]]
        a<=i<next.len() && (ll<=j<m || rr<=j<b) implies le(next[i],s[j]) by {
        if i==t.len() {
            if left && j>=r { assert(le(s[l],s[r])); }
            if !left && j<m { assert(le(s[r],s[l])); }
        }
    }
    if ll==m && rr==b {
        extend(t,next,2*w,0,a,b);
        assert(consumed(s,m,m,b) =~= s.take(b));
        assert(consumed(s,b,end(b,w,n),end(b,w,n)) =~= s.take(b));
        assert(b<n ==> b%(2*w)==0) by {
            if b<n { vstd::arithmetic::div_mod::lemma_mod_add_multiples_vanish(a,2*w); }
        }
    } else {
        extend(t,next,2*w,0,a,a);
    }
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(p =>
    ensures p.start==0,p.width==width,
        forall|s:Seq<Slot>| 0<width<=s.len() && runs(s,width as int,0,s.len() as int) ==>
            #[trigger] state(s,Seq::empty(),p),
))]
pub(crate) fn begin(width: usize) -> MergePass {
    #[cfg(verus_keep_ghost)]
    proof! {
        let p=MergePass{width,start:0,left:0,right:width};
        assert forall|s:Seq<Slot>| 0<width<=s.len() && runs(s,width as int,0,s.len() as int)
            implies #[trigger] state(s,Seq::empty(),p) by {
            assert(consumed(s,0,width as int,width as int) =~= Seq::<Slot>::empty());
        }
    }
    MergePass {
        width,
        start: 0,
        left: 0,
        right: width,
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires state(s@,old(t)@,*old(p)),old(p).start<s.len(),s.len()<=i32::MAX,
    ensures state(s@,final(t)@,*final(p)),final(p).width==old(p).width, final(t)@.len()==old(t)@.len()+1,
))]
fn take_one(s: &[Slot], t: &mut Vec<Slot>, p: &mut MergePass) {
    let mid = budget_end(p.start, p.width, s.len());
    let end = budget_end(mid, p.width, s.len());
    let left = p.left < mid && (p.right >= end || s[p.left] <= s[p.right]);
    #[cfg(verus_keep_ghost)]
    proof! { advance(s@,t@,*p,left); }
    if left {
        t.push(s[p.left]);
        p.left += 1;
    } else {
        t.push(s[p.right]);
        p.right += 1;
    }
    if p.left == mid && p.right == end {
        p.start = end;
        p.left = end;
        p.right = budget_end(end, p.width, s.len());
    }
}

#[cfg_attr(verus_keep_ghost,verus_spec(k =>
    requires state(s@,old(t)@,*old(p)),s.len()<=i32::MAX,
    ensures state(s@,final(t)@,*final(p)),final(p).width==old(p).width, final(t)@.len()==old(t)@.len()+k,
        final(p).start <= s.len(), k <= budget, final(t)@.len() <= s.len(),
        (final(p).start==s.len()) == (final(t)@.len()==s.len()),
        final(p).start < s.len() ==> k==budget,
        final(p).start==s.len() ==> runs(final(t)@,2*final(p).width,0,s.len() as int)
            && final(t)@.to_multiset() == s@.to_multiset(),
))]
pub(crate) fn merge_some(s: &[Slot], t: &mut Vec<Slot>, p: &mut MergePass, budget: usize) -> usize {
    let mut k = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant state(s@,t@,*p),s.len()<=i32::MAX,p.width==old(p).width,
            k <= budget, t@.len()==old(t)@.len()+k,
        decreases budget-k
    ))]
    while k < budget && p.start < s.len() {
        take_one(s, t, p);
        k += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! {
        if p.start==s.len() {
            let n=s.len() as int;
            assert(consumed(s@,n,n,n) =~= s@);
        }
    }
    k
}

#[cfg(verus_keep_ghost)]
verus! {
// A final pass gives exactly the order of the batch sort. Equal slots
// are indistinguishable, including duplicate edges from one face.
fn last_pass(s:&[Slot], batch:&[Slot], width:usize, first:usize)
    requires 0 < width <= s.len() <= i32::MAX, s.len() <= 2*width,
        runs(s@,width as int,0,s.len() as int),
        crate::adjacency::sorted(batch@), batch@.to_multiset()==s@.to_multiset(),
{
    let mut p=begin(width);
    let mut t=Vec::new();
    assert(state(s@,t@,p));
    let k=merge_some(s,&mut t,&mut p,first);
    let rest=merge_some(s,&mut t,&mut p,s.len()-k);
    assert(t.len()==s.len());
    assert(ordered(t@,0,s.len() as int));
    assert(vstd::relations::total_ordering(|a:Slot,b:Slot| le(a,b)));
    assert(vstd::relations::sorted_by(t@,|a:Slot,b:Slot| le(a,b)));
    assert(vstd::relations::sorted_by(batch@,|a:Slot,b:Slot| le(a,b)));
    proof { lemma_sorted_unique(t@,batch@,|a:Slot,b:Slot| le(a,b)); }
    assert(t@==batch@);
}
}
