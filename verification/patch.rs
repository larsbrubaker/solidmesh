//! Replace a disk of triangles while keeping its directed boundary.
//! The untouched complement is arbitrary. Interior edges of the new
//! disk must be absent there, and new vertices must be fresh.
use crate::strict::*;
use crate::fans::*;
use vstd::prelude::*;

verus! {
pub(crate) open spec fn hit(s:Seq<Link>,v:i32,x:i32,out:bool)->bool {
    exists|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v && (if out {s[i].1}else{s[i].2})==x
}

pub(crate) open spec fn touches(s:Seq<Link>,v:i32,x:i32)->bool {
    hit(s,v,x,true) || hit(s,v,x,false)
}

pub(crate) open spec fn center(s:Seq<Link>,v:i32)->bool {
    exists|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v
}

pub(crate) open spec fn distinct(s:Seq<Link>)->bool {
    forall|i:int,j:int| #![trigger s[i],s[j]] 0<=i<s.len() && 0<=j<s.len() &&
        s[i].0==s[j].0 && (s[i].1==s[j].1 || s[i].2==s[j].2) ==> i==j
}

pub(crate) open spec fn rim(s:Seq<Link>,v:i32,x:i32,out:bool)->bool {
    hit(s,v,x,out) && !hit(s,v,x,!out)
}

pub(crate) open spec fn fits(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>)->bool {
    &&& distinct(b)
    &&& forall|v:i32,x:i32,out:bool| #[trigger] rim(a,v,x,out)==rim(b,v,x,out)
    &&& forall|v:i32,x:i32| #[trigger] touches(r,v,x) ==> !(hit(b,v,x,true) && hit(b,v,x,false))
    &&& forall|v:i32| #[trigger] center(b,v) && center(r,v) ==> center(a,v)
    &&& forall|v:i32| #[trigger] connected(b,v)
}

pub(crate) proof fn join(a:Seq<Link>,r:Seq<Link>,v:i32,x:i32,out:bool)
    ensures hit(a+r,v,x,out)==(hit(a,v,x,out)||hit(r,v,x,out)),
{
    if hit(a+r,v,x,out) {
        let s=a+r;
        let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v && (if out {s[i].1}else{s[i].2})==x;
        if i<a.len(){assert(s[i]==a[i]);}else{assert(s[i]==r[i-a.len()]);}
    }
    if hit(a,v,x,out){
        let i=choose|i:int|0<=i<a.len() && (#[trigger] a[i]).0==v && (if out {a[i].1}else{a[i].2})==x;
        assert((a+r)[i]==a[i]);
    }
    if hit(r,v,x,out){
        let i=choose|i:int|0<=i<r.len() && (#[trigger] r[i]).0==v && (if out {r[i].1}else{r[i].2})==x;
        assert((a+r)[a.len()+i]==r[i]);
    }
}

pub(crate) proof fn separate(a:Seq<Link>,r:Seq<Link>,v:i32,x:i32,out:bool)
    requires fans(a+r),hit(r,v,x,out),
    ensures !hit(a,v,x,out),
{
    if hit(a,v,x,out){
        let i=choose|i:int|0<=i<a.len() && (#[trigger] a[i]).0==v && (if out {a[i].1}else{a[i].2})==x;
        let j=choose|j:int|0<=j<r.len() && (#[trigger] r[j]).0==v && (if out {r[j].1}else{r[j].2})==x;
        assert((a+r)[i]==a[i]);
        assert((a+r)[a.len()+j]==r[j]);
    }
}

proof fn shared(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>,v:i32,x:i32,out:bool)
    requires fans(a+r),fits(a,b,r),hit(r,v,x,out),
    ensures !hit(b,v,x,out),touches(a,v,x)==touches(b,v,x),
{
    separate(a,r,v,x,out);
    assert(rim(a,v,x,out)==rim(b,v,x,out));
    assert(rim(a,v,x,!out)==rim(b,v,x,!out));
    assert(touches(r,v,x));
}

pub(crate) proof fn balance(s:Seq<Link>,v:i32,x:i32,out:bool)
    requires fans(s),hit(s,v,x,out),
    ensures hit(s,v,x,!out),
{
    let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v && (if out {s[i].1}else{s[i].2})==x;
    assert(balanced(s,i));
}

proof fn transfer(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>,v:i32,x:i32,out:bool)
    requires fans(a+r),fits(a,b,r),hit(b+r,v,x,out),
    ensures hit(b+r,v,x,!out),
{
    join(a,r,v,x,out);
    join(a,r,v,x,!out);
    join(b,r,v,x,out);
    join(b,r,v,x,!out);
    assert(rim(a,v,x,out)==rim(b,v,x,out));
    if hit(a+r,v,x,out){balance(a+r,v,x,out);}
    if hit(r,v,x,out){shared(a,b,r,v,x,out);}
}

proof fn endpoints(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>)
    requires fans(a+r),fits(a,b,r),
    ensures distinct(b+r),forall|i:int|0<=i<(b+r).len() ==> #[trigger] balanced(b+r,i),
{
    let t=b+r;
    let k=b.len() as int;
    assert forall|i:int|0<=i<t.len() implies #[trigger] balanced(t,i) by {
        let (v,x,y)=t[i];
        assert(hit(t,v,x,true) && hit(t,v,y,false));
        transfer(a,b,r,v,x,true);
        transfer(a,b,r,v,y,false);
    }
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {
        if i<k && j<k {assert(b[i]==t[i] && b[j]==t[j]);}
        else if i>=k && j>=k {
            assert((a+r)[a.len()+i-k]==t[i] && (a+r)[a.len()+j-k]==t[j]);
        }else{
            let (m,n)=if i<k {(i,j)}else{(j,i)};
            let (v,x,y)=t[n];
            assert(r[n-k]==t[n] && b[m]==t[m]);
            shared(a,b,r,v,x,true);
            shared(a,b,r,v,y,false);
        }
    }
}
}

verus! {
type Color=spec_fn(i32)->bool;

pub(crate) open spec fn sample(s:Seq<Link>,v:i32,p:Color)->bool {
    let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v;
    p(s[i].1)
}

pub(crate) proof fn constant(s:Seq<Link>,v:i32,p:Color,x:i32)
    requires connected(s,v),uncut(s,v,p),touches(s,v,x),
    ensures p(x)==sample(s,v,p),center(s,v),
{
    let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v;
    let out=hit(s,v,x,true);
    assert(hit(s,v,x,out));
    let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==v && (if out {s[j].1}else{s[j].2})==x;
    assert(center(s,v));
    assert(p(s[i].1)==p(s[j].1));
}

// Pull a coloring back by painting all the old patch neighbors with
// the new patch's single color. Shared neighbors already have that color.
spec fn pull(a:Seq<Link>,b:Seq<Link>,v:i32,p:Color)->Color {
    |x:i32| if touches(a,v,x) {sample(b,v,p)}else{p(x)}
}

proof fn restrict(s:Seq<Link>,r:Seq<Link>,v:i32,p:Color)
    requires uncut(s+r,v,p),
    ensures uncut(s,v,p),uncut(r,v,p),
{
    assert forall|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v implies p(s[i].1)==p(s[i].2) by {
        assert((s+r)[i]==s[i]);
    }
    assert forall|i:int|0<=i<r.len() && (#[trigger] r[i]).0==v implies p(r[i].1)==p(r[i].2) by {
        assert((s+r)[s.len()+i]==r[i]);
    }
}

proof fn unchanged(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>,v:i32,p:Color,x:i32,out:bool)
    requires fans(a+r),fits(a,b,r),uncut(b,v,p),hit(r,v,x,out),
    ensures pull(a,b,v,p)(x)==p(x),
{
    shared(a,b,r,v,x,out);
    if touches(a,v,x){constant(b,v,p,x);}
}

proof fn extend(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>,v:i32,p:Color)
    requires fans(a+r),fits(a,b,r),uncut(b+r,v,p),
    ensures uncut(a+r,v,pull(a,b,v,p)),
{
    restrict(b,r,v,p);
    let q=pull(a,b,v,p);
    let s=a+r;
    assert forall|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v implies q(s[i].1)==q(s[i].2) by {
        let (_,x,y)=s[i];
        if i<a.len(){
            assert(a[i]==s[i]);
            assert(touches(a,v,x) && touches(a,v,y));
        }else{
            assert(r[i-a.len()]==s[i]);
            unchanged(a,b,r,v,p,x,true);
            unchanged(a,b,r,v,p,y,false);
        }
    }
}

proof fn agree(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>,v:i32,p:Color,i:int)
    requires fans(a+r),fits(a,b,r),uncut(b+r,v,p),0<=i<(b+r).len(),(b+r)[i].0==v,
    ensures p((b+r)[i].1)==(if center(b,v){sample(b,v,p)}else{sample(a+r,v,pull(a,b,v,p))}),
{
    restrict(b,r,v,p);
    let x=(b+r)[i].1;
    if i<b.len() {
        assert(b[i]==(b+r)[i]);
        constant(b,v,p,x);
    }else{
        assert(r[i-b.len()]==(b+r)[i]);
        assert(center(r,v));
        unchanged(a,b,r,v,p,x,true);
        let q=pull(a,b,v,p);
        extend(a,b,r,v,p);
        join(a,r,v,x,true);
        constant(a+r,v,q,x);
        if center(b,v) {
            assert(center(a,v));
            let j=choose|j:int|0<=j<a.len() && (#[trigger] a[j]).0==v;
            let y=a[j].1;
            assert(touches(a,v,y));
            join(a,r,v,y,true);
            constant(a+r,v,q,y);
        }
    }
}

pub(crate) proof fn replace(a:Seq<Link>,b:Seq<Link>,r:Seq<Link>)
    requires fans(a+r),fits(a,b,r),
    ensures fans(b+r),
{
    endpoints(a,b,r);
    let t=b+r;
    assert forall|v:i32| #[trigger] connected(t,v) by {
        assert forall|p:Color| #[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
                && t[i].0==v && t[j].0==v implies p(t[i].1)==p(t[j].1) by {
                agree(a,b,r,v,p,i);
                agree(a,b,r,v,p,j);
            }
        }
    }
}
}
