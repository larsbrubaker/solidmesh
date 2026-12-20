//! Two incident triangles (a,b,c) and (b,a,d), with every other face
//! arbitrary. The boundary is a->d->b->c->a for all three patches.
use crate::strict::*;
use crate::fans::*;
use crate::patch::*;
use vstd::prelude::*;

verus! {
pub(crate) open spec fn quad(a:i32,b:i32,c:i32,d:i32)->bool {
    a!=b && a!=c && a!=d && b!=c && b!=d && c!=d
}

pub(crate) open spec fn pair(a:i32,b:i32,c:i32,d:i32)->Seq<Link> {
    seq![(a,b,c),(b,c,a),(c,a,b),(b,a,d),(a,d,b),(d,b,a)]
}

spec fn split(a:i32,b:i32,c:i32,d:i32,x:i32)->Seq<Link> {
    seq![(a,x,c),(x,c,a),(c,a,x),(x,a,d),(a,d,x),(d,x,a),
         (x,b,c),(b,c,x),(c,x,b),(x,d,b),(d,b,x),(b,x,d)]
}

pub(crate) open spec fn fresh(a:i32,b:i32,c:i32,d:i32,x:i32)->bool {
    x!=a && x!=b && x!=c && x!=d
}

pub(crate) open spec fn sides(a:i32,b:i32,c:i32,d:i32,v:i32,w:i32)->bool {
    (v==a && w==d)||(v==d && w==b)||(v==b && w==c)||(v==c && w==a)
}

pub(crate) proof fn pair_shape(a:i32,b:i32,c:i32,d:i32,v:i32,w:i32)
    requires quad(a,b,c,d),
    ensures ({
        let t=pair(a,b,c,d);
        let diag=(v==a && w==b)||(v==b && w==a);
        &&& hit(t,v,w,true)==(sides(a,b,c,d,v,w)||diag)
        &&& hit(t,v,w,false)==(sides(a,b,c,d,w,v)||diag)
        &&& center(t,v)==(!fresh(a,b,c,d,v))
    }),
{
    let t=pair(a,b,c,d);
    assert(t[0]==(a,b,c) && t[1]==(b,c,a) && t[2]==(c,a,b));
    assert(t[3]==(b,a,d) && t[4]==(a,d,b) && t[5]==(d,b,a));
    assert forall|i:int|0<=i<t.len() implies #[trigger] t[i]==
        (if i==0{t[0]}else if i==1{t[1]}else if i==2{t[2]}else if i==3{t[3]}else if i==4{t[4]}else{t[5]}) by {}
}

proof fn pair_local(a:i32,b:i32,c:i32,d:i32)
    requires quad(a,b,c,d),
    ensures distinct(pair(a,b,c,d)),forall|v:i32|#[trigger] connected(pair(a,b,c,d),v),
{
    let t=pair(a,b,c,d);
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {}
    assert forall|v:i32|#[trigger] connected(t,v) by {
        assert forall|p:spec_fn(i32)->bool|#[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            assert(t[0]==(a,b,c) && t[1]==(b,c,a) && t[2]==(c,a,b));
            assert(t[3]==(b,a,d) && t[4]==(a,d,b) && t[5]==(d,b,a));
        }
    }
}
proof fn split_shape(a:i32,b:i32,c:i32,d:i32,x:i32,v:i32,w:i32)
    requires quad(a,b,c,d),fresh(a,b,c,d,x),
    ensures ({
        let t=split(a,b,c,d,x);
        let spoke=(v==x && !fresh(a,b,c,d,w))||(w==x && !fresh(a,b,c,d,v));
        &&& hit(t,v,w,true)==(sides(a,b,c,d,v,w)||spoke)
        &&& hit(t,v,w,false)==(sides(a,b,c,d,w,v)||spoke)
        &&& center(t,v)==(!fresh(a,b,c,d,v)||v==x)
    }),
{
    let t=split(a,b,c,d,x);
    assert(t[0]==(a,x,c) && t[1]==(x,c,a) && t[2]==(c,a,x));
    assert(t[3]==(x,a,d) && t[4]==(a,d,x) && t[5]==(d,x,a));
    assert(t[6]==(x,b,c) && t[7]==(b,c,x) && t[8]==(c,x,b));
    assert(t[9]==(x,d,b) && t[10]==(d,b,x) && t[11]==(b,x,d));
}

proof fn split_local(a:i32,b:i32,c:i32,d:i32,x:i32)
    requires quad(a,b,c,d),fresh(a,b,c,d,x),
    ensures distinct(split(a,b,c,d,x)),forall|v:i32|#[trigger] connected(split(a,b,c,d,x),v),
{
    let t=split(a,b,c,d,x);
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {}
    assert forall|v:i32|#[trigger] connected(t,v) by {
        assert forall|p:spec_fn(i32)->bool|#[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            assert(t[0]==(a,x,c) && t[1]==(x,c,a) && t[2]==(c,a,x));
            assert(t[3]==(x,a,d) && t[4]==(a,d,x) && t[5]==(d,x,a));
            assert(t[6]==(x,b,c) && t[7]==(b,c,x) && t[8]==(c,x,b));
            assert(t[9]==(x,d,b) && t[10]==(d,b,x) && t[11]==(b,x,d));
        }
    }
}

proof fn split_fans(a:i32,b:i32,c:i32,d:i32,x:i32,r:Seq<Link>)
    requires quad(a,b,c,d),fresh(a,b,c,d,x),fans(pair(a,b,c,d)+r),
        forall|i:int|0<=i<r.len() ==> (#[trigger] r[i]).0!=x && r[i].1!=x && r[i].2!=x,
    ensures fans(split(a,b,c,d,x)+r),
{
    let u=pair(a,b,c,d);
    let t=split(a,b,c,d,x);
    split_local(a,b,c,d,x);
    assert forall|v:i32,w:i32,o:bool| #[trigger] rim(u,v,w,o)==rim(t,v,w,o) by {
        pair_shape(a,b,c,d,v,w);
        split_shape(a,b,c,d,x,v,w);
    }
    assert forall|v:i32,w:i32| #[trigger] touches(r,v,w) implies !(hit(t,v,w,true) && hit(t,v,w,false)) by {
        split_shape(a,b,c,d,x,v,w);
    }
    assert forall|v:i32| #[trigger] center(t,v) && center(r,v) implies center(u,v) by {
        pair_shape(a,b,c,d,v,v);
        split_shape(a,b,c,d,x,v,v);
    }
    replace(u,t,r);
}

proof fn flip_fans(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),!touches(r,c,d),!touches(r,d,c),
    ensures fans(pair(c,d,b,a)+r),
{
    let u=pair(a,b,c,d);
    let t=pair(c,d,b,a);
    pair_local(c,d,b,a);
    assert forall|v:i32,w:i32,o:bool| #[trigger] rim(u,v,w,o)==rim(t,v,w,o) by {
        pair_shape(a,b,c,d,v,w);
        pair_shape(c,d,b,a,v,w);
    }
    assert forall|v:i32,w:i32| #[trigger] touches(r,v,w) implies !(hit(t,v,w,true) && hit(t,v,w,false)) by {
        pair_shape(c,d,b,a,v,w);
    }
    assert forall|v:i32| #[trigger] center(t,v) && center(r,v) implies center(u,v) by {
        pair_shape(a,b,c,d,v,v);
        pair_shape(c,d,b,a,v,v);
    }
    replace(u,t,r);
}
}

use crate::adjacency::Face;
use crate::edge_patch::*;
use crate::collapse_topology::replace_slot;
verus! {
// A live face array can store the edited faces in any order, and start
// each triangle at any of its three corners. Multiplicity is enforced by
// the length and the fact that a strict array has unique directed links.
pub(crate) open spec fn layout(f:Seq<Face>,s:Seq<Link>)->bool {
    links(f).len()==s.len() && forall|x:Link| #![trigger links(f).contains(x)] #![trigger s.contains(x)] links(f).contains(x)==s.contains(x)
}

pub(crate) open spec fn sound(x:Link,n:int)->bool {
    0<=x.0<n && 0<=x.1<n && 0<=x.2<n && x.0!=x.1 && x.1!=x.2 && x.2!=x.0
}

pub(crate) open spec fn bounded(s:Seq<Link>,n:int)->bool {
    forall|i:int|0<=i<s.len() ==> sound(#[trigger] s[i],n)
}

pub(crate) proof fn unpack(f:Seq<Face>,s:Seq<Link>,n:int)
    requires strict(f,n),layout(f,s),
    ensures fans(s),bounded(s,n),
{
    characterization(f,n);
    reorder(links(f),s);
    let t=links(f);
    assert forall|i:int|0<=i<s.len() implies sound(#[trigger] s[i],n) by {
        assert(s.contains(s[i]));
        assert(t.contains(s[i]));
        let j=row(t,s[i]);
        assert(0<=j<t.len() && t[j]==s[i]);
        assert(valid(f[j/3],n));
    }
}

pub(crate) proof fn pack(f:Seq<Face>,s:Seq<Link>,n:int)
    requires fans(s),bounded(s,n),layout(f,s),
    ensures strict(f,n),
{
    characterization(f,n);
    reorder(s,links(f));
    let t=links(f);
    assert forall|i:int|0<=i<f.len() implies valid(#[trigger] f[i],n) by {
        let x=t[3*i];
        assert(t.contains(x));
        assert(s.contains(x));
        assert(sound(s[row(s,x)],n));
    }
}

proof fn split_strict(f:Seq<Face>,g:Seq<Face>,r:Seq<Link>,a:i32,b:i32,c:i32,d:i32,x:i32,n:int)
    requires 0<=x<n,strict(f,n),!center(links(f),x),quad(a,b,c,d),
        layout(f,pair(a,b,c,d)+r),layout(g,split(a,b,c,d,x)+r),
    ensures strict(g,n),
{
    let s=pair(a,b,c,d)+r;
    let t=split(a,b,c,d,x)+r;
    unpack(f,s,n);
    assert(sound(s[0],n) && sound(s[3],n));
    assert forall|i:int|0<=i<s.len() implies (#[trigger] s[i]).0!=x by {
        assert(s.contains(s[i]));
        assert(links(f).contains(s[i]));
        assert(links(f)[row(links(f),s[i])]==s[i]);
    }
    assert forall|i:int|0<=i<s.len() implies (#[trigger] s[i]).1!=x && s[i].2!=x by {
        assert(s.contains(s[i]));
        let t=links(f);
        let j=row(t,s[i]);
        assert(t[j]==s[i]);
        let k=3*(j/3);
        assert(t[k].0!=x && t[k+1].0!=x && t[k+2].0!=x);
    }
    assert forall|i:int|0<=i<r.len() implies (#[trigger] r[i]).0!=x && r[i].1!=x && r[i].2!=x by {
        assert(s[6+i]==r[i]);
    }
    split_fans(a,b,c,d,x,r);
    assert forall|i:int|0<=i<t.len() implies sound(#[trigger] t[i],n) by {
        if i>=12 {assert(t[i]==s[i-6]);}
    }
    pack(g,t,n);
}

proof fn flip_strict(f:Seq<Face>,g:Seq<Face>,r:Seq<Link>,a:i32,b:i32,c:i32,d:i32,n:int)
    requires strict(f,n),quad(a,b,c,d),!touches(r,c,d),!touches(r,d,c),
        layout(f,pair(a,b,c,d)+r),layout(g,pair(c,d,b,a)+r),
    ensures strict(g,n),
{
    let s=pair(a,b,c,d)+r;
    let t=pair(c,d,b,a)+r;
    unpack(f,s,n);
    assert(sound(s[0],n) && sound(s[3],n));
    flip_fans(a,b,c,d,r);
    assert forall|i:int|0<=i<t.len() implies sound(#[trigger] t[i],n) by {
        if i>=6 {assert(t[i]==s[i]);}
    }
    pack(g,t,n);
}
}

verus! {
spec fn corners(t:[i32;3])->Seq<Link> {
    seq![(t[0],t[1],t[2]),(t[1],t[2],t[0]),(t[2],t[0],t[1])]
}

spec fn rotated(t:[i32;3],a:i32,b:i32,c:i32)->bool {
    (t[0],t[1],t[2])==(a,b,c) || (t[0],t[1],t[2])==(b,c,a) || (t[0],t[1],t[2])==(c,a,b)
}

proof fn rotate(t:[i32;3],a:i32,b:i32,c:i32,l:Link)
    requires rotated(t,a,b,c),
    ensures corners(t).contains(l)==corners([a,b,c]).contains(l),
{
    let s=corners(t);
    let u=corners([a,b,c]);
    assert(s.contains(l)==(l==s[0] || l==s[1] || l==s[2]));
    assert(u.contains(l)==(l==u[0] || l==u[1] || l==u[2]));
}

proof fn concat(a:Seq<Link>,b:Seq<Link>,l:Link)
    ensures (a+b).contains(l)==(a.contains(l)||b.contains(l)),
{
    if (a+b).contains(l){
        let i=row(a+b,l);
        if i<a.len(){assert(a[i]==l);}else{assert(b[i-a.len()]==l);}
    }
    if a.contains(l){assert((a+b)[row(a,l)]==l);}
    if b.contains(l){assert((a+b)[a.len()+row(b,l)]==l);}
}

proof fn four(p:[i32;3],q:[i32;3],w:[i32;3],z:[i32;3],r:Seq<Link>,l:Link)
    ensures (corners(p)+corners(q)+corners(w)+corners(z)+r).contains(l)==(
        corners(p).contains(l)||corners(q).contains(l)||corners(w).contains(l)||corners(z).contains(l)||r.contains(l)),
{
    concat(corners(p),corners(q),l);
    concat(corners(p)+corners(q),corners(w),l);
    concat(corners(p)+corners(q)+corners(w),corners(z),l);
    concat(corners(p)+corners(q)+corners(w)+corners(z),r,l);
}

fn split_edit(mut u:[i32;3],mut v:[i32;3],a:i32,b:i32,c:i32,d:i32,x:i32,
    Ghost(f):Ghost<Seq<Face>>,Ghost(r):Ghost<Seq<Link>>,Ghost(n):Ghost<int>)
    ->(out:Option<([i32;3],[i32;3],[i32;3],[i32;3])>)
    requires rotated(u,a,b,c),rotated(v,b,a,d),layout(f,pair(a,b,c,d)+r),
        strict(f,n),0<=x<n,!center(links(f),x),
    ensures out.is_some()==(c!=d),
        out matches Some((p,q,w,z)) ==> forall|g:Seq<Face>|
            #[trigger] layout(g,corners(p)+corners(q)+corners(w)+corners(z)+r) ==> strict(g,n),
{
    if !distinct_tips(c,d){return None;}
    proof {
        let s=pair(a,b,c,d)+r;
        unpack(f,s,n);
        assert(sound(s[0],n) && sound(s[3],n));
        assert(quad(a,b,c,d));
    }
    replace_slot(&mut u,b,x);
    replace_slot(&mut v,b,x);
    let (w,z)=children(b,c,d,x);
    proof {
        assert(rotated(u,a,x,c));
        assert(rotated(v,x,a,d));
        let y=corners(u)+corners(v)+corners(w)+corners(z)+r;
        let t=split(a,b,c,d,x)+r;
        assert forall|l:Link| #![trigger y.contains(l)] #![trigger t.contains(l)]
            y.contains(l)==t.contains(l) by {
            four(u,v,w,z,r,l);
            four([a,x,c],[x,a,d],w,z,r,l);
            rotate(u,a,x,c,l);
            rotate(v,x,a,d,l);
            assert(split(a,b,c,d,x) =~= corners([a,x,c])+corners([x,a,d])+corners(w)+corners(z));
        }
        assert forall|g:Seq<Face>|#[trigger] layout(g,y) implies strict(g,n) by {
            split_strict(f,g,r,a,b,c,d,x,n);
        }
    }
    Some((u,v,w,z))
}

fn flip_edit(a:i32,b:i32,c:i32,d:i32,Ghost(f):Ghost<Seq<Face>>,
    Ghost(r):Ghost<Seq<Link>>,Ghost(n):Ghost<int>)->(out:Option<([i32;3],[i32;3])>)
    requires strict(f,n),layout(f,pair(a,b,c,d)+r),!touches(r,c,d),!touches(r,d,c),
    ensures out.is_some()==(c!=d),
        out matches Some((u,v)) ==> forall|g:Seq<Face>|
            #[trigger] layout(g,corners(u)+corners(v)+r) ==> strict(g,n),
{
    if !distinct_tips(c,d){return None;}
    let (u,v)=flipped(a,b,c,d);
    proof {
        let s=pair(a,b,c,d)+r;
        unpack(f,s,n);
        assert(sound(s[0],n) && sound(s[3],n));
        assert(pair(c,d,b,a) =~= corners(u)+corners(v));
        assert forall|g:Seq<Face>|#[trigger] layout(g,corners(u)+corners(v)+r) implies strict(g,n) by {
            flip_strict(f,g,r,a,b,c,d,n);
        }
    }
    Some((u,v))
}
}

verus! {
// Replace one triangle with the three triangles formed by joining an
// unused vertex to all its corners. No barycentric assumption is needed.
spec fn star(a:i32,b:i32,c:i32,x:i32)->Seq<Link> {
    corners([a,b,x])+corners([b,c,x])+corners([c,a,x])
}

proof fn star_shape(a:i32,b:i32,c:i32,x:i32,v:i32,w:i32)
    requires quad(a,b,c,x),
    ensures ({
        let t=star(a,b,c,x);
        let u=corners([a,b,c]);
        let spoke=(v==x && (w==a || w==b || w==c))||(w==x && (v==a || v==b || v==c));
        &&& rim(u,v,w,true)==rim(t,v,w,true)
        &&& rim(u,v,w,false)==rim(t,v,w,false)
        &&& (hit(t,v,w,true) && hit(t,v,w,false))==spoke
        &&& center(t,v)==(center(u,v)||v==x)
    }),
{
    let t=star(a,b,c,x);
    let u=corners([a,b,c]);
    assert(u[0]==(a,b,c) && u[1]==(b,c,a) && u[2]==(c,a,b));
    assert(t[0]==(a,b,x) && t[1]==(b,x,a) && t[2]==(x,a,b));
    assert(t[3]==(b,c,x) && t[4]==(c,x,b) && t[5]==(x,b,c));
    assert(t[6]==(c,a,x) && t[7]==(a,x,c) && t[8]==(x,c,a));
}

proof fn star_local(a:i32,b:i32,c:i32,x:i32)
    requires quad(a,b,c,x),
    ensures distinct(star(a,b,c,x)),forall|v:i32|#[trigger] connected(star(a,b,c,x),v),
{
    let t=star(a,b,c,x);
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {}
    assert forall|v:i32|#[trigger] connected(t,v) by {
        assert forall|p:spec_fn(i32)->bool|#[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            assert(t[0]==(a,b,x) && t[1]==(b,x,a) && t[2]==(x,a,b));
            assert(t[3]==(b,c,x) && t[4]==(c,x,b) && t[5]==(x,b,c));
            assert(t[6]==(c,a,x) && t[7]==(a,x,c) && t[8]==(x,c,a));
        }
    }
}

proof fn star_fans(a:i32,b:i32,c:i32,x:i32,r:Seq<Link>)
    requires quad(a,b,c,x),fans(corners([a,b,c])+r),
        forall|i:int|0<=i<r.len() ==> (#[trigger] r[i]).0!=x && r[i].1!=x && r[i].2!=x,
    ensures fans(star(a,b,c,x)+r),
{
    let u=corners([a,b,c]);
    let t=star(a,b,c,x);
    star_local(a,b,c,x);
    assert forall|v:i32,w:i32,o:bool| #[trigger] rim(u,v,w,o)==rim(t,v,w,o) by {
        star_shape(a,b,c,x,v,w);
    }
    assert forall|v:i32,w:i32| #[trigger] touches(r,v,w) implies !(hit(t,v,w,true) && hit(t,v,w,false)) by {
        star_shape(a,b,c,x,v,w);
    }
    assert forall|v:i32| #[trigger] center(t,v) && center(r,v) implies center(u,v) by {
        star_shape(a,b,c,x,v,v);
    }
    replace(u,t,r);
}

fn poke_edit(t:[i32;3],x:i32,Ghost(f):Ghost<Seq<Face>>,Ghost(r):Ghost<Seq<Link>>,
    Ghost(n):Ghost<int>)->(out:[[i32;3];3])
    requires strict(f,n),layout(f,corners(t)+r),0<=x<n,
        forall|i:int|0<=i<f.len() ==> (#[trigger] f[i]).v0!=x && f[i].v1!=x && f[i].v2!=x,
    ensures forall|g:Seq<Face>| #[trigger] layout(g,corners(out[0])+corners(out[1])+corners(out[2])+r) ==> strict(g,n),
{
    let out=inset(t,x);
    proof {
        let (a,b,c)=(t[0],t[1],t[2]);
        let s=corners(t)+r;
        let y=star(a,b,c,x)+r;
        unpack(f,s,n);
        assert forall|i:int|0<=i<s.len() implies (#[trigger] s[i]).0!=x && s[i].1!=x && s[i].2!=x by {
            assert(s.contains(s[i]));
            assert(links(f).contains(s[i]));
            let j=row(links(f),s[i]);
            assert(links(f)[j]==s[i]);
            assert(f[j/3].v0!=x);
        }
        assert(sound(s[0],n));
        assert forall|i:int|0<=i<r.len() implies (#[trigger] r[i]).0!=x && r[i].1!=x && r[i].2!=x by {
            assert(s[3+i]==r[i]);
        }
        assert(t =~= [a,b,c]);
        star_fans(a,b,c,x,r);
        assert forall|i:int|0<=i<y.len() implies sound(#[trigger] y[i],n) by {
            if i>=9 {assert(y[i]==s[i-6]);}
        }
        assert forall|g:Seq<Face>| #[trigger] layout(g,y) implies strict(g,n) by {
            pack(g,y,n);
        }
    }
    out
}
}
