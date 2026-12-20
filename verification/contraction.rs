//! Interior edge contraction. Remove (a,b,c) and (b,a,d), then
//! relabel a to b on every surviving corner. No degree bound.
use crate::strict::Link;
use crate::fans::*;
use crate::interior::*;
use crate::patch::*;
use vstd::{prelude::*,set_lib::*};

verus! {
type Color=spec_fn(i32)->bool;

// On a cycle a coloring cannot change in only one direction. Count
// the two endpoint sets of the links whose starting color is true.
proof fn monotone(s:Seq<Link>,v:i32,p:Color)
    requires fans(s),forall|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v && p(s[i].1) ==> p(s[i].2),
    ensures uncut(s,v,p),
{
    let all=set_int_range(0,s.len() as int);
    lemma_int_range(0,s.len() as int);
    let rows=all.filter(|i:int|s[i].0==v && p(s[i].1));
    let start=|i:int|s[i].1;
    let end=|i:int|s[i].2;
    assert forall|i:int,j:int|rows.contains(i) && rows.contains(j) && start(i)==start(j) implies i==j by {}
    assert forall|i:int,j:int|rows.contains(i) && rows.contains(j) && end(i)==end(j) implies i==j by {}
    lemma_map_size(rows,rows.map(start),start);
    lemma_map_size(rows,rows.map(end),end);
    assert forall|i:int|#[trigger] rows.contains(i) implies rows.map(start).contains(end(i)) by {
        assert(balanced(s,i));
        let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[i].0 && s[j].1==s[i].2;
        assert(rows.contains(j));
    }
    assert(rows.map(end).subset_of(rows.map(start)));
    assert forall|k:int|0<=k<s.len() && (#[trigger] s[k]).0==v implies p(s[k].1)==p(s[k].2) by {
        if p(s[k].2) {
            assert(balanced(s,k));
            let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[k].0 && s[j].1==s[k].2;
            assert(rows.contains(j));
            assert(rows.map(start).contains(end(k)));
            if !rows.map(end).contains(end(k)) {
                rows.map(end).lemma_subset_not_in_lt(rows.map(start),end(k));
            }
            let m=choose|m:int|rows.contains(m) && end(m)==end(k);
            assert(m==k);
        }
    }
}

spec fn rename(x:i32,a:i32,b:i32)->i32 {if x==a {b}else{x}}

spec fn changed(t:Link,a:i32,b:i32)->Link {
    (rename(t.0,a,b),rename(t.1,a,b),rename(t.2,a,b))
}

spec fn remap(r:Seq<Link>,a:i32,b:i32)->Seq<Link> {
    Seq::new(r.len(),|i:int|changed(r[i],a,b))
}

spec fn neighborhood(s:Seq<Link>,a:i32,b:i32,c:i32,d:i32)->bool {
    forall|x:i32| #[trigger] touches(s,a,x) && #[trigger] touches(s,b,x) ==> x==c || x==d
}

// The remainder has exactly the reverse boundary of the missing patch.
proof fn complement(u:Seq<Link>,r:Seq<Link>,v:i32,x:i32,o:bool)
    requires fans(u+r),
    ensures rim(u,v,x,o)==rim(r,v,x,!o),hit(u,v,x,o) ==> !hit(r,v,x,o),
{
    join(u,r,v,x,o);
    join(u,r,v,x,!o);
    if hit(u+r,v,x,o){balance(u+r,v,x,o);}
    if hit(u+r,v,x,!o){balance(u+r,v,x,!o);}
    if hit(r,v,x,o){separate(u,r,v,x,o);}
    if hit(r,v,x,!o){separate(u,r,v,x,!o);}
}

spec fn supported(s:Seq<Link>,a:i32,b:i32,c:i32,d:i32)->bool {
    &&& neighborhood(s,a,b,c,d)
    &&& forall|v:i32,x:i32| #[trigger] touches(s,v,x) ==> touches(s,x,v)
}

proof fn expose(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,v:i32,x:i32,o:bool)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),
    ensures ({
        let u=pair(a,b,c,d);
        &&& hit(r,v,x,o) ==> touches(u+r,v,x) && !hit(u,v,x,o)
        &&& rim(r,v,x,o)==(if o {sides(a,b,c,d,x,v)}else{sides(a,b,c,d,v,x)})
        &&& hit(r,v,x,o) ==> !(v==a && x==b) && !(v==b && x==a)
    }),
{
    let u=pair(a,b,c,d);
    join(u,r,v,x,o);
    complement(u,r,v,x,o);
    complement(u,r,v,x,!o);
    pair_shape(a,b,c,d,v,x);
}

// The only edges that could coalesce are at common neighbors. The
// removed faces use complementary slots there, leaving no collision.
proof fn collision(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,v:i32,x:i32,w:i32,y:i32,o:bool)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),supported(pair(a,b,c,d)+r,a,b,c,d),
        hit(r,v,x,o),hit(r,w,y,o),v!=x,w!=y,
        rename(v,a,b)==rename(w,a,b),rename(x,a,b)==rename(y,a,b),
    ensures v==w,x==y,
{
    let u=pair(a,b,c,d);
    expose(a,b,c,d,r,v,x,o);
    expose(a,b,c,d,r,w,y,o);
    if v!=w {
        assert(x==y);
        assert(touches(u+r,a,x) && touches(u+r,b,x));
        assert(x==c || x==d);
        pair_shape(a,b,c,d,v,x);
        pair_shape(a,b,c,d,w,y);
    }
    if x!=y {
        assert(touches(u+r,a,v) && touches(u+r,b,v));
        assert(v==c || v==d);
        pair_shape(a,b,c,d,v,x);
        pair_shape(a,b,c,d,w,y);
    }
}

proof fn unique_after(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,n:int)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),supported(pair(a,b,c,d)+r,a,b,c,d),bounded(r,n),
    ensures distinct(remap(r,a,b)),
{
    let s=pair(a,b,c,d)+r;
    let t=remap(r,a,b);
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {
        assert(s[6+i]==r[i] && s[6+j]==r[j]);
        let (v,x,y)=r[i];
        let (w,h,k)=r[j];
        if t[i].1==t[j].1 {collision(a,b,c,d,r,v,x,w,h,true);}
        else {collision(a,b,c,d,r,v,y,w,k,false);}
    }
}

proof fn mapped_hit(r:Seq<Link>,a:i32,b:i32,v:i32,x:i32,o:bool)
    requires hit(r,v,x,o),
    ensures hit(remap(r,a,b),rename(v,a,b),rename(x,a,b),o),
{
    let j=choose|j:int|0<=j<r.len() && (#[trigger] r[j]).0==v && (if o {r[j].1}else{r[j].2})==x;
    assert(remap(r,a,b)[j]==changed(r[j],a,b));
}

proof fn other_side(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,v:i32,x:i32,o:bool)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),hit(r,v,x,o),
    ensures hit(remap(r,a,b),rename(v,a,b),rename(x,a,b),!o),
{
    if hit(r,v,x,!o){mapped_hit(r,a,b,v,x,!o);return;}
    expose(a,b,c,d,r,v,x,o);
    let w=if v==a {b}else if v==b {a}else{v};
    let y=if x==a {b}else if x==b {a}else{x};
    expose(a,b,c,d,r,w,y,!o);
    assert(rim(r,w,y,!o));
    mapped_hit(r,a,b,w,y,!o);
}

proof fn balance_after(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),
    ensures forall|i:int|0<=i<r.len() ==> #[trigger] balanced(remap(r,a,b),i),
{
    let t=remap(r,a,b);
    assert forall|i:int|0<=i<r.len() implies #[trigger] balanced(t,i) by {
        let (v,x,y)=r[i];
        other_side(a,b,c,d,r,v,x,true);
        other_side(a,b,c,d,r,v,y,false);
    }
}
}

verus! {
// At a, the deleted path was d -> b -> c. Coloring b like c
// leaves only d -> b able to change color, impossible on a cycle.
proof fn tips(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,p:Color,n:int)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),uncut(remap(r,a,b),b,p),bounded(r,n),
    ensures p(c)==p(d),
{
    let s=pair(a,b,c,d)+r;
    let q=|x:i32|if x==b {p(c)}else{p(x)};
    let color=|x:i32|q(x)==p(c);
    assert forall|i:int|0<=i<s.len() && (#[trigger] s[i]).0==a && color(s[i].1)
        implies color(s[i].2) by {
        if i>=6 {
            let (_,x,y)=s[i];
            assert(r[i-6]==s[i]);
            expose(a,b,c,d,r,a,x,true);
            expose(a,b,c,d,r,a,y,false);
            assert(remap(r,a,b)[i-6]==changed(s[i],a,b));
            // Neither neighbor is the center in a valid triangle.
            assert(x!=a && y!=a);
        }
    }
    monotone(s,a,color);
    assert(s[4]==(a,d,b));
}

spec fn pull(a:i32,b:i32,c:i32,v:i32,p:Color)->Color {
    |x:i32| if v==b && (x==a || x==b){p(c)}else{p(rename(x,a,b))}
}

proof fn back_color(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,n:int,v:i32,p:Color)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),bounded(r,n),uncut(remap(r,a,b),v,p),
    ensures ({
        let q=pull(a,b,c,v,p);
        &&& forall|w:i32| #[trigger] rename(w,a,b)==v ==> uncut(pair(a,b,c,d)+r,w,q)
        &&& forall|i:int|0<=i<r.len() && (#[trigger] remap(r,a,b)[i]).0==v ==>
            q(r[i].1)==p(remap(r,a,b)[i].1) && q(r[i].2)==p(remap(r,a,b)[i].2)
    }),
{
    let s=pair(a,b,c,d)+r;
    let t=remap(r,a,b);
    let q=pull(a,b,c,v,p);
    if v==b {tips(a,b,c,d,r,p,n);}
    assert forall|i:int|0<=i<r.len() && (#[trigger] t[i]).0==v implies
            q(r[i].1)==p(t[i].1) && q(r[i].2)==p(t[i].2) by {
        let (w,x,y)=r[i];
        expose(a,b,c,d,r,w,x,true);
        expose(a,b,c,d,r,w,y,false);
    }
    assert forall|w:i32| #[trigger] rename(w,a,b)==v implies uncut(s,w,q) by {
        assert forall|i:int|0<=i<s.len() && (#[trigger] s[i]).0==w implies q(s[i].1)==q(s[i].2) by {
            if i>=6 {
                assert(r[i-6]==s[i]);
                assert(t[i-6]==changed(s[i],a,b));
            }
        }
    }
}

proof fn connected_after(a:i32,b:i32,c:i32,d:i32,r:Seq<Link>,n:int)
    requires quad(a,b,c,d),fans(pair(a,b,c,d)+r),bounded(r,n),
    ensures forall|v:i32| #[trigger] connected(remap(r,a,b),v),
{
    let s=pair(a,b,c,d)+r;
    let t=remap(r,a,b);
    assert forall|v:i32| #[trigger] connected(t,v) by {
        assert forall|p:Color| #[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            back_color(a,b,c,d,r,n,v,p);
            let q=pull(a,b,c,v,p);
            assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
                && t[i].0==v && t[j].0==v implies p(t[i].1)==p(t[j].1) by {
                let w=r[i].0;
                let z=r[j].0;
                assert(s[6+i]==r[i] && s[6+j]==r[j]);
                assert(uncut(s,w,q) && uncut(s,z,q));
                constant(s,w,q,r[i].1);
                constant(s,z,q,r[j].1);
                if w!=z {
                    assert(s[0]==(a,b,c) && s[1]==(b,c,a));
                    constant(s,w,q,c);
                    constant(s,z,q,c);
                }
            }
        }
    }
}
}

use crate::strict::{strict,links};
use crate::adjacency::Face;
use crate::collapse_topology::{adjacent,valid,other,permitted,shared_edges,replace_slot};
verus! {
proof fn symmetry(f:Seq<Face>,s:Seq<Link>,v:i32,x:i32)
    requires layout(f,s),touches(s,v,x),
    ensures touches(s,x,v),
{
    let o=hit(s,v,x,true);
    let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==v && (if o {s[i].1}else{s[i].2})==x;
    assert(s.contains(s[i]));
    let t=links(f);
    assert(t.contains(s[i]));
    let j=row(t,s[i]);
    assert(t[j]==s[i]);
    let k=3*(j/3);
    let l=if o {k+(j+1)%3}else{k+(j+2)%3};
    assert(t[l].0==x && (if o {t[l].2}else{t[l].1})==v);
    assert(t.contains(t[l]));
    assert(s.contains(t[l]));
    assert(s[row(s,t[l])]==t[l]);
}

proof fn contract(f:Seq<Face>,g:Seq<Face>,n:int,a:i32,b:i32,c:i32,d:i32,r:Seq<Link>)
    requires strict(f,n),layout(f,pair(a,b,c,d)+r),c!=d,
        neighborhood(pair(a,b,c,d)+r,a,b,c,d),layout(g,remap(r,a,b)),
    ensures strict(g,n),
{
    let s=pair(a,b,c,d)+r;
    let t=remap(r,a,b);
    unpack(f,s,n);
    assert(sound(s[0],n) && sound(s[3],n));
    assert(quad(a,b,c,d));
    assert forall|v:i32,x:i32| #[trigger] touches(s,v,x) implies touches(s,x,v) by {
        symmetry(f,s,v,x);
    }
    assert forall|i:int|0<=i<r.len() implies sound(#[trigger] r[i],n) by {
        assert(s[6+i]==r[i]);
    }
    unique_after(a,b,c,d,r,n);
    balance_after(a,b,c,d,r);
    connected_after(a,b,c,d,r,n);
    assert forall|i:int|0<=i<t.len() implies sound(#[trigger] t[i],n) by {
        let (v,x,y)=r[i];
        expose(a,b,c,d,r,v,x,true);
        expose(a,b,c,d,r,v,y,false);
        // A triangle containing a and b in the last two slots would
        // also have the removed edge in another rotation of that face.
        if (x==a && y==b) || (x==b && y==a) {
            assert(s[6+i]==r[i]);
            assert(s.contains(r[i]));
            let u=links(f);
            assert(u.contains(r[i]));
            let j=row(u,r[i]);
            let k=3*(j/3)+(j+1)%3;
            assert(u[k]==(x,y,v));
            assert(u.contains(u[k]));
            assert(s.contains(u[k]));
            let m=row(s,u[k]);
            assert(s[m]==(x,y,v));
            assert(s[0]==(a,b,c) && s[3]==(b,a,d));
            assert(m==0 || m==3);
            assert(s[2]==(c,a,b) && s[5]==(d,b,a));
            assert(s[6+i]==r[i]);
            assert(false);
        }
    }
    pack(g,t,n);
}

spec fn complete(s:Seq<Link>,es:Seq<[i32;4]>,ids:Seq<i32>,parts:(&[i32],&[i32],&[i32]),a:i32,b:i32)->bool {
    &&& forall|x:i32| #[trigger] touches(s,a,x) ==> adjacent(es,ids,a,x)
    &&& forall|x:i32| #[trigger] touches(s,b,x) ==> adjacent(es,parts.0@,b,x)
        || adjacent(es,parts.1@,b,x) || adjacent(es,parts.2@,b,x)
}

// Other edit guards can refuse additional cases. The common-neighbor
// guard alone suffices for the strict vertex-link property.
fn checked_contraction(es:&[[i32;4]],ids:&[i32],parts:(&[i32],&[i32],&[i32]),v:[i32;4],
    Ghost(f):Ghost<Seq<Face>>,Ghost(r):Ghost<Seq<Link>>,Ghost(n):Ghost<int>)->(ok:bool)
    requires valid(es@,ids@),valid(es@,parts.0@),valid(es@,parts.1@),valid(es@,parts.2@),
        strict(f,n),layout(f,pair(v[0],v[1],v[2],v[3])+r),
        complete(pair(v[0],v[1],v[2],v[3])+r,es@,ids@,parts,v[0],v[1]),
    ensures ok ==> forall|g:Seq<Face>| #[trigger] layout(g,remap(r,v[0],v[1])) ==> strict(g,n),
        ok==(v[2]!=v[3] && forall|i:int|0<=i<ids.len() ==> permitted(es@,#[trigger] ids@[i],parts,v)),
{
    let [a,b,c,d]=v;
    if c==d || shared_edges(es,ids,parts,v).is_none(){return false;}
    proof {
        let s=pair(a,b,c,d)+r;
        unpack(f,s,n);
        assert forall|x:i32| #[trigger] touches(s,a,x) && #[trigger] touches(s,b,x) implies x==c || x==d by {
            let j=choose|j:int|0<=j<ids.len() && other(es@[#[trigger] ids@[j] as int],a)==x;
            assert(permitted(es@,ids@[j],parts,v));
            assert(x!=b) by {
                let o=hit(s,b,x,true);
                let i=choose|i:int|0<=i<s.len() && (#[trigger] s[i]).0==b && (if o {s[i].1}else{s[i].2})==x;
                assert(sound(s[i],n));
            }
        }
        assert forall|g:Seq<Face>| #[trigger] layout(g,remap(r,a,b)) implies strict(g,n) by {
            contract(f,g,n,a,b,c,d,r);
        }
    }
    true
}

fn relabel(mut t:[i32;3],a:i32,b:i32)->(out:[i32;3])
    requires t[0]!=t[1],t[0]!=t[2],t[1]!=t[2],
    ensures (out[0],out[1],out[2])==changed((t[0],t[1],t[2]),a,b),
{
    replace_slot(&mut t,a,b);
    t
}
}
