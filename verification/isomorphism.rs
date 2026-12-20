//! Relabeling vertices and reversing all faces preserve single-fan topology.
//! Only used IDs need an inverse. Compaction discards every other ID.
use crate::adjacency::Face;
use crate::strict::*;
use crate::fans::*;
use crate::topology_edits::*;
use vstd::prelude::*;

verus! {
type Rename=spec_fn(i32)->i32;

spec fn slot(i:int,flip:bool)->int {
    if flip {3*(i/3)+2-i%3}else{i}
}

proof fn inverse(i:int,n:int,flip:bool)
    requires 0<=i<3*n,
    ensures 0<=slot(i,flip)<3*n,slot(slot(i,flip),flip)==i,
        slot(i,flip)/3==i/3,slot(i,flip)%3==(if flip {2-i%3}else{i%3}),
{}

spec fn image(x:Link,h:Rename,flip:bool)->Link {
    if flip {(h(x.0),h(x.2),h(x.1))}else{(h(x.0),h(x.1),h(x.2))}
}

spec fn maps(s:Seq<Link>,t:Seq<Link>,h:Rename,flip:bool)->bool {
    s.len()==t.len() && s.len()%3==0 &&
    forall|i:int|0<=i<s.len() ==> t[slot(i,flip)]==image(#[trigger] s[i],h,flip)
}

proof fn transport(s:Seq<Link>,t:Seq<Link>,h:Rename,g:Rename,flip:bool)
    requires fans(s),maps(s,t,h,flip),maps(t,s,g,flip),
    ensures fans(t),
{
    let n=s.len() as int/3;
    assert forall|i:int|0<=i<t.len() implies #[trigger] balanced(t,i) by {
        inverse(i,n,flip);
        let a=slot(i,flip);
        assert(balanced(s,a));
        let b=choose|b:int|0<=b<s.len() && (#[trigger] s[b]).0==s[a].0 && s[b].1==s[a].2;
        let c=choose|c:int|0<=c<s.len() && (#[trigger] s[c]).0==s[a].0 && s[c].2==s[a].1;
        inverse(b,n,flip);
        inverse(c,n,flip);
        assert(t[slot(b,flip)]==image(s[b],h,flip));
        assert(t[slot(c,flip)]==image(s[c],h,flip));
    }
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {
        inverse(i,n,flip);
        inverse(j,n,flip);
        assert(s[slot(i,flip)]==image(t[i],g,flip));
        assert(s[slot(j,flip)]==image(t[j],g,flip));
    }
    assert forall|v:i32| #[trigger] connected(t,v) by {
        assert(connected(s,g(v)));
        assert forall|p:spec_fn(i32)->bool| #[trigger] uncut(t,v,p) implies
            forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
            if h(g(v))==v {
                let q=|x:i32|p(h(x));
                assert forall|k:int|0<=k<s.len() && (#[trigger] s[k]).0==g(v) implies
                    q(s[k].1)==q(s[k].2) by {
                    inverse(k,n,flip);
                    assert(t[slot(k,flip)]==image(s[k],h,flip));
                }
                assert(uncut(s,g(v),q));
                assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
                    && t[i].0==v && t[j].0==v implies p(t[i].1)==p(t[j].1) by {
                    inverse(i,n,flip);
                    inverse(j,n,flip);
                    let a=slot(i,flip);
                    let b=slot(j,flip);
                    assert(q(s[a].1)==q(s[b].1));
                    assert(t[i]==image(s[a],h,flip));
                    assert(t[j]==image(s[b],h,flip));
                }
            }else{
                assert forall|i:int|0<=i<t.len() implies (#[trigger] t[i]).0!=v by {
                    inverse(i,n,flip);
                    assert(t[i]==image(s[slot(i,flip)],h,flip));
                }
            }
        }
    }
}
}

verus! {
proof fn equivalent(f:Seq<Face>,t:Seq<Face>,n:int,m:int,h:Rename,g:Rename,flip:bool)
    requires maps(links(f),links(t),h,flip),maps(links(t),links(f),g,flip),
        valid_faces(f,n)==valid_faces(t,m),
    ensures strict(f,n)==strict(t,m),
{
    characterization(f,n);
    characterization(t,m);
    if fans(links(f)) {transport(links(f),links(t),h,g,flip);}
    if fans(links(t)) {transport(links(t),links(f),g,h,flip);}
}

proof fn flip_map(f:Seq<Face>,t:Seq<Face>)
    requires f.len()==t.len(),forall|i:int|0<=i<t.len() ==> #[trigger] t[i]==reverse(f[i]),
    ensures maps(links(f),links(t),|x:i32|x,true),
{
    assert forall|i:int|0<=i<links(f).len() implies
        links(t)[slot(i,true)]==image(#[trigger] links(f)[i],|x:i32|x,true) by {
        inverse(i,f.len() as int,true);
        assert(t[i/3]==reverse(f[i/3]));
    }
}

fn reverse_strict(f:&mut [Face],n:usize)
    ensures strict(old(f)@,n as int)==strict(final(f)@,n as int),
{
    reverse_all(f);
    proof {
        flip_map(old(f)@,f@);
        assert forall|i:int|0<=i<f.len() implies #[trigger] old(f)@[i]==reverse(f@[i]) by {}
        flip_map(f@,old(f)@);
        assert(valid_faces(old(f)@,n as int)==valid_faces(f@,n as int));
        equivalent(old(f)@,f@,n as int,n as int,|x:i32|x,|x:i32|x,true);
    }
}

spec fn back(m:Seq<i32>,y:i32)->i32 {
    (choose|x:int| 0<=x<m.len() && #[trigger] m[x]==y) as i32
}

proof fn restore<T>(f:Seq<Face>,v:Seq<T>,out:Seq<T>,t:Seq<Face>,m:Seq<i32>,x:i32)
    requires compacted(f,v,out,t,m),v.len()<=i32::MAX,0<=x<v.len(),used(f,f.len() as int,x as int),
    ensures back(m,m[x as int])==x,
{
    let flags=Seq::new(v.len(),|j:int|used(f,f.len() as int,j));
    assert(flags[x as int]);
    assert(0<=m[x as int]);
    let j=choose|j:int|0<=j<m.len() && #[trigger] m[j]==m[x as int];
    assert(flags[j]);
    assert(j==x);
}

fn compact_strict<T:Copy>(f:&[Face],v:&[T])->(r:(Vec<T>,Vec<Face>))
    requires v.len()<=i32::MAX,forall|i:int|0<=i<f.len() ==> bounded(#[trigger] f@[i],v.len() as int),
    ensures strict(f@,v.len() as int)==strict(r.1@,r.0.len() as int),
{
    let (out,t)=compact(f,v);
    proof {
        let m=choose|m:Seq<i32>|compacted(f@,v@,out@,t@,m);
        let h=|x:i32|m[x as int];
        let g=|y:i32|back(m,y);
        let s=links(f@);
        let u=links(t@);
        assert forall|i:int|0<=i<s.len() implies
            u[i]==image(#[trigger] s[i],h,false) && s[i]==image(u[i],g,false) by {
            let a=f@[i/3];
            assert(t@[i/3]==renamed(a,m));
            restore(f@,v@,out@,t@,m,a.v0);
            restore(f@,v@,out@,t@,m,a.v1);
            restore(f@,v@,out@,t@,m,a.v2);
        }
        assert(maps(s,u,h,false));
        assert forall|i:int|0<=i<u.len() implies s[i]==image(#[trigger] u[i],g,false) by {}
        assert forall|i:int|0<=i<f.len() implies valid(#[trigger] f@[i],v.len() as int)==valid(t@[i],out.len() as int) by {assert(t@[i]==renamed(f@[i],m));}
        assert(valid_faces(f@,v.len() as int)==valid_faces(t@,out.len() as int));
        equivalent(f@,t@,v.len() as int,out.len() as int,h,g,false);
    }
    (out,t)
}
}

use crate::append::{append,joined,shifted};
verus! {
spec fn segment(s:Seq<Link>,t:Seq<Link>,k:int)->bool {
    0<=k && k+s.len()<=t.len() &&
        forall|i:int|0<=i<s.len() ==> t[k+i]==#[trigger] s[i]
}

proof fn lift_balance(s:Seq<Link>,t:Seq<Link>,k:int,i:int)
    requires segment(s,t,k),fans(s),k<=i<k+s.len(),
    ensures balanced(t,i),
{
    assert(balanced(s,i-k));
    let j=choose|j:int|0<=j<s.len() && (#[trigger] s[j]).0==s[i-k].0 && s[j].1==s[i-k].2;
    let l=choose|l:int|0<=l<s.len() && (#[trigger] s[l]).0==s[i-k].0 && s[l].2==s[i-k].1;
    assert(t[k+j]==s[j] && t[k+l]==s[l]);
}

proof fn lift_fan(s:Seq<Link>,t:Seq<Link>,k:int,v:i32)
    requires segment(s,t,k),fans(s),
        forall|i:int|0<=i<t.len() && (#[trigger] t[i]).0==v ==> k<=i<k+s.len(),
    ensures connected(t,v),
{
    assert(connected(s,v));
    assert forall|p:spec_fn(i32)->bool| #[trigger] uncut(t,v,p) implies
        forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
        && t[i].0==v && t[j].0==v ==> p(t[i].1)==p(t[j].1) by {
        assert(uncut(s,v,p));
        assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len()
            && t[i].0==v && t[j].0==v implies p(t[i].1)==p(t[j].1) by {
            assert(t[i]==s[i-k] && t[j]==s[j-k]);
        }
    }
}

proof fn disjoint(s:Seq<Link>,u:Seq<Link>,t:Seq<Link>,base:int)
    requires segment(s,t,0),segment(u,t,s.len() as int),s.len()+u.len()==t.len(),
        fans(s),fans(u),forall|i:int|0<=i<t.len() ==> ((#[trigger] t[i]).0<base)==(i<s.len()),
    ensures fans(t),
{
    let k=s.len() as int;
    assert forall|i:int|0<=i<t.len() implies #[trigger] balanced(t,i) by {
        if i<k {lift_balance(s,t,0,i);}else{lift_balance(u,t,k,i);}
    }
    assert forall|i:int,j:int| #![trigger t[i],t[j]] 0<=i<t.len() && 0<=j<t.len() &&
        t[i].0==t[j].0 && (t[i].1==t[j].1 || t[i].2==t[j].2) implies i==j by {
        if i<k {assert(s[i]==t[i] && s[j]==t[j]);}
        else{assert(u[i-k]==t[i] && u[j-k]==t[j]);}
    }
    assert forall|v:i32| #[trigger] connected(t,v) by {
        if v<base {lift_fan(s,t,0,v);}else{lift_fan(u,t,k,v);}
    }
}

proof fn preserve_append(a:Seq<Face>,b:Seq<Face>,o:Seq<Face>,base:int,n:int)
    requires 0<=base,0<=n,base+n<=i32::MAX,strict(a,base),strict(b,n),joined(a,b,o,base,n),
    ensures strict(o,base+n),
{
    characterization(a,base);
    characterization(b,n);
    characterization(o,base+n);
    let s=links(a);
    let t=links(o);
    let r=links(b);
    let k=s.len() as int;
    let u=t.skip(k);
    let h=|x:i32|(base+x) as i32;
    let g=|x:i32|(x-base) as i32;
    assert forall|i:int|0<=i<o.len() implies valid(#[trigger] o[i],base+n) by {
        if i<a.len(){assert(valid(a[i],base));}
        else{assert(o[i]==o[a.len()+(i-a.len())]);assert(shifted(o[i],b[i-a.len()],base));assert(valid(b[i-a.len()],n));}
    }
    assert forall|i:int|0<=i<s.len() implies t[i]==#[trigger] s[i] && t[i].0<base by {
        assert(o[i/3]==a[i/3]);
    }
    assert forall|i:int|0<=i<r.len() implies
        u[i]==image(#[trigger] r[i],h,false) && r[i]==image(u[i],g,false) && base<=u[i].0 by {
        assert((k+i)/3==a.len()+i/3 && (k+i)%3==i%3);
        assert(shifted(o[a.len()+i/3],b[i/3],base));
        assert(valid(b[i/3],n));
        assert(t[k+i]==u[i]);
    }
    assert forall|i:int|0<=i<u.len() implies r[i]==image(#[trigger] u[i],g,false) by {
        assert(u[i]==image(r[i],h,false));
    }
    transport(r,u,h,g,false);
    assert forall|i:int|0<=i<t.len() implies ((#[trigger] t[i]).0<base)==(i<k) by {
        if i<k {assert(s[i]==t[i]);}else{assert(u[i-k]==image(r[i-k],h,false));}
    }
    disjoint(s,u,t,base);
}

fn copy_strict<T:Copy>(vertices:&mut Vec<T>,faces:&mut Vec<Face>,v:&[T],src:&[Face])
    requires strict(old(faces)@,old(vertices).len() as int),strict(src@,v.len() as int),
    ensures strict(final(faces)@,final(vertices).len() as int),
{
    if append(vertices,faces,v,src) {
        proof {preserve_append(old(faces)@,src@,faces@,old(vertices).len() as int,v.len() as int);}
    }
}
}
