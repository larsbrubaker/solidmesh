//! Clipper 6 output topology. The point payload is opaque here. A splice
//! exchanges two successor links, joining rings or cutting one in two.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy, Debug)]
pub(super) struct Node<P> {
    pub idx: i32,
    pub pt: P,
    pub next: usize,
    pub prev: usize,
}

#[cfg(verus_keep_ghost)]
verus! {
pub(super) open spec fn linked<P>(s:Seq<Node<P>>,i:int)->bool {
    &&& 0<=i<s.len()
    &&& s[i].next<s.len() && s[i].prev<s.len()
    &&& s[s[i].next as int].prev==i && s[s[i].prev as int].next==i
}

pub(super) open spec fn cycle<P>(s:Seq<Node<P>>,p:Seq<usize>,start:usize)->bool {
    &&& 0<p.len()<=s.len() && p[0]==start && p.no_duplicates()
    &&& forall|j:int| 0<=j<p.len() ==> {
        let i=#[trigger] p[j] as int;
        &&& linked(s,i)
        &&& s[i].next==(if j+1<p.len(){p[j+1]}else{start})
    }
}
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires a<old(s).len(),b<old(s).len(),old(s)@[a as int].next<old(s).len(),old(s)@[b as int].next<old(s).len(),
    ensures final(s).len()==old(s).len(),
        final(s)@[a as int].next==old(s)@[b as int].next,
        final(s)@[b as int].next==old(s)@[a as int].next,
        forall|i:int| 0<=i<old(s).len() ==> {
            let t=#[trigger] final(s)@[i];
            let x=old(s)@[a as int].next;
            let y=old(s)@[b as int].next;
            &&& t.idx==old(s)@[i].idx && t.pt==old(s)@[i].pt
            &&& t.next==(if i==a {y} else if i==b {x} else {old(s)@[i].next})
            &&& t.prev==(if i==x {b} else if i==y {a} else {old(s)@[i].prev})
        },
        linked(old(s)@,a as int) && linked(old(s)@,b as int) ==> (
            forall|i:int| 0<=i<old(s).len() && #[trigger] linked(old(s)@,i) ==> linked(final(s)@,i)),
))]
pub(super) fn splice<P: Copy>(s: &mut [Node<P>], a: usize, b: usize) {
    let x = s[a].next;
    let y = s[b].next;
    s[a].next = y;
    s[b].next = x;
    s[y].prev = a;
    s[x].prev = b;
}

#[cfg_attr(verus_keep_ghost,verus_spec(
    requires i<old(s).len(),linked(old(s)@,i as int),
    ensures final(s).len()==old(s).len(),
        forall|j:int| 0<=j<old(s).len() && j!=i && #[trigger] linked(old(s)@,j) ==>
            linked(final(s)@,j) && final(s)@[j].next!=i && final(s)@[j].prev!=i,
        forall|j:int| 0<=j<old(s).len() ==> {
            let x=#[trigger] final(s)@[j];
            &&& x.pt==old(s)@[j].pt && x.idx==old(s)@[j].idx
            &&& x.next==(if j==old(s)@[i as int].prev {old(s)@[i as int].next}else{old(s)@[j].next})
            &&& x.prev==(if j==old(s)@[i as int].next {old(s)@[i as int].prev}else{old(s)@[j].prev})
        },
))]
pub(super) fn bypass<P: Copy>(s: &mut [Node<P>], i: usize) {
    let (a, b) = (s[i].prev, s[i].next);
    s[a].next = b;
    s[b].prev = a;
}

#[cfg_attr(verus_keep_ghost,verus_spec(n =>
    ensures n<=s.len(),
        forall|p:Seq<usize>| #[trigger] cycle(s@,p,start) ==> n==p.len(),
))]
pub(super) fn count<P: Copy>(s: &[Node<P>], start: usize) -> usize {
    let mut i = start;
    let mut k = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant k<=s.len(),
            forall|p:Seq<usize>| #[trigger] cycle(s@,p,start) ==> k<p.len() && i==p[k as int],
        decreases s.len()-k
    ))]
    while k < s.len() {
        if i >= s.len() {
            return 0;
        }
        let next = s[i].next;
        if next >= s.len() || s[next].prev != i {
            return 0;
        }
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|p:Seq<usize>| #[trigger] cycle(s@,p,start) implies
                (next==start)==(k+1==p.len()) && (k+1<p.len() ==> next==p[k+1]) by {
                assert(p[k as int]==i);
                if k+1<p.len(){ assert(p[k+1]!=p[0]); }
            }
        }
        k += 1;
        if next == start {
            return k;
        }
        i = next;
    }
    0
}

#[cfg(verus_keep_ghost)]
verus! {
spec fn flipped<P>(x:Node<P>)->Node<P>{
    Node{pt:x.pt,idx:x.idx,next:x.prev,prev:x.next}
}
pub(super) closed spec fn changed<P>(before:Seq<Node<P>>,after:Seq<Node<P>>,p:Seq<usize>,k:int)->bool {
    &&& after.len()==before.len()
    &&& forall|j:int| 0<=j<p.len() ==> {
        let a=#[trigger] p[j] as int;
        after[a]==if j<k {flipped(before[a])}else{before[a]}
    }
    &&& forall|i:usize| i<before.len() && !p.contains(i) ==> #[trigger] after[i as int]==before[i as int]
}
}

// Validate first so a broken chain cannot leave half a ring reversed.
#[cfg_attr(verus_keep_ghost,verus_spec(ok =>
    ensures final(s).len()==old(s).len(),
        forall|p:Seq<usize>| #[trigger] cycle(old(s)@,p,start) ==> ok &&
            changed(old(s)@,final(s)@,p,p.len() as int),
))]
pub(super) fn reverse<P: Copy>(s: &mut [Node<P>], start: usize) -> bool {
    let n = count(s, start);
    if n == 0 {
        return false;
    }
    let mut i = start;
    let mut k = 0;
    #[cfg_attr(verus_keep_ghost,verus_spec(
        invariant s.len()==old(s).len(),k<=n<=s.len(),
            forall|p:Seq<usize>| #[trigger] cycle(old(s)@,p,start) ==> p.len()==n &&
                (k<n ==> p[k as int]==i) && changed(old(s)@,s@,p,k as int),
        decreases n-k
    ))]
    while k < n {
        if i >= s.len() {
            return false;
        }
        let x = s[i];
        s[i] = Node {
            pt: x.pt,
            idx: x.idx,
            next: x.prev,
            prev: x.next,
        };
        #[cfg(verus_keep_ghost)]
        proof! {
            assert forall|p:Seq<usize>| #[trigger] cycle(old(s)@,p,start) implies
                p.len()==n && (k+1<n ==> p[k+1]==x.next) && changed(old(s)@,s@,p,k+1) by {
                assert(p[k as int]==i);
                assert(p.contains(i));
                assert forall|j:int| 0<=j<p.len() implies
                    s@[#[trigger] p[j] as int]==(if j<k+1 {flipped(old(s)@[p[j] as int])}else{old(s)@[p[j] as int]}) by {
                    if j!=k { assert(p[j]!=p[k as int]); }
                }
            }
        }
        i = x.next;
        k += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    fn nodes() -> [Node<usize>; 5] {
        std::array::from_fn(|i| Node {
            pt: i,
            idx: 42,
            prev: i,
            next: i,
        })
    }
    fn state(s: &[Node<usize>; 5]) -> [(usize, i32, usize, usize); 5] {
        s.map(|n| (n.pt, n.idx, n.prev, n.next))
    }
    #[test]
    fn join_split_reverse_and_remove() {
        let mut s = nodes();
        assert_eq!(count(&s, 0), 1);
        splice(&mut s, 0, 1);
        splice(&mut s, 2, 3);
        let before = state(&s);
        splice(&mut s, 1, 3);
        assert_eq!(count(&s, 0), 4);
        assert!(reverse(&mut s, 2));
        assert_eq!(s.map(|x| x.next), [3, 0, 1, 2, 4]);
        assert!(reverse(&mut s, 0));
        splice(&mut s, 1, 3);
        assert_eq!(state(&s), before);
        bypass(&mut s, 0);
        assert_eq!(count(&s, 1), 1);
        assert_eq!(count(&s, 3), 2);
    }
    #[test]
    fn invalid_ring_is_rejected_before_mutation() {
        for bad in [1, 3, usize::MAX] {
            let mut s = nodes();
            splice(&mut s, 0, 1);
            splice(&mut s, 1, 2);
            s[2].next = bad;
            let before = state(&s);
            assert_eq!(count(&s, 0), 0);
            assert!(!reverse(&mut s, 0));
            assert!(!reverse(&mut s, 5));
            assert_eq!(state(&s), before);
        }
    }
}
