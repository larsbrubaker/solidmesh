//! Independent consequences of the strict predicate. A first return at
//! the full degree cannot omit any link or pass through one twice.
use crate::strict::*;
use vstd::{prelude::*, set_lib::*};
verus! {
proof fn advance_equal(s: Seq<Link>, a: int, b: int, i: nat, j: nat, steps: nat)
    requires at(s, a, b, i) == at(s, a, b, j),
    ensures at(s, a, b, i + steps) == at(s, a, b, j + steps),
    decreases steps,
{
    if steps > 0 {
        advance_equal(s, a, b, i, j, (steps - 1) as nat);
    }
}

pub(crate) proof fn in_range(s: Seq<Link>, a: int, b: int, k: nat)
    requires group(s, a, b), cycle(s, a, b), k <= b - a,
    ensures a <= at(s, a, b, k) < b,
{
    if k > 0 {
        let p = at(s, a, b, (k - 1) as nat);
        if a <= p < b {
            let y = s[p].2;
            if exists|i: int| found(s, a, b, y, i) {
                assert(found(s, a, b, y, lookup(s, a, b, y)));
            }
        }
        if at(s, a, b, k) == -1 { missing(s, a, b, k, (b - a) as nat); }
    }
}

proof fn different(s: Seq<Link>, a: int, b: int, i: nat, j: nat)
    requires group(s, a, b), cycle(s, a, b), i < j < b - a,
    ensures at(s, a, b, i) != at(s, a, b, j),
{
    if at(s, a, b, i) == at(s, a, b, j) {
        let tail = (b - a - j) as nat;
        advance_equal(s, a, b, i, j, tail);
        assert(at(s, a, b, i + tail) != a);
    }
}

pub(crate) proof fn covers_group(s: Seq<Link>, a: int, b: int)
    requires group(s, a, b), cycle(s, a, b),
    ensures set_int_range(0, b - a).map(|i: int| at(s, a, b, i as nat)) == set_int_range(a, b),
{
    let steps = set_int_range(0, b - a);
    let rows = set_int_range(a, b);
    lemma_int_range(0, b - a);
    lemma_int_range(a, b);
    let f = |i: int| at(s, a, b, i as nat);
    assert forall|i: int, j: int| steps.contains(i) && steps.contains(j) && f(i) == f(j)
        implies i == j by {
        if i < j { different(s, a, b, i as nat, j as nat); }
        if i > j { different(s, a, b, j as nat, i as nat); }
    }
    lemma_map_size(steps, steps.map(f), f);
    assert forall|i: int| #[trigger] steps.contains(i) implies rows.contains(f(i)) by {
        in_range(s, a, b, i as nat);
    }
    assert(steps.map(f).subset_of(rows));
    assert forall|r: int| #[trigger] rows.contains(r) implies steps.map(f).contains(r) by {
        if !steps.map(f).contains(r) {
            steps.map(f).lemma_subset_not_in_lt(rows, r);
        }
    }
    assert(steps.map(f) =~= rows);
}

fn strict_contract(faces: &[crate::adjacency::Face], n: usize, a: usize, b: usize, i: usize)
    requires faces.len() <= usize::MAX / 3,
{
    let ok = classify(faces, n);
    assert(ok == strict(faces@, n as int));
    proof! {
        let s = canonical(faces@);
        if ok && group(s, a as int, b as int) {
            links(faces@).lemma_sort_by_ensures(|x: Link, y: Link| le(x, y));
            assert(links(faces@).len() == 3 * faces@.len());
            broadcast use vstd::seq_lib::group_to_multiset_ensures;
            assert(s.to_multiset().len() == s.len());
            assert(links(faces@).to_multiset().len() == links(faces@).len());
            assert(s.len() == 3 * faces@.len());
            assert(checked(s, s.len() as int));
            assert(cycle(s, a as int, b as int));
            assert(unique(s, a as int, b as int));
            covers_group(s, a as int, b as int);
            if a <= i < b { opposite(s, a as int, b as int, i as int); }
        }
    }
}
}

verus! {
// Every destination in a link has exactly one predecessor. In (v, x, y),
// x is the endpoint of v->x, and y is the origin of y->v. Thus the
// reverse traversal of v->x exists once, even at high-valence vertices.
pub(crate) proof fn successor(s: Seq<Link>, a: int, b: int, k: nat)
    requires group(s, a, b), unique(s, a, b), cycle(s, a, b), k < b - a,
    ensures s[at(s, a, b, k)].2 == s[at(s, a, b, k + 1)].1,
{
    in_range(s, a, b, k);
    in_range(s, a, b, k + 1);
    let y = s[at(s, a, b, k)].2;
    assert(at(s, a, b, k + 1) == lookup(s, a, b, y));
    assert(found(s, a, b, y, lookup(s, a, b, y)));
}

pub(crate) proof fn opposite(s: Seq<Link>, a: int, b: int, i: int)
    requires group(s, a, b), unique(s, a, b), cycle(s, a, b), a <= i < b,
    ensures exists|p: int| a <= p < b && (#[trigger] s[p]).2 == s[i].1 &&
        forall|q: int| a <= q < b && (#[trigger] s[q]).2 == s[i].1 ==> q == p,
{
    covers_group(s, a, b);
    lemma_int_range(0, b - a);
    lemma_int_range(a, b);
    let steps = set_int_range(0, b - a);
    let f = |k: int| at(s, a, b, k as nat);
    assert(steps.map(f).contains(i));
    let k = choose|k: int| steps.contains(k) && f(k) == i;
    let prev = if k == 0 { b - a - 1 } else { k - 1 };
    successor(s, a, b, prev as nat);
    in_range(s, a, b, prev as nat);
    assert(f(prev + 1) == i);
    let p = f(prev);
    assert(s[p].2 == s[i].1);
    assert forall|q: int| a <= q < b && (#[trigger] s[q]).2 == s[i].1 implies q == p by {
        assert(steps.map(f).contains(q));
        let m = choose|m: int| steps.contains(m) && f(m) == q;
        successor(s, a, b, m as nat);
        in_range(s, a, b, (m + 1) as nat);
        assert(s[f(m + 1)].1 == s[i].1);
        assert(f(m + 1) == i);
        if m + 1 == b - a {
            assert(k == 0);
        } else if k < m + 1 {
            different(s, a, b, k as nat, (m + 1) as nat);
        } else if m + 1 < k {
            different(s, a, b, (m + 1) as nat, k as nat);
        }
        assert(m == prev);
    }
}
}
