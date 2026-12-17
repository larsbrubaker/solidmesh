//! Connect the compressed representation to the original face indices.
//! For any row and input face, the row names the face exactly when one
//! of its three corners contributed the row key.
use crate::adjacency::*;
use vstd::{prelude::*, seq_lib::to_multiset_contains};

verus! {
proof fn membership(g: MeshEdgeGraph, f: Seq<Face>, s: Seq<Slot>, r: int, id: int)
    requires
        f.len() <= MAX_FACES, 0 <= id < f.len(),
        sorted(s), s.len() == 3 * f.len(),
        s.to_multiset() == uses(f).to_multiset(),
        rows(g, s, s.len() as int), g.face_starts@.len() == g.edge_vertex0@.len() + 1,
        g.face_starts@[g.edge_vertex0@.len() as int] == s.len(),
        0 <= r < g.edge_vertex0@.len(),
    ensures
        (exists|p: int| g.face_starts@[r] <= p < g.face_starts@[r + 1]
            && #[trigger] g.face_indices@[p] == id)
        <==> (exists|c: int| 0 <= c < 3 &&
            #[trigger] incidence(f[id], c) == s[g.face_starts@[r] as int].0),
{
    let a = g.face_starts@[r] as int;
    let b = g.face_starts@[r + 1] as int;
    assert(row(g, s, s.len() as int, r));
    let key = s[a].0;
    let x = (key, id as i32);
    to_multiset_contains(s, x);
    to_multiset_contains(uses(f), x);
    if exists|p: int| a <= p < b && g.face_indices@[p] == id {
        let p = choose|p: int| a <= p < b && g.face_indices@[p] == id;
        assert(s[p] == x);
        assert(s.contains(x));
        let j = choose|j: int| 0 <= j < uses(f).len() && uses(f)[j] == x;
        assert(j / 3 == id);
        assert(incidence(f[id], j % 3) == key);
    }
    if exists|c: int| 0 <= c < 3 && incidence(f[id], c) == key {
        let c = choose|c: int| 0 <= c < 3 && incidence(f[id], c) == key;
        assert(uses(f)[3 * id + c] == x);
        assert(uses(f).contains(x));
        let p = choose|p: int| 0 <= p < s.len() && s[p] == x;
        if p < a { assert(s[p].0 <= s[a - 1].0); }
        if p >= b {
            assert(row(g, s, s.len() as int, r + 1));
            assert(s[b - 1].0 == key);
            assert(s[p].0 >= s[b].0);
        }
        assert(a <= p < b && g.face_indices@[p] == id);
    }
}
}

verus! {
fn row_contract(faces: &[Face], row_index: usize, face_index: usize)
    requires faces.len() <= MAX_FACES,
{
    let g = build(faces);
    proof! {
        let f = faces@;
        let r = row_index as int;
        let id = face_index as int;
        if r < g.edge_vertex0@.len() && id < f.len() {
            let s = choose|s: Seq<Slot>| #[trigger] sorted(s) && s.len() == 3 * f.len()
                && s.to_multiset() == uses(f).to_multiset() && rows(g, s, s.len() as int);
            membership(g, f, s, r, id);
            assert(row(g, s, s.len() as int, r));
            let k = s[g.face_starts@[r] as int].0;
            assert(g.edge_vertex0@[r] == low(k) && g.edge_vertex1@[r] == high(k));
        }
    }
}
}
