//! Triangle indices and the edge-to-face graph shared by the batch and
//! incremental builders. Slots preserve multiplicity, even on a degenerate
//! face where the same undirected edge may occur more than once.

use solidmesh_math::Vector3Float;
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

/// One triangle: indices into the mesh's vertex list and the face normal.
#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Face {
    pub normal: Vector3Float,
    pub v0: i32,
    pub v1: i32,
    pub v2: i32,
}

/// The unique edges of a mesh and their adjacent faces, held as flat arrays.
#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MeshEdgeGraph {
    pub(crate) edge_vertex0: Vec<i32>,
    pub(crate) edge_vertex1: Vec<i32>,
    // One terminal offset makes the last interval work like every other.
    pub(crate) face_starts: Vec<i32>,
    pub(crate) face_indices: Vec<i32>,
}

pub(crate) type Slot = (u64, i32);
#[cfg_attr(verus_keep_ghost, verus_verify)]
pub(crate) const MAX_FACES: usize = i32::MAX as usize / 3;

/// Both graph constructors store the terminal offset as an i32. Reject a
/// graph too large for the representation before allocating or narrowing.
pub(crate) fn check_size(faces: usize) {
    assert!(
        faces <= MAX_FACES,
        "edge graph supports at most {MAX_FACES} faces"
    );
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn low(k: u64) -> i32 { (k >> 32) as i32 }
pub(crate) open spec fn high(k: u64) -> i32 { (k & 0xFFFF_FFFFu64) as i32 }

pub(crate) open spec fn pack(a: i32, b: i32) -> u64 {
    if a < b {
        ((a as u32 as u64) << 32) | (b as u32 as u64)
    } else {
        ((b as u32 as u64) << 32) | (a as u32 as u64)
    }
}

pub(crate) open spec fn incidence(f: Face, c: int) -> u64 {
    if c == 0 { pack(f.v0, f.v1) }
    else if c == 1 { pack(f.v1, f.v2) }
    else { pack(f.v2, f.v0) }
}

pub(crate) open spec fn uses(f: Seq<Face>) -> Seq<Slot> {
    Seq::new(3 * f.len(), |p: int| (incidence(f[p / 3], p % 3), (p / 3) as i32))
}

pub(crate) open spec fn sorted(s: Seq<Slot>) -> bool {
    forall|i: int, j: int| #![trigger s[i], s[j]] 0 <= i < j < s.len() ==>
        (s[i].0 < s[j].0 || (s[i].0 == s[j].0 && s[i].1 <= s[j].1))
}
}

/// Sort endpoints by signed index before packing their unsigned bit patterns.
#[cfg_attr(verus_keep_ghost, verus_spec(k =>
    ensures k == pack(vertex_a, vertex_b),
        low(k) == if vertex_a < vertex_b {vertex_a} else {vertex_b},
        high(k) == if vertex_a < vertex_b {vertex_b} else {vertex_a},
))]
pub(crate) fn edge_key(vertex_a: i32, vertex_b: i32) -> u64 {
    let (low, high) = if vertex_a < vertex_b {
        (vertex_a, vertex_b)
    } else {
        (vertex_b, vertex_a)
    };
    #[cfg(verus_keep_ghost)]
    proof! {
        assert(((((low as u32 as u64) << 32) | high as u32 as u64) >> 32) as i32 == low) by(bit_vector);
        assert(((((low as u32 as u64) << 32) | high as u32 as u64) & 0xFFFF_FFFFu64) as i32 == high) by(bit_vector);
    }
    (u64::from(low as u32) << 32) | u64::from(high as u32)
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires old(slots)@.len() == 3 * i as int, i < MAX_FACES,
    ensures final(slots)@.len() == old(slots)@.len() + 3,
        forall|p: int| 0 <= p < old(slots)@.len() ==> #[trigger] final(slots)@[p] == old(slots)@[p],
        forall|p: int| 3 * i <= p < 3 * i + 3 ==> #[trigger] final(slots)@[p] == (incidence(*f, p % 3), i as i32),
))]
pub(crate) fn add_face(slots: &mut Vec<Slot>, f: &Face, i: usize) {
    let id = i as i32;
    slots.push((edge_key(f.v0, f.v1), id));
    slots.push((edge_key(f.v1, f.v2), id));
    slots.push((edge_key(f.v2, f.v0), id));
}

#[cfg_attr(verus_keep_ghost, verus_spec(s =>
    requires faces.len() <= MAX_FACES,
    ensures s@ == uses(faces@),
))]
fn face_slots(faces: &[Face]) -> Vec<Slot> {
    let mut s = Vec::with_capacity(3 * faces.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant i <= faces.len() <= MAX_FACES, s@.len() == 3 * i,
            forall|p: int| 0 <= p < s@.len() ==> #[trigger] s@[p] == uses(faces@)[p],
        decreases faces.len() - i
    ))]
    while i < faces.len() {
        add_face(&mut s, &faces[i], i);
        i += 1;
    }
    #[cfg(verus_keep_ghost)]
    proof! { assert(s@ =~= uses(faces@)); }
    s
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    ensures sorted(final(s)@), final(s)@.len() == old(s)@.len(),
        final(s)@.to_multiset() == old(s)@.to_multiset(),
))]
pub(crate) fn sort_slots(s: &mut [Slot]) {
    s.sort_unstable();
}

#[cfg(verus_keep_ghost)]
verus! {
// Each row is exactly one maximal run. During construction the last run
// ends at the cursor, which becomes the terminal offset at completion.
pub(crate) open spec fn rows(g: MeshEdgeGraph, s: Seq<Slot>, end: int) -> bool {
    let n = g.edge_vertex0@.len();
    &&& g.edge_vertex1@.len() == n
    &&& g.face_indices@.len() == end
    &&& 0 <= n <= end <= s.len()
    &&& (end > 0 ==> n > 0 && g.face_starts@[0] == 0)
    &&& forall|p: int| 0 <= p < end ==> #[trigger] g.face_indices@[p] == s[p].1
    &&& forall|r: int| 0 <= r < n ==> #[trigger] row(g, s, end, r)
}

pub(crate) open spec fn row(g: MeshEdgeGraph, s: Seq<Slot>, end: int, r: int) -> bool {
    let n = g.edge_vertex0@.len();
    let a = g.face_starts@[r] as int;
    let b = if r + 1 < n { g.face_starts@[r + 1] as int } else { end };
    &&& 0 <= a < b <= end
    &&& a == 0 || s[a - 1].0 < s[a].0
    &&& g.edge_vertex0@[r] == low(s[a].0)
    &&& g.edge_vertex1@[r] == high(s[a].0)
    &&& forall|p: int| a <= p < b ==> (#[trigger] s[p]).0 == s[a].0
}

pub(crate) open spec fn prefix(g: MeshEdgeGraph, s: Seq<Slot>, end: int) -> bool {
    g.face_starts@.len() == g.edge_vertex0@.len() && rows(g, s, end)
}

pub(crate) open spec fn graph_of(g: MeshEdgeGraph, f: Seq<Face>) -> bool {
    &&& g.face_starts@.len() == g.edge_vertex0@.len() + 1
    &&& g.face_starts@[g.edge_vertex0@.len() as int] == 3 * f.len()
    &&& exists|s: Seq<Slot>| #[trigger] sorted(s) && s.len() == 3 * f.len()
        && s.to_multiset() == uses(f).to_multiset() && rows(g, s, s.len() as int)
}
}

#[cfg_attr(verus_keep_ghost, verus_spec(g =>
    ensures g.face_indices@.len() == 0, g.face_starts@.len() == 0,
            g.edge_vertex0@.len() == 0, g.edge_vertex1@.len() == 0,
))]
pub(crate) fn empty_graph(capacity: usize) -> MeshEdgeGraph {
    MeshEdgeGraph {
        edge_vertex0: Vec::new(),
        edge_vertex1: Vec::new(),
        face_starts: Vec::new(),
        face_indices: Vec::with_capacity(capacity),
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires sorted(s@), i < s.len() <= i32::MAX, prefix(*old(g), s@, i as int),
    ensures prefix(*final(g), s@, i + 1),
))]
pub(crate) fn append_slot(g: &mut MeshEdgeGraph, s: &[Slot], i: usize) {
    let (k, face) = s[i];
    if i == 0 || k != s[i - 1].0 {
        g.edge_vertex0.push((k >> 32) as i32);
        g.edge_vertex1.push((k & 0xFFFF_FFFF) as i32);
        g.face_starts.push(i as i32);
    }
    g.face_indices.push(face);
    #[cfg(verus_keep_ghost)]
    proof! {
        let n = old(g).edge_vertex0@.len();
        assert forall|r: int| 0 <= r < g.edge_vertex0@.len() implies
            #[trigger] row(*g, s@, i + 1, r) by {
            if r < n {
                assert(row(*old(g), s@, i as int, r));
                if r == n - 1 {
                    assert(s@[i - 1].0 == s@[old(g).face_starts@[r] as int].0);
                }
            }
        }
    }
}

#[cfg_attr(verus_keep_ghost, verus_spec(g =>
    requires faces.len() <= MAX_FACES,
    ensures graph_of(g, faces@), offsets(g),
))]
pub(crate) fn build(faces: &[Face]) -> MeshEdgeGraph {
    let mut slots = face_slots(faces);
    sort_slots(&mut slots);
    let mut graph = empty_graph(slots.len());
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant
            i <= slots.len() <= i32::MAX, sorted(slots@),
            slots@.len() == 3 * faces@.len(),
            slots@.to_multiset() == uses(faces@).to_multiset(),
            prefix(graph, slots@, i as int),
        decreases slots.len() - i
    ))]
    while i < slots.len() {
        append_slot(&mut graph, &slots, i);
        i += 1;
    }
    finish(&mut graph, &slots);
    #[cfg(verus_keep_ghost)]
    proof! { valid_offsets(graph, faces@); }
    graph
}

#[cfg_attr(verus_keep_ghost, verus_spec(
    requires s.len() <= i32::MAX, prefix(*old(g), s@, s.len() as int),
    ensures rows(*final(g), s@, s.len() as int),
        final(g).face_starts@.len() == final(g).edge_vertex0@.len() + 1,
        final(g).face_starts@[final(g).edge_vertex0@.len() as int] == s.len(),
))]
pub(crate) fn finish(g: &mut MeshEdgeGraph, s: &[Slot]) {
    g.face_starts.push(s.len() as i32);
    #[cfg(verus_keep_ghost)]
    proof! {
        assert forall|r: int| 0 <= r < g.edge_vertex0@.len() implies
            #[trigger] row(*g, s@, s.len() as int, r) by {
            assert(row(*old(g), s@, s.len() as int, r));
        }
    }
}

#[cfg(verus_keep_ghost)]
verus! {
pub closed spec fn offsets(g: MeshEdgeGraph) -> bool {
    &&& g.face_starts@.len() == g.edge_vertex0@.len() + 1
    &&& forall|r: int| 0 <= r < g.edge_vertex0@.len() ==>
        0 <= (#[trigger] g.face_starts@[r]) < g.face_starts@[r + 1] <= g.face_indices@.len()
}

proof fn valid_offsets(g: MeshEdgeGraph, faces: Seq<Face>)
    requires graph_of(g, faces),
    ensures offsets(g),
{
    let s = choose|s: Seq<Slot>| #[trigger] sorted(s) && s.len() == 3 * faces.len()
        && s.to_multiset() == uses(faces).to_multiset() && rows(g, s, s.len() as int);
    assert forall|r: int| 0 <= r < g.edge_vertex0@.len() implies
        0 <= (#[trigger] g.face_starts@[r]) < g.face_starts@[r + 1] <= g.face_indices@.len() by {
        assert(row(g, s, s.len() as int, r));
    }
}
}

/// The legacy edge-count test deliberately ignores orientation and vertex fans.
#[cfg_attr(verus_keep_ghost, verus_spec(ok =>
    requires offsets(*g),
    ensures ok == (forall|r: int| 0 <= r < g.edge_vertex0@.len() ==>
        (#[trigger] g.face_starts@[r]) + 2 == g.face_starts@[r + 1]),
))]
pub(crate) fn two_per_edge(g: &MeshEdgeGraph) -> bool {
    let mut i = 0;
    #[cfg_attr(verus_keep_ghost, verus_spec(
        invariant offsets(*g), i <= g.edge_vertex0.len(),
            forall|r: int| 0 <= r < i ==> (#[trigger] g.face_starts@[r]) + 2 == g.face_starts@[r + 1],
        decreases g.edge_vertex0.len() - i
    ))]
    while i < g.edge_vertex0.len() {
        if g.face_starts[i + 1] - g.face_starts[i] != 2 {
            return false;
        }
        i += 1;
    }
    true
}

/// Cap a partial traversal before adding to its cursor. A caller may switch
/// to an unlimited budget after earlier steps consumed part of the buffer.
#[cfg_attr(verus_keep_ghost, verus_spec(end =>
    requires start <= len,
    ensures start <= end <= len,
        end == if start + budget < len { start + budget } else { len as int },
))]
pub(crate) fn budget_end(start: usize, budget: usize, len: usize) -> usize {
    start + budget.min(len - start)
}

#[cfg(verus_keep_ghost)]
verus! {
// Keep the storage private while specifying the public queries.
pub closed spec fn v0(g: MeshEdgeGraph) -> Seq<i32> { g.edge_vertex0@ }
pub closed spec fn v1(g: MeshEdgeGraph) -> Seq<i32> { g.edge_vertex1@ }
pub closed spec fn starts(g: MeshEdgeGraph) -> Seq<i32> { g.face_starts@ }
pub closed spec fn ids(g: MeshEdgeGraph) -> Seq<i32> { g.face_indices@ }
}

impl MeshEdgeGraph {
    /// The number of unique edges in the mesh.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires v0(*self).len() <= i32::MAX,
        ensures result == v0(*self).len(),
    ))]
    pub fn edge_count(&self) -> i32 {
        self.edge_vertex0.len() as i32
    }

    /// The lower of the two vertex indices of the given edge.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires 0 <= edge_index < v0(*self).len(),
        ensures result == v0(*self)[edge_index as int],
    ))]
    pub fn get_vertex0(&self, edge_index: i32) -> i32 {
        self.edge_vertex0[edge_index as usize]
    }

    /// The higher of the two vertex indices of the given edge.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires 0 <= edge_index < v1(*self).len(),
        ensures result == v1(*self)[edge_index as int],
    ))]
    pub fn get_vertex1(&self, edge_index: i32) -> i32 {
        self.edge_vertex1[edge_index as usize]
    }

    /// How many faces share the given edge. 2 is manifold, 1 is a boundary edge, more is
    /// non-manifold.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires offsets(*self), 0 <= edge_index < v0(*self).len(),
        ensures result == starts(*self)[edge_index + 1] - starts(*self)[edge_index as int],
    ))]
    pub fn get_face_count(&self, edge_index: i32) -> i32 {
        let e = edge_index as usize;
        self.face_starts[e + 1] - self.face_starts[e]
    }

    /// One of the faces sharing the given edge, `face_offset` in `0..get_face_count()`. Faces
    /// are in ascending face index order.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires offsets(*self), 0 <= edge_index < v0(*self).len(),
            0 <= face_offset < starts(*self)[edge_index + 1] - starts(*self)[edge_index as int],
        ensures result == ids(*self)[starts(*self)[edge_index as int] + face_offset],
    ))]
    pub fn get_face(&self, edge_index: i32, face_offset: i32) -> i32 {
        self.face_indices[(self.face_starts[edge_index as usize] + face_offset) as usize]
    }

    /// All the faces sharing the given edge, in ascending face index order, without copying.
    #[cfg_attr(verus_keep_ghost, verus_spec(result =>
        requires offsets(*self), 0 <= edge_index < v0(*self).len(),
        ensures result@ == ids(*self).subrange(
            starts(*self)[edge_index as int] as int, starts(*self)[edge_index + 1] as int),
    ))]
    pub fn get_faces(&self, edge_index: i32) -> &[i32] {
        let e = edge_index as usize;
        &self.face_indices[self.face_starts[e] as usize..self.face_starts[e + 1] as usize]
    }
}

#[cfg(verus_keep_ghost)]
verus! {
// Relate the public queries to the graph the constructor returned.
fn query_contract(faces: &[Face], r: i32, pos: i32)
    requires faces.len() <= MAX_FACES,
{
    let g = build(faces);
    proof! {
        let s = choose|s: Seq<Slot>| #[trigger] sorted(s) && s.len() == 3 * faces@.len()
            && s.to_multiset() == uses(faces@).to_multiset() && rows(g, s, s.len() as int);
        assert(g.edge_vertex0@.len() <= i32::MAX);
        assert(g.edge_vertex1@.len() == g.edge_vertex0@.len());
    }
    let count = g.edge_count();
    if 0 <= r && r < count {
        let v = g.get_vertex0(r);
        let w = g.get_vertex1(r);
        let n = g.get_face_count(r);
        let list = g.get_faces(r);
        assert(n > 0 && n == list@.len());
        if 0 <= pos && pos < n {
            let face = g.get_face(r, pos);
            assert(face == list@[pos as int]);
            proof! {
                let s = choose|s: Seq<Slot>| #[trigger] sorted(s) && s.len() == 3 * faces@.len()
                    && s.to_multiset() == uses(faces@).to_multiset() && rows(g, s, s.len() as int);
                assert(row(g, s, s.len() as int, r as int));
                let i = g.face_starts@[r as int] + pos;
                let key = s[i].0;
                assert(v == low(key) && w == high(key));
                assert(s[i].1 == face);
                let x = s[i];
                vstd::seq_lib::to_multiset_contains(s, x);
                vstd::seq_lib::to_multiset_contains(uses(faces@), x);
                assert(s.contains(x));
                let p = choose|p: int| 0 <= p < uses(faces@).len() && uses(faces@)[p] == x;
                assert(0 <= face < faces.len());
                assert(incidence(faces@[face as int], p % 3) == key);
            }
        }
    }
}
}
