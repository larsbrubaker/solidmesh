//! Rust-only tests for the dynamic `DMesh3` (`dmesh3*.rs`): they pin the topology invariants and
//! the id-reuse and one-ring orders the repair depends on.

use super::dmesh3::{DMesh3, MeshResult, INVALID_ID, NON_MANIFOLD_ID};

/// Two triangles sharing edge [0,2]: a unit square in z = 0, wound +z.
fn square() -> DMesh3 {
    let mut m = DMesh3::default();
    for p in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ] {
        m.append_vertex(p);
    }
    assert_eq!(m.append_triangle(0, 1, 2), 0);
    assert_eq!(m.append_triangle(0, 2, 3), 1);
    m
}

/// A closed tetrahedron.
fn tetrahedron() -> DMesh3 {
    let mut m = DMesh3::default();
    for p in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ] {
        m.append_vertex(p);
    }
    m.append_triangle(0, 2, 1);
    m.append_triangle(0, 1, 3);
    m.append_triangle(1, 2, 3);
    m.append_triangle(2, 0, 3);
    m
}

/// Every edge's triangles contain both its vertices, every triangle's edges are its edges,
/// and every vertex's edge list holds exactly the edges on it.
pub(super) fn check_valid(m: &DMesh3) {
    for eid in m.edge_indices() {
        let [a, b, t0, t1] = m.get_edge(eid);
        assert!(a < b);
        assert!(m.vtx_edges(a).contains(&eid) && m.vtx_edges(b).contains(&eid));
        for t in [t0, t1] {
            if t != INVALID_ID {
                assert!(m.tri_has_v(t, a) && m.tri_has_v(t, b));
                assert!(m.get_tri_edges(t).contains(&eid));
            }
        }
    }
    for tid in m.triangle_indices() {
        let t = m.get_triangle(tid);
        for j in 0..3 {
            let e = m.get_tri_edges(tid)[j];
            assert_eq!(e, m.find_edge(t[j], t[(j + 1) % 3]));
        }
    }
    for vid in m.vertex_indices() {
        for eid in m.vtx_edges(vid) {
            assert!(m.is_edge(eid));
        }
    }
}

#[test]
fn rust_only_append_refuses_a_third_triangle_on_an_edge() {
    let mut m = square();
    m.append_vertex([1.0, 1.0, 1.0]);
    assert_eq!(m.append_triangle(0, 2, 4), NON_MANIFOLD_ID);
    assert_eq!(m.append_triangle(0, 0, 4), INVALID_ID);
    assert_eq!(m.edge_count(), 5);
    assert!(!m.is_closed());
    assert_eq!(m.boundary_edge_indices().count(), 4);
    check_valid(&m);
    assert!(tetrahedron().is_closed());
}

#[test]
fn rust_only_remove_triangle_frees_ids_and_reuses_them_last_freed_first() {
    let mut m = square();
    assert_eq!(m.remove_triangle(1, true, false), MeshResult::Ok);
    assert_eq!(m.triangle_count(), 1);
    // vertex 3 lost its last triangle and goes with it; edges [0,2] stays (on triangle 0)
    assert!(!m.is_vertex(3));
    assert_eq!(m.edge_count(), 3);
    assert!(m.is_boundary_edge(m.find_edge(0, 2)));
    check_valid(&m);
    // the freed vertex and triangle ids come back before new ones
    assert_eq!(m.append_vertex([0.0, 1.0, 0.0]), 3);
    assert_eq!(m.append_triangle(0, 2, 3), 1);
    check_valid(&m);
    let mesh = m.to_mesh();
    assert_eq!((mesh.vertices.len(), mesh.faces.len()), (4, 2));
}

#[test]
fn rust_only_flip_split_and_poke_keep_topology_valid() {
    let mut m = square();
    let e02 = m.find_edge(0, 2);
    let (result, flip) = m.flip_edge(e02).unwrap();
    assert_eq!(result, MeshResult::Ok);
    assert_eq!((flip.ov0, flip.ov1), (1, 3));
    assert_eq!(m.find_edge(0, 2), INVALID_ID);
    assert_ne!(m.find_edge(1, 3), INVALID_ID);
    check_valid(&m);

    let e13 = m.find_edge(1, 3);
    let (result, split) = m.split_edge(e13, 0.5);
    assert_eq!(result, MeshResult::Ok);
    assert_eq!(m.vertex(split.v_new), [0.5, 0.5, 0.0]);
    assert_eq!(m.triangle_count(), 4);
    check_valid(&m);

    let (result, poke) = m.poke_triangle(0, [1.0 / 3.0; 3]);
    assert_eq!(result, MeshResult::Ok);
    assert_eq!(m.triangle_count(), 6);
    assert_eq!(m.get_vtx_edge_count(poke.new_vid), 3);
    check_valid(&m);
}

#[test]
fn rust_only_collapse_edge_removes_the_vertex_and_its_two_triangles() {
    let mut m = square();
    let e02 = m.find_edge(0, 2);
    let (_, split) = m.split_edge(e02, 0.5);
    let center = split.v_new;
    assert_eq!(m.triangle_count(), 4);
    // the center onto a corner takes the two triangles on that edge and undoes the split
    let (result, info) = m.collapse_edge(0, center);
    assert_eq!(result, MeshResult::Ok);
    assert!(!info.is_boundary);
    assert!(!m.is_vertex(center));
    assert_eq!(m.triangle_count(), 2);
    assert_ne!(m.find_edge(0, 2), INVALID_ID);
    check_valid(&m);

    let mut t = tetrahedron();
    let (result, _) = t.collapse_edge(0, 3);
    assert_eq!(result, MeshResult::FailedCollapseTetrahedron);
    check_valid(&t);

    // a boundary edge collapse on the square takes one triangle
    let mut m = square();
    let (result, info) = m.collapse_edge(0, 1);
    assert_eq!(result, MeshResult::Ok);
    assert!(info.is_boundary);
    assert!(!m.is_vertex(1));
    assert_eq!(m.triangle_count(), 1);
    check_valid(&m);
}

#[test]
fn rust_only_merge_edges_closes_a_crack_between_two_triangles() {
    // two triangles whose shared edge was duplicated: [0,1,2] and [3,2',1'] with 4 == 2, 5 == 1
    let mut m = DMesh3::default();
    for p in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ] {
        m.append_vertex(p);
    }
    m.append_triangle(0, 1, 2);
    m.append_triangle(3, 4, 5);
    let keep = m.find_edge(1, 2);
    let discard = m.find_edge(4, 5);
    let (result, info) = m.merge_edges(keep, discard);
    assert_eq!(result, MeshResult::Ok);
    assert_eq!(m.vertex_count(), 4);
    assert!(!m.is_boundary_edge(keep));
    assert!(!m.is_edge(discard));
    assert_eq!(info.v_kept, [1, 2]);
    check_valid(&m);
}

#[test]
fn rust_only_bowtie_and_compact_copy() {
    // two triangles meeting only at vertex 0
    let mut m = DMesh3::default();
    for p in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ] {
        m.append_vertex(p);
    }
    m.append_triangle(0, 1, 2);
    m.append_triangle(0, 3, 4);
    assert!(m.is_bowtie_vertex(0));
    assert!(!m.is_bowtie_vertex(1));
    assert!(!square().is_bowtie_vertex(0));

    m.remove_triangle(0, true, false);
    assert!(!m.is_compact());
    let c = m.compact_copy();
    assert!(c.is_compact());
    assert_eq!((c.vertex_count(), c.triangle_count()), (3, 1));
    assert_eq!(c.get_triangle(0), [0, 1, 2]);
    assert_eq!(c.vertex(1), [-1.0, 0.0, 0.0]);
}

#[test]
fn collapse_refuses_boundary_pinch_and_last_triangle_without_mutating() {
    let mut m = square();
    let before = (m.edges.clone(), m.triangles.clone());
    assert_eq!(
        m.collapse_edge(0, 2).0,
        MeshResult::FailedInvalidNeighbourhood
    );
    assert_eq!((&m.edges, &m.triangles), (&before.0, &before.1));
    assert_eq!(m.collapse_edge(0, 1).0, MeshResult::Ok);
    assert_eq!(m.collapse_edge(0, 2).0, MeshResult::FailedCollapseTriangle);
    check_valid(&m);
}

#[test]
fn collapse_checks_shared_neighbors_in_every_overflow_segment() {
    use super::collapse_topology::shared_edges;
    let edges = [
        [0, 1, 0, 1],
        [0, 2, 0, -1],
        [3, 0, 1, -1],
        [1, 2, 0, -1],
        [3, 1, 1, -1],
        [0, 4, 2, -1],
        [4, 1, 3, -1],
    ];
    let empty: &[i32] = &[];
    let kept: &[i32] = &[0, 3, 4];
    let extra: &[i32] = &[6];
    let query = |parts| shared_edges(&edges, &[0, 1, 2, 5], parts, [0, 1, 2, 3]);
    assert_eq!(query((kept, empty, empty)), Some((1, 2)));
    for parts in [
        (extra, kept, empty),
        (kept, extra, empty),
        (kept, empty, extra),
    ] {
        assert_eq!(query(parts), None);
    }
}

#[test]
fn collapse_relabels_only_the_first_matching_slot() {
    use super::collapse_topology::*;
    let mut t = [7, 3, 7];
    assert_eq!(replace_slot(&mut t, 7, 2), 0);
    assert_eq!(replace_slot(&mut t, 5, 1), -1);
    assert_eq!(t, [2, 3, 7]);
    let mut e = [1, 3, 7, 9];
    assert_eq!(replace_endpoint(&mut e, 1, 4), 0);
    assert_eq!(e, [3, 4, 7, 9]);
    assert_eq!(replace_face(&mut e, 7, INVALID_ID), 0);
    assert_eq!(e, [3, 4, 9, INVALID_ID]);
}

#[test]
fn doubled_triangle_refuses_split() {
    check_doubled(false);
}
#[test]
fn doubled_triangle_refuses_flip() {
    check_doubled(true);
}
fn check_doubled(flip: bool) {
    for (a, b) in [(1, 2), (2, 0), (0, 1)] {
        let mut m = DMesh3::default();
        for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]] {
            m.append_vertex(p);
        }
        assert_eq!(m.append_triangle(0, 1, 2), 0);
        assert_eq!(m.append_triangle(1, 0, 2), 1);
        check_valid(&m);
        assert!(m.is_closed());
        let before = (m.edges.clone(), m.triangles.clone(), m.vertex_count());
        let eid = m.find_edge(a, b);
        let result = if flip {
            m.flip_edge(eid).unwrap().0
        } else {
            m.split_edge(eid, 0.5).0
        };
        check_valid(&m);
        assert_eq!(result, MeshResult::FailedFoundDuplicateTriangle);
        assert_eq!(m.vertex_count(), before.2);
        assert_eq!((m.edges, m.triangles), (before.0, before.1));
    }
}

/// Two fans glued around an equator. At degree 17 both pole lists overflow.
fn bipyramid(n: i32) -> DMesh3 {
    let mut m = DMesh3::default();
    m.append_vertex([0., 0., 1.]);
    m.append_vertex([0., 0., -1.]);
    for i in 0..n {
        let theta = std::f64::consts::TAU * f64::from(i) / f64::from(n);
        m.append_vertex([libm::cos(theta), libm::sin(theta), 0.]);
    }
    for i in 0..n {
        let a = i + 2;
        let b = 2 + (i + 1) % n;
        assert!(m.append_triangle(0, a, b) >= 0);
        assert!(m.append_triangle(1, b, a) >= 0);
    }
    m
}

fn check_strict(m: &DMesh3) {
    check_valid(m);
    assert!(m.is_closed());
    assert!(m.to_mesh().is_2_manifold());
}

#[test]
fn strict_fans_survive_interior_edits_and_id_reuse() {
    for n in [4, 8, 9, 17] {
        let mut inserted = bipyramid(n);
        assert_eq!(inserted.poke_triangle(0, [1.0 / 3.0; 3]).0, MeshResult::Ok);
        check_strict(&inserted);
        let mut m = bipyramid(n);
        check_strict(&m);
        let equator = m.find_edge(2, 3);
        assert_eq!(m.flip_edge(equator).unwrap().0, MeshResult::Ok);
        check_strict(&m);
        assert_eq!(m.flip_edge(equator).unwrap().0, MeshResult::Ok);
        check_strict(&m);
        for (keep, remove) in [(0, 2), (2, 0)] {
            let mut mesh = bipyramid(n);
            assert_eq!(mesh.collapse_edge(keep, remove).0, MeshResult::Ok);
            check_strict(&mesh);
            let (result, info) = mesh.split_edge(mesh.find_edge(keep, 3), 0.5);
            assert_eq!(result, MeshResult::Ok);
            assert_eq!(info.v_new, remove);
            check_strict(&mesh);
            assert_eq!(mesh.collapse_edge(keep, info.v_new).0, MeshResult::Ok);
            check_strict(&mesh);
        }
    }
}
