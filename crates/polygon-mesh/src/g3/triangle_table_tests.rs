//! Rust-only tests for `TriangleTable` (`triangle_table.rs`): a table taken from a `DMesh3`
//! answers as that mesh does - the same live ids and corners - so a spatial tree built over it
//! has the very boxes, layout and search answers of a tree over the mesh, whether every id is
//! live or edits have freed some.

use super::dmesh3::DMesh3;
use super::dmesh_aabb_tree3::DMeshAABBTree3;
use super::triangle_table::{TreeMesh, TriangleTable};

/// An `n` by `n` wavy grid of squares, two triangles each.
fn wavy_grid(n: i32) -> DMesh3 {
    let mut m = DMesh3::default();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (f64::from(i), f64::from(j));
            m.append_vertex([x, y, 0.3 * libm::sin(x * 0.7) * libm::cos(y * 0.5)]);
        }
    }
    let at = |i: i32, j: i32| j * (n + 1) + i;
    for j in 0..n {
        for i in 0..n {
            m.append_triangle(at(i, j), at(i + 1, j), at(i + 1, j + 1));
            m.append_triangle(at(i, j), at(i + 1, j + 1), at(i, j + 1));
        }
    }
    m
}

/// The table and the mesh agree on ids and positions, and trees over each are identical.
fn assert_same_as_mesh(mesh: &DMesh3) {
    let table = TriangleTable::of(mesh);
    assert_eq!(TreeMesh::triangle_count(&table), mesh.triangle_count());
    let table_ids: Vec<i32> = TreeMesh::triangle_indices(&table).collect();
    let mesh_ids: Vec<i32> = mesh.triangle_indices().collect();
    assert_eq!(table_ids, mesh_ids);
    let table_vertices: Vec<i32> = table.vertex_indices().collect();
    let mesh_vertices: Vec<i32> = mesh.vertex_indices().collect();
    assert_eq!(table_vertices, mesh_vertices);
    for &v in &mesh_vertices {
        assert_eq!(table.vertex(v), mesh.vertex(v));
    }

    let over_table = DMeshAABBTree3::new(&table);
    let over_mesh = DMeshAABBTree3::new(mesh);
    assert_eq!(over_table.ids, mesh_ids);
    assert_eq!(over_table.ids, over_mesh.ids);
    let a = over_table.tree.as_ref().expect("nonempty table");
    let b = over_mesh.tree.as_ref().expect("nonempty mesh");
    assert_eq!(a.nodes(), b.nodes());
    assert_eq!(a.primitive_indices(), b.primitive_indices());
    for k in 0..200 {
        let t = f64::from(k);
        let p = [
            (t * 0.37) % 13.0 - 1.0,
            (t * 0.61) % 13.0 - 1.0,
            (t * 0.13) % 3.0 - 1.5,
        ];
        assert_eq!(
            over_table.find_nearest_triangle(p, f64::MAX),
            over_mesh.find_nearest_triangle(p, f64::MAX)
        );
        assert_eq!(
            over_table.find_nearest_triangle(p, 0.5),
            over_mesh.find_nearest_triangle(p, 0.5)
        );
        assert_eq!(
            over_table.any_triangle_within(p, 0.4),
            over_mesh.any_triangle_within(p, 0.4)
        );
    }
}

#[test]
fn a_triangle_table_of_an_unedited_mesh_builds_the_same_tree() {
    assert_same_as_mesh(&wavy_grid(11));
}

#[test]
fn a_triangle_table_of_an_edited_mesh_keeps_only_the_live_ids() {
    let mut mesh = wavy_grid(11);
    // A corner triangle takes its lone corner vertex with it, so both tables have freed ids.
    for tid in [0, 20, 40, 41, 100, 221] {
        mesh.remove_triangle(tid, true, false);
    }
    assert!(mesh.triangle_count() < mesh.max_triangle_id() as usize);
    assert!(mesh.vertex_count() < mesh.max_vertex_id() as usize);
    assert_same_as_mesh(&mesh);
}

#[test]
fn empty_index_has_no_hits_or_winding() {
    use super::{fast_winding::FastWinding, ray_intersection::Ray3d};
    let mesh = DMesh3::default();
    let tree = DMeshAABBTree3::new(&mesh);
    assert_eq!(tree.find_nearest_triangle([0.; 3], 1.), -1);
    assert!(!tree.any_triangle_within([0.; 3], 1.));
    assert_eq!(tree.find_nearest_triangles(&tree), None);
    assert_eq!(
        tree.find_nearest_hit_triangle(&Ray3d::new([0.; 3], [0., 0., 1.]), 1., None),
        Some(-1)
    );
    assert_eq!(FastWinding::new(&tree).fast_winding_number([0.; 3]), 0.);
}

#[test]
fn sparse_faces_queries_match_exhaustive_distances_and_rays() {
    use super::{
        dmesh3::tri_distance_sqr,
        ray_intersection::{ray_triangle_intersects, Ray3d},
    };
    let mut mesh = wavy_grid(11);
    for tid in [0, 20, 40, 41, 100, 221] {
        mesh.remove_triangle(tid, true, false);
    }
    let tree = DMeshAABBTree3::new(&mesh);
    for k in 0..70 {
        let t = f64::from(k);
        let p = [(0.13 + t * 0.37) % 11., (0.22 + t * 0.71) % 11., 2.];
        let ray = Ray3d::new(p, [0., 0., -1.]);
        let mut hit = -1;
        let mut distance = f64::MAX;
        let mut nearest = f64::MAX;
        let mut within = vec![];
        for id in mesh.triangle_indices() {
            let tri = mesh.get_tri_vertices(id as usize);
            let d = tri_distance_sqr(&tri, p);
            if d <= 6.25 {
                within.push((id, d.to_bits()));
            }
            if id % 3 == 0 {
                continue;
            }
            nearest = nearest.min(d);
            if let Some(h) = ray_triangle_intersects(&ray, tri[0], tri[1], tri[2]) {
                if h < distance {
                    distance = h;
                    hit = id;
                }
            }
        }
        let keep = |id| id % 3 != 0;
        assert_eq!(
            tree.find_nearest_hit_triangle(&ray, f64::MAX, Some(&keep)),
            Some(hit)
        );
        let tid = tree.find_nearest_triangle_where(p, f64::MAX, &keep);
        assert!(tid >= 0 && keep(tid));
        assert_eq!(
            tri_distance_sqr(&mesh.get_tri_vertices(tid as usize), p).to_bits(),
            nearest.to_bits()
        );
        let mut actual = vec![];
        tree.visit_triangles_within(p, 2.5, &mut |id, d| {
            actual.push((id, d.to_bits()));
            f64::INFINITY
        });
        actual.sort_unstable();
        assert_eq!(actual, within);
    }
}

#[test]
fn nearest_pair_over_sparse_meshes_matches_all_triangle_pairs() {
    use super::dist_triangle3_triangle3::dist_triangle3_triangle3;
    let mut a = wavy_grid(4);
    a.remove_triangle(0, true, false);
    let mut b = wavy_grid(5);
    b.remove_triangle(3, true, false);
    for p in &mut b.vertices {
        p[0] += 3.37;
        p[2] += 2.15;
    }
    let mut distance = f64::MAX;
    for i in a.triangle_indices() {
        for j in b.triangle_indices() {
            let d = dist_triangle3_triangle3(
                &b.get_tri_vertices(j as usize),
                &a.get_tri_vertices(i as usize),
            );
            distance = distance.min(d.distance_squared);
        }
    }
    let ((i, j), actual) = DMeshAABBTree3::new(&a)
        .find_nearest_triangles(&DMeshAABBTree3::new(&b))
        .expect("nonempty meshes");
    assert!(a.triangle_indices().any(|id| id == i));
    assert!(b.triangle_indices().any(|id| id == j));
    assert_eq!(actual.to_bits(), distance.sqrt().to_bits());
}

#[test]
fn compact_bounds_keep_sub_float_offsets_and_exact_radius_boundaries() {
    let mut mesh = DMesh3::default();
    for i in 0..8 {
        let x = 1e9 + 128.0 * f64::from(i) + 1.25;
        let v = mesh.append_vertex([x, 0., 0.]);
        mesh.append_vertex([x, 2., 0.]);
        mesh.append_vertex([x, 0., 2.]);
        mesh.append_triangle(v, v + 1, v + 2);
    }
    let tree = DMeshAABBTree3::new(&mesh);
    for i in 0..8 {
        let x = 1e9 + 128.0 * f64::from(i) + 1.25;
        let p = [x + 0.125, 0.25, 0.25];
        assert!(tree.any_triangle_within([x, 0.25, 0.25], 0.));
        assert_eq!(tree.find_nearest_triangle(p, 0.125), -1);
        assert_eq!(tree.find_nearest_triangle(p, 0.126), i);
        assert!(tree.any_triangle_within(p, 0.125));
    }
}

#[test]
fn every_grouped_triangle_survives_an_odd_count_and_extreme_coordinates() {
    let mut mesh = DMesh3::default();
    for x in [1e160, 0., 1., 2., 3.] {
        let v = mesh.append_vertex([x, 0., 0.]);
        mesh.append_vertex([x, 2., 0.]);
        mesh.append_vertex([x, 0., 2.]);
        mesh.append_triangle(v, v + 1, v + 2);
    }
    let tree = DMeshAABBTree3::for_reduction(&mesh);
    for (id, x) in [1e160, 0., 1., 2., 3.].into_iter().enumerate() {
        let p = [x, 0.25, 0.25];
        assert_eq!(tree.find_nearest_triangle(p, 0.1), id as i32);
    }
}
