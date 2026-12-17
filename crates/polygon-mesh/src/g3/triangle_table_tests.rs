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
    assert_eq!(over_table.box_to_index, over_mesh.box_to_index);
    assert_eq!(over_table.box_centers, over_mesh.box_centers);
    assert_eq!(over_table.box_extents, over_mesh.box_extents);
    assert_eq!(over_table.index_list, over_mesh.index_list);
    assert_eq!(over_table.triangles_end, over_mesh.triangles_end);
    assert_eq!(over_table.root_index, over_mesh.root_index);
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
