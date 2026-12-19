//! The edge graph built a budget of faces at a time (`MeshEdgeGraphSteps`) is the graph built in
//! one go (`Mesh::get_mesh_edge_graph`), on closed solids, a mesh with non-manifold and
//! degenerate faces, an empty mesh, Batman.stl and a 100,000-face sheet, at budgets from one face
//! up; and a big mesh's graph takes many steps, so a frame can stop between them.

use solidmesh_math::Vector3Float;
use solidmesh_mesh::processors::stl_processing;
use solidmesh_mesh::solids::platonic_solids;
use solidmesh_mesh::{CancelToken, Mesh, MeshEdgeGraph, MeshEdgeGraphSteps};

/// The graph built in steps of `budget` faces, and how many steps it took.
fn stepped_graph(mesh: &Mesh, budget: usize) -> (MeshEdgeGraph, usize) {
    let mut steps = MeshEdgeGraphSteps::new(mesh);
    let mut count = 0;
    loop {
        count += 1;
        if let Some(graph) = steps.step(budget) {
            return (graph, count);
        }
        assert!(count < 10_000_000, "the stepped graph never finished");
    }
}

fn batman() -> Mesh {
    let path = format!("{}/tests/fixtures/Batman.stl", env!("CARGO_MANIFEST_DIR"));
    stl_processing::load_file(std::path::Path::new(&path), &CancelToken::new(), None)
        .expect("Batman.stl loads")
}

/// A flat `columns x rows` grid of squares, two triangles each.
fn sheet(columns: i32, rows: i32) -> Mesh {
    let mut mesh = Mesh::new();
    for y in 0..=rows {
        for x in 0..=columns {
            mesh.vertices
                .push(Vector3Float::new(f64::from(x), f64::from(y), 0.0));
        }
    }
    let at = |x: i32, y: i32| y * (columns + 1) + x;
    for y in 0..rows {
        for x in 0..columns {
            mesh.faces
                .add(at(x, y), at(x + 1, y), at(x + 1, y + 1), &mesh.vertices);
            mesh.faces
                .add(at(x, y), at(x + 1, y + 1), at(x, y + 1), &mesh.vertices);
        }
    }
    mesh
}

/// Three faces on one edge, a boundary, and two degenerate faces (a repeated corner), whose
/// repeated slots compare equal.
fn non_manifold_and_degenerate() -> Mesh {
    let mut mesh = Mesh::new();
    for (x, y, z) in [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, 1.0),
    ] {
        mesh.vertices.push(Vector3Float::new(x, y, z));
    }
    mesh.faces.add(0, 1, 2, &mesh.vertices);
    mesh.faces.add(0, 3, 1, &mesh.vertices);
    mesh.faces.add(0, 1, 4, &mesh.vertices);
    mesh.faces.add(2, 2, 4, &mesh.vertices);
    mesh.faces.add(1, 4, 1, &mesh.vertices);
    mesh
}

#[test]
fn the_edge_graph_built_in_steps_is_the_graph_built_in_one_go() {
    let meshes = [
        ("tetrahedron", platonic_solids::create_tetrahedron(1.0)),
        ("cube", platonic_solids::create_cube(10.0, 10.0, 10.0)),
        ("icosahedron", platonic_solids::create_icosahedron(1.0)),
        ("non-manifold", non_manifold_and_degenerate()),
        ("empty", Mesh::new()),
        ("Batman", batman()),
        ("sheet", sheet(250, 200)),
    ];
    for (name, mesh) in &meshes {
        let one_go = mesh.get_mesh_edge_graph();
        for budget in [1, 7, 1_000, 4_096, usize::MAX / 8] {
            let (stepped, _) = stepped_graph(mesh, budget);
            assert_eq!(stepped, one_go, "{name} in steps of {budget} faces");
        }
    }
}

#[test]
fn a_big_mesh_s_edge_graph_spans_many_steps() {
    let mesh = sheet(250, 200);
    assert_eq!(mesh.faces.len(), 100_000);
    let (_, count) = stepped_graph(&mesh, 4_096);
    // Filling alone is 100,000 / 4,096 steps; the sort, merges and walk add more.
    assert!(count > 50, "the graph was built in {count} steps");
}

#[test]
fn unlimited_budget_can_finish_a_partial_row_walk() {
    let mesh = platonic_solids::create_tetrahedron(1.0);
    let mut steps = MeshEdgeGraphSteps::new(&mesh);
    // Four fills, one sort, then a partial walk with a nonzero cursor.
    for _ in 0..6 {
        assert!(steps.step(1).is_none());
    }
    assert_eq!(steps.step(usize::MAX), Some(mesh.get_mesh_edge_graph()));
}

#[test]
fn resume_merges_at_run_boundaries_with_duplicates_and_short_tails() {
    for count in [255, 256, 257, 511, 512, 513, 1025] {
        let mut mesh = sheet(513, 1);
        mesh.faces.truncate(count);
        // Repeat a vertex so two slots from the same face compare equal.
        mesh.faces.add(0, 0, 1, &mesh.vertices);
        let expected = mesh.get_mesh_edge_graph();
        let mut steps = MeshEdgeGraphSteps::new(&mesh);
        for _ in 0..count + 1 {
            assert!(steps.step(0).is_none());
        }
        for _ in 0..(count + 1usize).div_ceil(256) + 1 {
            assert!(steps.step(1).is_none());
        }
        assert_eq!(steps.step(usize::MAX), Some(expected));
        assert_eq!(stepped_graph(&mesh, 0).0, mesh.get_mesh_edge_graph());
    }
}

#[test]
fn changing_budgets_finish_once_even_on_empty_and_partial_runs() {
    let budgets = [0, 7, 1, 0, 255, 257, 3, 63];
    for n in [0, 1, 255, 256, 257, 511, 512, 513, 2049] {
        let mut mesh = sheet(1025, 1);
        mesh.faces.truncate(n);
        let mut steps = MeshEdgeGraphSteps::new(&mesh);
        let expected = mesh.get_mesh_edge_graph();
        let result = budgets
            .into_iter()
            .cycle()
            .take(2000)
            .find_map(|budget| steps.step(budget));
        assert_eq!(result, Some(expected), "face count {n}");
        assert!(steps.step(0).is_none());
        assert!(steps.step(usize::MAX).is_none());
    }
}
