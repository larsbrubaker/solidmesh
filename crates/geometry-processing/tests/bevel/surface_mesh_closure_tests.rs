//! The gate the surface
//! construction's answer has to pass before anything is published - every edge used by exactly two
//! faces. It is read on the built mesh because no step of the build can see it - a step knows the
//! ring it emitted, not whether the ring next door emitted the other side of it.

use solidmesh::bevel::surface::surface_mesh_closure;
use solidmesh_math::Vector3;
use solidmesh_mesh::solids::platonic_solids;
use solidmesh_mesh::Mesh;

/// A solid nothing has been done to is closed, and says nothing about where.
#[test]
fn a_solid_is_closed() {
    let (closed, open_at) =
        surface_mesh_closure::is_closed(&platonic_solids::create_cube(20.0, 20.0, 20.0));

    assert!(closed);
    assert_eq!(open_at, Vector3::ZERO);
}

/// A triangle taken out leaves its three edges used once each, and the place it names is one of
/// them - a place a refusal can be shown at rather than a bare "something went wrong".
#[test]
fn a_missing_triangle_is_three_open_edges_and_a_place_to_show() {
    let cube = platonic_solids::create_cube(20.0, 20.0, 20.0);
    let dropped = without(&cube, 0);

    let (open, open_at) = surface_mesh_closure::open_edge_count(&dropped);
    assert_eq!(open, 3);
    assert!(!surface_mesh_closure::is_closed(&dropped).0);

    let face = &cube.faces[0];
    let nearest = [face.v0, face.v1, face.v2]
        .iter()
        .map(|&corner| {
            (Vector3::from_vector3_float(cube.vertices[corner as usize]) - open_at).length()
        })
        .fold(f64::INFINITY, f64::min);

    assert!(
        nearest < 20.0,
        "the place named is the middle of one of the edges the missing triangle left open"
    );
}

/// And a surface doubled back over itself is not closed either, which is the failure this gate
/// exists for: manifoldness and shell count both accept a fold, and the edge use count does not.
#[test]
fn a_folded_over_face_is_not_closed_either() {
    let mut cube = platonic_solids::create_cube(20.0, 20.0, 20.0);
    let face = cube.faces[0];

    cube.faces.add(face.v0, face.v2, face.v1, &cube.vertices);

    assert_eq!(
        surface_mesh_closure::open_edge_count(&cube).0,
        3,
        "the three edges of the doubled triangle are used three times each"
    );
}

/// The same mesh less one face, which is the only way this fixture is built.
fn without(mesh: &Mesh, dropped: usize) -> Mesh {
    let mut left = Mesh::new();

    for &vertex in &mesh.vertices {
        left.vertices.push(vertex);
    }

    for (index, face) in mesh.faces.iter().enumerate() {
        if index == dropped {
            continue;
        }

        left.faces.add(face.v0, face.v1, face.v2, &left.vertices);
    }

    left
}

#[test]
fn a_pinched_bevel_is_rejected_at_the_shared_vertex_even_with_all_edges_paired() {
    let mut mesh = Mesh::new();
    let tip = Vector3::new(5., 6., 7.);
    mesh.vertices
        .push(solidmesh_math::Vector3Float::from_vector3(tip));
    for sign in [1., -1.] {
        let first = mesh.vertices.len() as i32;
        for i in 0..3 {
            let mut p = tip;
            p[i] += sign;
            mesh.vertices
                .push(solidmesh_math::Vector3Float::from_vector3(p));
        }
        let (a, b, c) = (first, first + 1, first + 2);
        for [i, j, k] in [[0, b, a], [0, a, c], [0, c, b], [a, b, c]] {
            if sign > 0. {
                mesh.faces.add(i, j, k, &mesh.vertices);
            } else {
                mesh.faces.add(i, k, j, &mesh.vertices);
            }
        }
    }
    assert_eq!(surface_mesh_closure::open_edge_count(&mesh).0, 0);
    assert_eq!(surface_mesh_closure::is_closed(&mesh), (false, tip));
}

#[test]
fn the_bevel_gate_refuses_a_triangle_collapsed_by_float_storage() {
    let mut mesh = platonic_solids::create_cube(20., 20., 20.);
    let f = mesh.faces[0];
    mesh.vertices[f.v1 as usize] = mesh.vertices[f.v0 as usize];
    assert!(mesh.is_2_manifold());
    assert!(!surface_mesh_closure::is_closed(&mesh).0);
}
