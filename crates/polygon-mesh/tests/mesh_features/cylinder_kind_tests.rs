//! What a cylinder fit says about the round it found, and why a ball has none: a hole's wall goes
//! all the way round and looks in, a peg's goes round and looks out, a filleted edge goes part
//! of the way and looks out; every face of a ball is refused as curved two ways and every face of
//! a thin ring as no cylinder (it bends gently along its length), and a rounding beside flats
//! too narrow to show where it ends still says that.

use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::shapes::{icosphere, prism, torus, uv_sphere};
use super::support::{filleted_box, hole_wall_face, plate_with_hole, stl_style};

fn features(mesh: &Mesh) -> MeshFeatures {
    MeshFeatures::new(mesh, &CancelToken::new()).expect("not cancelled")
}

/// A face of `mesh` whose normal lies across z and whose middle is `radius` from the z axis
/// through `(x, y)`.
fn wall_face(mesh: &Mesh, x: f64, y: f64, radius: f64) -> usize {
    (0..mesh.faces.len())
        .find(|&face| {
            let f = &mesh.faces[face];
            let at = |i: i32| mesh.vertices[usize::try_from(i).expect("a vertex")].as_vector3();
            let (a, b, c) = (at(f.v0), at(f.v1), at(f.v2));
            let middle = (a + b + c) * (1.0 / 3.0);
            let off = ((middle.x - x).powi(2) + (middle.y - y).powi(2)).sqrt();
            let normal = (b - a).cross(c - a).get_normal();
            (off - radius).abs() < radius * 0.05 && normal.z.abs() < 0.1
        })
        .expect("a face on the wall")
}

#[test]
fn a_holes_wall_goes_all_the_way_round_and_looks_in() {
    let (plate, _) = plate_with_hole();
    for mesh in [plate.clone(), stl_style(&plate)] {
        let fit = features(&mesh)
            .cylinder(hole_wall_face(&mesh), &CancelToken::new())
            .expect("the wall is a cylinder");
        assert!(fit.closed, "a hole goes all the way round");
        assert!(fit.inward, "a hole's wall looks in at its axis");
    }
}

#[test]
fn a_pegs_wall_goes_all_the_way_round_and_looks_out() {
    let peg = prism(32, 4.0, 12.0);
    let fit = features(&peg)
        .cylinder(wall_face(&peg, 0.0, 0.0, 4.0), &CancelToken::new())
        .expect("the wall is a cylinder");
    assert!(fit.closed);
    assert!(!fit.inward, "a peg's wall looks out");
}

#[test]
fn a_filleted_edge_goes_part_of_the_way_round_and_looks_out() {
    let mesh = filleted_box();
    let features = features(&mesh);
    let fit = (0..mesh.faces.len())
        .find_map(|face| features.cylinder(face, &CancelToken::new()).ok())
        .expect("the fillet is a cylinder");
    assert!(!fit.closed, "a fillet is part of a round");
    assert!(!fit.inward, "an outside rounding looks out");
}

/// `mesh` with every coordinate within a trillionth of zero made zero, so the copies of a uv
/// sphere's bottom pole (where the sine of a half turn leaves them 1e-16 apart) are one vertex
/// and the ball is closed: left apart, each face at that pole is a lone fan blade with open
/// borders on two sides, which is not a ball's surface.
fn closed(mut mesh: Mesh) -> Mesh {
    for vertex in &mut mesh.vertices {
        for c in [&mut vertex.x, &mut vertex.y, &mut vertex.z] {
            if c.abs() < 1e-12 {
                *c = 0.0;
            }
        }
    }
    mesh
}

#[test]
fn every_face_of_a_ball_is_refused_as_curved_two_ways_and_of_a_thin_ring_as_no_cylinder() {
    // a ring of tube 2 round 50 bends along its length 25 times less than round its tube: there
    // it is a pipe bent gently, refused, but not as a ball is
    let parts = [
        ("uv sphere", closed(uv_sphere(10.0, 24, 12)), true),
        ("fine uv sphere", closed(uv_sphere(10.0, 64, 32)), true),
        ("icosphere", icosphere(10.0, 2), true),
        ("torus 24x12", torus(50.0, 2.0, 24, 12), false),
        ("torus 64x32", torus(50.0, 2.0, 64, 32), false),
    ];
    let mut wrong = Vec::new();
    for (name, part, ball) in &parts {
        for mesh in [part.clone(), stl_style(part)] {
            let features = features(&mesh);
            for face in 0..mesh.faces.len() {
                let got = features.cylinder(face, &CancelToken::new());
                let right = match (ball, &got) {
                    (true, got) => *got == Err(FeatureError::DoublyCurved),
                    (false, Err(why)) => *why != FeatureError::DoublyCurved,
                    (false, Ok(_)) => false,
                };
                if !right {
                    wrong.push(format!("{name} face {face}: {got:?}"));
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(12)]
    );
}

#[test]
fn prepared_facets_give_the_same_fits() {
    let (plate, _) = plate_with_hole();
    let wall = hole_wall_face(&plate);
    let prepared = features(&plate);
    prepared
        .prepare_cylinders(&CancelToken::new())
        .expect("not cancelled");
    let found = features(&plate).cylinder(wall, &CancelToken::new());
    assert!(found.is_ok(), "{found:?}");
    assert_eq!(prepared.cylinder(wall, &CancelToken::new()), found);
}
