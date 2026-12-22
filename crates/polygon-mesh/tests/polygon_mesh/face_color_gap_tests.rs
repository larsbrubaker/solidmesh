//! The color of the faces that close a gap in a painted part
//! (`Mesh::restore_face_colors_from_surfaces`): each is part of the side it closes, so color
//! spreads over a whole flat or gently curved side before it crosses an edge to the next one.
//! Most start from a plate with a round bore, whose broad sides are fans reaching the bore: many
//! of the triangles in a gap there touch only the wall of the bore.

use std::f64::consts::TAU;

use solidmesh_math::{Color, Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::csg::{boolean_processing::do_boolean, BooleanOptions, CsgModes};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{AdvancedRepairOptions, CancelToken, Mesh};

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);
const BLUE: Color = Color::rgba(0, 0, 255, 255);

const BORE_RADIUS: f64 = 18.0;

/// A closed prism along x whose outline is `outline`, going counterclockwise seen from +x.
fn prism(outline: &[[f64; 2]], length: f64) -> Mesh {
    let mut mesh = Mesh::new();
    let count = outline.len() as i32;
    for x in [-length / 2.0, length / 2.0] {
        for [y, z] in outline {
            mesh.vertices.push(Vector3Float::new(x, *y, *z));
        }
    }
    for side in 0..count {
        let next = (side + 1) % count;
        mesh.faces.add(side, next, count + next, &mesh.vertices);
        mesh.faces
            .add(side, count + next, count + side, &mesh.vertices);
    }
    for side in 1..count - 1 {
        mesh.faces.add(0, side + 1, side, &mesh.vertices);
        mesh.faces
            .add(count, count + side, count + side + 1, &mesh.vertices);
    }
    assert!(mesh.is_closed_consistently_wound() && mesh.get_volume() > 0.0);
    mesh
}

/// The outline of the bore, 40 sides round.
fn circle() -> Vec<[f64; 2]> {
    (0..40)
        .map(|side| {
            let (sin, cos) = (TAU * f64::from(side) / 40.0).sin_cos();
            [BORE_RADIUS * cos, BORE_RADIUS * sin]
        })
        .collect()
}

/// A red 3 x 80 x 60 plate with a green bore of 40 sides along x.
fn bored_plate() -> Mesh {
    do_boolean(
        &create_cube(3.0, 80.0, 60.0),
        Matrix4X4::IDENTITY,
        &prism(&circle(), 10.0),
        Matrix4X4::IDENTITY,
        CsgModes::Subtract,
        &CancelToken::new(),
        &BooleanOptions {
            mesh_colors: Some(vec![RED, GREEN]),
            ..BooleanOptions::default()
        },
    )
    .expect("the bore cuts")
}

fn corners(mesh: &Mesh, face: usize) -> [Vector3; 3] {
    let f = mesh.faces[face];
    [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize].as_vector3())
}

fn normal(mesh: &Mesh, face: usize) -> Vector3 {
    let [a, b, c] = corners(mesh, face);
    (b - a).cross(c - a).get_normal()
}

fn middle(mesh: &Mesh, face: usize) -> Vector3 {
    let [a, b, c] = corners(mesh, face);
    (a + b + c) / 3.0
}

fn is_broad(mesh: &Mesh, face: usize) -> bool {
    normal(mesh, face).x.abs() > 0.999
}

fn is_bore(mesh: &Mesh, face: usize) -> bool {
    !is_broad(mesh, face)
        && corners(mesh, face)
            .iter()
            .all(|p| p.y.hypot(p.z) < BORE_RADIUS + 0.01)
}

/// `mesh` with the faces `gone` picks out left off, keeping the others' colors.
fn without(mesh: &Mesh, gone: impl Fn(usize) -> bool) -> Mesh {
    let painted = mesh.face_colors.as_ref().expect("painted");
    let mut open = Mesh::new();
    open.vertices = mesh.vertices.clone();
    let mut colors = Vec::new();
    for face in (0..mesh.faces.len()).filter(|&face| !gone(face)) {
        let f = mesh.faces[face];
        open.faces.add(f.v0, f.v1, f.v2, &open.vertices);
        colors.push(painted[face]);
    }
    assert!(open.faces.len() < mesh.faces.len(), "something is missing");
    open.face_colors = Some(colors);
    open
}

/// The quarter of the plate's broad side at +x that is at +y and -z.
fn quarter(plate: &Mesh, face: usize) -> bool {
    let at = middle(plate, face);
    is_broad(plate, face) && at.x > 0.0 && at.y > 0.0 && at.z < 0.0
}

/// How many of `mesh`'s faces are not `expected`.
fn miscolored(mesh: &Mesh, expected: impl Fn(usize) -> Color) -> usize {
    let colors = mesh.face_colors.as_ref().expect("still painted");
    assert_eq!(colors.len(), mesh.faces.len());
    (0..colors.len())
        .filter(|&face| colors[face] != expected(face))
        .count()
}

fn assert_closed_red_with_a_green_bore(closed: &Mesh, plate: &Mesh) {
    assert!(closed.is_closed_consistently_wound());
    let change = closed.get_volume() - plate.get_volume();
    assert!(change.abs() < 0.01, "closed flat, not {change} off");
    let wrong = miscolored(closed, |f| if is_bore(closed, f) { GREEN } else { RED });
    assert_eq!(wrong, 0, "of {} faces", closed.faces.len());
}

/// `mesh`'s colors put back from what is left of it without the faces `gone` picks out: the same
/// faces close the gap, so their right colors are the ones they had.
fn assert_gap_fills_as_it_was(mesh: &Mesh, gone: impl Fn(usize) -> bool) {
    let source = without(mesh, gone);
    let mut rebuilt = mesh.clone();
    rebuilt.face_colors = None;
    rebuilt.restore_face_colors_from_surfaces(&source);
    let painted = mesh.face_colors.as_ref().expect("painted");
    let wrong = miscolored(&rebuilt, |face| painted[face]);
    assert_eq!(wrong, 0, "of {} faces", painted.len());
}

#[test]
fn a_closed_gap_in_a_broad_side_is_that_side_and_not_the_bore_it_touches() {
    let plate = bored_plate();
    let open = without(&plate, |face| quarter(&plate, face));
    let mut closed = open.auto_repaired().expect("the repair runs");
    closed.restore_face_colors_from_surfaces(&open);
    assert_closed_red_with_a_green_bore(&closed, &plate);
}

#[test]
fn the_advanced_repair_closes_a_broad_side_in_its_own_color() {
    let plate = bored_plate();
    let open = without(&plate, |face| quarter(&plate, face));
    let options = AdvancedRepairOptions {
        fill_holes: true,
        ..Default::default()
    };
    let closed = open
        .advanced_repaired(&options, &CancelToken::new())
        .expect("the repair runs");
    assert_closed_red_with_a_green_bore(&closed, &plate);
}

/// A gap across the edge between a broad side and the bore, taking some of each. Red fills the
/// flat part and green goes on round the bore, and the two meet at the edge.
#[test]
fn a_gap_across_the_edge_of_a_bore_keeps_each_color_on_its_own_side() {
    let plate = bored_plate();
    let bore_part = |face: usize| {
        let at = middle(&plate, face);
        is_bore(&plate, face) && at.y > 0.0 && at.z < 0.0
    };
    let gone = |face: usize| quarter(&plate, face) || bore_part(face);
    let missing = |bore: bool| {
        (0..plate.faces.len())
            .filter(|&face| gone(face) && is_bore(&plate, face) == bore)
            .count()
    };
    assert!(missing(true) > 4 && missing(false) > 4);
    assert_gap_fills_as_it_was(&plate, gone);
}

/// A whole end of a bar is missing, so every face beside the gap is a wall standing square to it.
/// There is nothing flat to start from: the walls' color crosses the edge and fills the end.
#[test]
fn an_end_with_only_square_walls_round_it_takes_their_color() {
    let mut bar = prism(&circle(), 30.0);
    let near_end = |face: usize| normal(&bar, face).x < -0.999;
    let colors = (0..bar.faces.len())
        .map(|face| if near_end(face) { BLUE } else { RED })
        .collect();
    bar.face_colors = Some(colors);
    assert_gap_fills_as_it_was(&bar, |face| normal(&bar, face).x > 0.999);
}

/// A red block with a blue chamfer, missing the strip of its top beside the edge between them and
/// all but the farthest strip of the chamfer. Red reaches the edge long before blue does. The edge
/// is a shallow one, at 30 degrees shallower than some bends in a coarse round, but the chamfer is
/// flat, so blue fills it before red goes over the edge.
#[test]
fn a_gap_across_a_chamfer_keeps_each_color_on_its_own_side() {
    for degrees in [30.0_f64, 45.0] {
        let block = chamfered_block(degrees);
        assert_gap_fills_as_it_was(&block, |face| {
            let at = middle(&block, face);
            (is_chamfer(&block, face) && at.y < 18.0)
                || (normal(&block, face).z > 0.999 && at.y > 5.0)
        });
    }
}

fn is_chamfer(mesh: &Mesh, face: usize) -> bool {
    let n = normal(mesh, face);
    n.y > 0.4 && n.z > 0.4
}

/// A red block whose blue chamfer slopes `degrees` down from its top, both cut into strips along
/// x, as a repair would cut them.
fn chamfered_block(degrees: f64) -> Mesh {
    const STRIPS: usize = 6;
    let lerp =
        |a: [f64; 2], b: [f64; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    let (edge, far) = ([10.0, 15.0], [-20.0, 15.0]);
    let wall = [20.0, 15.0 - 10.0 * degrees.to_radians().tan()];
    let mut outline = vec![[-20.0, -10.0], [20.0, -10.0]];
    for k in 0..STRIPS {
        outline.push(lerp(wall, edge, k as f64 / STRIPS as f64));
    }
    for k in 0..=STRIPS {
        outline.push(lerp(edge, far, k as f64 / STRIPS as f64));
    }
    let mut block = prism(&outline, 30.0);
    let colors = (0..block.faces.len())
        .map(|face| if is_chamfer(&block, face) { BLUE } else { RED })
        .collect();
    block.face_colors = Some(colors);
    block
}
