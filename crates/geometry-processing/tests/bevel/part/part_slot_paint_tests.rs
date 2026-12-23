//! The colors of a painted slotted hub after each of its fillets (`part_slot_mount_tests.rs` says what
//! the part is), one test for each way the level line builds them: the strips between two rounds, the
//! seams where a cove turns into a round, two rims seamed one after the other, a rim built after the
//! edge picked beside it, and the ride along an unpicked edge. One of the two surfaces a rim joins is
//! red and the rest of the part green, so whatever is left of that surface must be red and everything
//! else green, the round included: it takes the color that covers more of the part. No triangle of the
//! wrong color may be left on either side of a corner.

use std::sync::Arc;

use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartRequest,
};
use solidmesh::topology::BevelEdgeGroup;
use solidmesh_math::{Color, Vector3};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_slot_boss_tests::WithABoss;
use super::part_slot_floor_seam_tests::{with_both_floors, OTHER_FLOOR};
use super::part_slot_mount_tests::{slot_mount, SlotMount, HUB};

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);

const SEAMED: &str = "level-line: seamed at its cove-to-round corners";

/// The face's corners and its normal, or none for a face too thin to say which way it looks.
fn read(mesh: &Mesh, face: usize) -> ([Vector3; 3], Option<Vector3>) {
    let f = mesh.faces[face];
    let at = [f.v0, f.v1, f.v2].map(|v| Vector3::from_vector3_float(mesh.vertices[v as usize]));
    let square = (at[1] - at[0]).cross(at[2] - at[0]);
    let longest = [at[1] - at[0], at[2] - at[1], at[0] - at[2]]
        .map(|edge| edge.length())
        .into_iter()
        .fold(0.0, f64::max);
    let wide = square.length() > 1e-3 * longest;
    (at, wide.then(|| square.get_normal()))
}

/// Whether the face lies in the plane of the picked face of `pick` and looks its way.
fn on_the_face(pick: &BevelEdgeGroup, at: &[Vector3; 3], normal: Vector3) -> bool {
    let (out, distance) = (pick.anchor_normal0, pick.anchor_plane_distance0);
    normal.dot(out) > 0.9999 && at.iter().all(|p| (p.dot(out) - distance).abs() < 1e-3)
}

/// `mesh` with every face red that `red` says is, and the rest green.
fn painted(mut mesh: Mesh, red: impl Fn(&[Vector3; 3], Option<Vector3>) -> bool) -> Mesh {
    let colors = (0..mesh.faces.len())
        .map(|face| {
            let (at, normal) = read(&mesh, face);
            if red(&at, normal) {
                RED
            } else {
                GREEN
            }
        })
        .collect();
    mesh.face_colors = Some(colors);
    mesh
}

/// `mesh` with every one of `picks` filleted at `size`, none refused, by the way `route` names.
fn filleted(mesh: Mesh, picks: &[BevelEdgeGroup], size: f64, route: &str) -> Mesh {
    routing::set_last_route(None);
    let request = BevelPartRequest::new(Some(Arc::new(mesh)), picks.to_vec(), size, 8, true, 20.0);
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    let outcome = bevel_part_with_options(request, options, &CancelToken::new(), None)
        .unwrap_or_else(|error| panic!("the build ran: {error}"));
    for row in outcome.group_results.iter().flatten() {
        assert!(row.failure.is_none(), "{:?}", row.failure);
    }
    assert_eq!(routing::last_route().as_deref(), Some(route));
    outcome.mesh.expect("a part")
}

/// Every face of `mesh` wide enough to read wears the color `wanted` gives it, where it gives one, and
/// both colors are worn.
fn assert_worn(mesh: &Mesh, wanted: impl Fn(&[Vector3; 3], Vector3) -> Option<Color>) {
    let colors = mesh.face_colors.as_ref().expect("the part stays painted");
    assert_eq!(colors.len(), mesh.faces.len());
    let (mut worn, mut wrong) = ([0; 2], Vec::new());
    for (face, &color) in colors.iter().enumerate() {
        let (at, normal) = read(mesh, face);
        let Some(want) = normal.and_then(|normal| wanted(&at, normal)) else {
            continue;
        };
        worn[usize::from(want == RED)] += 1;
        if color != want {
            wrong.push((at, color));
        }
    }
    assert!(worn[0] > 0 && worn[1] > 0, "{worn:?}");
    assert!(
        wrong.is_empty(),
        "{} of {worn:?} faces: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(4)]
    );
}

/// The faces `picks` run round painted red, and still the only red after the fillet.
fn check_the_picked_faces(mesh: Mesh, picks: &[BevelEdgeGroup], size: f64, route: &str) {
    let red =
        |at: &[Vector3; 3], normal: Vector3| picks.iter().any(|pick| on_the_face(pick, at, normal));
    let part = painted(mesh, |at, normal| normal.is_some_and(|out| red(at, out)));
    let built = filleted(part, picks, size, route);
    assert_worn(&built, |at, normal| {
        Some(if red(at, normal) { RED } else { GREEN })
    });
}

fn mesh_of(part: &SlotMount) -> Mesh {
    Mesh::from_arrays(&part.vertices, &part.faces)
}

/// The Y slot's own face is curved, so here the hub's outer wall, which the rim meets it at, is the red
/// one: its facets stand upright, their corners on the hub's circle to within a facet's bow.
#[test]
fn the_strips_between_two_rounds_keep_the_colors_apart() {
    let on_the_wall = |at: &[Vector3; 3], normal: Vector3| {
        let middle = (at[0] + at[1] + at[2]) / 3.0;
        let outward = Vector3::new(middle.x, middle.y, 0.0).get_normal();
        normal.dot(outward) > 0.999
            && (at.iter()).all(|p| (HUB - 0.015..HUB + 1e-3).contains(&p.x.hypot(p.y)))
    };
    let part = slot_mount();
    let mesh = painted(mesh_of(&part), |at, normal| {
        normal.is_some_and(|out| on_the_wall(at, out))
    });
    let picks = [part.picks["y_slot"].clone()];
    let built = filleted(mesh, &picks, part.size, "level-line");
    assert_worn(&built, |at, normal| {
        Some(if on_the_wall(at, normal) { RED } else { GREEN })
    });
}

#[test]
fn the_seams_of_a_slots_floor_keep_the_colors_apart() {
    let part = slot_mount();
    let pick = part.picks["slot_floor"].clone();
    check_the_picked_faces(mesh_of(&part), &[pick], part.size, SEAMED);
}

/// The second rim is cut into the part the first one left, which carries no colors.
#[test]
fn two_rims_seamed_in_turn_keep_the_colors_apart() {
    let part = with_both_floors();
    let picks = ["slot_floor", OTHER_FLOOR].map(|pick| part.picks[pick].clone());
    check_the_picked_faces(mesh_of(&part), &picks, part.size, SEAMED);
}

/// The floor goes second, on the painted part the boss's root left.
#[test]
fn a_floor_built_after_a_bosss_root_keeps_the_colors_apart() {
    let part = WithABoss::new(8.0, 55.0);
    let red = |at: &[Vector3; 3], normal: Vector3| on_the_face(&part.floor, at, normal);
    let mesh = painted((*part.mesh).clone(), |at, normal| {
        normal.is_some_and(|out| red(at, out))
    });
    let picks = [part.floor.clone(), part.root(false)];
    let built = filleted(mesh, &picks, 1.0, SEAMED);
    assert_worn(&built, |at, normal| {
        Some(if red(at, normal) { RED } else { GREEN })
    });
}

/// The hub's root rides the plate's edge into the cusps, where the round narrows to nothing beside the
/// plate's side. With the plate's top red nothing else is; and with the whole plate red its side stays
/// red to the edge and the hub's wall green, under a round of one color.
#[test]
fn a_root_that_rides_an_edge_keeps_the_colors_apart() {
    const RIDES: &str = "level-line: rides an unpicked crease";
    let part = slot_mount();
    let root = part.picks["hub_root"].clone();
    let top = root.anchor_plane_distance0;
    check_the_picked_faces(
        mesh_of(&part),
        std::slice::from_ref(&root),
        part.size,
        RIDES,
    );

    let in_the_plate = |at: &[Vector3; 3]| at.iter().all(|p| p.z < top + 1e-3);
    let mesh = painted(mesh_of(&part), |at, _| in_the_plate(at));
    let built = filleted(mesh, &[root], part.size, RIDES);
    let above = |at: &[Vector3; 3]| at.iter().all(|p| p.z > top + part.size - 1e-3);
    assert_worn(&built, |at, _| {
        if in_the_plate(at) {
            Some(RED)
        } else {
            above(at).then_some(GREEN)
        }
    });
    let colors = built.face_colors.as_ref().expect("painted");
    let round: Vec<Color> = (0..built.faces.len())
        .filter(|&face| {
            // Off the hub's wall, and over the plate's top.
            let (at, normal) = read(&built, face);
            let middle = (at[0] + at[1] + at[2]) / 3.0;
            normal.is_some_and(|out| out.z > 0.1 && out.z < 0.99)
                && middle.z > top + 1e-3
                && middle.z < top + part.size
        })
        .map(|face| colors[face])
        .collect();
    assert!(round.len() > 50, "{}", round.len());
    assert!(round.iter().all(|&color| color == round[0]), "the round");
}
