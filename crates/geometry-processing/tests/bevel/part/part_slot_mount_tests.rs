//! Three 2 mm fillets on one real part, a slotted hub on a plate, each asked as MatterCAD asks it
//! (`BevelGeometry::Fitted`, crests allowed, 8 segments, bend threshold 20 degrees). The part's
//! mesh and the three picks, as the designs saved them, are in `tests/bevel/fixtures/slot-mount.json`.
//!
//! The part: a hub of radius 40, 60 tall, round the Z axis with a bore of radius 20, standing in the
//! end of a plate 22 thick whose sides y = -40 and y = 40 run tangent into it; across the hub's top a
//! slot along X (floor z = 50, walls y = -12 and y = 12) and a slot along Y (walls x = -7 and x = 7,
//! round bottom of radius 7 about z = 47). The picks, by name in the fixture:
//! - `slot_floor`: the rim of the X slot's floor between the bore and the outer wall at -x. It turns
//!   between a round (over the bore and the outer wall) and a cove (against the walls) at its four
//!   corners.
//! - `hub_root`: the hub's concave root on the plate. Where a side is tangent to the hub the plate's
//!   top narrows to a cusp of no width, so the cove rides the plate's unpicked, sharp top edge.
//! - `y_slot`: the rim of the Y slot's -y half: up its outer mouth, along both top edges and round
//!   the bore's mouth, all convex, turning at four corners on the top whose third edge is unpicked
//!   and stays sharp.
//!
//! A corner is measured by which way its facets face as well as by where its vertices stand: a
//! folded or twisted corner can keep every vertex within a few hundredths of the right surface.
//!
//! The ideal surface each round is measured against is written out below in closed form. The corners
//! of the slot floor's rim, where a cove meets a round, are `part_slot_floor_seam_tests.rs`'s; what
//! each pick is built by, and two of them picked at once, `part_slot_mount_picks_tests.rs`'s.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use serde::Deserialize;
use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartOutcome,
    BevelPartRequest,
};
use solidmesh::topology::BevelEdgeGroup;
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

use super::ridden_cove_shape::RiddenCove;

const RADIUS: f64 = 2.0;
pub(super) const HUB: f64 = 40.0;
pub(super) const BORE: f64 = 20.0;

#[derive(Deserialize)]
pub(super) struct SlotMount {
    pub(super) vertices: Vec<f64>,
    pub(super) faces: Vec<i32>,
    pub(super) picks: BTreeMap<String, BevelEdgeGroup>,
    pub(super) size: f64,
    pub(super) segments: i32,
    pub(super) bend_threshold_degrees: f64,
}

pub(super) fn slot_mount() -> SlotMount {
    let path = format!(
        "{}/tests/bevel/fixtures/slot-mount.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    serde_json::from_str(&text).unwrap_or_else(|e| panic!("{path}: {e}"))
}

/// The part with one pick filleted at `size`, by the call MatterCAD makes.
fn fillet(part: &SlotMount, pick: &str, size: f64) -> BevelPartOutcome {
    fillet_with(part, &[pick], size, |_| {})
}

/// The part with `picks` filleted together, as [`fillet`] does one, the request changed before it is
/// asked.
pub(super) fn fillet_with(
    part: &SlotMount,
    picks: &[&str],
    size: f64,
    change: impl FnOnce(&mut BevelPartRequest),
) -> BevelPartOutcome {
    let mut request = BevelPartRequest::new(
        Some(Arc::new(Mesh::from_arrays(&part.vertices, &part.faces))),
        picks.iter().map(|&pick| part.picks[pick].clone()).collect(),
        size,
        part.segments,
        true,
        part.bend_threshold_degrees,
    );
    change(&mut request);
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    bevel_part_with_options(request, options, &CancelToken::new(), None)
        .unwrap_or_else(|error| panic!("the build ran: {error}"))
}

/// The pick filleted at `size`, refused nowhere, as one closed part that does not cross
/// itself.
pub(super) fn sound_fillet(part: &SlotMount, pick: &str, size: f64) -> Mesh {
    sound(pick, fillet(part, pick, size))
}

/// The mesh of an answer to `pick` that refuses nothing and is one closed part that does not cross
/// itself.
pub(super) fn sound(pick: &str, outcome: BevelPartOutcome) -> Mesh {
    for row in outcome.group_results.iter().flatten() {
        assert!(row.failure.is_none(), "{pick} refused: {:?}", row.failure);
        assert!(
            row.loop_failures.is_none(),
            "{pick}: {:?}",
            row.loop_failures
        );
    }
    let mesh = outcome
        .mesh
        .unwrap_or_else(|| panic!("{pick} gives no mesh"));
    assert!(
        mesh.is_2_manifold() && mesh.is_closed_consistently_wound(),
        "{pick} is not closed"
    );
    assert_eq!(
        classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
        BooleanOperandVerdict::Clean,
        "{pick}"
    );
    mesh
}

/// The answer's vertices the source does not have: the round's own.
fn vertices_of_the_round(part: &SlotMount, mesh: &Mesh) -> Vec<Vector3> {
    let bits = |x: f64, y: f64, z: f64| [x as f32, y as f32, z as f32].map(|c| (c + 0.0).to_bits());
    let source: std::collections::HashSet<[u32; 3]> = part
        .vertices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|v| bits(v[0], v[1], v[2]))
        .collect();
    mesh.vertices
        .iter()
        .map(|v| Vector3::from_vector3_float(*v))
        .filter(|v| !source.contains(&bits(v.x, v.y, v.z)))
        .collect()
}

/// The farthest any of `points` stands off `surface` (a signed distance), and where.
fn worst(points: &[Vector3], surface: impl Fn(Vector3) -> f64) -> (f64, Vector3) {
    points
        .iter()
        .map(|&p| (surface(p), p))
        .max_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
        .expect("the round has vertices here")
}

/// The floor's rim clear of its corners: a round over the bore's mouth and over the outer wall, a
/// cove against each wall. The corners are `part_slot_floor_seam_tests.rs`'s.
#[test]
fn the_slot_floors_rim_rounds_at_two() {
    let part = slot_mount();
    let mesh = sound_fillet(&part, "slot_floor", part.size);
    check_the_slot_floor(&part, &mesh);
}

/// Every vertex of the floor's round clear of its corners, against its ideal surface.
pub(super) fn check_the_slot_floor(part: &SlotMount, mesh: &Mesh) {
    let round = vertices_of_the_round(part, mesh);
    let from_the_axis = |p: Vector3| p.x.hypot(p.y);

    // A setback or more clear of the corners, where the rim is one round or one cove, and only the
    // vertices inside the square the round is drawn in: past it the faces are flat and carry points
    // of their own.
    let of = |keep: &dyn Fn(Vector3) -> bool| -> Vec<Vector3> {
        round
            .iter()
            .copied()
            .filter(|&p| p.x < 0.0 && keep(p))
            .collect()
    };
    let within = |value: f64, low: f64| value > low + 1e-3 && value < low + RADIUS - 1e-3;
    let over_the_outer_wall =
        of(&|p| p.y.abs() < 7.0 && within(p.z, 48.0) && within(from_the_axis(p), HUB - RADIUS));
    let over_the_bore =
        of(&|p| p.y.abs() < 7.0 && within(p.z, 48.0) && within(from_the_axis(p), BORE));
    let against_the_walls =
        of(&|p| (-34.0..-25.0).contains(&p.x) && within(p.z, 50.0) && within(p.y.abs(), 10.0));
    for (name, points, (off, at)) in [
        (
            "outer wall",
            over_the_outer_wall.len(),
            worst(&over_the_outer_wall, |p| {
                (from_the_axis(p) - (HUB - RADIUS)).hypot(p.z - 48.0) - RADIUS
            }),
        ),
        (
            "bore",
            over_the_bore.len(),
            worst(&over_the_bore, |p| {
                (from_the_axis(p) - (BORE + RADIUS)).hypot(p.z - 48.0) - RADIUS
            }),
        ),
        (
            "walls",
            against_the_walls.len(),
            worst(&against_the_walls, |p| {
                (p.y.abs() - 10.0).hypot(p.z - 52.0) - RADIUS
            }),
        ),
    ] {
        assert!(points >= 14, "{name}: only {points} points on the round");
        assert!(off.abs() < 0.05, "{name}: {off} off its radius at {at:?}");
    }
}

/// The cove round the hub's root runs all the way into both cusps. Where the plate's top is
/// narrower than the cove, the cove ends ON the plate's edge, which nobody picked: the edge stays on
/// its line and sharp, the plate's sides stay as high as they were, and the cove is the circle of
/// radius 2 tangent to the hub through the edge, down to nothing at the cusp
/// (`ridden_cove_shape.rs`).
#[test]
fn the_hubs_root_rides_over_the_plates_edge_into_the_cusp() {
    let part = slot_mount();
    let mesh = sound_fillet(&part, "hub_root", part.size);
    check_the_hubs_root(&part, &mesh);
}

/// The hub's root at 2 against the cove it is owed.
pub(super) fn check_the_hubs_root(part: &SlotMount, mesh: &Mesh) {
    let owed = RiddenCove {
        hub: HUB,
        nose: None,
        top: 22.0,
        lean: 0.0,
        radius: RADIUS,
        loose: 1e-3,
    };
    // The edge from its corner in each cusp to where the plate's own rounded end begins.
    let edge = [
        (
            Vector3::new(3.1e-5, -40.0, 22.0),
            Vector3::new(120.322998, -39.999001, 22.0),
        ),
        (
            Vector3::new(0.057074, 39.999004, 22.0),
            Vector3::new(120.0, 40.0, 22.0),
        ),
    ];
    let measured = owed.measure(mesh, &edge);
    assert!(measured.corners > 1000, "{measured:#?}");
    assert!(measured.off.0 < 0.02, "{measured:#?}");
    // A round of 8 segments turns 11.25 degrees a row.
    assert!(measured.faces_off.0 < 12.0, "{measured:#?}");
    assert!(measured.fold.0 < 12.0, "a fold: {measured:#?}");
    assert!(measured.turn.0 < 22.0, "a crease: {measured:#?}");
    assert_eq!(measured.above_the_top, 0, "{measured:#?}");
    assert!(measured.edge_lost < 1e-3, "{measured:#?}");

    // The whole of the ride and the plain cove a little past it.
    let (off, faces_off) = owed.mirror_images(mesh, 14.0);
    assert!(
        off < 0.02 && faces_off < 12.0,
        "the two cusps are {off} and {faces_off} degrees apart"
    );

    // Everything the round did not draw is on the faces the part had.
    let strays = vertices_of_the_round(part, mesh)
        .into_iter()
        .filter(|p| p.z <= 22.0 || p.z >= 24.0 || p.x.hypot(p.y) >= HUB + RADIUS)
        .map(|p| {
            [p.z - 22.0, p.x.hypot(p.y) - HUB, p.y.abs() - HUB]
                .map(f64::abs)
                .into_iter()
                .fold(f64::INFINITY, f64::min)
        })
        .fold(0.0, f64::max);
    assert!(strays < 0.02, "a vertex {strays} off every face");
}

/// The part's surface at one of the Y slot's top corners, as a signed distance (positive outside),
/// read at x of either sign: the round of the top edge x = 7, z = 60 and the round of the mouth
/// edge down the hub's wall (`outer`) or the bore's, each a true cylinder of `radius`, meeting where
/// both are cut away, with the top's own edge past them left sharp.
fn top_corner(radius: f64, outer: bool, p: Vector3) -> f64 {
    let ball = if outer { HUB - radius } else { BORE + radius };
    let centre = (7.0 + radius, -(ball * ball - (7.0 + radius).powi(2)).sqrt());
    let sign = if outer { 1.0 } else { -1.0 };
    let wall = (sign * centre.0 / ball, sign * centre.1 / ball);
    let x = p.x.abs();
    let past_the_wall = sign * (x.hypot(p.y) - if outer { HUB } else { BORE });
    let past_the_side = 7.0 - x;
    let past_the_top = p.z - 60.0;

    // The mouth's round, between where the ball touches the slot's side and where it touches the
    // wall; the two walls themselves past those.
    let (u, v) = (x - centre.0, p.y - centre.1);
    let turn = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    let whole = turn((-1.0, 0.0), wall);
    let mouth = if turn((-1.0, 0.0), (u, v)) * whole > 0.0 && turn((u, v), wall) * whole > 0.0 {
        u.hypot(v) - radius
    } else {
        past_the_side.max(past_the_wall)
    };
    let (a, b) = (past_the_side + radius, past_the_top + radius);
    let top = if a > 0.0 && b > 0.0 {
        a.hypot(b) - radius
    } else {
        past_the_side.max(past_the_top)
    };
    mouth.max(top)
}

/// How far the round's vertices within a radius and a half of each top corner stand off the ideal corner: the worst,
/// where, and how many stand more than 0.05 off, by corner.
fn top_corners(
    part: &SlotMount,
    mesh: &Mesh,
    radius: f64,
) -> Vec<(&'static str, f64, Vector3, usize)> {
    let round = vertices_of_the_round(part, mesh);
    [
        ("mouth at -x", true, -1.0),
        ("mouth at +x", true, 1.0),
        ("bore at -x", false, -1.0),
        ("bore at +x", false, 1.0),
    ]
    .into_iter()
    .map(|(name, outer, side)| {
        let wall: f64 = if outer { HUB } else { BORE };
        let corner_y = -(wall * wall - 49.0).sqrt();
        let near: Vec<Vector3> = round
            .iter()
            .copied()
            .filter(|p| p.x * side > 6.9 && p.x * side < 7.0 + (1.5 * radius))
            .filter(|p| (p.y - corner_y).abs() < 1.5 * radius && p.z > 60.0 - (1.5 * radius))
            .collect();
        let (off, at) = worst(&near, |p| top_corner(radius, outer, p));
        let bumps = near
            .iter()
            .filter(|&&p| top_corner(radius, outer, p).abs() > 0.05)
            .count();
        (name, off, at, bumps)
    })
    .collect()
}

/// The facets of the round at each top corner, against the ideal corner: how far the worst one's
/// normal turns from the ideal's at its middle, in degrees, and how many are slivers, less than an
/// eighth of a facet's width high, that nothing forces. A sliver's own normal is noise, so it is counted and not measured. A
/// dark triangle or a crease in the picture is a facet turned away here.
///
/// A sliver is forced where one of its edges is itself that short: no triangle is higher than
/// its shortest edge, and the kept faces are cut round a corner in steps that short, one triangle of
/// the corner standing on each.
fn top_corner_facets(
    part: &SlotMount,
    mesh: &Mesh,
    radius: f64,
) -> Vec<(&'static str, f64, usize)> {
    let round: std::collections::HashSet<[u64; 3]> = vertices_of_the_round(part, mesh)
        .iter()
        .map(|p| [p.x, p.y, p.z].map(f64::to_bits))
        .collect();
    let thin = radius * 11.25_f64.to_radians() / 8.0;
    let at = |v: i32| Vector3::from_vector3_float(mesh.vertices[v as usize]);
    let is_round = |p: Vector3| round.contains(&[p.x, p.y, p.z].map(f64::to_bits));
    [
        ("mouth at -x", true, -1.0),
        ("mouth at +x", true, 1.0),
        ("bore at -x", false, -1.0),
        ("bore at +x", false, 1.0),
    ]
    .into_iter()
    .map(|(name, outer, side)| {
        let wall: f64 = if outer { HUB } else { BORE };
        let corner_y = -(wall * wall - 49.0).sqrt();
        let (mut worst_turn, mut slivers) = (0.0_f64, 0);
        for face in mesh.faces.iter() {
            let (a, b, c) = (at(face.v0), at(face.v1), at(face.v2));
            let middle = (a + b + c) / 3.0;
            let here = middle.x * side > 6.9
                && middle.x * side < 7.0 + (1.25 * radius)
                && (middle.y - corner_y).abs() < 1.5 * radius
                && middle.z > 60.0 - radius;
            if !here || !(is_round(a) && is_round(b) && is_round(c)) {
                continue;
            }

            let square = (b - a).cross(c - a);
            let longest = (b - a).length().max((c - b).length()).max((a - c).length());
            if square.length() < thin * longest {
                let shortest = (b - a).length().min((c - b).length()).min((a - c).length());
                slivers += usize::from(shortest >= thin);
                continue;
            }

            let step = 1e-5;
            let slope = |d: Vector3| {
                (top_corner(radius, outer, middle + d * step)
                    - top_corner(radius, outer, middle - d * step))
                    / (2.0 * step)
            };
            let ideal = Vector3::new(
                slope(Vector3::new(1.0, 0.0, 0.0)),
                slope(Vector3::new(0.0, 1.0, 0.0)),
                slope(Vector3::new(0.0, 0.0, 1.0)),
            );
            let turn = square.get_normal().dot(ideal.get_normal());
            worst_turn = worst_turn.max(turn.clamp(-1.0, 1.0).acos().to_degrees());
        }
        (name, worst_turn, slivers)
    })
    .collect()
}

/// Every vertex of the four corners is on the ideal corner, every facet faces the way the ideal does,
/// none is thin that need not be, and a corner is as smooth as its mirror across the slot. A segment
/// of the round turns 11.25 degrees, so a facet of it stands within half that of the ideal along the
/// arc and within the whole of it across the seam.
pub(super) fn check_the_top_corners(part: &SlotMount, mesh: &Mesh, size: f64) {
    let corners = top_corners(part, mesh, size);
    // The mouth's rows are drawn on the flat of the hub's wall, which it leaves by this much over a
    // radius: 0.05 at 2.
    let near = (size * size / (2.0 * HUB)).max(0.05);
    assert!(
        corners.iter().all(|(_, off, _, _)| off.abs() < near),
        "at {size}: {corners:#?}"
    );
    let facets = top_corner_facets(part, mesh, size);
    assert!(
        facets
            .iter()
            .all(|&(_, turn, slivers)| turn < 11.25 && slivers == 0),
        "at {size}: {facets:#?}"
    );
    assert!(
        facets
            .chunks(2)
            .all(|mirrors| (mirrors[0].1 - mirrors[1].1).abs() < 11.25 / 2.0),
        "at {size}: {facets:#?}"
    );
}

/// Where a round of the slot's top edge meets the round of its mouth in the hub's curved wall, the
/// two are carried on to the seam they meet in.
#[test]
fn the_y_slots_four_top_corners_are_smooth() {
    let part = slot_mount();
    check_the_top_corners(&part, &sound_fillet(&part, "y_slot", RADIUS), RADIUS);
}

/// Past the end of the mouth's round the top edge's round meets the bore's wall itself, and the
/// corner leaves no step there: the seam is on the wall's own facets, whose middles stand
/// 20 (1 - cos 1.5) = 0.007 inside the bore's radius.
#[test]
fn the_seam_past_the_round_is_on_the_bores_wall() {
    let part = slot_mount();
    let mesh = sound_fillet(&part, "y_slot", part.size);
    let on_the_seam: Vec<Vector3> = vertices_of_the_round(&part, &mesh)
        .into_iter()
        .filter(|p| p.x.abs() > 8.4 && p.x.abs() < 9.0 && p.z > 59.5 && p.z < 59.99)
        .filter(|p| p.y < 0.0 && (p.x.hypot(p.y) - BORE).abs() < 0.1)
        .collect();
    assert!(on_the_seam.len() >= 2, "{on_the_seam:?}");
    let (off, at) = worst(&on_the_seam, |p| p.x.hypot(p.y) - BORE);
    assert!(off.abs() < 0.008, "{off} off the bore at {at:?}");
}

/// The same corners from a quarter of that size to over twice it. At 1 and under the hub's wall is flat
/// enough across a mouth corner for its rounds' mitre, and from 4 the bore's rim meets both rounds
/// part way along an edge.
#[test]
fn the_y_slots_top_corners_are_smooth_at_other_sizes() {
    let part = slot_mount();
    for size in [0.5, 1.0, 1.5, 2.4, 2.8, 3.5, 4.0, 4.4] {
        check_the_top_corners(&part, &sound_fillet(&part, "y_slot", size), size);
    }
}

/// A size past what the hub's root takes is refused with one that fits, though the plate's top leaves
/// next to no room beside its own edge in the cusp: rounded onto that edge the root takes 9.5.
#[test]
fn the_hubs_root_too_large_is_told_a_size_that_fits() {
    let part = slot_mount();
    for size in [12.0, 20.0] {
        let outcome = fillet_with(&part, &["hub_root"], size, |request| {
            request.size_search_budget_ms = 600_000;
        });
        let row = outcome.group_results[0].as_ref().expect("a row");
        assert!(row.failure.is_some(), "{size}: {row:?}");
        let fits = row.largest_size_that_fits.expect("a size that fits");
        println!("{size}: up to {fits} fits");
        assert!(fits > 9.0 && fits < 12.0, "{size}: {fits}");
        sound_fillet(&part, "hub_root", fits);
    }
}

/// Each pick's route, room, rows and time at a few sizes. `PICK` and `SIZES` narrow it, `OUT` names
/// a directory the answers are written to as OBJ.
#[test]
#[ignore = "a probe: prints what each pick comes to, asserts nothing"]
fn probe_the_slot_mount() {
    let part = slot_mount();
    let only = std::env::var("PICK").ok();
    let sizes = std::env::var("SIZES").unwrap_or_else(|_| "2".to_string());
    for pick in part
        .picks
        .keys()
        .filter(|p| only.as_ref().is_none_or(|o| o == *p))
    {
        for size in sizes.split(',').map(|s| s.parse::<f64>().expect("a size")) {
            routing::set_first_route(None);
            routing::set_last_route(None);
            let rooms = Arc::new(Mutex::new(Vec::new()));
            let heard = Arc::clone(&rooms);
            routing::set_watch_room(Some(Arc::new(move |room| {
                heard.lock().expect("one thread").push(room)
            })));
            let started = Instant::now();
            let outcome = fillet(&part, pick, size);
            routing::set_watch_room(None);
            println!(
                "{pick} at {size}: {:.2} s, rooms {:?}, first {:?}, last {:?}",
                started.elapsed().as_secs_f64(),
                rooms.lock().expect("one thread"),
                routing::first_route(),
                routing::last_route()
            );
            for row in outcome.group_results.iter().flatten() {
                println!(
                    "  {} edges, {} loops, fits {:?}, {:?} {:?}",
                    row.edge_count,
                    row.loop_count,
                    row.largest_size_that_fits,
                    row.failure,
                    row.loop_failures
                );
            }
            let Some(mesh) = &outcome.mesh else { continue };
            println!(
                "  {} faces, {:?}",
                mesh.faces.len(),
                classify_boolean_operand(mesh, Matrix4X4::IDENTITY, false)
            );
            if pick == "y_slot" {
                println!("  {:?}", top_corners(&part, mesh, size));
            }
            if let Ok(directory) = std::env::var("OUT") {
                let mut text = String::new();
                for v in mesh.vertices.iter() {
                    text += &format!("v {} {} {}\n", v.x, v.y, v.z);
                }
                for f in mesh.faces.iter() {
                    text += &format!("f {} {} {}\n", f.v0 + 1, f.v1 + 1, f.v2 + 1);
                }
                std::fs::write(format!("{directory}/{pick}-{size}.obj"), text).expect("written");
            }
        }
    }
}
