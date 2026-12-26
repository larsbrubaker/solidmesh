//! A cove run into a cusp, on parts made for it (`hub_on_a_slab.rs`), each asked as MatterCAD asks it
//! and measured against the shape owed (`ridden_cove_shape.rs`): the sizes, places and shapes a hub
//! on a slab comes in. Where the round cannot be right the answer owed is the refusal a pick had
//! before, never a part that is wrong.

use std::collections::HashSet;
use std::sync::{Arc, Mutex};

use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartOutcome,
    BevelPartRequest, BevelProgress, BevelProgressReport,
};
use solidmesh::bevel::BevelAdvisoryCode;
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind, FeatureEdgeSet};
use solidmesh_math::{Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_bevel_platform_bits_tests::digest;
use super::part_progress_without_the_clock_tests::WatchInstalled;
use super::ridden_cove_shape::RiddenCove;
use crate::hub_on_a_slab::{BuiltHub, HubOnASlab};
use crate::level_line_fixture::LevelLineFixture;

/// The sides of every hub here.
const SIDES: usize = 128;

pub(super) fn round_it(mesh: Mesh, picks: Vec<BevelEdgeGroup>, size: f64) -> BevelPartOutcome {
    // The search for a size that fits runs to its end, however slow the machine.
    round_it_searching(mesh, picks, size, 600_000)
}

/// As [`round_it`], a refusal's search for a size that fits given `milliseconds`: none where only
/// whether the pick builds is asked.
fn round_it_searching(
    mesh: Mesh,
    picks: Vec<BevelEdgeGroup>,
    size: f64,
    milliseconds: i32,
) -> BevelPartOutcome {
    let mut request = BevelPartRequest::new(Some(Arc::new(mesh)), picks, size, 8, true, 20.0);
    request.size_search_budget_ms = milliseconds;
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    bevel_part_with_options(request, options, &CancelToken::new(), None)
        .unwrap_or_else(|error| panic!("the build ran: {error}"))
}

pub(super) fn as_it_stands(p: Vector3) -> Vector3 {
    p
}

/// The whole root rounded at `size` where the part stands.
fn whole_root(part: &HubOnASlab, size: f64) -> BevelPartOutcome {
    let built = part.build();
    let pick = built.pick(
        built.root.len() / 2,
        BevelSelectionKind::TangentChain,
        as_it_stands,
    );
    round_it(built.mesh(as_it_stands, false), vec![pick], size)
}

/// The part of an answer refused nowhere: closed, and not crossing itself.
pub(super) fn sound(outcome: BevelPartOutcome) -> Mesh {
    for row in outcome.group_results.iter().flatten() {
        assert!(
            row.failure.is_none() && row.loop_failures.is_none(),
            "refused: {:?} {:?}",
            row.failure,
            row.loop_failures
        );
    }
    let mesh = outcome.mesh.expect("an answer refused nowhere has a mesh");
    assert!(mesh.is_2_manifold() && mesh.is_closed_consistently_wound());
    assert_eq!(
        classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
        BooleanOperandVerdict::Clean
    );
    mesh
}

/// Refused, for one of the reasons the pick had before.
fn assert_refused(outcome: &BevelPartOutcome) {
    let row = outcome.group_results[0].as_ref().expect("a row");
    let code = row.failure.as_ref().map(|advisory| advisory.code());
    assert!(
        matches!(
            code,
            Some(
                BevelAdvisoryCode::SizeReachesPastCrease
                    | BevelAdvisoryCode::SurfaceStripRunsOffACurvedFace
            )
        ),
        "{row:?}"
    );
}

fn owed(part: &HubOnASlab, size: f64) -> RiddenCove {
    RiddenCove {
        hub: part.radius,
        nose: None,
        top: part.slab,
        lean: part.lean,
        radius: size,
        loose: 0.0,
    }
}

/// What the shape turns over the one segment of the round and the one side of the hub a facet spans.
fn spans(owed: &RiddenCove) -> f64 {
    (90.0 / 8.0) + owed.turn_a_side(SIDES)
}

/// The shape owed, within what the hub's sides and the round's segments leave of it. A corner is off
/// by less than a hundredth of the size and the hub's side it is on. A facet spans one segment of the
/// round and one side of the hub, so it faces off the shape by at most half of what the shape turns
/// over the two, and turns from its neighbour by at most the whole of it past the shape; the
/// closer bounds below are what sound rounds measure, so a fold is over them. Nothing is raised, and
/// the edge is kept.
fn assert_shape(owed: &RiddenCove, mesh: &Mesh, built: &BuiltHub) {
    assert_shape_within(owed, mesh, built, (owed.radius / 100.0) + 0.02);
}

/// [`assert_shape`] with no corner as far off as `corners_within`.
pub(super) fn assert_shape_within(
    owed: &RiddenCove,
    mesh: &Mesh,
    built: &BuiltHub,
    corners_within: f64,
) {
    let measured = owed.measure(mesh, &built.edge_segments());
    let spans = spans(owed);
    println!("size {}, spans {spans}: {measured:?}", owed.radius);
    assert!(measured.corners > 300, "{measured:#?}");
    assert!(measured.off.0 < corners_within, "{measured:#?}");
    assert!(measured.faces_off.0 < spans / 2.0, "{measured:#?}");
    // How far the facets of a sound round face off it, turn from their neighbours past it, and turn
    // from them at all, by the most measured here: the hub's sides are the larger part of a facet of
    // a round under 1.
    let (off, fold, turn) = if owed.radius < 1.0 {
        (12.0, 23.0, 37.0)
    } else {
        (8.5, 15.5, 25.5)
    };
    assert!(measured.faces_off.0 < off, "{measured:#?}");
    assert!(measured.fold.0 < fold, "a fold: {measured:#?}");
    assert!(measured.turn.0 < turn, "a crease: {measured:#?}");
    assert_eq!(measured.above_the_top, 0, "{measured:#?}");
    assert!(measured.edge_lost < 1e-3, "{measured:#?}");
}

#[test]
fn a_cove_runs_into_both_cusps_at_every_size() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    for size in [0.5, 1.0, 3.0, 5.0] {
        let mesh = sound(whole_root(&part, size));
        assert!(
            routing::last_route().is_some_and(|route| route.contains("rides an unpicked crease")),
            "{:?}",
            routing::last_route()
        );
        let owed = owed(&part, size);
        assert_shape(&owed, &mesh, &built);
        // The two are cut into facets from opposite ends of the root, so their diagonals differ.
        let (off, faces_off) = owed.mirror_images(&mesh, 25.0);
        assert!(
            off < (size / 100.0) + 0.02 && faces_off < spans(&owed),
            "size {size}: the two cusps are {off} and {faces_off} degrees apart"
        );
    }
}

/// The same part turned over, moved and mirrored rounds to the same shape.
#[test]
fn the_ride_does_not_depend_on_where_the_part_stands() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    let (sine, cosine) = 0.6_f64.sin_cos();
    let (tilt_sine, tilt_cosine) = 2.2_f64.sin_cos();
    let axes = [
        Vector3::new(cosine, sine * tilt_cosine, sine * tilt_sine),
        Vector3::new(-sine, cosine * tilt_cosine, cosine * tilt_sine),
        Vector3::new(0.0, -tilt_sine, tilt_cosine),
    ];
    let to = Vector3::new(17.0, -9.0, 4.0);
    for mirrors in [false, true] {
        let hand = if mirrors { -1.0 } else { 1.0 };
        let place = |p: Vector3| (axes[0] * (p.x * hand)) + (axes[1] * p.y) + (axes[2] * p.z) + to;
        let pick = built.pick(20, BevelSelectionKind::TangentChain, place);
        let mesh = sound(round_it(built.mesh(place, mirrors), vec![pick], 3.0));
        let vertices: Vec<f64> = mesh
            .vertices
            .iter()
            .flat_map(|&v| {
                let p = Vector3::from_vector3_float(v) - to;
                [p.dot(axes[0]) * hand, p.dot(axes[1]), p.dot(axes[2])]
            })
            .collect();
        let faces: Vec<i32> = mesh
            .faces
            .iter()
            .flat_map(|f| {
                if mirrors {
                    [f.v0, f.v2, f.v1]
                } else {
                    [f.v0, f.v1, f.v2]
                }
            })
            .collect();
        let back = Mesh::from_arrays(&vertices, &faces);
        assert_shape(&owed(&part, 3.0), &back, &built);
    }
}

/// Part of the root picked, from one cusp to partway round: the round runs into the cusp and stops
/// flat at the other end.
#[test]
fn a_cove_with_a_cusp_at_one_end_stops_flat_at_the_other() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    for from_the_first in [true, false] {
        let count = built.root.len() - 1;
        let picks = (0..count / 2)
            .map(|k| if from_the_first { k } else { count - 1 - k })
            .map(|k| built.pick(k, BevelSelectionKind::Edge, as_it_stands))
            .collect();
        let mesh = sound(round_it(built.mesh(as_it_stands, false), picks, 2.0));
        let owed = owed(&part, 2.0);
        // The stop is a flat face square to the root, and what it is square to is not the shape's.
        let round = owed.facets(&mesh);
        let hand = if from_the_first { -1.0 } else { 1.0 };
        assert!(round.iter().flatten().all(|p| p.y * hand > -1.0));
        let short_of_the_stop = |facet: &&[Vector3; 3]| facet.iter().all(|p| p.y * hand > 3.0);
        let worst = round
            .iter()
            .filter(short_of_the_stop)
            .flatten()
            .map(|&p| owed.off(p).abs())
            .fold(0.0, f64::max);
        assert!(worst < 0.04, "{worst} off");
        let measured = owed.measure(&mesh, &built.edge_segments());
        assert_eq!(measured.above_the_top, 0, "{measured:#?}");
        assert!(measured.edge_lost < 1e-3, "{measured:#?}");
    }
}

/// The root running into a cusp at one end and square onto a face of the slab at the other: the ride
/// closes only against a cusp or a flat stop, so the pick keeps its refusal.
#[test]
fn a_root_ending_on_a_face_keeps_its_refusal() {
    let mut part = HubOnASlab::tangent();
    part.outline = vec![(120.0, -40.0), (120.0, 50.0), (0.0, 50.0)];
    let outcome = whole_root(&part, 2.0);
    let row = outcome.group_results[0].as_ref().expect("a row");
    assert!(row.failure.is_some(), "{row:?}");
}

/// A hub that leans in or out as it rises: the wall is not square to the top, and the round is the
/// circle tangent to the wall it has.
#[test]
fn a_leaning_hub_rounds_to_its_own_angle() {
    for lean in [0.15, -0.15] {
        let part = HubOnASlab {
            lean,
            ..HubOnASlab::tangent()
        };
        let mesh = sound(whole_root(&part, 2.0));
        assert_shape(&owed(&part, 2.0), &mesh, &part.build());
    }
}

pub(super) fn owed_beside_a_strip(part: &HubOnASlab, width: f64, size: f64) -> RiddenCove {
    RiddenCove {
        nose: Some(40.0 + width),
        ..owed(part, size)
    }
}

pub(super) fn it_rode() -> bool {
    routing::last_route().is_some_and(|route| route.contains("rides an unpicked crease"))
}

/// Every vertex of the slab's top edge is in the part, to the last bit.
pub(super) fn assert_the_edge_is_where_it_was(built: &BuiltHub, mesh: &Mesh) {
    let bits = |v: Vector3Float| [v.x, v.y, v.z].map(|c| (c + 0.0).to_bits());
    let there: HashSet<[u32; 3]> = mesh.vertices.iter().map(|&v| bits(v)).collect();
    for &v in &built.edge {
        let p = built.positions[v as usize];
        let stored = Vector3Float::new(p.x, p.y, p.z);
        assert!(there.contains(&bits(stored)), "the edge moved at {p:?}");
    }
}

/// A slab whose top is nowhere as wide as the round: the round lands on the slab's edge the whole way,
/// from one cusp to the other, and the edge, which nobody picked, stays sharp and where it was.
#[test]
fn a_strip_narrower_than_the_round_keeps_its_far_edge() {
    for (width, size) in [(1.5, 3.0), (1.5, 1.6), (0.5, 3.0), (2.9, 3.0), (4.0, 5.0)] {
        let part = HubOnASlab::strip(width);
        let built = part.build();
        let mesh = sound(whole_root(&part, size));
        println!("strip {width}, size {size}: {:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        assert_shape(&owed_beside_a_strip(&part, width, size), &mesh, &built);
        assert!(it_rode(), "{:?}", routing::last_route());
    }
}

/// A slab whose top is wide enough for the round partway along the root and narrows to the cusps: the
/// round lands on the slab's edge where the top is narrower than its setback and on the top where it
/// is not, and the edge stays sharp and where it was all the way.
#[test]
fn a_strip_wider_than_the_round_mid_way_keeps_its_far_edge() {
    for (width, size) in [(1.5, 1.4), (1.5, 0.45), (3.5, 3.0), (6.0, 5.0)] {
        let part = HubOnASlab::strip(width);
        let built = part.build();
        let mesh = sound(whole_root(&part, size));
        assert!(it_rode(), "{:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        // The corners measure up to 0.0243 off (3.5 at 3, where one row runs aslant), a plain round's of
        // that size on the wide slab 0.035.
        let owed = owed_beside_a_strip(&part, width, size);
        assert_shape_within(&owed, &mesh, &built, 0.026);
    }
}

/// The round does not jump as its size passes the strip's width, from landing on the top partway along
/// to landing on the edge the whole way: each of the two is the shape owed at the other's size too.
#[test]
fn a_round_passing_a_strips_width_does_not_jump() {
    let part = HubOnASlab::strip(1.5);
    let built = part.build();
    let sizes = [1.49, 1.51];
    let rounds = sizes.map(|size| {
        let mesh = sound(whole_root(&part, size));
        assert!(it_rode(), "{:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        mesh
    });
    for (k, mesh) in rounds.iter().enumerate() {
        for size in sizes {
            let owed = owed_beside_a_strip(&part, 1.5, size);
            let off = owed_beside_a_strip(&part, 1.5, sizes[k])
                .facets(mesh)
                .iter()
                .flatten()
                .map(|&p| owed.off(p).abs())
                .fold(0.0, f64::max);
            // An even row's corners are 0.0121 off, and the two shapes 0.02 of radius apart.
            println!("built at {}, against {size}: {off}", sizes[k]);
            assert!(off < 0.025, "built at {}, against {size}: {off}", sizes[k]);
        }
    }
}

/// The same strip on a part turned over, where its faces are square to each other only to single
/// precision.
#[test]
fn a_strips_far_edge_stays_however_the_part_stands() {
    let part = HubOnASlab::strip(1.5);
    let built = part.build();
    let (sine, cosine) = 0.6_f64.sin_cos();
    let axes = [
        Vector3::new(cosine, sine * 0.6, sine * 0.8),
        Vector3::new(-sine, cosine * 0.6, cosine * 0.8),
        Vector3::new(0.0, -0.8, 0.6),
    ];
    let to = Vector3::new(17.0, -9.0, 4.0);
    let place = |p: Vector3| (axes[0] * p.x) + (axes[1] * p.y) + (axes[2] * p.z) + to;
    for size in [1.4, 3.0] {
        let pick = built.pick(20, BevelSelectionKind::TangentChain, place);
        let mesh = sound(round_it(built.mesh(place, false), vec![pick], size));
        assert!(it_rode(), "{:?}", routing::last_route());
        let vertices: Vec<f64> = mesh
            .vertices
            .iter()
            .flat_map(|&v| {
                let p = Vector3::from_vector3_float(v) - to;
                axes.map(|axis| p.dot(axis))
            })
            .collect();
        let faces: Vec<i32> = mesh.faces.iter().flat_map(|f| [f.v0, f.v1, f.v2]).collect();
        let back = Mesh::from_arrays(&vertices, &faces);
        assert_shape(&owed_beside_a_strip(&part, 1.5, size), &back, &built);
    }
}

/// A ride that fails beside a strip leaves the pick the part it has without it: nothing that built is
/// refused, and the bar never goes back for the build that follows. The two digests were recorded from the
/// library as it was before it offered a ride beside a strip at all (d74deef).
#[test]
fn a_ride_that_fails_beside_a_strip_leaves_the_part_it_had() {
    let built = HubOnASlab::strip(1.5).build();
    for (size, expected) in [(1.4, "8c231bcb52c8ed2b"), (3.0, "a2009e9cc68e4347")] {
        let pick = built.pick(32, BevelSelectionKind::TangentChain, as_it_stands);
        let mesh = Arc::new(built.mesh(as_it_stands, false));
        let told = Arc::new(Mutex::new(Vec::new()));
        let hears = told.clone();
        let progress: BevelProgressReport = Arc::new(move |ratio: f64, _: &BevelProgress| {
            hears.lock().expect("no report panics").push(ratio);
        });
        let _watch = WatchInstalled::throttle_at(0);
        routing::fail_the_ride(true);
        let outcome = bevel_part_with_options(
            BevelPartRequest::new(Some(mesh), vec![pick], size, 8, true, 20.0),
            BevelOptions::default(),
            &CancelToken::new(),
            Some(progress),
        );
        routing::fail_the_ride(false);
        assert_eq!(routing::last_route().as_deref(), Some("level-line"));
        let mesh = sound(outcome.expect("the build ran"));
        assert_eq!(digest(&mesh), expected, "size {size}");
        let told = told.lock().expect("no report panics");
        assert!(told.len() > 10 && told.is_sorted(), "{told:?}");
    }
}

/// A strip ridden at no size asked for is offered one it rides at.
#[test]
fn a_strip_refused_for_its_size_is_offered_a_size_that_rides() {
    let part = HubOnASlab::strip(6.0);
    let refused = whole_root(&part, 45.0);
    assert_refused(&refused);
    let row = refused.group_results[0].as_ref().expect("a row");
    let fits = row.largest_size_that_fits.expect("a size that fits");
    println!("a strip 6 wide at 45 is offered {fits}");
    assert!(fits > 20.0 && fits < 45.0, "{fits}");
    let mesh = sound(whole_root(&part, fits));
    assert!(it_rode(), "{:?}", routing::last_route());
    assert_the_edge_is_where_it_was(&part.build(), &mesh);
}

/// Edges of the root picked one by one: `edges` of them from one cusp or the other.
fn from_a_cusp(built: &BuiltHub, edges: usize, the_first: bool) -> Vec<BevelEdgeGroup> {
    let last = built.root.len() - 2;
    (0..edges)
        .map(|k| if the_first { k } else { last - k })
        .map(|k| built.pick(k, BevelSelectionKind::Edge, as_it_stands))
        .collect()
}

/// A ridge microns wide beside the middle of the root, well inside the seam allowance and nowhere near
/// the cusps the round rides into, is no wall: the root rides over it, as it always did. Read with every
/// crease the part has, the ride finds the ridge in its way and comes to no part, so it takes the
/// reading that leaves the ridge out.
#[test]
fn a_root_with_a_ridge_beside_its_middle_still_rides() {
    for (width, size, expected) in [
        (0.02, 2.0, "87853bf87cf5d404"),
        (0.01, 2.0, "d446ad443c3111b6"),
        (0.02, 5.0, "43eb56fbc858e17a"),
    ] {
        let built = HubOnASlab::tangent()
            .build()
            .with_a_ridge_beside_the_root(width);
        // The root's runs before, beside and after the ridge, picked as one chain.
        let picks = [4, 32, 60]
            .map(|k| built.pick(k, BevelSelectionKind::TangentChain, as_it_stands))
            .to_vec();
        let mesh = built.mesh(as_it_stands, false);
        let mesh = sound(round_it_searching(mesh, picks, size, 0));
        assert!(it_rode(), "{:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        assert_eq!(digest(&mesh), expected, "a ridge {width} wide, size {size}");
    }
}

/// Part of the root picked from a cusp comes to the part or the refusal it always did, beside a strip
/// and on the wide slab: the round is landed on the far edge before anything else is built only where
/// the whole root is picked (`ridden_edge_tests.rs` asks the kernel the same of half a root).
#[test]
fn part_of_a_root_picked_from_a_cusp_builds_as_before() {
    let (strip, wide) = (HubOnASlab::strip(1.5), HubOnASlab::tangent());
    let mut wrong = Vec::new();
    for (part, edges, the_first, size, expected) in [
        (&strip, 8, true, 3.0, Some("6a074a9234d6eaf9")),
        (&strip, 32, true, 1.0, Some("e3e32f6a3a77c4d3")),
        (&wide, 3, true, 3.0, None),
        (&wide, 6, true, 3.0, Some("d19c355bb8ea638e")),
        (&wide, 6, false, 3.0, Some("8c98595308dd1755")),
    ] {
        let built = part.build();
        let picks = from_a_cusp(&built, edges, the_first);
        let mesh = built.mesh(as_it_stands, false);
        let outcome = round_it_searching(mesh, picks, size, 0);
        let came_to = outcome.mesh.as_ref().map(digest);
        if came_to.as_deref() != expected {
            wrong.push(format!(
                "{edges} edges, size {size}, {the_first}: {came_to:?}"
            ));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The strip beside a hub that leans in or out as it rises.
#[test]
fn a_strip_beside_a_leaning_hub_keeps_its_far_edge() {
    // Leaning in, one row of the round runs aslant from the wall to the next corner of the edge, so its
    // corners cut in under the round: 0.0503 is the most measured at 3 and 0.0317 where the top is wider
    // than the round partway along, and an even row's 0.013. A plain round of size 3 on the same hub is
    // up to 0.028 off.
    for (lean, size, corners_within) in [
        (0.15, 3.0, 0.055),
        (0.15, 1.6275, 0.035),
        (-0.15, 3.0, 0.02),
        (-0.15, 1.2, 0.02),
    ] {
        let part = HubOnASlab {
            lean,
            ..HubOnASlab::strip(1.5)
        };
        let built = part.build();
        let mesh = sound(whole_root(&part, size));
        assert!(it_rode(), "{:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        let owed = owed_beside_a_strip(&part, 1.5, size);
        assert_shape_within(&owed, &mesh, &built, corners_within);
    }
}

/// A part whose picked creases have a second one microns beside them, the pick's own doubled: no round
/// is squeezed onto it, and the concave picks come to the parts and refusals they always did. None of
/// them rides, so this says nothing of a ride past a doubled crease:
/// [`a_root_with_a_ridge_beside_its_middle_still_rides`] does.
#[test]
fn a_doubled_seam_file_builds_as_before() {
    let fixture = LevelLineFixture::load("issue-single-edge-c3243-r025");
    let vertices: Vec<f64> = fixture
        .positions
        .iter()
        .flat_map(|p| [p.x, p.y, p.z])
        .collect();
    let faces: Vec<i32> = fixture
        .indices
        .iter()
        .flat_map(|t| [t.0, t.1, t.2])
        .collect();
    let mesh = Arc::new(Mesh::from_arrays(&vertices, &faces));
    let edges = FeatureEdgeSet::create_with_angle(&mesh, 20.0);
    let (chain, edge) = (BevelSelectionKind::TangentChain, BevelSelectionKind::Edge);
    let picks = [
        (chain, 1744, 0.25, None),
        (chain, 9384, 0.25, None),
        (chain, 9384, 0.5, None),
        (chain, 16526, 0.25, Some("922f35099a57bd3f")),
        (chain, 16526, 0.5, Some("1baa95a357c21cff")),
        (chain, 16526, 1.0, None),
        (edge, 1744, 0.25, None),
        (edge, 9384, 0.25, Some("158a4d430c3e651e")),
        (edge, 9384, 0.5, None),
        (edge, 16526, 0.25, None),
        (edge, 16526, 1.0, None),
    ];
    for (kind, at, size, part) in picks {
        let picked = edges
            .edges()
            .iter()
            .find(|one| one.mesh_edge_index == at)
            .expect("the crease is an edge");
        assert!(picked.turn_angle_degrees < 0.0, "{at} is concave");
        let middle = (picked.start + picked.end) * 0.5;
        let pick = BevelEdgeGroup {
            selection_kind: kind,
            anchor_midpoint: middle,
            anchor_direction: picked.direction,
            anchor_normal0: picked.normal0,
            anchor_plane_distance0: picked.normal0.dot(middle),
            anchor_normal1: picked.normal1,
            anchor_plane_distance1: picked.normal1.dot(middle),
            ..BevelEdgeGroup::default()
        };
        let mut request =
            BevelPartRequest::new(Some(mesh.clone()), vec![pick], size, 8, true, 20.0);
        // Whether it builds is asked, not what size would.
        request.size_search_budget_ms = 0;
        let options = BevelOptions {
            geometry: BevelGeometry::Fitted,
            intersection: BevelIntersection::AllowCrest,
        };
        let outcome = bevel_part_with_options(request, options, &CancelToken::new(), None)
            .unwrap_or_else(|error| panic!("the build ran: {error}"));
        assert!(!it_rode(), "{kind:?} at {at}, size {size}");
        assert_eq!(
            outcome.mesh.as_ref().map(digest).as_deref(),
            part,
            "{kind:?} at {at}, size {size}"
        );
    }
}

/// Where the strip's far edge turns by less than a right angle the round flows on over it, as it does
/// over any gentle edge.
#[test]
fn a_strip_with_a_gentle_far_edge_is_flowed_over() {
    let built = HubOnASlab::strip(1.5).build();
    // The slab's side spreads out toward the ground.
    let spread = |p: Vector3| match p.z < 1.0 && p.x > 0.0 {
        true => Vector3::new(p.x * 1.3, p.y, p.z),
        false => p,
    };
    let pick = built.pick(
        built.root.len() / 2,
        BevelSelectionKind::TangentChain,
        spread,
    );
    for size in [1.4, 3.0] {
        let mesh = built.mesh(spread, false);
        sound(round_it(mesh, vec![pick.clone()], size));
        assert!(!it_rode(), "{size}: {:?}", routing::last_route());
    }
}

/// A notch in the slab's side interrupts the edge the round would ride: the round cannot cross it,
/// so the pick keeps its refusal. Where the top is wide enough past the notch, the round does not
/// reach it and builds; a notch reaching into the round's own room there refuses it again.
#[test]
fn a_notch_in_the_ridden_edge_still_limits_the_round() {
    let notched = |from: f64, depth: f64| HubOnASlab {
        outline: vec![
            (from, -40.0),
            (from, -40.0 + depth),
            (from + 1.0, -40.0 + depth),
            (from + 1.0, -40.0),
            (120.0, -40.0),
            (120.0, 40.0),
        ],
        ..HubOnASlab::tangent()
    };
    assert_refused(&whole_root(&notched(8.0, 0.2), 2.0));
    assert_refused(&whole_root(&notched(20.0, 4.0), 2.0));

    let clear = notched(30.0, 1.0);
    let built = clear.build();
    let mesh = sound(whole_root(&clear, 2.0));
    assert_shape(&owed(&clear, 2.0), &mesh, &built);
}

/// A slab whose sides leave the hub at an angle comes to a point, not a cusp: the rail would leave it
/// straight up. And a round so large its rail climbs steeper than the build reads. Both refuse.
#[test]
fn a_rail_too_steep_to_build_keeps_its_refusal() {
    let mut wedge = HubOnASlab::tangent();
    wedge.outline = vec![(120.0, -75.0), (120.0, 75.0)];
    assert_refused(&whole_root(&wedge, 2.0));
    assert_refused(&whole_root(&HubOnASlab::tangent(), 14.0));
}

/// The tangent hub's root and the root of a post `gap` from the hub, each picked where asked, at
/// `size` on a slab ending at x = `end`.
fn root_and_post(gap: f64, end: f64, size: f64, root: bool, post: bool) -> BevelPartOutcome {
    let part = HubOnASlab {
        outline: vec![(end, -40.0), (end, 40.0)],
        post: Some((46.0 + gap, 6.0)),
        ..HubOnASlab::tangent()
    };
    let built = part.build();
    let mut picks = Vec::new();
    if root {
        let k = built.root.len() / 2;
        picks.push(built.pick(k, BevelSelectionKind::TangentChain, as_it_stands));
    }
    if post {
        let ends = (built.post[0], built.post[1]);
        picks.push(built.pick_of(ends, BevelSelectionKind::TangentChain, as_it_stands));
    }
    round_it(built.mesh(as_it_stands, false), picks, size)
}

/// Two meshes the same to the last bit.
pub(super) fn assert_same(one: &Mesh, other: &Mesh) {
    let bits = |mesh: &Mesh| -> Vec<[u32; 3]> {
        let of = |v: &solidmesh_math::Vector3Float| [v.x, v.y, v.z].map(f32::to_bits);
        mesh.vertices.iter().map(of).collect()
    };
    let faces =
        |mesh: &Mesh| -> Vec<[i32; 3]> { mesh.faces.iter().map(|f| [f.v0, f.v1, f.v2]).collect() };
    assert!(bits(one) == bits(other) && faces(one) == faces(other));
}

/// The root and a post's root too close for both, each of which rounds alone: neither builds beside
/// the other and nobody is named, so one is refused and the other rounded just as it is alone. The
/// root rounds alone only by its ride, which must not clear it of the refusal: both would then be
/// refused and nothing built.
#[test]
fn a_root_that_collides_with_a_post_leaves_the_post_its_round() {
    for gap in [3.0, 3.5] {
        sound(root_and_post(gap, 120.0, 2.0, true, false));
        let post_alone = sound(root_and_post(gap, 120.0, 2.0, false, true));

        let both = root_and_post(gap, 120.0, 2.0, true, true);
        let refused = |k: usize| {
            both.group_results[k]
                .as_ref()
                .expect("a row")
                .failure
                .is_some()
        };
        assert!(refused(0) && !refused(1), "{:?}", both.group_results);
        assert_same(both.mesh.as_ref().expect("the post's round"), &post_alone);
    }
}

/// A post too near the slab's end for the size is told the size that fits it, picked with a root that
/// rides as it is alone.
#[test]
fn a_post_picked_with_a_root_that_rides_is_told_its_size() {
    let both = root_and_post(16.0, 70.0, 3.0, true, true);
    let rows: Vec<_> = both.group_results.iter().flatten().collect();
    assert!(rows[0].failure.is_none() && rows[1].failure.is_some());
    let fits = rows[1].largest_size_that_fits.expect("a size that fits");
    assert!(fits > 1.8 && fits < 2.0, "{fits}");
}

/// The root picked with an edge far from it keeps the refusal it had before anything was ridden, and
/// the edge is rounded as it is alone. Rounding them together, as each rounds alone, is not built yet.
#[test]
fn a_root_picked_with_a_far_edge_is_refused_and_the_edge_rounded() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    let root = built.pick(32, BevelSelectionKind::TangentChain, as_it_stands);
    let far = built.pick_of(
        (built.edge[1], built.edge[2]),
        BevelSelectionKind::Edge,
        as_it_stands,
    );
    let edge_alone = sound(round_it(
        built.mesh(as_it_stands, false),
        vec![far.clone()],
        2.0,
    ));
    let both = round_it(built.mesh(as_it_stands, false), vec![root, far], 2.0);
    assert_refused(&both);
    assert!(both.group_results[1]
        .as_ref()
        .expect("a row")
        .failure
        .is_none());
    assert_same(both.mesh.as_ref().expect("the edge's round"), &edge_alone);
}

/// A fault inside the ride is no ride: the pick is refused as it was, and the build does not fail.
#[test]
fn a_ride_that_fails_leaves_the_refusal() {
    routing::fail_the_ride(true);
    let outcome = whole_root(&HubOnASlab::tangent(), 2.0);
    routing::fail_the_ride(false);
    assert_refused(&outcome);
    assert!(outcome.mesh.is_none());
}
