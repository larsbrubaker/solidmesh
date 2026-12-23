//! The floor under a pick (the part builder's `plain_floor`): what is answered where the first pass lost
//! a group, or a loop of one, that the plain readings build. No part is known that asks for more than the
//! plain pass, so each outcome is planted (`level_line_routing::plant_in_the_floor`) in a pick that
//! builds both ways: a stair's tread, with its rim round a post, and the root of the riser behind it. The
//! part answered is held against the same picks built outright, colors and all.

use std::sync::Arc;

use solidmesh::bevel::level_line::level_line_routing::{
    last_route, plant_in_the_floor, set_last_route, stop_a_size_trial,
    take_what_stops_a_size_trial, PlantedOutcome, PlantedPasses, PlantedStop, LEVEL_LINE_ROUTE,
};
use solidmesh::bevel::level_line::plain_readings::{
    note_a_refinement, read_plainly, watch_refinements,
};
use solidmesh::bevel::part::{
    bevel_part, bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions,
    BevelPartError, BevelPartOutcome, BevelPartRequest,
};
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::{Color, Vector3};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_slot_boss_tests::{a_box, a_stair_with_a_post, pick_on};
use crate::hub_on_a_slab::HubOnASlab;
use PlantedOutcome::{LostLoops, RefinedThenStopped, Refused, Stopped};
use PlantedStop::{Cancelled, Fault};

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);

/// The places of the two picks.
const TREAD: i32 = 0;
const ROOT: i32 = 1;

/// The stair, the tread's own face red and the rest green, and its two picks.
struct Stair {
    mesh: Arc<Mesh>,
    picks: [BevelEdgeGroup; 2],
}

impl Stair {
    fn new() -> Self {
        let (mesh, tread, root) = a_stair_with_a_post();
        let mut mesh = (*mesh).clone();
        let on_the_tread = |v: i32| (mesh.vertices[v as usize].z - 20.0).abs() < 1e-4;
        let colors = (mesh.faces.iter())
            .map(|f| [f.v0, f.v1, f.v2].into_iter().all(on_the_tread))
            .map(|red| if red { RED } else { GREEN })
            .collect();
        mesh.face_colors = Some(colors);
        Stair {
            mesh: Arc::new(mesh),
            picks: [tread, root],
        }
    }

    /// The picks at `places` filleted as one, with `planted` in its passes.
    fn filleted(
        &self,
        places: &[i32],
        planted: PlantedPasses,
    ) -> Result<BevelPartOutcome, BevelPartError> {
        let picks = (places.iter())
            .map(|&place| self.picks[place as usize].clone())
            .collect();
        let mut request = BevelPartRequest::new(Some(self.mesh.clone()), picks, 2.5, 8, true, 20.0);
        request.size_search_budget_ms = 1;
        let options = BevelOptions {
            geometry: BevelGeometry::Fitted,
            intersection: BevelIntersection::AllowCrest,
        };
        plant_in_the_floor(planted);
        let outcome = bevel_part_with_options(request, options, &CancelToken::new(), None);
        plant_in_the_floor([None; 2]);
        outcome
    }

    /// The part those picks come to when nothing is planted, all of them built whole.
    fn outright(&self, places: &[i32]) -> Mesh {
        let outcome = self.filleted(places, [None; 2]).expect("it builds");
        assert_eq!(rows(&outcome), vec![Row::Whole; places.len()]);
        outcome.mesh.expect("a part")
    }

    /// [`Stair::outright`], read plainly.
    fn plainly(&self, places: &[i32]) -> Mesh {
        let _plainly = read_plainly();
        self.outright(places)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Row {
    Whole,
    Less(usize),
    Refused,
}

fn rows(outcome: &BevelPartOutcome) -> Vec<Row> {
    (outcome.group_results.iter())
        .map(|row| row.as_ref().expect("a row for each pick"))
        .map(|row| match row.loop_failures.as_ref().map_or(0, Vec::len) {
            _ if row.failed() => Row::Refused,
            0 => Row::Whole,
            lost => Row::Less(lost),
        })
        .collect()
}

/// Both picks with `planted` in their passes come to `wanted` rows and to the part `outright`, closed and
/// in both colors.
fn check(stair: &Stair, planted: PlantedPasses, wanted: [Row; 2], outright: &Mesh) {
    let outcome = (stair.filleted(&[TREAD, ROOT], planted)).expect("the pick is answered");
    assert_eq!(rows(&outcome), wanted, "{planted:?}");
    let mesh = outcome.mesh.expect("a part");
    assert!(mesh.is_2_manifold() && mesh.is_closed_consistently_wound());
    assert_eq!(mesh.vertices, outright.vertices, "{planted:?}");
    assert_eq!(mesh.faces, outright.faces, "{planted:?}");
    assert_eq!(mesh.face_colors, outright.face_colors, "{planted:?}");
    let colors = mesh.face_colors.expect("the part stays painted");
    assert!(colors.contains(&RED) && colors.contains(&GREEN));
}

/// The two ways a pick is read come to different parts here, so the checks below can tell them apart.
#[test]
fn the_plain_part_is_not_the_refined_one() {
    let stair = Stair::new();
    for places in [&[TREAD][..], &[TREAD, ROOT]] {
        let (refined, plain) = (stair.outright(places), stair.plainly(places));
        assert_ne!(refined.vertices, plain.vertices);
    }
}

/// A rim is read both ways round, and as a rule only one way is a rail: the other's refusal refines
/// nothing. The rim of the post's top has no corner to refine; the tread's has.
#[test]
fn only_a_rim_a_refinement_changed_is_noted() {
    let stair = Stair::new();
    let up = Vector3::new(0.0, 0.0, 1.0);
    let top = Vector3::new(30.0, 11.0, 40.0);
    let post = pick_on(&stair.mesh, BevelSelectionKind::FaceGroup, top, up);
    for (pick, refined) in [(post, false), (stair.picks[0].clone(), true)] {
        let mesh = Some(stair.mesh.clone());
        let request = BevelPartRequest::new(mesh, vec![pick], 1.0, 8, true, 20.0);
        let watch = watch_refinements();
        set_last_route(None);
        let outcome = bevel_part(request, &CancelToken::new(), None).expect("it builds");
        assert_eq!(rows(&outcome), [Row::Whole]);
        assert!(last_route().is_some_and(|route| route.starts_with(LEVEL_LINE_ROUTE)));
        assert_eq!(watch.refined(), refined);
    }
}

/// `picks` filleted at `size` as one, with all the time a search for a size could need: the answer, and
/// whether a refinement was noted on the way.
fn searched(mesh: &Arc<Mesh>, picks: &[BevelEdgeGroup], size: f64) -> (BevelPartOutcome, bool) {
    let mut request =
        BevelPartRequest::new(Some(mesh.clone()), picks.to_vec(), size, 8, true, 20.0);
    request.size_search_budget_ms = 600_000;
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    let watch = watch_refinements();
    let outcome = bevel_part_with_options(request, options, &CancelToken::new(), None);
    (outcome.expect("the build ran"), watch.refined())
}

/// The first of `picks` is refused at `size` with nothing refined, and offered a size: one the pick
/// builds at, and only refined. The search that found it notes nothing.
fn check_the_search_notes_nothing(mesh: &Arc<Mesh>, picks: &[BevelEdgeGroup], size: f64) {
    let (outcome, noted) = searched(mesh, picks, size);
    assert_eq!(rows(&outcome)[0], Row::Refused);
    assert!(!noted, "the search's builds are no part of the answer");
    let row = outcome.group_results[0].as_ref();
    let offered = row.and_then(|row| row.largest_size_that_fits);
    let (outcome, noted) = searched(mesh, picks, offered.expect("a size to offer"));
    assert_eq!(rows(&outcome), vec![Row::Whole; picks.len()]);
    assert!(noted, "the size offered is built refined");
}

/// A hub on a slab that narrows to a cusp, with a notch that leaves the round of the hub's root less room,
/// and the pick of that root.
fn a_notched_hub() -> (Arc<Mesh>, BevelEdgeGroup) {
    let hub = HubOnASlab {
        outline: vec![
            (20.0, -40.0),
            (20.0, -36.0),
            (21.0, -36.0),
            (21.0, -40.0),
            (120.0, -40.0),
            (120.0, 40.0),
        ],
        ..HubOnASlab::tangent()
    };
    let built = hub.build();
    let middle = built.root.len() / 2;
    let root = built.pick(middle, BevelSelectionKind::TangentChain, |p| p);
    let mesh = Arc::new(built.mesh(|p| p, false));
    (mesh, root)
}

/// The root of the notched hub at a size it has no room for: the search halves its way to one it has
/// (`the_largest_that_builds`).
#[test]
fn a_search_for_a_size_notes_nothing() {
    let (mesh, root) = a_notched_hub();
    check_the_search_notes_nothing(&mesh, &[root], 2.0);
}

/// Both answers have the same part, closed, or neither has one.
fn check_the_same_part(one: &BevelPartOutcome, other: &BevelPartOutcome) {
    assert_eq!(one.mesh.is_some(), other.mesh.is_some());
    if let (Some(one), Some(other)) = (&one.mesh, &other.mesh) {
        assert!(one.is_2_manifold() && one.is_closed_consistently_wound());
        assert_eq!(one.vertices, other.vertices);
        assert_eq!(one.faces, other.faces);
    }
}

/// A half-round bar of radius 10, `height` high and `sides` round, and four boxes standing well apart from
/// it and each other: the rim of the bar's flat side, and those of the boxes' tops.
fn a_bar_beside_boxes(sides: i32, height: f64) -> (Arc<Mesh>, Vec<BevelEdgeGroup>) {
    let mut corners = Vec::new();
    for z in [0.0, height] {
        for k in 0..=sides {
            let turn = std::f64::consts::PI * (f64::from(k) / f64::from(sides) - 0.5);
            corners.extend([10.0 * turn.cos(), 10.0 * turn.sin(), z]);
        }
    }
    let mut faces = Vec::new();
    let around = sides + 1;
    for k in 0..around {
        let next = (k + 1) % around;
        faces.extend([k, next, next + around, k, next + around, k + around]);
        if k > 0 && next > 0 {
            faces.extend([0, next, k, around, k + around, next + around]);
        }
    }
    let lefts = [100.0, 200.0, 300.0, 400.0];
    for left in lefts {
        let one = a_box([left, 0.0, 0.0], [left + 60.0, 60.0, 30.0]);
        let first = (corners.len() / 3) as i32;
        corners.extend((one.vertices.iter()).flat_map(|v| [v.x, v.y, v.z].map(f64::from)));
        faces.extend((one.faces.iter()).flat_map(|f| [f.v0, f.v1, f.v2].map(|v| v + first)));
    }
    let mesh = Arc::new(Mesh::from_arrays(&corners, &faces));
    let rim = |at: Vector3, out: Vector3| pick_on(&mesh, BevelSelectionKind::FaceGroup, at, out);
    let flat = rim(Vector3::new(0.0, 0.0, height), Vector3::new(-1.0, 0.0, 0.0));
    let up = Vector3::new(0.0, 0.0, 1.0);
    let mut picks = vec![flat];
    picks.extend(lefts.map(|left| rim(Vector3::new(left + 30.0, 0.0, 30.0), up)));
    (mesh, picks)
}

/// The bar's flat side at a size it has no room for, with the boxes' tops, which do: enough rims for the
/// one that cannot stay to be named at once, with the size it was read to have
/// (`the_settled_size_confirmed`). At that size its corners, on the round side, are built refined.
#[test]
fn a_size_read_for_a_rim_that_cannot_stay_notes_nothing() {
    let (mesh, picks) = a_bar_beside_boxes(20, 30.0);
    check_the_search_notes_nothing(&mesh, &picks, 10.0);
}

/// The bar lower and of fewer sides: its rim is read in pieces, more of them than there are rims in the
/// pick, and the piece with too little room is none of the rims by number.
#[test]
fn a_rim_read_in_pieces_is_built_as_it_is_plainly() {
    let (mesh, picks) = a_bar_beside_boxes(16, 12.0);
    let (outcome, _) = searched(&mesh, &picks, 6.5);
    let plainly = read_plainly();
    let (plain, _) = searched(&mesh, &picks, 6.5);
    drop(plainly);
    let mut only_the_bar_refused = vec![Row::Whole; picks.len()];
    only_the_bar_refused[0] = Row::Refused;
    assert_eq!(rows(&plain), only_the_bar_refused);
    assert_eq!(rows(&outcome), only_the_bar_refused);
    check_the_same_part(&outcome, &plain);
}

#[test]
fn a_loop_the_first_pass_lost_is_built() {
    let stair = Stair::new();
    let plain = stair.plainly(&[TREAD, ROOT]);
    check(
        &stair,
        [Some(LostLoops(TREAD, 1)), None],
        [Row::Whole; 2],
        &plain,
    );
}

#[test]
fn a_group_the_first_pass_lost_is_built_plainly_with_the_rest() {
    let stair = Stair::new();
    let plain = stair.plainly(&[TREAD, ROOT]);
    check(
        &stair,
        [Some(Refused(TREAD)), None],
        [Row::Whole; 2],
        &plain,
    );
}

/// The plain part is the answer as it is, though the first pass had the group it is without.
#[test]
fn a_group_only_the_plain_pass_builds_brings_the_whole_plain_part() {
    let stair = Stair::new();
    let plain = stair.plainly(&[TREAD]);
    let planted = [Some(Refused(TREAD)), Some(Refused(ROOT))];
    check(&stair, planted, [Row::Whole, Row::Refused], &plain);
}

/// A loss in both passes: the plain part is taken only where it has more of the group than the first.
#[test]
fn a_loss_in_both_passes_is_settled_by_which_lost_less() {
    let stair = Stair::new();
    let both = [TREAD, ROOT];
    let (first, plain) = (stair.outright(&both), stair.plainly(&both));
    let lost = |loops| Some(LostLoops(TREAD, loops));
    for (in_the_first, in_the_plain, least, part) in
        [(1, 1, 1, &first), (1, 2, 1, &first), (2, 1, 1, &plain)]
    {
        let planted = [lost(in_the_first), lost(in_the_plain)];
        check(&stair, planted, [Row::Less(least), Row::Whole], part);
    }
    let root = stair.outright(&[ROOT]);
    check(
        &stair,
        [Some(Refused(TREAD)); 2],
        [Row::Refused, Row::Whole],
        &root,
    );
}

#[test]
fn a_fault_in_the_plain_pass_leaves_the_first_answer() {
    let stair = Stair::new();
    let first = stair.outright(&[ROOT]);
    let planted = [Some(Refused(TREAD)), Some(Stopped(Fault))];
    check(&stair, planted, [Row::Refused, Row::Whole], &first);
}

/// A first pass that stops at a fault is made up for by the plain one, whether or not a refinement was
/// noted by then. Where that stops too the pick fails.
#[test]
fn a_fault_in_the_first_pass_is_answered_by_the_plain_one() {
    let stair = Stair::new();
    let plain = stair.plainly(&[TREAD, ROOT]);
    for first in [RefinedThenStopped(Fault), Stopped(Fault)] {
        check(&stair, [Some(first), None], [Row::Whole; 2], &plain);
        let answer = stair.filleted(&[TREAD, ROOT], [Some(first), Some(Stopped(Fault))]);
        assert!(
            matches!(answer, Err(BevelPartError::Failed(_))),
            "{first:?}"
        );
    }
}

/// A build that is made only to offer a refused pick a size notes nothing, so a fault in it says nothing
/// of a refinement. The plain pass, which offers no size, answers all the same, as if nothing had stopped.
#[test]
fn a_fault_in_a_search_for_a_size_is_answered_by_the_plain_pass() {
    let (hub, root) = a_notched_hub();
    let (bar, beside) = a_bar_beside_boxes(20, 30.0);
    for (mesh, picks, size) in [(hub, vec![root], 2.0), (bar, beside, 10.0)] {
        let plainly = read_plainly();
        let (plain, _) = searched(&mesh, &picks, size);
        drop(plainly);
        assert_eq!(rows(&plain)[0], Row::Refused);
        assert_eq!(plain.mesh.is_some(), picks.len() > 1);

        stop_a_size_trial(Some(Fault));
        let (stopped, _) = searched(&mesh, &picks, size);
        assert_eq!(take_what_stops_a_size_trial(), None, "it was reached");
        assert_eq!(rows(&stopped), rows(&plain));
        check_the_same_part(&stopped, &plain);
    }
}

#[test]
fn a_cancel_in_either_pass_stops_the_pick() {
    let stair = Stair::new();
    for planted in [
        [Some(Stopped(Cancelled)), None],
        [Some(RefinedThenStopped(Cancelled)), None],
        [Some(Refused(TREAD)), Some(Stopped(Cancelled))],
        [Some(RefinedThenStopped(Fault)), Some(Stopped(Cancelled))],
    ] {
        let answer = stair.filleted(&[TREAD, ROOT], planted);
        assert!(
            matches!(answer, Err(BevelPartError::Cancelled)),
            "{planted:?}"
        );
    }
}

/// What a build notes is still noted for the build it is part of, whichever way it ends.
#[test]
fn a_watch_hands_on_what_it_saw() {
    let whole = watch_refinements();
    let part = watch_refinements();
    drop(part);
    assert!(!whole.refined());
    let part = watch_refinements();
    note_a_refinement();
    assert!(part.refined());
    drop(part);
    assert!(whole.refined());
    let part = watch_refinements();
    assert!(!part.refined(), "a watch starts from none");
    drop(part);
    assert!(whole.refined());
}
