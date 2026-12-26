//! A pick cancelled while it builds is never answered: whatever step the cancel lands in, and however the
//! error it raises there is wrapped, `Err(Cancelled)` comes back, not a part, a refusal or another error.
//! The token is a real one, cancelled from a report of the build's own progress, on picks that build in
//! one pass, that lose a rim, and that build a rim after its partner.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartError,
    BevelPartRequest, BevelProgress, BevelProgressReport,
};
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_progress_without_the_clock_tests::WatchInstalled;
use super::part_slot_boss_tests::{a_stair_with_a_post, WithABoss};
use crate::hub_on_a_slab::HubOnASlab;

/// `picks` filleted at `size`, cancelled at the `at`-th report: what came back, in short, whether the
/// token was cancelled, and how many reports there were.
fn cancelled_at(
    mesh: &Arc<Mesh>,
    picks: &[BevelEdgeGroup],
    size: f64,
    at: usize,
) -> (String, bool, usize) {
    let mut request =
        BevelPartRequest::new(Some(mesh.clone()), picks.to_vec(), size, 8, true, 20.0);
    // Neither how far a search for a size goes nor when a report is due is left to the clock, so every
    // build of the pick reports alike, and at every place it asks whether it is cancelled.
    request.size_search_budget_ms = 600_000;
    let _watch = WatchInstalled::throttle_at(0);
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    let token = CancelToken::new();
    let reports = Arc::new(AtomicUsize::new(0));
    let (cancel, count) = (token.clone(), reports.clone());
    let progress: BevelProgressReport = Arc::new(move |_: f64, _: &BevelProgress| {
        if count.fetch_add(1, Ordering::SeqCst) + 1 == at {
            cancel.cancel();
        }
    });
    let said = match bevel_part_with_options(request, options, &token, Some(progress)) {
        Ok(outcome) => format!("an answer, with a part: {}", outcome.mesh.is_some()),
        Err(BevelPartError::Cancelled) => "cancelled".to_string(),
        Err(error) => format!("{error:?}"),
    };
    (said, token.is_cancelled(), reports.load(Ordering::SeqCst))
}

/// Cancels the build at `early` reports spread over its first two thirds and `late` over the last, its
/// last report among them.
fn check(mesh: &Arc<Mesh>, picks: &[BevelEdgeGroup], size: f64, early: usize, late: usize) {
    let (_, cancelled, reports) = cancelled_at(mesh, picks, size, usize::MAX);
    assert!(!cancelled && reports > early + late, "{reports} reports");
    let two_thirds = reports * 2 / 3;
    let ats = (0..early)
        .map(|k| 1 + k * two_thirds / early)
        .chain((1..=late).map(|k| two_thirds + k * (reports - two_thirds) / late));
    let mut wrong = Vec::new();
    for at in ats {
        let (said, cancelled, _) = cancelled_at(mesh, picks, size, at);
        assert!(cancelled, "report {at} of {reports} never came");
        if said != "cancelled" {
            wrong.push(format!("report {at} of {reports}: {said}"));
        }
    }
    assert!(wrong.is_empty(), "at {size}: {wrong:#?}");
}

#[test]
fn a_cancelled_pick_is_never_answered() {
    let (mesh, tread, root) = a_stair_with_a_post();
    check(&mesh, &[tread, root], 2.5, 8, 16);
}

/// A cove beside a strip narrower than the round, all along (3) or only toward its ends (1.4), which
/// rides the strip's far edge before anything else is built.
#[test]
fn a_cancelled_ride_is_never_answered() {
    let built = HubOnASlab::strip(1.5).build();
    let mesh = Arc::new(built.mesh(|p| p, false));
    for size in [1.4, 3.0] {
        let pick = built.pick(32, BevelSelectionKind::TangentChain, |p| p);
        check(&mesh, &[pick], size, 8, 16);
    }
}

/// At 4 mm one of the two is refused, so the pick is built over again without it, and again plainly.
#[test]
fn a_cancelled_pick_that_loses_a_rim_is_never_answered() {
    let (mesh, tread, root) = a_stair_with_a_post();
    check(&mesh, &[tread, root], 4.0, 8, 16);
}

/// The floor is built after the root, on the part that left.
#[test]
fn a_cancelled_pick_built_in_two_is_never_answered() {
    let part = WithABoss::new(8.0, 55.0);
    let picks = [part.floor.clone(), part.root(false)];
    check(&part.mesh, &picks, 1.0, 4, 8);
}
