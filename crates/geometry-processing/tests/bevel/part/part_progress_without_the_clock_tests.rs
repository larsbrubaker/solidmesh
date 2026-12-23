//! A bevel's progress reports heard without the wall clock: a test that pins the exact list of
//! reports a build sends sets every allowance's `WorkBudget::report_throttle_ms` to `i64::MAX`
//! through the budget watch (`level_line_routing::set_watch_budget`), so it hears only the
//! phase-change reports and the list is the same however slowly the machine runs. A listener that
//! sleeps through a build's first reports stands in for a loaded machine: with the throttle at its
//! default the pauses make the clock-driven reports fire, so it hears more than a listener that
//! does not sleep, and with the throttle off the two hear the same reports to the bit.

use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh::bevel::level_line::WorkBudget;
use solidmesh::bevel::part::{bevel_part, BevelPartRequest, BevelProgress, BevelProgressReport};
use solidmesh::topology::bevel_edge_group_resolver::create_groups_for_all_edges;
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::CancelToken;

/// How long the slow listener holds the build on a report: past the default 50 ms throttle, so
/// the next cancellation check after the report finds the throttle elapsed.
const SLOW_LISTENER_PAUSE: Duration = Duration::from_millis(60);

/// How many of a build's first reports the slow listener pauses on: enough for the throttle to
/// fire several times, few enough that the test stays quick.
const SLOW_REPORTS: usize = 10;

/// One report as a test compares it: the bar's fraction to the bit, and what it said.
type Heard = (u64, BevelProgress);

/// A 10 mm cube, its four upright edges each a group of its own, filleted 1 mm (a size that fits,
/// so no size search runs; that search has a wall-clock allowance of its own).
fn four_upright_edges_filleted() -> BevelPartRequest {
    let cube = create_cube(10.0, 10.0, 10.0);
    let groups: Vec<_> = create_groups_for_all_edges(&cube, 20.0, None)
        .expect("a cube has edges")
        .into_iter()
        .filter(|group| group.anchor_midpoint.z.abs() < 1e-9)
        .collect();
    assert_eq!(4, groups.len(), "a cube has four upright edges");
    BevelPartRequest::new(Some(Arc::new(cube)), groups, 1.0, 4, true, 20.0)
}

/// Clears the budget watch when dropped, so a failed assertion leaves no watch on the thread.
pub(super) struct WatchInstalled;

impl WatchInstalled {
    /// Turns the clock-driven reports off for every allowance the build makes.
    fn throttle_off() -> Self {
        Self::throttle_at(i64::MAX)
    }

    /// Has every allowance the build makes wait this many milliseconds between reports: 0 reports at
    /// every cancellation check, whatever the clock says.
    pub(super) fn throttle_at(milliseconds: i64) -> Self {
        routing::set_watch_budget(Some(Rc::new(move |budget: &Rc<WorkBudget>| {
            budget.report_throttle_ms.set(milliseconds)
        })));
        WatchInstalled
    }
}

impl Drop for WatchInstalled {
    fn drop(&mut self) {
        routing::set_watch_budget(None);
    }
}

/// The reports one build of [`four_upright_edges_filleted`] sends to a listener that pauses
/// `pause` on each of the first [`SLOW_REPORTS`].
fn reports_heard(pause: Duration) -> Vec<Heard> {
    let heard = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::clone(&heard);
    let progress: BevelProgressReport = Arc::new(move |ratio: f64, progress: &BevelProgress| {
        let mut heard = sink.lock().expect("the test's own lock");
        heard.push((ratio.to_bits(), *progress));
        let pausing = heard.len() <= SLOW_REPORTS;
        drop(heard);
        if pausing && !pause.is_zero() {
            std::thread::sleep(pause);
        }
    });

    let outcome = bevel_part(
        four_upright_edges_filleted(),
        &CancelToken::new(),
        Some(progress),
    )
    .expect("the build runs");
    assert!(outcome.mesh.is_some(), "the four edges build");

    let heard = heard.lock().expect("the build is over").clone();
    heard
}

/// With the throttle off through the watch, a listener that holds the build on its reports hears
/// exactly what one that does not hears; with the throttle at its default it hears more, which is
/// what shows the throttle is the clock-driven part the switch turns off.
#[test]
fn a_build_heard_with_the_throttle_off_does_not_depend_on_the_clock() {
    let quick_with_throttle = reports_heard(Duration::ZERO);
    let slow_with_throttle = reports_heard(SLOW_LISTENER_PAUSE);
    assert!(
        slow_with_throttle.len() > quick_with_throttle.len(),
        "a listener pausing {SLOW_LISTENER_PAUSE:?} on {SLOW_REPORTS} reports heard {} reports and a \
         quick one {}: \
         the pause should have let the throttled reports fire",
        slow_with_throttle.len(),
        quick_with_throttle.len()
    );

    let _watch = WatchInstalled::throttle_off();
    let quick = reports_heard(Duration::ZERO);
    let slow = reports_heard(SLOW_LISTENER_PAUSE);
    println!(
        "throttle at its default: quick {} reports, slow {}; throttle off: quick {}, slow {}",
        quick_with_throttle.len(),
        slow_with_throttle.len(),
        quick.len(),
        slow.len()
    );
    assert!(!quick.is_empty(), "the phase changes still report");
    assert_eq!(quick, slow, "the reports heard depend on the clock");
}
