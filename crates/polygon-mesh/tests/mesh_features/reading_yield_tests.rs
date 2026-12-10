//! Reading a mesh's features and its facets with the UI offered its turn as it goes
//! (`MeshFeatures::new_async`, `MeshFeatures::prepare_cylinders_async`): the same answers as the
//! reading at once, the UI offered its turn many times on a big mesh, a cancel at an offer
//! stopping the reading, and a preparation stopped before or part way through keeping nothing
//! (the next one offers every turn again) while a finished one is kept.

use std::cell::Cell;
use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use solidmesh_mesh::{CancelToken, Cancelled, FeatureError, MeshFeatures};

use super::shapes::uv_sphere;

/// A hand-back that is pending once, as a host's frame hand-off is.
#[derive(Default)]
struct PendOnce(bool);

impl Future for PendOnce {
    type Output = ();
    fn poll(mut self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        if self.0 {
            Poll::Ready(())
        } else {
            self.0 = true;
            Poll::Pending
        }
    }
}

/// Runs `future` to its end, counting the polls it took and the longest one.
fn run<F: Future>(future: F) -> (F::Output, usize, Duration) {
    let mut future = std::pin::pin!(future);
    let mut cx = Context::from_waker(Waker::noop());
    let (mut polls, mut longest) = (0, Duration::ZERO);
    loop {
        let started = Instant::now();
        let poll = future.as_mut().poll(&mut cx);
        longest = longest.max(started.elapsed());
        polls += 1;
        if let Poll::Ready(output) = poll {
            return (output, polls, longest);
        }
    }
}

#[test]
fn reading_with_offers_gives_the_same_features_and_offers_many_turns() {
    let ball = uv_sphere(10.0, 300, 150);
    let offers = Cell::new(0);
    let ui_yield = || {
        offers.set(offers.get() + 1);
        PendOnce::default()
    };
    let cancel = CancelToken::new();
    let (read, polls, longest) = run(MeshFeatures::new_async(&ball, &cancel, Some(&ui_yield)));
    let read = read.expect("not cancelled");
    let at_once = MeshFeatures::new(&ball, &cancel).expect("not cancelled");
    assert_eq!(read.sharp_edges(), at_once.sharp_edges());
    assert_eq!(read.corners(), at_once.corners());
    let faces = ball.faces.len();
    assert!(
        offers.get() >= faces / solidmesh_mesh::mesh_features::FACES_PER_YIELD,
        "{} offers over {faces} faces",
        offers.get()
    );
    assert_eq!(
        polls,
        offers.get() + 1,
        "every offer handed the thread back"
    );

    offers.set(0);
    let (prepared, polls, _) = run(read.prepare_cylinders_async(&cancel, Some(&ui_yield)));
    prepared.expect("not cancelled");
    assert!(offers.get() >= faces / solidmesh_mesh::mesh_features::FACES_PER_YIELD);
    assert_eq!(polls, offers.get() + 1);
    let seed = 1000;
    assert_eq!(
        read.cylinder(seed, &cancel),
        at_once.cylinder(seed, &cancel),
        "prepared facets measure as found ones do"
    );
    eprintln!("longest stretch reading {faces} faces: {longest:?}");
}

#[test]
fn a_cancel_at_an_offer_stops_the_reading() {
    let ball = uv_sphere(10.0, 300, 150);
    let cancel = CancelToken::new();
    let ui_yield = || {
        cancel.cancel();
        PendOnce::default()
    };
    let (read, _, _) = run(MeshFeatures::new_async(&ball, &cancel, Some(&ui_yield)));
    assert!(matches!(read, Err(Cancelled)));
}

/// How many turns preparing `features`' facets offers, `cancel` set at the offer `cancel_at`
/// (counting from 1) when there is one, and what it answered.
fn prepare_offering(
    features: &MeshFeatures,
    cancel_at: Option<usize>,
) -> (Result<(), FeatureError>, usize) {
    let cancel = CancelToken::new();
    let offers = Cell::new(0);
    let ui_yield = || {
        offers.set(offers.get() + 1);
        if Some(offers.get()) == cancel_at {
            cancel.cancel();
        }
        PendOnce::default()
    };
    let (prepared, _, _) = run(features.prepare_cylinders_async(&cancel, Some(&ui_yield)));
    (prepared, offers.get())
}

#[test]
fn a_cancelled_preparation_keeps_nothing_and_a_finished_one_is_kept() {
    let ball = uv_sphere(10.0, 300, 150);
    let read = || MeshFeatures::new(&ball, &CancelToken::new()).expect("not cancelled");
    // what finding the facets offers from nothing
    let (fresh, all) = prepare_offering(&read(), None);
    fresh.expect("not cancelled");
    assert!(all > 1, "{all} offers");

    let features = read();
    let stopped = CancelToken::new();
    stopped.cancel();
    assert_eq!(
        features.prepare_cylinders(&stopped),
        Err(FeatureError::Cancelled)
    );
    let (halfway, _) = prepare_offering(&features, Some(1));
    assert_eq!(halfway, Err(FeatureError::Cancelled));
    // both stops kept nothing: the whole finding is still to do, every offer again
    let (again, offered) = prepare_offering(&features, None);
    again.expect("not cancelled");
    assert_eq!(offered, all, "the facets are found from nothing again");
    // and once found they are kept: preparing again finds nothing to do
    assert_eq!(prepare_offering(&features, None), (Ok(()), 0));
    let wall = 1000;
    assert_eq!(
        features.cylinder(wall, &CancelToken::new()),
        read().cylinder(wall, &CancelToken::new())
    );
}
