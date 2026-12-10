//! Reading a mesh's features and its facets with the UI offered its turn as it goes
//! (`MeshFeatures::new_async`, `MeshFeatures::prepare_cylinders_async`): the same answers as the
//! reading at once, the UI offered its turn many times on a big mesh, and a cancel at an offer
//! stopping the reading.

use std::cell::Cell;
use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use solidmesh_mesh::{CancelToken, Cancelled, FeatureError, MeshFeatures};

use super::shapes::uv_sphere;
use super::support::{hole_wall_face, plate_with_hole};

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

    let (plate, _) = plate_with_hole();
    let features = MeshFeatures::new(&plate, &CancelToken::new()).expect("not cancelled");
    let stop = CancelToken::new();
    stop.cancel();
    let (prepared, _, _) = run(features.prepare_cylinders_async(&stop, Some(&ui_yield)));
    assert_eq!(prepared, Err(FeatureError::Cancelled));
    // nothing was kept: the facets are found again on the next pick
    assert!(features
        .cylinder(hole_wall_face(&plate), &CancelToken::new())
        .is_ok());
}
