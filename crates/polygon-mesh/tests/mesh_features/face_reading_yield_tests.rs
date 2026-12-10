//! Reading a picked face with the UI offered its turn as it goes (`MeshFeatures::flat_face_async`,
//! `MeshFeatures::cylinder_async`): the same answer to the bit as the reading at once, the flat
//! face or a refusal alike, the UI offered its turn many times on a face of many triangles, and a
//! cancel at an offer stopping the reading.

use std::cell::Cell;
use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll, Waker};

use solidmesh_math::Vector3;
use solidmesh_mesh::mesh_features::FACES_PER_YIELD;
use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::shapes::prism;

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

/// Runs `future` to its end, counting the polls it took.
fn run<F: Future>(future: F) -> (F::Output, usize) {
    let mut future = std::pin::pin!(future);
    let mut cx = Context::from_waker(Waker::noop());
    let mut polls = 0;
    loop {
        polls += 1;
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return (output, polls);
        }
    }
}

/// A flat 100 x 100 sheet on z 0 of `cells` x `cells` squares, two triangles each.
fn sheet(cells: usize) -> Mesh {
    let mut mesh = Mesh::new();
    let step = 100.0 / cells as f64;
    let at = |i: usize, j: usize| Vector3::new(i as f64 * step, j as f64 * step, 0.0);
    for i in 0..cells {
        for j in 0..cells {
            mesh.create_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
            mesh.create_face(&[at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    mesh
}

#[test]
fn a_big_flat_face_read_with_offers_is_the_same_face_and_offers_many_turns() {
    let mesh = sheet(200);
    let faces = mesh.faces.len();
    let cancel = CancelToken::new();
    let features = MeshFeatures::new(&mesh, &cancel).expect("not cancelled");
    features.prepare_cylinders(&cancel).expect("not cancelled");
    let offers = Cell::new(0);
    let ui_yield = || {
        offers.set(offers.get() + 1);
        PendOnce::default()
    };

    let (stepped, polls) = run(features.flat_face_async(1234, &cancel, Some(&ui_yield)));
    let at_once = features.flat_face(1234, &cancel);
    assert_eq!(stepped, at_once, "the same face to the bit");
    assert_eq!(at_once.expect("a flat face").faces.len(), faces);
    // each of the region's three growths, its area and its outline go over every face
    assert!(
        offers.get() >= 4 * (faces / FACES_PER_YIELD),
        "{} offers over {faces} faces",
        offers.get()
    );
    assert_eq!(
        polls,
        offers.get() + 1,
        "every offer handed the thread back"
    );

    // the cylinder search on the same face refuses it as flat, the same way, after going over
    // the whole facet
    offers.set(0);
    let (stepped, polls) = run(features.cylinder_async(1234, &cancel, Some(&ui_yield)));
    let at_once = features.cylinder(1234, &cancel);
    assert_eq!(stepped, at_once);
    assert_eq!(at_once, Err(FeatureError::Flat));
    assert!(
        offers.get() >= faces / FACES_PER_YIELD,
        "{} offers",
        offers.get()
    );
    assert_eq!(polls, offers.get() + 1);
}

#[test]
fn a_cylinder_read_with_offers_is_the_same_fit() {
    let tube = prism(256, 10.0, 30.0);
    let cancel = CancelToken::new();
    let features = MeshFeatures::new(&tube, &cancel).expect("not cancelled");
    // a face of the side wall: its corners at two heights
    let side = (0..tube.faces.len())
        .find(|&face| {
            let f = &tube.faces[face];
            let z = |v: i32| tube.vertices[v as usize].as_vector3().z;
            z(f.v0) != z(f.v1) || z(f.v1) != z(f.v2)
        })
        .expect("a side face");
    let offers = Cell::new(0);
    let ui_yield = || {
        offers.set(offers.get() + 1);
        PendOnce::default()
    };
    // unprepared, so the facet table is read with offers too
    let (stepped, polls) = run(features.cylinder_async(side, &cancel, Some(&ui_yield)));
    let at_once = features.cylinder(side, &cancel);
    assert_eq!(stepped, at_once, "the same fit to the bit");
    let fit = at_once.expect("the wall is a cylinder");
    assert!(fit.closed && !fit.inward);
    assert_eq!(polls, offers.get() + 1);
}

#[test]
fn a_cancel_at_an_offer_stops_the_reading() {
    let mesh = sheet(200);
    let cancel = CancelToken::new();
    let features = MeshFeatures::new(&mesh, &cancel).expect("not cancelled");
    let stop = || {
        cancel.cancel();
        PendOnce::default()
    };
    let (read, _) = run(features.flat_face_async(10, &cancel, Some(&stop)));
    assert_eq!(read, Err(FeatureError::Cancelled));
    let (read, _) = run(features.cylinder_async(10, &cancel, Some(&stop)));
    assert_eq!(read, Err(FeatureError::Cancelled));
}
