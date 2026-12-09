//! The yielding reduce (`Mesh::reduced_to_triangle_count_async`) is the synchronous reduce with
//! stops: these tests hold its result to the synchronous one bit for bit (vertices, faces, UVs,
//! pictures and colours) on an open bare part, a textured part with UV seams and a closed part
//! kept on its surface, however it is polled; count its stops through its progress reports;
//! check the progress only rises and ends at 1; stop it with its token before it starts and in
//! the middle of its collapses; and pin that its future is `Send`, which a job on a worker pool
//! needs.

use std::future::Future;
use std::pin::{pin, Pin};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Waker};

use crate::reduce_face_data_tests::atlas_sphere;
use crate::reduce_test_support::banded_picture;
use solidmesh_math::progress::ProgressReporter;
use solidmesh_math::Vector3Float;
use solidmesh_mesh::{CancelToken, Cancelled, Mesh, REDUCE_COLLAPSES_PER_YIELD};

/// Polls until ready, however often the future suspends.
pub(crate) fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

/// Polls one step at a time, counting the times the future handed its thread back.
pub(crate) fn step_by_step<F: Future>(future: F) -> (F::Output, usize) {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = pin!(future);
    let mut suspensions = 0;
    loop {
        match future.as_mut().poll(&mut context) {
            Poll::Ready(output) => return (output, suspensions),
            Poll::Pending => suspensions += 1,
        }
    }
}

/// Suspends its task once, as the browser's hop back to the event loop does.
pub(crate) struct SuspendOnce(bool);

impl Future for SuspendOnce {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
        if self.0 {
            return Poll::Ready(());
        }
        self.0 = true;
        context.waker().wake_by_ref();
        Poll::Pending
    }
}

/// The host's yield: one suspension per hop.
pub(crate) fn suspend() -> SuspendOnce {
    SuspendOnce(false)
}

/// A reporter that records every ratio it hears.
pub(crate) fn recording() -> (ProgressReporter, Arc<Mutex<Vec<f64>>>) {
    let ratios = Arc::new(Mutex::new(Vec::new()));
    let sink = ratios.clone();
    let reporter = ProgressReporter::from_fn(move |ratio, _message| {
        sink.lock().expect("unpoisoned").push(ratio);
    });
    (reporter, ratios)
}

/// A mesh as bits, compared whole.
#[derive(Debug, PartialEq)]
pub(crate) struct MeshBits {
    vertices: Vec<u32>,
    faces: Vec<[u32; 6]>,
    textures: Vec<(i32, usize, [u32; 6])>,
    colors: String,
}

/// Everything a reduced mesh carries, as bits: vertex coordinates, faces with their normals,
/// each face's picture (by identity) and UVs, and the face colours.
pub(crate) fn bits(mesh: &Mesh) -> MeshBits {
    let vertices = mesh
        .vertices
        .iter()
        .flat_map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()])
        .collect();
    let faces = mesh
        .faces
        .iter()
        .map(|f| {
            [
                f.v0 as u32,
                f.v1 as u32,
                f.v2 as u32,
                f.normal.x.to_bits(),
                f.normal.y.to_bits(),
                f.normal.z.to_bits(),
            ]
        })
        .collect();
    let textures = mesh
        .face_textures
        .iter()
        .map(|(face, t)| {
            let image = t
                .image
                .as_ref()
                .map_or(0, |image| Arc::as_ptr(image) as *const u8 as usize);
            let uv = [t.uv0.x, t.uv0.y, t.uv1.x, t.uv1.y, t.uv2.x, t.uv2.y].map(|c| c.to_bits());
            (*face, image, uv)
        })
        .collect();
    MeshBits {
        vertices,
        faces,
        textures,
        colors: format!("{:?}", mesh.face_colors),
    }
}

/// An open, wavy `n` by `n` grid of squares: a part with a boundary and no pictures.
pub(crate) fn wavy_grid(n: i32) -> Mesh {
    let mut mesh = Mesh::new();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (f64::from(i), f64::from(j));
            let z = 0.3 * libm::sin(x * 0.4) * libm::cos(y * 0.3);
            mesh.vertices.push(Vector3Float::new(x, y, z));
        }
    }
    let at = |i: i32, j: i32| j * (n + 1) + i;
    for j in 0..n {
        for i in 0..n {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            mesh.faces.add(a, b, c, &mesh.vertices);
            mesh.faces.add(a, c, d, &mesh.vertices);
        }
    }
    mesh
}

/// The three kinds of part with their Maintain Surface setting: open and bare (guarded),
/// textured with seams and colours (seam rules, kept on the surface), closed and bare kept on
/// its surface (guarded and projected).
fn parts() -> Vec<(&'static str, Mesh, bool)> {
    let picture = banded_picture();
    vec![
        ("open bare grid", wavy_grid(40), false),
        (
            "textured sphere",
            atlas_sphere(24, 32, Some(&picture), true),
            true,
        ),
        (
            "closed bare sphere",
            atlas_sphere(40, 64, None, false),
            true,
        ),
    ]
}

#[test]
fn the_yielding_reduce_gives_the_synchronous_mesh_bit_for_bit_however_it_is_polled() {
    for (what, part, maintain) in parts() {
        let count = part.faces.len() as i32;
        for target in [count / 2, count / 10] {
            let expected = bits(&part.reduced_to_triangle_count(target, maintain));
            let cancel = CancelToken::new();

            // Nobody watching and no yield: one poll runs it all.
            let quiet = block_on(part.reduced_to_triangle_count_async(
                target,
                maintain,
                &ProgressReporter::null(),
                None::<&fn() -> SuspendOnce>,
                &cancel,
            ))
            .expect("not cancelled");
            assert_eq!(bits(&quiet), expected, "{what} at {target}, polled at once");

            // Watched, with a host yield that suspends: polled one hop at a time.
            let (reporter, _) = recording();
            let (stepped, suspensions) = step_by_step(part.reduced_to_triangle_count_async(
                target,
                maintain,
                &reporter,
                Some(&suspend),
                &cancel,
            ));
            let stepped = stepped.expect("not cancelled");
            assert_eq!(
                bits(&stepped),
                expected,
                "{what} at {target}, polled step by step"
            );
            // The first hop of a watched job always goes through the reporter's throttle.
            assert!(
                suspensions >= 1,
                "{what} at {target} never handed its thread back"
            );
        }
    }
}

#[test]
fn the_yielding_reduce_stops_at_every_phase_and_every_stretch_of_collapses() {
    let part = atlas_sphere(100, 200, None, false);
    let count = part.faces.len();
    let target = (count / 10) as i32;
    let (reporter, ratios) = recording();
    let reduced = block_on(part.reduced_to_triangle_count_async(
        target,
        false,
        &reporter,
        Some(&suspend),
        &CancelToken::new(),
    ))
    .expect("not cancelled");
    let reports = ratios.lock().expect("unpoisoned").len();
    // Each stop reports once, and the end once more. A guarded bare part stops before the work,
    // around the original's copy, after its spatial tree, after the setup, after precompute, the
    // quadrics and the queue (and between their pieces, `reduce_setup_stops_tests`), once the
    // collapses are done and before the read-back: at least 10 stops.
    // A collapse turn removes at most two triangles, so the loop took at least removed / 2
    // turns, with a stop after every full stretch of them.
    let removed = count - reduced.faces.len();
    let stretches = removed / 2 / REDUCE_COLLAPSES_PER_YIELD;
    assert!(
        stretches >= 5,
        "the part is too small to need several stretches"
    );
    assert!(
        reports > 10 + stretches,
        "{reports} reports for {stretches} stretches of collapses"
    );
}

#[test]
fn the_yielding_reduce_reports_progress_that_only_rises_and_ends_at_one() {
    for (what, part, maintain) in parts() {
        let target = part.faces.len() as i32 / 10;
        let (reporter, ratios) = recording();
        block_on(part.reduced_to_triangle_count_async(
            target,
            maintain,
            &reporter,
            None::<&fn() -> SuspendOnce>,
            &CancelToken::new(),
        ))
        .expect("not cancelled");
        let ratios = ratios.lock().expect("unpoisoned").clone();
        assert!(ratios.len() > 2, "{what}: {ratios:?}");
        assert!(
            ratios.windows(2).all(|w| w[0] <= w[1]),
            "{what} went backwards: {ratios:?}"
        );
        assert!(
            ratios.iter().all(|r| (0.0..=1.0).contains(r)),
            "{what}: {ratios:?}"
        );
        assert_eq!(ratios.last().copied(), Some(1.0), "{what}");
    }
}

/// Reduces `part` to a tenth with a token the reporter cancels at its `k`-th report (`None`:
/// cancelled before the start); the answer, how many reports came, and whether `part` is as
/// it was.
fn cancelled_reduce(
    part: &Mesh,
    maintain: bool,
    k: Option<usize>,
) -> (Result<Mesh, Cancelled>, usize) {
    let cancel = CancelToken::new();
    let reports = Arc::new(AtomicUsize::new(0));
    let (token, seen) = (cancel.clone(), reports.clone());
    let reporter = ProgressReporter::from_fn(move |_ratio, _message| {
        let n = seen.fetch_add(1, Ordering::SeqCst) + 1;
        if Some(n) == k {
            token.cancel();
        }
    });
    if k.is_none() {
        cancel.cancel();
    }
    let before = bits(part);
    let answer = step_by_step(part.reduced_to_triangle_count_async(
        part.faces.len() as i32 / 10,
        maintain,
        &reporter,
        Some(&suspend),
        &cancel,
    ))
    .0;
    assert_eq!(bits(part), before, "the input changed");
    (answer, reports.load(Ordering::SeqCst))
}

#[test]
fn a_cancelled_reduce_answers_cancelled_and_leaves_its_input_alone() {
    let part = atlas_sphere(100, 200, None, false);

    let (answer, reports) = cancelled_reduce(&part, false, None);
    assert_eq!(answer.err(), Some(Cancelled), "cancelled before the start");
    assert_eq!(
        reports, 0,
        "a reduce cancelled before it starts reports nothing"
    );

    // The tenth and fourteenth stops lie in the setup's pieces (the vertex quadrics of this
    // 40,000-triangle part, `reduce_setup_stops_tests`); the run stops there, reporting nothing
    // more.
    for k in [10, 14] {
        let (answer, reports) = cancelled_reduce(&part, false, Some(k));
        assert_eq!(answer.err(), Some(Cancelled), "cancelled at report {k}");
        assert_eq!(reports, k, "reports went on after the cancel at {k}");
    }

    // Maintain Surface projects every collapse onto the original as it goes.
    let (answer, reports) = cancelled_reduce(&part, true, Some(12));
    assert_eq!(
        answer.err(),
        Some(Cancelled),
        "cancelled while keeping to the surface"
    );
    assert_eq!(reports, 12);

    // A textured part, with its seam planes and picture write.
    let picture = banded_picture();
    let textured = atlas_sphere(60, 96, Some(&picture), true);
    let (answer, reports) = cancelled_reduce(&textured, true, Some(11));
    assert_eq!(answer.err(), Some(Cancelled), "cancelled textured reduce");
    assert_eq!(reports, 11);
}

fn assert_send<T: Send>(_: &T) {}

#[test]
fn the_yielding_reduce_is_a_send_future() {
    let part = wavy_grid(4);
    let reporter = ProgressReporter::null();
    let cancel = CancelToken::new();
    let ui_yield = || std::future::ready(());
    let future = part.reduced_to_triangle_count_async(8, true, &reporter, Some(&ui_yield), &cancel);
    assert_send(&future);
    assert!(block_on(future).is_ok());
}
