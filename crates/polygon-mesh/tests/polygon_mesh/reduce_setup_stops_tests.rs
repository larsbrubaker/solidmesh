//! The yielding reduce's setup stops in bounded pieces: on a large part the vertex quadrics, the
//! first edge queue and the distance guard's first placing of its points each stop every piece
//! (counted through the progress reports, one per stop), so the page keeps painting and Stop
//! answers during them; a cancel inside the queue's fill or the guard's start ends the run at
//! that stop; the progress rises through the setup; and the pieces change nothing (the result is
//! the synchronous reduce's to the bit, with and without Maintain Surface).

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use crate::reduce_async_tests::{bits, block_on, recording, step_by_step, suspend, wavy_grid};
use crate::reduce_face_data_tests::atlas_sphere;
use crate::reduce_test_support::banded_picture;
use solidmesh_math::progress::ProgressReporter;
use solidmesh_mesh::{
    CancelToken, Cancelled, Mesh, REDUCE_EDGES_PER_YIELD, REDUCE_POINTS_PER_YIELD,
};

/// A closed bare sphere of 200,000 triangles (300,000 edges, 100,002 vertices).
fn large_sphere() -> Mesh {
    atlas_sphere(101, 1000, None, false)
}

/// The ratios a reduce of `part` to two triangles fewer reports, one per stop: nearly every stop
/// is in the setup (the guard starts at once, since the part is within its late start of the
/// target, and the collapses end within a stretch).
fn setup_reports(part: &Mesh, maintain: bool) -> Vec<f64> {
    let (reporter, ratios) = recording();
    block_on(part.reduced_to_triangle_count_async(
        part.faces.len() as i32 - 2,
        maintain,
        &reporter,
        Some(&suspend),
        &CancelToken::new(),
    ))
    .expect("not cancelled");
    let ratios = ratios.lock().expect("unpoisoned").clone();
    ratios
}

#[test]
fn the_setup_of_a_large_reduce_stops_every_piece() {
    let part = large_sphere();
    let triangles = part.faces.len();
    let vertices = part.vertices.len();
    let edges = triangles * 3 / 2;
    for maintain in [false, true] {
        let ratios = setup_reports(&part, maintain);
        // The quadrics stop at least every piece of triangles and of vertices but the last, the
        // queue every piece of edges scored, after the sort and every piece of edges queued but
        // the last, and the guard every piece of points (one per vertex at least).
        let pieces = (triangles + vertices) / REDUCE_EDGES_PER_YIELD - 1
            + 2 * edges / REDUCE_EDGES_PER_YIELD
            + vertices / REDUCE_POINTS_PER_YIELD;
        assert!(
            ratios.len() >= pieces,
            "maintain {maintain}: {} stops for {pieces} pieces of setup",
            ratios.len()
        );
        // The bar moves through the setup and never falls.
        assert!(
            ratios.windows(2).all(|w| w[0] <= w[1]),
            "maintain {maintain} went backwards"
        );
        let mut distinct = ratios.clone();
        distinct.dedup();
        assert!(
            distinct.len() >= pieces / 2,
            "maintain {maintain}: only {} distinct ratios",
            distinct.len()
        );
    }
}

/// Reduces `part` to two triangles fewer with a token the reporter cancels at its `k`-th report;
/// the answer and how many reports came.
fn cancelled_at(part: &Mesh, maintain: bool, k: usize) -> (Result<Mesh, Cancelled>, usize) {
    let cancel = CancelToken::new();
    let reports = Arc::new(AtomicUsize::new(0));
    let (token, seen) = (cancel.clone(), reports.clone());
    let reporter = ProgressReporter::from_fn(move |_ratio, _message| {
        if seen.fetch_add(1, Ordering::SeqCst) + 1 == k {
            token.cancel();
        }
    });
    let answer = step_by_step(part.reduced_to_triangle_count_async(
        part.faces.len() as i32 - 2,
        maintain,
        &reporter,
        Some(&suspend),
        &cancel,
    ))
    .0;
    (answer, reports.load(Ordering::SeqCst))
}

#[test]
fn a_cancel_inside_the_queue_or_the_guards_start_ends_the_reduce_there() {
    let part = large_sphere();
    let triangles = part.faces.len();
    let vertices = part.vertices.len();
    let edges = triangles * 3 / 2;
    let ratios = setup_reports(&part, false);

    // Inside the queue's scoring: past the six stops before the quadrics and every quadrics
    // piece, half way through the edges' pieces.
    let quadrics = (triangles + vertices).div_ceil(REDUCE_EDGES_PER_YIELD);
    let in_queue = 6 + quadrics + edges / REDUCE_EDGES_PER_YIELD / 2;
    // Inside the guard's start: its stops all report the ratio the queue ended at (nothing has
    // collapsed yet), the longest run of one ratio; the middle of that run.
    let (mut run_start, mut run_len, mut best) = (0, 0, (0, 0));
    for i in 0..ratios.len() {
        if i > 0 && ratios[i] == ratios[i - 1] {
            run_len += 1;
        } else {
            (run_start, run_len) = (i, 1);
        }
        if run_len > best.1 {
            best = (run_start, run_len);
        }
    }
    assert!(
        best.1 >= vertices / REDUCE_POINTS_PER_YIELD,
        "the guard's start made {} stops for {vertices} points",
        best.1
    );
    let in_guard = best.0 + best.1 / 2 + 1;
    assert!(in_queue < best.0, "{in_queue} is not before the guard");

    for (what, k) in [("queue", in_queue), ("guard", in_guard)] {
        let (answer, reports) = cancelled_at(&part, false, k);
        assert_eq!(answer.err(), Some(Cancelled), "cancelled in the {what}");
        assert_eq!(reports, k, "reports went on after the cancel in the {what}");
    }
    // Maintain Surface scores each edge with its projections: a cancel lands inside them too.
    let (answer, reports) = cancelled_at(&part, true, in_queue);
    assert_eq!(
        answer.err(),
        Some(Cancelled),
        "cancelled while scoring on the surface"
    );
    assert_eq!(reports, in_queue);
}

#[test]
fn the_pieces_give_the_synchronous_mesh_bit_for_bit_with_and_without_maintain_surface() {
    let picture = banded_picture();
    let parts = [
        ("open bare grid", wavy_grid(60)),
        ("closed bare sphere", atlas_sphere(60, 100, None, false)),
        (
            "textured sphere",
            atlas_sphere(40, 64, Some(&picture), true),
        ),
    ];
    for (what, part) in parts {
        let count = part.faces.len() as i32;
        for maintain in [false, true] {
            // A light reduce starts the guard at once; a deep one starts it late.
            for target in [count - count / 8, count / 3, count / 20] {
                let expected = bits(&part.reduced_to_triangle_count(target, maintain));
                let (reporter, _) = recording();
                let (stepped, _) = step_by_step(part.reduced_to_triangle_count_async(
                    target,
                    maintain,
                    &reporter,
                    Some(&suspend),
                    &CancelToken::new(),
                ));
                assert_eq!(
                    bits(&stepped.expect("not cancelled")),
                    expected,
                    "{what}, maintain {maintain}, at {target}"
                );
            }
        }
    }
}
