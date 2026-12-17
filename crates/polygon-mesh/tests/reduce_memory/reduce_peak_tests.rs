//! Reduce's peak working memory per source triangle, the figure that decides how large a part a
//! phone's browser can simplify: a closed 200 by 200 torus (80,000 triangles) reduced to 15% of
//! its triangles, Simplify's call (Maintain Surface off, so the distance guard runs), on the
//! yielding entry MatterCAD's worker uses and on the synchronous one.

use std::future::Future;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use crate::counting_allocator::{live, peak, reset_peak};
use solidmesh_math::progress::ProgressReporter;
use solidmesh_mesh::{CancelToken, Mesh};

/// A closed torus of `n` by `n` quads (2 n² triangles), ring radius 50 and tube radius 20.
fn torus(n: usize) -> Mesh {
    let (ring, tube) = (50.0f64, 20.0f64);
    let mut v = Vec::with_capacity(n * n * 3);
    for i in 0..n {
        let u = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
        for j in 0..n {
            let w = 2.0 * std::f64::consts::PI * j as f64 / n as f64;
            let r = ring + tube * libm::cos(w);
            v.extend([r * libm::cos(u), r * libm::sin(u), tube * libm::sin(w)]);
        }
    }
    // Indices fit an `i32`: n is small.
    let id = |i: usize, j: usize| ((i % n) * n + (j % n)) as i32;
    let mut f = Vec::with_capacity(n * n * 6);
    for i in 0..n {
        for j in 0..n {
            let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
            f.extend([a, b, c, a, c, d]);
        }
    }
    Mesh::from_arrays(&v, &f)
}

/// Polls until ready.
fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

/// The peak bytes above what was alive before `reduce` ran, per source triangle, with the
/// result's triangle count.
fn peak_per_triangle(source: &Mesh, reduce: impl FnOnce() -> Mesh) -> (f64, usize) {
    let before = live();
    reset_peak();
    let reduced = reduce();
    let above = peak() - before;
    (
        above as f64 / source.faces.len() as f64,
        reduced.faces.len(),
    )
}

/// The most the yielding reduce may hold at once per source triangle. Measured on this torus:
/// 793 bytes when it held its spent setup buffers to the end and grew its tables by doubling,
/// 608 once it freed them when spent and reserved its tables exactly, 488 once each edge's
/// record stopped storing its quadric, 400 once its copy of the original kept only positions
/// and triangles; the bound sits between the last two, with room for another platform's
/// allocation sizes.
const MAX_BYTES_PER_TRIANGLE: f64 = 445.0;

/// How much more the yielding reduce may hold than the synchronous one, per source triangle:
/// both run the same phases, so only what the stops keep alive may differ. Measured: 100 bytes
/// more while it held the spent buffers, none since.
const MAX_YIELDING_OVER_SYNC: f64 = 16.0;

#[test]
fn the_reduce_peak_stays_within_its_bytes_per_source_triangle() {
    let part = torus(200);
    let target = part.faces.len() as i32 * 15 / 100;
    let (yielding, yielding_count) = peak_per_triangle(&part, || {
        block_on(part.reduced_to_triangle_count_async(
            target,
            false,
            &ProgressReporter::null(),
            None::<&fn() -> std::future::Ready<()>>,
            &CancelToken::new(),
        ))
        .expect("not cancelled")
    });
    let (sync, sync_count) =
        peak_per_triangle(&part, || part.reduced_to_triangle_count(target, false));
    println!("peak bytes per source triangle: yielding {yielding:.1}, synchronous {sync:.1}");
    assert_eq!(yielding_count, target as usize);
    assert_eq!(sync_count, target as usize);
    assert!(
        yielding <= MAX_BYTES_PER_TRIANGLE,
        "the yielding reduce held {yielding:.1} bytes per source triangle at once, over {MAX_BYTES_PER_TRIANGLE}"
    );
    assert!(
        yielding <= sync + MAX_YIELDING_OVER_SYNC,
        "the yielding reduce held {yielding:.1} bytes per source triangle, the synchronous {sync:.1}"
    );
}
