//! The yielding reduce: [`crate::Mesh::reduced_to_triangle_count_async`], for a host where the
//! reduce and the UI share one thread (the browser) or a job that must report progress and stop
//! when asked. A child module of `reducer.rs`.
//!
//! It runs the very phases the synchronous reduce runs, through the same functions
//! (`reducer_mesh.rs`'s setup, then `precompute`, the vertex quadrics in pieces of
//! `fill_vertex_quadrics`, `add_seam_planes`, the queue in pieces of `fill_queue` (both in
//! `reducer_setup.rs`), the guard's start in pieces of `Guard::rehome_points`, the collapse loop
//! in stretches of `collapse_steps`, `requeue_waiting` and the projection pass in chunks of
//! `project_vertices`), and stops only between them: no
//! operation moves, so the result is the synchronous one bit for bit. At every stop
//! ([`checkpoint`]) it reads the cancel token, reports a ratio that only rises, and offers the
//! host a yield through the reporter's throttle (`csg::manifold_kernel::yield_to_ui`, the
//! boolean's rule: a reporter nobody watches never yields). The stops are:
//! - before the work, around the copy of the original and its spatial tree, and after the
//!   reducer is set up;
//! - after `precompute`; between the pieces of the vertex quadrics (every
//!   [`REDUCE_EDGES_PER_YIELD`] triangles, then vertices) and once they are done; after
//!   `add_seam_planes`; between the pieces of the queue's fill (every [`REDUCE_EDGES_PER_YIELD`] edges scored, after the sort of their
//!   errors, every [`REDUCE_EDGES_PER_YIELD`] edges queued) and once it is full;
//! - every [`REDUCE_COLLAPSES_PER_YIELD`] turns of the collapse loop, just before the turn that
//!   starts the distance guard (its first measure of the whole original), after the guard's
//!   spatial tree of the current mesh and every [`REDUCE_POINTS_PER_YIELD`] points it places
//!   (`Guard::begin_rehome`, `rehome_points`, `finish_rehome`, which that turn's
//!   `maybe_start_guard` then finds done), and before each `requeue_waiting`;
//! - every [`REDUCE_VERTICES_PER_YIELD`] vertices of the after-collapse projection pass, a stop
//!   only the reducer-level driver (`Reducer::reduce_to_triangle_count_async`, for tests) makes:
//!   the `Mesh` entry's Maintain Surface projects each collapse as it is placed, so it never
//!   runs that pass;
//! - before the result is read back (`to_mesh`) and before its faces' pictures are written.
//!
//! Each stop reports once, and the finished reduce reports 1 once more, so a caller (or a test)
//! counts the stops by the reports. The pieces' work buffers (the triangles' plane quadrics, the
//! queue's sorted errors) are freed as soon as their phase is done, as the synchronous reduce
//! frees them, so the yielding reduce holds no more memory at its peak than that one. A cancelled reduce answers [`Cancelled`]; the input mesh is
//! only ever read.

use std::future::Future;

use solidmesh_math::progress::ProgressReporter;

use super::super::mesh_projection_target::MeshProjectionTarget;
use super::super::triangle_table::TriangleTable;
use super::super::DMeshAABBTree3;
use super::whole_mesh::{configure, guarded};
use super::{ReduceOptions, Reducer, REDUCE_EDGES_PER_YIELD};
use crate::csg::manifold_kernel::yield_to_ui;
use crate::{CancelToken, Cancelled, Mesh};

/// Turns of the collapse loop between two stops. Measured on a 998,000-triangle sphere reduced
/// to 300,000 (guarded, the default) in a native release build on an Apple M-series machine
/// shared with another build: 877 stretches of 1024 turns in 2.0 to 2.4 s, 2.3 to 2.8 ms a
/// stretch (about 2.5 µs a turn), so a stretch is 5 to 11 ms in wasm (2 to 4 times slower), under
/// a 16 ms frame, while the stop itself (a token read and a report) stays a negligible share.
pub const REDUCE_COLLAPSES_PER_YIELD: usize = 1024;

/// Points the distance guard places on the current mesh, when it starts, between two stops of
/// the yielding reduce. Placing a point is a nearest-triangle search in a spatial tree bounded
/// near the surface, a fraction of a collapse turn.
pub const REDUCE_POINTS_PER_YIELD: usize = 4096;

/// Vertices of the projection pass between two stops. A projection is a nearest-triangle search
/// in the original's spatial tree, a few microseconds each like a collapse turn.
pub(crate) const REDUCE_VERTICES_PER_YIELD: usize = 1024;

/// What the progress reports say the job is doing.
pub const REDUCE_PROGRESS_MESSAGE: &str = "reducing";

// The shares of the progress bar, measured on the same reduce: the setup (the mesh's
// conversion, the copy of the original, its spatial tree and the guard's samples) takes about 6%,
// the boundary, the quadrics and the queue about 9% (the queue two thirds of that), the
// collapses the rest but a fraction of a percent, and the read-back about 0.1%.
/// The ratio once the reducer is set up.
const SETUP_DONE: f64 = 0.06;
/// The ratio once the edge queue is filled.
const QUEUE_DONE: f64 = 0.15;
/// The ratio once the collapses are done.
const COLLAPSES_DONE: f64 = 0.99;
/// The ratio once the projection pass is done (when it runs).
const PROJECTION_DONE: f64 = 0.995;

/// The state a yielding reduce carries between its stops.
struct Stops<'c, Y: ?Sized> {
    reporter: &'c ProgressReporter,
    ui_yield: Option<&'c Y>,
    cancel: &'c CancelToken,
    /// The highest ratio reported so far, so a report never goes backwards.
    reached: f64,
}

/// One stop: the cancel token is read before and after the yield (a Stop pressed during the hop
/// lands here rather than one stretch later), and the ratio reported is never below the last.
async fn checkpoint<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
    stops: &mut Stops<'_, Y>,
    ratio: f64,
) -> Result<(), Cancelled> {
    if stops.cancel.is_cancelled() {
        return Err(Cancelled);
    }
    if ratio > stops.reached {
        stops.reached = ratio.min(1.0);
    }
    stops
        .reporter
        .report(stops.reached, REDUCE_PROGRESS_MESSAGE);
    yield_to_ui(stops.reporter, stops.ui_yield).await;
    if stops.cancel.is_cancelled() {
        return Err(Cancelled);
    }
    Ok(())
}

impl Reducer<'_, '_> {
    #[cfg(test)]
    /// [`Reducer::reduce_to_triangle_count`] with its stops: the reducer's own phases only, with
    /// no report at the end (the last report is the last stop).
    pub(crate) async fn reduce_to_triangle_count_async<
        F: Future<Output = ()>,
        Y: Fn() -> F + ?Sized,
    >(
        &mut self,
        n_count: i32,
        reporter: &ProgressReporter,
        ui_yield: Option<&Y>,
        cancel: &CancelToken,
    ) -> Result<(), Cancelled> {
        self.set_triangle_target(n_count);
        let mut stops = Stops {
            reporter,
            ui_yield,
            cancel,
            reached: 0.0,
        };
        self.do_reduce_async(&mut stops).await
    }

    /// [`Reducer::do_reduce`] toward a triangle-count target, stopping between its phases.
    async fn do_reduce_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &mut self,
        stops: &mut Stops<'_, Y>,
    ) -> Result<(), Cancelled> {
        if self.base.mesh.triangle_count() == 0 {
            return Ok(());
        }
        let span = QUEUE_DONE - SETUP_DONE;
        self.precompute(false);
        checkpoint(stops, SETUP_DONE + span * 0.01).await?;
        // The quadrics build in pieces of REDUCE_EDGES_PER_YIELD triangles or vertices.
        let to = SETUP_DONE + span * 0.33;
        let from = SETUP_DONE + span * 0.01;
        let mut quadrics = self.begin_vertex_quadrics();
        while !self.fill_vertex_quadrics(&mut quadrics, REDUCE_EDGES_PER_YIELD) {
            checkpoint(stops, from + (to - from) * quadrics.done()).await?;
        }
        // The triangles' plane quadrics and areas are spent once each vertex has its sum: freed
        // here, before the per-edge state is allocated, rather than when the reduce ends.
        drop(quadrics);
        checkpoint(stops, to).await?;
        if self.face_data.is_some() {
            self.add_seam_planes();
            checkpoint(stops, SETUP_DONE + span * 0.4).await?;
        }
        // The queue fills in pieces of REDUCE_EDGES_PER_YIELD edges, a stop between each.
        let from = SETUP_DONE + span * 0.4;
        let mut fill = self.begin_queue();
        while !self.fill_queue(&mut fill, REDUCE_EDGES_PER_YIELD) {
            checkpoint(stops, from + (QUEUE_DONE - from) * fill.done()).await?;
        }
        // The sorted errors and order are spent once every edge is queued.
        drop(fill);
        checkpoint(stops, QUEUE_DONE).await?;

        // Triangles removed over triangles to remove; a reduce the guard or the seams stop short
        // of its target jumps to the end of the share when the loop ends.
        let start = self.base.mesh.triangle_count() as i64;
        let to_remove = (start - i64::from(self.target_count)).max(1) as f64;
        let collapsed = |reducer: &Self| {
            let removed = (start - reducer.base.mesh.triangle_count() as i64) as f64;
            QUEUE_DONE + (COLLAPSES_DONE - QUEUE_DONE) * (removed / to_remove).min(1.0)
        };
        loop {
            loop {
                if self.guard_starts_next() {
                    let ratio = collapsed(self);
                    self.start_guard_async(stops, ratio).await?;
                }
                if self.collapse_steps(REDUCE_COLLAPSES_PER_YIELD) {
                    break;
                }
                checkpoint(stops, collapsed(self)).await?;
            }
            if self.target_reached() {
                break;
            }
            checkpoint(stops, collapsed(self)).await?;
            if !self.requeue_waiting() {
                break;
            }
        }
        checkpoint(stops, COLLAPSES_DONE).await?;

        if self.reprojects() {
            let vertices: Vec<i32> = self.base.mesh.vertex_indices().collect();
            let chunks = vertices.len().div_ceil(REDUCE_VERTICES_PER_YIELD).max(1) as f64;
            for (i, chunk) in vertices.chunks(REDUCE_VERTICES_PER_YIELD).enumerate() {
                let done = i as f64 / chunks;
                checkpoint(
                    stops,
                    COLLAPSES_DONE + (PROJECTION_DONE - COLLAPSES_DONE) * done,
                )
                .await?;
                self.project_vertices(chunk);
            }
        }
        Ok(())
    }
}

impl Reducer<'_, '_> {
    /// Whether the next turn of the collapse loop would start the guard: it would turn at all
    /// (an edge waits and the target is not reached, the checks `collapse_steps` makes first)
    /// and the guard is due.
    fn guard_starts_next(&self) -> bool {
        self.edge_queue.count() > 0 && !self.target_reached() && self.guard_due()
    }

    /// Starts the guard as the next collapse turn would (`Guard::rehome`), stopping after its
    /// spatial tree and between pieces of [`REDUCE_POINTS_PER_YIELD`] points; that turn then
    /// finds the guard started and collapses as it would have.
    async fn start_guard_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &mut self,
        stops: &mut Stops<'_, Y>,
        ratio: f64,
    ) -> Result<(), Cancelled> {
        let mesh = &*self.base.mesh;
        let Some(guard) = self.guard.as_mut() else {
            return Ok(());
        };
        let mut work = guard.begin_rehome(mesh);
        loop {
            checkpoint(stops, ratio).await?;
            if guard.rehome_points(mesh, &mut work, REDUCE_POINTS_PER_YIELD) {
                break;
            }
        }
        guard.finish_rehome(work);
        Ok(())
    }
}

impl Mesh {
    /// [`Mesh::reduced_to_triangle_count`] for a job that can hand the UI its thread back, report
    /// progress and be stopped: the same reduce, giving the same mesh bit for bit, with a stop
    /// between its phases and every [`REDUCE_COLLAPSES_PER_YIELD`] collapses. At each stop the token is
    /// read, `reporter` hears a ratio that only rises (ending at 1) and the host's `ui_yield`
    /// runs when the reporter's throttle lets a hop through (never for a reporter nobody
    /// watches, as with [`crate::csg::boolean_processing::do_array_async`]).
    ///
    /// A cancelled reduce answers [`Cancelled`]; `self` is only read. With a `Send + Sync`
    /// yield the returned future is `Send`.
    pub async fn reduced_to_triangle_count_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        target_count: i32,
        maintain_surface: bool,
        reporter: &ProgressReporter,
        ui_yield: Option<&Y>,
        cancel: &CancelToken,
    ) -> Result<Self, Cancelled> {
        let options = ReduceOptions {
            on_surface: maintain_surface,
            ..ReduceOptions::default()
        };
        self.reduced_with_stops(target_count, options, reporter, ui_yield, cancel)
            .await
    }

    /// `reduced_with` (`reducer_mesh.rs`) with the stops.
    async fn reduced_with_stops<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        target_count: i32,
        options: ReduceOptions,
        reporter: &ProgressReporter,
        ui_yield: Option<&Y>,
        cancel: &CancelToken,
    ) -> Result<Self, Cancelled> {
        let mut stops = Stops {
            reporter,
            ui_yield,
            cancel,
            reached: 0.0,
        };
        checkpoint(&mut stops, 0.0).await?;
        let (mut mesh, face_data) = self.to_dmesh3_with_face_data();
        let original = if guarded(&face_data, options) || options.on_surface {
            checkpoint(&mut stops, SETUP_DONE * 0.3).await?;
            let original = TriangleTable::of(&mesh);
            checkpoint(&mut stops, SETUP_DONE * 0.35).await?;
            Some(original)
        } else {
            None
        };
        let tree = original.as_ref().map(DMeshAABBTree3::for_reduction);
        let target = tree.as_ref().map(MeshProjectionTarget::new);
        checkpoint(&mut stops, SETUP_DONE * 0.7).await?;
        let mut reducer = Reducer::new(&mut mesh);
        configure(
            &mut reducer,
            options,
            face_data,
            (tree.as_ref(), target.as_ref()),
        );
        reducer.set_triangle_target(target_count);
        checkpoint(&mut stops, SETUP_DONE).await?;
        reducer.do_reduce_async(&mut stops).await?;
        checkpoint(&mut stops, PROJECTION_DONE).await?;
        let mut out = reducer.mesh().to_mesh();
        if let Some(data) = reducer.face_data() {
            checkpoint(&mut stops, (PROJECTION_DONE + 1.0) / 2.0).await?;
            data.write_faces(reducer.mesh(), &mut out);
        }
        reporter.report(1.0, REDUCE_PROGRESS_MESSAGE);
        Ok(out)
    }
}

// The reducer and everything it holds live across the stops of a job's future, which a stepped
// compute moves between worker threads: this stops compiling if any part of it is not `Send`.
const _: () = {
    const fn send<T: Send>() {}
    send::<Reducer<'static, 'static>>();
};
