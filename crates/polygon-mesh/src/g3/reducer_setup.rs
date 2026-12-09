//! The reducer's setup in bounded pieces: each vertex's quadric and the initial edge queue. A
//! child module of `reducer.rs`.
//!
//! The vertex quadrics ([`QuadricsFill`], [`Reducer::fill_vertex_quadrics`]) take a piece of
//! triangles' plane quadrics by triangle id at a time, then a piece of vertices' sums by vertex
//! id: each slot is written as one pass would write it, so the pieces change nothing.
//!
//! Every edge is scored (its summed quadric, collapse point and error, and with Maintain Surface
//! two nearest-point searches on the original, which make that reduce's scoring about ten times
//! slower), the errors are sorted with their edge ids, and the edges are queued in that order (a
//! sorted insert into the heap is faster). [`QueueFill`] carries the work between pieces:
//! [`Reducer::fill_queue`] scores up to a piece of edges by id, then sorts, then inserts up to a
//! piece of edges by sorted index, one of those per call. The synchronous reduce runs the pieces
//! back to back unbounded; the yielding one (`reducer_async.rs`) stops between them every
//! [`REDUCE_EDGES_PER_YIELD`] edges. Each edge is scored and inserted exactly as one pass would,
//! in the same order, so the queue is the same however the work is cut.
//!
//! The sort is one block (`solidmesh_math::fixed_tie_sort`'s introsort, whose fixed placement of
//! tied errors decides which edges collapse first): it cannot be cut into pieces and merged
//! without changing that order.

use std::cmp::Ordering;

use super::super::index_priority_queue::IndexPriorityQueue;
use super::super::quadric_error::QuadricError;
use super::super::vector3d::{add, cross, scale, sub, EPSILON};
use super::{QEdge, Reducer};

/// Edges of the initial queue scored, or queued, between two stops of the yielding reduce.
/// Scoring an edge on a part kept to its surface (two nearest-point searches) costs about what a
/// collapse turn costs, so a piece is about a stretch of [`super::REDUCE_COLLAPSES_PER_YIELD`]
/// collapses; without Maintain Surface a piece is a fraction of that.
pub const REDUCE_EDGES_PER_YIELD: usize = 1024;

/// The unit normal and the area of triangle `v1 v2 v3`.
fn fast_normal_area(v1: [f64; 3], v2: [f64; 3], v3: [f64; 3]) -> ([f64; 3], f64) {
    let edge1 = sub(v2, v1);
    let edge2 = sub(v3, v1);
    let v_cross = cross(edge1, edge2);
    // Normalizes in place and returns the length (zero, with a zero
    // vector, at or below the double epsilon).
    let length =
        (v_cross[0] * v_cross[0] + v_cross[1] * v_cross[1] + v_cross[2] * v_cross[2]).sqrt();
    if length > EPSILON {
        let inv_length = 1.0 / length;
        let n = [
            v_cross[0] * inv_length,
            v_cross[1] * inv_length,
            v_cross[2] * inv_length,
        ];
        (n, 0.5 * length)
    } else {
        ([0.0; 3], 0.0)
    }
}

/// Sorts `items` by `keys`: NaN keys move to the front in order, then an introsort orders
/// the rest, with its fixed placement of tied keys.
fn sort_keys_and_items_nan_first(keys: &mut [f32], items: &mut [i32]) {
    let mut pairs: Vec<(f32, i32)> = keys.iter().copied().zip(items.iter().copied()).collect();
    let mut left = 0;
    for i in 0..pairs.len() {
        if pairs[i].0.is_nan() {
            pairs.swap(left, i);
            left += 1;
        }
    }
    solidmesh_math::fixed_tie_sort::introspective_sort(&mut pairs[left..], &mut |a, b| {
        a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal)
    });
    for (i, (k, v)) in pairs.into_iter().enumerate() {
        keys[i] = k;
        items[i] = v;
    }
}

/// The vertex quadrics part-way built: the triangles' plane quadrics and areas, then the
/// vertices' sums.
pub(super) struct QuadricsFill {
    tri_quadrics: Vec<QuadricError>,
    tri_areas: Vec<f64>,
    vert_quadrics: Vec<QuadricError>,
    /// Triangle ids done so far.
    triangles: usize,
    /// Vertex ids done so far.
    vertices: usize,
}

impl QuadricsFill {
    /// How much of the build is done, 0 to 1 (a triangle and a vertex weigh about the same).
    pub(super) fn done(&self) -> f64 {
        let n = (self.tri_areas.len() + self.vert_quadrics.len()).max(1) as f64;
        (self.triangles + self.vertices) as f64 / n
    }
}

/// The initial queue part-way filled: how far the scoring and the inserts have gone.
pub(super) struct QueueFill {
    /// Each edge id's error while scoring; the errors in queue order once sorted.
    edge_errors: Vec<f32>,
    /// The edge ids in queue order, once sorted.
    order: Option<Vec<i32>>,
    /// Edges scored so far (ids below this).
    scored: usize,
    /// Sorted indices queued so far.
    inserted: usize,
}

impl QueueFill {
    /// How much of the fill is done, 0 to 1: the scoring is weighed as most of it (it is, on a
    /// part kept to its surface), then the sort and the inserts.
    pub(super) fn done(&self) -> f64 {
        let n = self.edge_errors.len().max(1) as f64;
        let scored = self.scored as f64 / n;
        let inserted = self.inserted as f64 / n;
        let sorted = if self.order.is_some() { 1.0 } else { 0.0 };
        0.7 * scored + 0.15 * sorted + 0.15 * inserted
    }
}

impl Reducer<'_, '_> {
    /// Each vertex's quadric is the area-weighted sum of its triangles' plane quadrics, in one go.
    pub(super) fn initialize_vertex_quadrics(&mut self) {
        let mut fill = self.begin_vertex_quadrics();
        while !self.fill_vertex_quadrics(&mut fill, usize::MAX) {}
    }

    /// The buffers for a build over every triangle and vertex id.
    pub(super) fn begin_vertex_quadrics(&self) -> QuadricsFill {
        let nt = self.base.mesh.max_triangle_id() as usize;
        let nv = self.base.mesh.max_vertex_id() as usize;
        QuadricsFill {
            tri_quadrics: vec![QuadricError::ZERO; nt],
            tri_areas: vec![0.0f64; nt],
            vert_quadrics: vec![QuadricError::ZERO; nv],
            triangles: 0,
            vertices: 0,
        }
    }

    /// One piece of the build: up to `max_items` triangles' plane quadrics, or else up to
    /// `max_items` vertices' sums; true once every vertex has its quadric (then the reducer's).
    pub(super) fn fill_vertex_quadrics(
        &mut self,
        fill: &mut QuadricsFill,
        max_items: usize,
    ) -> bool {
        let mesh = &*self.base.mesh;
        let nt = fill.tri_areas.len();
        if fill.triangles < nt {
            let end = fill.triangles.saturating_add(max_items).min(nt);
            for tid in fill.triangles..end {
                // Triangle ids fit an `i32`: the mesh hands them out as one.
                if mesh.is_triangle(tid as i32) {
                    // The centroid, then the unit normal and area.
                    let [v0, v1, v2] = mesh.get_tri_vertices(tid);
                    let c = scale(add(add(v0, v1), v2), 1.0 / 3.0);
                    let (n, area) = fast_normal_area(v0, v1, v2);
                    fill.tri_areas[tid] = area;
                    fill.tri_quadrics[tid] = QuadricError::from_plane(n, c);
                }
            }
            fill.triangles = end;
            return false;
        }
        let nv = fill.vert_quadrics.len();
        let end = fill.vertices.saturating_add(max_items).min(nv);
        for vid in fill.vertices..end {
            // Vertex ids fit an `i32`: the mesh hands them out as one.
            if mesh.is_vertex(vid as i32) {
                let quadric = &mut fill.vert_quadrics[vid];
                for tid in mesh.vtx_triangles(vid as i32) {
                    quadric.add(
                        fill.tri_areas[tid as usize],
                        &fill.tri_quadrics[tid as usize],
                    );
                }
            }
        }
        fill.vertices = end;
        if end < nv {
            return false;
        }
        self.vert_quadrics = std::mem::take(&mut fill.vert_quadrics);
        true
    }

    /// Score every edge, then queue them in error order, in one go.
    pub(super) fn initialize_queue(&mut self) {
        let mut fill = self.begin_queue();
        while !self.fill_queue(&mut fill, usize::MAX) {}
    }

    /// Clears the per-edge state and the queue for a fill over every edge id.
    pub(super) fn begin_queue(&mut self) -> QueueFill {
        let max_eid = self.base.mesh.max_edge_id();
        let n = max_eid as usize;
        self.edge_quadrics = vec![QEdge::default(); n];
        if self.face_data.is_some() {
            self.edge_uvs = vec![None; n];
        }
        self.edge_queue = IndexPriorityQueue::new(max_eid);
        QueueFill {
            edge_errors: vec![0.0f32; n],
            order: None,
            scored: 0,
            inserted: 0,
        }
    }

    /// One piece of the fill: up to `max_edges` edges scored (by id), or else the sort, or else
    /// up to `max_edges` edges queued (by sorted index); true once every edge is queued.
    pub(super) fn fill_queue(&mut self, fill: &mut QueueFill, max_edges: usize) -> bool {
        let n = fill.edge_errors.len();
        if fill.scored < n {
            let end = fill.scored.saturating_add(max_edges).min(n);
            for slot in fill.scored..end {
                self.score_queued_edge(slot, &mut fill.edge_errors);
            }
            fill.scored = end;
            return false;
        }
        let Some(order) = fill.order.as_ref() else {
            // Edge ids fit an `i32`: the mesh hands them out as one.
            let mut indices: Vec<i32> = (0..n as i32).collect();
            sort_keys_and_items_nan_first(&mut fill.edge_errors, &mut indices);
            fill.order = Some(indices);
            return false;
        };
        let end = fill.inserted.saturating_add(max_edges).min(n);
        let pieces = order[fill.inserted..end]
            .iter()
            .zip(&fill.edge_errors[fill.inserted..end]);
        for (&eid, &error) in pieces {
            if self.base.mesh.is_edge(eid) {
                self.edge_queue.insert(eid, error);
            }
        }
        fill.inserted = end;
        end == n
    }

    /// Scores edge `slot` (if it is one) into the per-edge state and `edge_errors`.
    fn score_queued_edge(&mut self, slot: usize, edge_errors: &mut [f32]) {
        // Edge ids fit an `i32`: the mesh hands them out as one.
        let eid = slot as i32;
        if !self.base.mesh.is_edge(eid) {
            return;
        }
        let [a, b] = self.base.mesh.get_edge_v(eid);
        let q = QuadricError::sum(
            &self.vert_quadrics[a as usize],
            &self.vert_quadrics[b as usize],
        );
        let (opt, err, uv) = self.score_edge(eid, &q, a, b);
        edge_errors[slot] = err as f32;
        self.edge_quadrics[slot] = QEdge {
            q,
            collapse_pt: opt,
            err: err as f32,
        };
        if let Some(uv_slot) = self.edge_uvs.get_mut(slot) {
            *uv_slot = uv;
        }
    }
}
