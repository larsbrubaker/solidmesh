//! `TransformedAabbCache`: the bounds of a mesh under a transform, remembered per transform.
//! [`crate::Mesh::get_axis_aligned_bounding_box_transformed`] is the entry point.
//!
//! The measure itself is public ([`TransformedBoundsFold`], [`transformed_bounds`]), so a caller
//! holding points rather than a mesh (a solid's vertices handed over before it is built, or a
//! cached copy of them) gets bounds bit for bit equal to what the mesh would report.
//!
//! The bounds are exactly those of every vertex transformed, whatever the mesh's vertex order or
//! triangulation. To stay fast they are measured over the vertices on or outside the mesh's
//! convex hull (`processors::hull_bounds_points`), worked out once per mesh change; a vertex
//! inside the hull can never be an extreme.
//!
//! A vertex with a NaN or infinite coordinate (a broken file's stray vertex) is left out, so one
//! such vertex cannot make the whole box NaN: the hull's on-or-outside test never keeps one, and
//! the measure over every vertex (a mesh with no hull) skips them too.
//!
//! `Mesh::mark_as_changed` clears it ([`TransformedAabbCache::changed`]); the hull and the point
//! set are keyed on [`crate::Mesh::changed_count`].

use std::sync::{Arc, Mutex};

use solidmesh_math::ieee_math::{max_f64, min_f64};
use solidmesh_math::{AxisAlignedBoundingBox, Matrix4X4, Vector3, Vector3Float};

use crate::processors::hull_bounds_points::points_on_or_outside_hull;
use crate::processors::ConvexHull;
use crate::Mesh;

/// Per-transform bounds of one mesh.
#[derive(Debug, Default)]
pub struct TransformedAabbCache {
    /// Bounds per transform; at most 101 entries, looked up by `Matrix4X4` equality.
    cache: Mutex<Vec<(Matrix4X4, AxisAlignedBoundingBox)>>,
    /// The vertices bounds are measured over, tagged with the `changed_count` they were found at.
    points: Mutex<Option<(i32, Arc<Vec<Vector3Float>>)>>,
}

impl Clone for TransformedAabbCache {
    /// A clone starts empty (it is a cache).
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl TransformedAabbCache {
    /// Forgets every cached transform.
    pub fn changed(&self) {
        let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        // set the aabbTransform to a bad value so we detect in needs to be recreated
        cache.clear();
        self.points.lock().unwrap_or_else(|e| e.into_inner()).take();
    }

    /// The bounds of every vertex of `mesh` under `transform`.
    pub fn get_axis_aligned_bounding_box(
        &self,
        mesh: &Mesh,
        transform: Matrix4X4,
    ) -> AxisAlignedBoundingBox {
        let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        if cache.len() > 100 {
            cache.clear();
        }

        // if we already have the transform with exact bounds than return it
        if let Some((_, aabb)) = cache.iter().find(|(m, _)| *m == transform) {
            // return, the fast cache for this transform is correct
            return *aabb;
        }

        let mut fold = TransformedBoundsFold::new(transform);
        match self.bounds_points(mesh) {
            Some(points) => points.iter().for_each(|&point| fold.include(point)),
            None => mesh.vertices.iter().for_each(|&point| fold.include(point)),
        }
        let bounds = fold.bounds_or_unset();
        cache.push((transform, bounds));
        bounds
    }
}

impl TransformedAabbCache {
    /// The vertices on or outside the mesh's hull, found once per mesh change. `None` when the
    /// mesh has no built hull (too few faces, flat, or the hull failed): then every vertex is
    /// measured.
    fn bounds_points(&self, mesh: &Mesh) -> Option<Arc<Vec<Vector3Float>>> {
        let changed_count = mesh.changed_count();
        let mut points = self.points.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((count, cached)) = &*points {
            if *count == changed_count {
                return Some(cached.clone());
            }
        }
        let ConvexHull::Hull(hull) = mesh.get_convex_hull(true)? else {
            return None;
        };
        let found = Arc::new(points_on_or_outside_hull(mesh, &hull));
        *points = Some((changed_count, found.clone()));
        Some(found)
    }
}

/// The bounds of `points` carried through `transform`, measured exactly as
/// [`crate::Mesh::get_axis_aligned_bounding_box_transformed`] measures a mesh's vertices; `None`
/// when no point has three finite coordinates. See [`TransformedBoundsFold`].
pub fn transformed_bounds(
    points: impl IntoIterator<Item = Vector3Float>,
    transform: Matrix4X4,
) -> Option<AxisAlignedBoundingBox> {
    let mut fold = TransformedBoundsFold::new(transform);
    points.into_iter().for_each(|point| fold.include(point));
    fold.bounds()
}

/// The bounds of points carried through a transform, fed one point at a time (from a visitor,
/// or a list through [`transformed_bounds`]).
///
/// Each point is widened from f32 to f64, transformed with [`Vector3::transform`] and taken into
/// the least and greatest corner with `min_f64`/`max_f64` (so of an equal -0 and +0 the least
/// keeps -0 and the greatest +0, whatever the order). A point with a NaN or infinite coordinate
/// is left out. While no transformed coordinate is NaN (a finite transform on points small
/// enough not to overflow), the result does not depend on the order the points come in, so it
/// equals the fold over every vertex of a mesh holding the same points: what the mesh reports.
#[derive(Clone, Copy, Debug)]
pub struct TransformedBoundsFold {
    transform: Matrix4X4,
    min_xyz: Vector3,
    max_xyz: Vector3,
    any: bool,
}

impl TransformedBoundsFold {
    /// A fold of no points yet under `transform`.
    pub fn new(transform: Matrix4X4) -> Self {
        TransformedBoundsFold {
            transform,
            min_xyz: Vector3::new(f64::MAX, f64::MAX, f64::MAX),
            max_xyz: Vector3::new(f64::MIN, f64::MIN, f64::MIN),
            any: false,
        }
    }

    /// Takes `point` in, unless a coordinate is NaN or infinite.
    pub fn include(&mut self, point: Vector3Float) {
        if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
            return;
        }
        let position = Vector3::from_vector3_float(point).transform(self.transform);
        self.any = true;

        self.min_xyz.x = min_f64(self.min_xyz.x, position.x);
        self.min_xyz.y = min_f64(self.min_xyz.y, position.y);
        self.min_xyz.z = min_f64(self.min_xyz.z, position.z);

        self.max_xyz.x = max_f64(self.max_xyz.x, position.x);
        self.max_xyz.y = max_f64(self.max_xyz.y, position.y);
        self.max_xyz.z = max_f64(self.max_xyz.z, position.z);
    }

    /// The bounds of the points taken in, or `None` when none was.
    pub fn bounds(&self) -> Option<AxisAlignedBoundingBox> {
        self.any.then(|| self.bounds_or_unset())
    }

    /// The bounds, or with no point taken in the inside-out box from `f64::MAX` to `f64::MIN`
    /// that a mesh with no finite vertex reports.
    fn bounds_or_unset(&self) -> AxisAlignedBoundingBox {
        AxisAlignedBoundingBox::new(self.min_xyz, self.max_xyz)
    }
}
