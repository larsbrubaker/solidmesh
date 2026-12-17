//! Mesh projection target (derived from geometry3Sharp): projects a point
//! onto the nearest point of a mesh's surface, found through the mesh's `DMeshAABBTree3`. The
//! `Reducer` (`reducer.rs`) projects onto the original mesh with it when Reduce's "Maintain
//! Surface" is on.

use super::dmesh3::DMesh3;
use super::dmesh_aabb_tree3::DMeshAABBTree3;
use super::mesh_constraints::ProjectionTarget;
use super::tri_distance::distance_sqr_closest;
use super::triangle_table::TreeMesh;

/// Projects onto the mesh of spatial tree `spatial` (a `DMesh3`, or the reducer's
/// `TriangleTable` of the original).
pub(crate) struct MeshProjectionTarget<'a, M = DMesh3> {
    spatial: &'a DMeshAABBTree3<'a, M>,
}

impl<'a, M: TreeMesh> MeshProjectionTarget<'a, M> {
    /// A target over the tree's mesh.
    pub(crate) fn new(spatial: &'a DMeshAABBTree3<'a, M>) -> Self {
        Self { spatial }
    }
}

impl<M: TreeMesh + Sync> ProjectionTarget for MeshProjectionTarget<'_, M> {
    /// The nearest point on the nearest triangle. A point with
    /// no nearest triangle (an empty mesh, or a non-finite point every distance test rejects) is
    /// returned unmoved: Reduce's "Maintain Surface" only projects points the quadrics produced,
    /// and one that cannot be projected is better kept than failing the whole reduce.
    fn project(&self, point: [f64; 3], _identifier: i32) -> [f64; 3] {
        let t_nearest_id = self.spatial.find_nearest_triangle(point, f64::MAX);
        if t_nearest_id < 0 {
            return point;
        }
        let triangle = self.spatial.mesh.get_tri_vertices(t_nearest_id as usize);
        let (_, near_pt) = distance_sqr_closest(&triangle, point);
        near_pt
    }
}
