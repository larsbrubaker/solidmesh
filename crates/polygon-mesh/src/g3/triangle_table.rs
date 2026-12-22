//! What the spatial tree (`dmesh_aabb_tree3.rs`) reads of a mesh - its live triangle ids, each
//! triangle's corners, centroid and bounds - as the trait [`TreeMesh`], and the lightest mesh
//! that answers it: [`TriangleTable`], a mesh's vertex positions and triangle corner ids with no
//! edges, edge lists or reference counts. `DMesh3` implements the trait with its own methods, so
//! every tree over a `DMesh3` is the one it always was; the reducer keeps its copy of the
//! original as a `TriangleTable` (`reducer_mesh.rs`), about a fifth of a `DMesh3`'s size, which is
//! all its distance guard and Maintain Surface projection read. A table can also be taken straight
//! from a [`Mesh`]'s faces or from segments between its vertices, which is how the face colors
//! find the surface or edge nearest a face (`face_color_surfaces.rs`).
//!
//! A table answers exactly as the `DMesh3` it was taken from: the same ids in the same ascending
//! order, the same f64 corners, and the centroid and bounds through the same functions
//! (`dmesh3::tri_centroid`, `dmesh3::tri_bounds`), so a tree built over either gives the same
//! boxes, the same splits and the same answers to the bit.

use super::dmesh3::{tri_bounds, tri_centroid, AxisAlignedBox3d, DMesh3};
use crate::mesh::Mesh;

/// The mesh a spatial tree is built over and searched in.
pub(crate) trait TreeMesh {
    /// The number of live triangles.
    fn triangle_count(&self) -> usize;
    /// The live triangle ids, ascending.
    fn triangle_indices(&self) -> impl Iterator<Item = i32> + '_;
    /// Triangle `tid`'s three corner positions.
    fn get_tri_vertices(&self, tid: usize) -> [[f64; 3]; 3];
    /// Triangle `tid`'s centroid.
    fn get_tri_centroid(&self, tid: usize) -> [f64; 3] {
        tri_centroid(self.get_tri_vertices(tid))
    }
    /// Triangle `tid`'s bounding box.
    fn get_tri_bounds(&self, tid: usize) -> AxisAlignedBox3d {
        tri_bounds(self.get_tri_vertices(tid))
    }
}

impl TreeMesh for DMesh3 {
    fn triangle_count(&self) -> usize {
        DMesh3::triangle_count(self)
    }

    fn triangle_indices(&self) -> impl Iterator<Item = i32> + '_ {
        DMesh3::triangle_indices(self)
    }

    fn get_tri_vertices(&self, tid: usize) -> [[f64; 3]; 3] {
        DMesh3::get_tri_vertices(self, tid)
    }
}

/// A mesh's vertex positions and triangles, by the ids the mesh gave them.
pub(crate) struct TriangleTable {
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[i32; 3]>,
    /// The live vertex ids, when some ids below the table's length are freed; `None` when every
    /// id is live (a mesh never edited, as the reducer's is when it is taken).
    live_vertices: Option<Vec<i32>>,
    /// The live triangle ids, as `live_vertices`.
    live_triangles: Option<Vec<i32>>,
}

impl TriangleTable {
    /// `mesh`'s positions and triangles, by its own ids.
    pub(crate) fn of(mesh: &DMesh3) -> Self {
        let all_vertices = mesh.vertex_count() == mesh.vertices.len();
        let all_triangles = mesh.triangle_count() == mesh.triangles.len();
        TriangleTable {
            vertices: mesh.vertices.clone(),
            triangles: mesh.triangles.clone(),
            live_vertices: (!all_vertices).then(|| mesh.vertex_indices().collect()),
            live_triangles: (!all_triangles).then(|| mesh.triangle_indices().collect()),
        }
    }

    /// A [`Mesh`]'s faces, each by its own index, whether or not they make a manifold.
    pub(crate) fn of_faces(mesh: &Mesh) -> Self {
        Self::of_corners(
            mesh,
            mesh.faces.iter().map(|f| [f.v0, f.v1, f.v2]).collect(),
        )
    }

    /// Straight segments between vertices of `mesh`, each as the triangle that has no width, so
    /// a tree over them answers which segment is nearest.
    pub(crate) fn of_segments(mesh: &Mesh, segments: impl Iterator<Item = [i32; 2]>) -> Self {
        Self::of_corners(mesh, segments.map(|[a, b]| [a, b, b]).collect())
    }

    fn of_corners(mesh: &Mesh, triangles: Vec<[i32; 3]>) -> Self {
        TriangleTable {
            vertices: mesh
                .vertices
                .iter()
                .map(|v| [f64::from(v.x), f64::from(v.y), f64::from(v.z)])
                .collect(),
            triangles,
            live_vertices: None,
            live_triangles: None,
        }
    }

    /// The live vertex ids, ascending.
    pub(crate) fn vertex_indices(&self) -> impl Iterator<Item = i32> + '_ {
        let all = match &self.live_vertices {
            None => 0..self.vertices.len() as i32,
            Some(_) => 0..0,
        };
        all.chain(self.live_vertices.iter().flatten().copied())
    }

    /// Vertex `vid`'s position.
    pub(crate) fn vertex(&self, vid: i32) -> [f64; 3] {
        self.vertices[vid as usize]
    }
}

impl TreeMesh for TriangleTable {
    fn triangle_count(&self) -> usize {
        self.live_triangles
            .as_ref()
            .map_or(self.triangles.len(), Vec::len)
    }

    fn triangle_indices(&self) -> impl Iterator<Item = i32> + '_ {
        let all = match &self.live_triangles {
            None => 0..self.triangles.len() as i32,
            Some(_) => 0..0,
        };
        all.chain(self.live_triangles.iter().flatten().copied())
    }

    fn get_tri_vertices(&self, tid: usize) -> [[f64; 3]; 3] {
        let [a, b, c] = self.triangles[tid];
        [
            self.vertices[a as usize],
            self.vertices[b as usize],
            self.vertices[c as usize],
        ]
    }
}
