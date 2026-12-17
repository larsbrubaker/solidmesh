//! A mesh's unique edges and the faces on each, plus the per-vertex face lists.
//!
//! [`MeshEdgeGraph`] exists because the object-per-edge view ([`MeshEdge`]) is far too
//! expensive for the outline render path, which walks every edge once and keeps nothing.
//! On a 5,113,368 face mesh (7,670,061 unique edges) a dictionary-of-lists build allocated
//! 2,279 MB and retained 824 MB. Here the whole thing is
//! four arrays and one sort: three (edgeKey, faceIndex) slots per face sorted by key, then a
//! walk over equal-key runs. Adjacency is stored CSR style: the faces on edge e are
//! `face_indices[face_starts[e] .. face_starts[e + 1]]`. `mesh_edge_graph_steps.rs` builds the
//! same graph a budget of faces at a time. The shared construction steps and
//! row queries are in `adjacency.rs` so Verus can check them directly.

use crate::mesh::Mesh;

pub use crate::adjacency::MeshEdgeGraph;

impl MeshEdgeGraph {
    /// Builds the edge graph for a mesh. O(n log n) in the face count, with no per-edge heap
    /// objects.
    ///
    /// # Panics
    /// If the three slots per face cannot be represented by signed 32-bit offsets.
    pub fn create(mesh: &Mesh) -> MeshEdgeGraph {
        crate::adjacency::check_size(mesh.faces.len());
        crate::adjacency::build(&mesh.faces)
    }
}

/// One unique edge of a mesh, together with the faces that share it.
///
/// This is the object-per-edge view of a mesh's edges. It costs a heap allocation per edge, so
/// code that only walks the edges once should use [`MeshEdgeGraph`] instead.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MeshEdge {
    faces: Vec<i32>,
    pub vertex0_index: i32,
    pub vertex1_index: i32,
}

impl MeshEdge {
    /// An edge with no faces.
    pub fn new(vertex0_index: i32, vertex1_index: i32) -> Self {
        Self::with_faces(vertex0_index, vertex1_index, Vec::new())
    }

    pub(crate) fn with_faces(vertex0_index: i32, vertex1_index: i32, faces: Vec<i32>) -> Self {
        MeshEdge {
            faces,
            vertex0_index,
            vertex1_index,
        }
    }

    /// The indices of all the faces that share this edge.
    pub fn faces(&self) -> &[i32] {
        &self.faces
    }

    /// A `MeshEdge` for every unique edge of the mesh, built on [`MeshEdgeGraph`].
    pub fn create_mesh_edge_list(mesh: &Mesh) -> Vec<MeshEdge> {
        let graph = MeshEdgeGraph::create(mesh);
        (0..graph.edge_count())
            .map(|e| {
                MeshEdge::with_faces(
                    graph.get_vertex0(e),
                    graph.get_vertex1(e),
                    graph.get_faces(e).to_vec(),
                )
            })
            .collect()
    }
}

/// The faces that use one vertex.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct VertexFaceList {
    faces: Vec<i32>,
}

impl VertexFaceList {
    /// The indices of all the faces that share this vertex.
    pub fn faces(&self) -> &[i32] {
        &self.faces
    }

    /// One list per vertex of `mesh`, each holding the faces that use it, in face order.
    pub fn create_vertex_face_list(mesh: &Mesh) -> Vec<VertexFaceList> {
        let mut mesh_vertex = vec![VertexFaceList::default(); mesh.vertices.len()];
        for (i, face) in mesh.faces.iter().enumerate() {
            mesh_vertex[face.v0 as usize].faces.push(i as i32);
            mesh_vertex[face.v1 as usize].faces.push(i as i32);
            mesh_vertex[face.v2 as usize].faces.push(i as i32);
        }
        mesh_vertex
    }
}
