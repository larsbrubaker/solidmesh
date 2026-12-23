//! Reduce on a whole [`crate::Mesh`]: the synchronous entry MatterCAD's Reduce operation calls
//! ([`crate::Mesh::reduced_to_triangle_count`]) and the setup it shares with the yielding entry
//! in `reducer_async.rs` - the mesh as a `DMesh3`, a copy of the original with its spatial tree
//! when the guard or Maintain Surface needs one (only its positions and triangles, a
//! `TriangleTable`: the guard and the projection read nothing else of it), the reducer
//! configured from [`ReduceOptions`],
//! and the result back as a `Mesh` with its face textures and colours. A child module of
//! `reducer.rs`, so it sets the reducer's private options directly.

use super::super::dmesh_aabb_tree3::DMeshAABBTree3;
use super::super::mesh_projection_target::MeshProjectionTarget;
use super::super::reducer_face_data::ReducerFaceData;
use super::super::triangle_table::TriangleTable;
use super::{ReduceOptions, Reducer, TargetProjectionMode};

impl crate::Mesh {
    /// The geometry of the Reduce operation (`DecimateObject3D`): the mesh as a `DMesh3`, a
    /// `Reducer` reducing to `target_count` triangles, then back to a `Mesh`.
    ///
    /// A mesh without face textures or colours runs with the distance guard. "Maintain
    /// Surface" (`maintain_surface`) keeps every vertex of such a result on the original
    /// surface: the quadric's point is projected onto a copy of the original as it is scored,
    /// and when the guard refuses it the reduce falls back, in order of quadric error, to the
    /// edge's ends and midpoint projected onto the original - the guard still bounding the
    /// distance both ways.
    ///
    /// A mesh with face textures or colours runs by the seam rules alone, without the guard,
    /// and "Maintain Surface" projects every collapse point onto the original as it is placed,
    /// except a vertex the seam rules place along a seam, which stays on the seam. Face
    /// textures and face colours come through: no reduced face straddles a seam between
    /// pictures, UV islands or colours, and each takes its region's picture and colour, with
    /// UVs that follow the collapses. The caller applies Reduce's floor of 4.
    pub fn reduced_to_triangle_count(&self, target_count: i32, maintain_surface: bool) -> Self {
        self.reduced_with(
            target_count,
            ReduceOptions {
                on_surface: maintain_surface,
                ..ReduceOptions::default()
            },
        )
    }

    /// [`crate::Mesh::reduced_to_triangle_count`] with its options spelled out, for tests that
    /// compare the reduce with and without the guard.
    pub(crate) fn reduced_with(&self, target_count: i32, options: ReduceOptions) -> Self {
        let (mut mesh, face_data) = self.to_dmesh3_with_face_data();
        let guarded = guarded(&face_data, options);
        let original = (guarded || options.on_surface).then(|| TriangleTable::of(&mesh));
        let tree = original.as_ref().map(DMeshAABBTree3::for_reduction);
        let target = tree.as_ref().map(MeshProjectionTarget::new);
        let mut reducer = Reducer::new(&mut mesh);
        configure(
            &mut reducer,
            options,
            face_data,
            (tree.as_ref(), target.as_ref()),
        );
        reducer.reduce_to_triangle_count(target_count);
        let mut out = reducer.mesh().to_mesh();
        if let Some(data) = reducer.face_data() {
            data.write_faces(reducer.mesh(), &mut out);
        }
        out
    }
}

/// Whether a reduce with `options` runs with the distance guard. A textured or coloured mesh
/// keeps the seam rules' order of collapses: the guard's refusals reorder them, which smears
/// pictures across the seams the rules protect. It keeps Maintain Surface as it was too: every
/// collapse projected onto the original.
pub(super) fn guarded(face_data: &Option<ReducerFaceData>, options: ReduceOptions) -> bool {
    options.guard && face_data.is_none()
}

/// Sets `reducer` up for a reduce with `options`: the projection target, the face data and the
/// guard over the original's spatial tree, which are present exactly when the options need them.
pub(super) fn configure<'a, 't>(
    reducer: &mut Reducer<'a, 't>,
    options: ReduceOptions,
    face_data: Option<ReducerFaceData>,
    (tree, target): (
        Option<&'t DMeshAABBTree3<'t, TriangleTable>>,
        Option<&'t MeshProjectionTarget<'t, TriangleTable>>,
    ),
) {
    let guarded = guarded(&face_data, options);
    let size = tree.map_or(0.0, |tree| largest_side(tree.mesh));
    if let (true, Some(target)) = (options.on_surface, target) {
        // Maintain Surface: every position a collapse may take lies on the original - the
        // quadric's point is projected as it is scored, and a guarded reduce projects the
        // positions it falls back to as well.
        reducer.set_projection_target(target);
        reducer.projection_mode = TargetProjectionMode::Inline;
        reducer.on_surface = guarded;
    }
    if let Some(data) = face_data {
        reducer.attach_face_data(data);
    }
    if let (true, Some(tree)) = (guarded, tree) {
        reducer.attach_guard(tree, size);
    }
}

/// The largest side of `mesh`'s axis-aligned bounding box.
fn largest_side(mesh: &TriangleTable) -> f64 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in mesh.vertex_indices() {
        let p = mesh.vertex(v);
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max)
}
