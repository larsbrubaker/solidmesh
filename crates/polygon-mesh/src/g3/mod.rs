//! The pieces of geometry3Sharp (<https://github.com/gradientspace/geometry3Sharp>, Copyright Ryan
//! Schmidt / gradientspace, Boost Software License 1.0) that this crate uses: an append-only
//! `DMesh3` with its topology edits, the TinyBVH-backed `DMeshAABBTree3` and its
//! nearest-triangle query, the mesh signed distance grid in its narrow-band flood mode (for
//! `sdf::MeshSdfGrid`) and its default signed narrow-band mode (`signed_distance_grid`), the
//! implicit functions and boolean operators (`implicit3d`), and `MarchingCubes` /
//! `MarchingCubesPro`, which the implicit booleans (`csg::implicit_boolean`) mesh with. See
//! `THIRD_PARTY_NOTICES.md`.
//! The dynamic `DMesh3` (`dmesh3*`, `ref_count_vector`, `small_list_set`) is the base the mesh
//! repair (`MeshAutoRepair`) builds on.
//! The remesher `MinimalHoleFill` runs (`remesher`, `remesher_pro`, with `mesh_constraints`,
//! `mesh_refiner_base`, `mesh_util` and `vector3d`) edits that `DMesh3`, on a submesh copy of
//! the fill that `region_operator` / `dsubmesh3` extract and splice back, sized with
//! `mesh_queries`' edge-length statistics. `mesh_auto_repair` (the Repair
//! tool's default pass, exposed as `Mesh::auto_repaired`) drives all of it.
//! `advanced_repair` (the Repair tool's Advanced path, `Mesh::advanced_repaired`) adds the
//! kernel face orientation and `remove_occluded_triangles`, which tests points with the fast
//! winding number (`fast_winding`) or axis rays.
//! `dmesh_aabb_tree3_pairs` (the trees' nearest triangle pair) and `dist_triangle3_triangle3`
//! measure the gap between two meshes for `mesh_distance`.
//! `reducer` (the Reduce tool's `Mesh::reduced_to_triangle_count`, held by its child
//! `reducer_mesh`, and the yielding `Mesh::reduced_to_triangle_count_async` in its child
//! `reducer_async`; its vertex quadrics and first edge queue built in pieces by its child
//! `reducer_setup`) is
//! Garland-Heckbert quadric simplification over the same `DMesh3`, with `quadric_error`, `index_priority_queue`, the
//! face textures and colours it carries (`reducer_face_data`, placed and priced by its child
//! `reducer_seams` with `attribute_quadric`) and, to keep the surface,
//! `mesh_projection_target`; its copy of the original is a `triangle_table` (positions and
//! triangles only), which the spatial tree reads through the same `TreeMesh` trait as a
//! `DMesh3`.

pub(crate) mod advanced_repair;
pub(crate) mod attribute_quadric;
mod collapse_topology;
pub(crate) mod dist_triangle3_triangle3;
pub(crate) mod dmesh3;
pub(crate) mod dmesh3_collapse;
pub(crate) mod dmesh3_edge_ops;
pub(crate) mod dmesh3_queries;
pub(crate) mod dmesh3_set_triangle;
pub(crate) mod dmesh_aabb_tree3;
mod dmesh_aabb_tree3_pairs;
pub(crate) mod dsubmesh3;
pub(crate) mod dynamic_priority_queue;
pub(crate) mod edge_loop;
mod edge_patch;
pub(crate) mod fast_winding;
pub(crate) mod implicit3d;
pub(crate) mod index_priority_queue;
pub(crate) mod marching_cubes;
pub(crate) mod marching_cubes_pro;
pub(crate) mod merge_coincident_edges;
pub(crate) mod mesh_auto_repair;
pub(crate) mod mesh_boundary_loops;
pub(crate) mod mesh_constraints;
pub(crate) mod mesh_editor;
pub(crate) mod mesh_face_selection;
pub(crate) mod mesh_iterators;
pub(crate) mod mesh_projection_target;
pub(crate) mod mesh_queries;
pub(crate) mod mesh_refiner_base;
pub(crate) mod mesh_repair_orientation;
pub(crate) mod mesh_signed_distance_grid;
pub(crate) mod mesh_util;
pub(crate) mod minimal_hole_fill;
pub(crate) mod point_set_hashtable;
pub(crate) mod quadric_error;
pub(crate) mod ray_intersection;
pub(crate) mod reducer;
pub(crate) mod reducer_face_data;
pub(crate) mod ref_count_vector;
pub(crate) mod region_operator;
pub(crate) mod remesher;
pub(crate) mod remesher_pro;
pub(crate) mod remove_occluded_triangles;
pub(crate) mod signed_distance_grid;
pub(crate) mod simple_hole_filler;
pub(crate) mod small_list_set;
pub(crate) mod tri_distance;
pub(crate) mod triangle_table;
pub(crate) mod vector3d;

pub(crate) use dmesh3::DMesh3;
pub(crate) use dmesh_aabb_tree3::DMeshAABBTree3;

#[cfg(test)]
mod dmesh3_tests;
#[cfg(test)]
mod mesh_auto_repair_tests;
#[cfg(test)]
mod mesh_repair_ops_tests;
#[cfg(test)]
mod mesh_topology_tests;
#[cfg(test)]
mod minimal_hole_fill_tests;
#[cfg(test)]
mod reducer_guard_tests;
#[cfg(test)]
mod reducer_tests;
#[cfg(test)]
mod region_operator_tests;
#[cfg(test)]
mod remesher_tests;
#[cfg(test)]
mod remove_occluded_triangles_tests;
#[cfg(test)]
mod triangle_table_tests;
