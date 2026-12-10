//! The mesh-features test binary: sharp edge chains, flat faces, and circle and cylinder fits on
//! meshes built here, one file per test class.

#[path = "mesh_features/box_tests.rs"]
mod box_tests;
#[path = "mesh_features/cylinder_kind_tests.rs"]
mod cylinder_kind_tests;
#[path = "mesh_features/cylinder_matrix_tests.rs"]
mod cylinder_matrix_tests;
#[path = "mesh_features/cylinder_refusal_tests.rs"]
mod cylinder_refusal_tests;
#[path = "mesh_features/face_reading_yield_tests.rs"]
mod face_reading_yield_tests;
#[path = "mesh_features/flat_rounded_tests.rs"]
mod flat_rounded_tests;
#[path = "mesh_features/hole_tests.rs"]
mod hole_tests;
#[path = "mesh_features/outline_tests.rs"]
mod outline_tests;
#[path = "mesh_features/reading_yield_tests.rs"]
mod reading_yield_tests;
#[path = "mesh_features/rounded_tests.rs"]
mod rounded_tests;
#[path = "mesh_features/shapes.rs"]
mod shapes;
#[path = "mesh_features/support.rs"]
mod support;
#[path = "mesh_features/two_way_bend_tests.rs"]
mod two_way_bend_tests;
