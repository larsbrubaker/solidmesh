//! The public transformed-bounds fold (`transformed_bounds`, `TransformedBoundsFold`) gives,
//! bit for bit, what `Mesh::get_axis_aligned_bounding_box_transformed` reports: over every vertex
//! for a mesh with no hull, and for a mesh with a hull too, whose bounds are measured over only
//! the vertices on or outside it and must still equal the bounds of every vertex.

use solidmesh_math::{AxisAlignedBoundingBox, Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::processors::ConvexHull;
use solidmesh_mesh::solids::platonic_solids::{create_cube, create_icosahedron};
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::{transformed_bounds, Mesh, TransformedBoundsFold};

/// The six numbers of a box as bits, so -0 and +0 differ.
fn bits(bounds: AxisAlignedBoundingBox) -> [u64; 6] {
    let (low, high) = (bounds.min_xyz, bounds.max_xyz);
    [low.x, low.y, low.z, high.x, high.y, high.z].map(f64::to_bits)
}

/// Turns, non-uniform scales, a shear, negative entries and large moves.
fn transforms() -> Vec<Matrix4X4> {
    let turn = |x: f64, y: f64, z: f64| Matrix4X4::create_rotation(Vector3::new(x, y, z));
    let mut shear = Matrix4X4::IDENTITY;
    shear.row1.x = 0.7;
    shear.row2.y = -1.3;
    vec![
        Matrix4X4::IDENTITY,
        turn(0.0, 0.0, std::f64::consts::FRAC_PI_2),
        turn(0.3, -1.1, 2.6),
        Matrix4X4::create_scale(-2.0, 0.5, 3.0) * turn(1.0, 0.2, -0.4),
        shear * Matrix4X4::create_translation(1e4, -250.5, 3e-3),
        turn(-0.9, 0.05, 0.6) * Matrix4X4::create_scale(1e-3, 1e3, 1.0) * shear,
    ]
}

/// The fold over every vertex of `mesh` matches the mesh's own transformed bounds.
fn assert_fold_matches(mesh: &Mesh, name: &str) {
    for transform in transforms() {
        let folded = transformed_bounds(mesh.vertices.iter().copied(), transform)
            .expect("the mesh has a finite vertex");
        let reported = mesh.get_axis_aligned_bounding_box_transformed(transform);
        assert_eq!(
            bits(folded),
            bits(reported),
            "{name}, transform {transform:?}"
        );
    }
}

#[test]
fn the_fold_is_what_a_mesh_with_a_hull_reports() {
    let meshes = [
        ("cube", create_cube(20.0, 20.1, 123.456)),
        ("icosahedron", create_icosahedron(7.5)),
        (
            "rounded box",
            RoundedCornerBox::create(30, Vector3::new(20.0, 20.1, 123.456), 2.0),
        ),
    ];
    for (name, mesh) in &meshes {
        assert!(
            matches!(mesh.get_convex_hull(true), Some(ConvexHull::Hull(_))),
            "{name} has a hull, so its bounds are measured over the hull's points"
        );
        assert_fold_matches(mesh, name);
    }
}

#[test]
fn the_fold_is_what_a_mesh_without_a_hull_reports() {
    // flat, so no hull is built and every vertex is measured, including a broken one
    let mut flat = Mesh::new();
    flat.create_face(&[
        Vector3::new(-3.0, 0.0, 0.0),
        Vector3::new(5.0, -0.0, 0.0),
        Vector3::new(5.0, 7.25, 0.0),
        Vector3::new(-3.0, 7.25, 0.0),
    ]);
    flat.vertices
        .push(Vector3Float::new_f32(f32::NAN, 1.0, 1.0));
    flat.mark_as_changed();
    assert!(!matches!(
        flat.get_convex_hull(true),
        Some(ConvexHull::Hull(_))
    ));
    assert_fold_matches(&flat, "flat quad");
}

#[test]
fn a_box_visited_before_it_is_built_folds_to_the_built_boxes_bounds() {
    let size = Vector3::new(20.0, 20.1, 123.456);
    let built = RoundedCornerBox::create(30, size, 2.0);
    for transform in transforms() {
        let mut fold = TransformedBoundsFold::new(transform);
        RoundedCornerBox::visit_vertices(30, size, 2.0, |vertex| fold.include(vertex));
        let folded = fold.bounds().expect("the box has vertices");
        let reported = built.get_axis_aligned_bounding_box_transformed(transform);
        assert_eq!(bits(folded), bits(reported), "transform {transform:?}");
    }
}

#[test]
fn no_finite_point_has_no_bounds() {
    assert!(transformed_bounds([], Matrix4X4::IDENTITY).is_none());
    let broken = [
        Vector3Float::new_f32(f32::NAN, 0.0, 0.0),
        Vector3Float::new_f32(0.0, f32::INFINITY, 0.0),
    ];
    assert!(transformed_bounds(broken, Matrix4X4::IDENTITY).is_none());
    assert!(TransformedBoundsFold::new(Matrix4X4::IDENTITY)
        .bounds()
        .is_none());
}

#[test]
fn a_flattened_axis_keeps_the_zero_sign_only_an_inner_vertex_carries() {
    // A tetrahedron with a vertex well inside its hull, measured through transforms whose x
    // column is all zero (or vanishingly small) with a translation of -0: every vertex comes out
    // at a zero, and only the inner vertex's (-0.3 * 0 = -0) keeps the least at -0.
    let corners = [
        Vector3::new(-3.0, 1.0, 1.0),
        Vector3::new(1.0, -3.0, 1.0),
        Vector3::new(1.0, 1.0, -3.0),
        Vector3::new(0.0, 0.0, 5.0),
    ];
    let [a, b, c, d] = corners;
    let mut mesh = Mesh::new();
    for triangle in [[a, c, b], [a, b, d], [b, c, d], [c, a, d]] {
        mesh.create_face(&triangle);
    }
    mesh.vertices.push(Vector3Float::new_f32(-0.3, -0.3, -0.3));
    mesh.mark_as_changed();
    assert!(matches!(
        mesh.get_convex_hull(true),
        Some(ConvexHull::Hull(_))
    ));
    for column in [0.0, -0.0, 1e-310, 1e-301] {
        let mut flatten = Matrix4X4::IDENTITY;
        (flatten.row0.x, flatten.row1.x, flatten.row2.x) = (column, column, column);
        flatten.row3.x = -0.0;
        let folded = transformed_bounds(mesh.vertices.iter().copied(), flatten)
            .expect("the mesh has finite vertices");
        let reported = mesh.get_axis_aligned_bounding_box_transformed(flatten);
        assert_eq!(bits(folded), bits(reported), "column {column}");
        if column == 0.0 {
            assert_eq!(folded.min_xyz.x.to_bits(), (-0.0f64).to_bits());
        }
    }
    assert_fold_matches(&mesh, "tetrahedron with an inner vertex");
}
