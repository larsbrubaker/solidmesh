//! The vertices `cube_vertices` and `RoundedCornerBox::visit_vertices` hand over without building
//! a mesh, held bit for bit and in order to the vertices of the mesh the builder returns, over a
//! grid of sizes, segment counts and radii; and the bounds folded from them through turned, scaled
//! and moved transforms held bit for bit to the built mesh's vertices folded through the same ones.

use solidmesh_math::{AxisAlignedBoundingBox, Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::solids::platonic_solids::{create_cube, cube_vertices, cube_vertices_vector};
use solidmesh_mesh::solids::RoundedCornerBox;

/// A vertex as its three f32 bit patterns, so -0 and +0 differ.
fn vertex_bits(vertex: Vector3Float) -> [u32; 3] {
    [vertex.x, vertex.y, vertex.z].map(f32::to_bits)
}

/// The six numbers of a box as bits.
fn bounds_bits(bounds: AxisAlignedBoundingBox) -> [u64; 6] {
    let (low, high) = (bounds.min_xyz, bounds.max_xyz);
    [low.x, low.y, low.z, high.x, high.y, high.z].map(f64::to_bits)
}

/// The bounds of `vertices` carried through `transform`, the way a caller placing a turned part
/// measures it.
fn transformed_bounds(vertices: &[Vector3Float], transform: Matrix4X4) -> AxisAlignedBoundingBox {
    let mut bounds = AxisAlignedBoundingBox::empty();
    for &vertex in vertices {
        bounds.expand_to_include_point(Vector3::from_vector3_float(vertex).transform(transform));
    }
    bounds
}

/// A turn about each axis, a non-uniform scale and a move, in a few mixes, and no change at all.
fn transforms() -> Vec<Matrix4X4> {
    let turn = |x: f64, y: f64, z: f64| Matrix4X4::create_rotation(Vector3::new(x, y, z));
    vec![
        Matrix4X4::IDENTITY,
        turn(0.3, 0.0, 0.0),
        turn(0.0, 0.0, std::f64::consts::FRAC_PI_4),
        turn(0.1, 1.2, -2.3) * Matrix4X4::create_scale(1.5, 0.25, 3.0),
        Matrix4X4::create_scale(2.0, 1.0, 0.5)
            * turn(-0.7, 0.4, 2.9)
            * Matrix4X4::create_translation(12.5, -3.25, 100.0),
        turn(1e-7, 0.0, 0.0) * Matrix4X4::create_translation(-1e3, 0.001, 7.0),
    ]
}

/// Mixed sizes: equal sides, a long thin box, sides from half a micron to a kilometre, and boxes
/// flat in one direction (one with a side of -0, as a size typed as "-0" arrives).
const SIZES: [[f64; 3]; 14] = [
    [0.001, 0.001, 0.001],
    [0.0005, 1.0, 20.0],
    [1.0, 1.0, 1.0],
    [20.0, 20.0, 20.0],
    [20.0, 20.1, 123.456],
    [20.1, 0.001, 1e6],
    [123.456, 123.456, 1.0],
    [1e6, 1e6, 1e6],
    [1e6, 20.0, 0.0005],
    [1.0, 20.1, 0.001],
    [0.0, 20.0, 20.0],
    [20.0, 20.0, 0.0],
    [-0.0, 20.0, 20.0],
    [20.0, -0.0, 5.0],
];

#[test]
fn rounded_box_visits_the_built_meshes_vertices() {
    let mut boxes = 0;
    for size in SIZES {
        let size = Vector3::new(size[0], size[1], size[2]);
        let smallest = size.x.min(size.y.min(size.z));
        let radii = [
            0.0,
            smallest * 1e-9,
            smallest * 1e-12,
            2.0,
            smallest / 2.0,
            smallest * 0.75,
        ];
        for segments in [1, 2, 3, 9, 30] {
            for radius in radii {
                let built = RoundedCornerBox::create(segments, size, radius);
                let mut visited = Vec::new();
                let count = RoundedCornerBox::visit_vertices(segments, size, radius, |vertex| {
                    visited.push(vertex)
                });
                let case = format!("segments {segments}, size {size:?}, radius {radius}");
                assert_eq!(count, Some(built.vertices.len()), "{case}");
                let visited_bits: Vec<[u32; 3]> =
                    visited.iter().copied().map(vertex_bits).collect();
                let built_bits: Vec<[u32; 3]> =
                    built.vertices.iter().copied().map(vertex_bits).collect();
                assert_eq!(visited_bits, built_bits, "{case}");
                for transform in transforms() {
                    assert_eq!(
                        bounds_bits(transformed_bounds(&visited, transform)),
                        bounds_bits(transformed_bounds(&built.vertices, transform)),
                        "{case}, transform {transform:?}"
                    );
                }
                boxes += 1;
            }
        }
    }
    assert_eq!(boxes, SIZES.len() * 6 * 5);
}

#[test]
fn rounded_box_visits_a_ninety_segment_box() {
    let size = Vector3::new(20.0, 20.1, 123.456);
    let built = RoundedCornerBox::create(90, size, 2.0);
    let mut visited = Vec::new();
    let count = RoundedCornerBox::visit_vertices(90, size, 2.0, |vertex| visited.push(vertex));
    assert_eq!(count, Some(built.vertices.len()));
    let bits = |list: &[Vector3Float]| list.iter().copied().map(vertex_bits).collect::<Vec<_>>();
    assert_eq!(bits(&visited), bits(&built.vertices));
    for transform in transforms() {
        assert_eq!(
            bounds_bits(transformed_bounds(&visited, transform)),
            bounds_bits(transformed_bounds(&built.vertices, transform)),
        );
    }
}

#[test]
fn cube_vertices_are_the_built_meshes_vertices() {
    let mut sizes: Vec<[f64; 3]> = SIZES.to_vec();
    sizes.extend([[-1.0, 2.0, 3.0], [0.1, 0.2, 0.3], [1e300, 3e-300, 7.0]]);
    for [x, y, z] in sizes {
        let built = create_cube(x, y, z);
        let built_bits: Vec<[u32; 3]> = built.vertices.iter().copied().map(vertex_bits).collect();
        let vertices = cube_vertices(x, y, z).expect("a finite size has vertices");
        assert_eq!(
            vertices.map(vertex_bits).to_vec(),
            built_bits,
            "size {x} {y} {z}"
        );
        let from_vector = cube_vertices_vector(Vector3::new(x, y, z)).expect("finite");
        assert_eq!(from_vector.map(vertex_bits), vertices.map(vertex_bits));
        for transform in transforms() {
            assert_eq!(
                bounds_bits(transformed_bounds(&vertices, transform)),
                bounds_bits(transformed_bounds(&built.vertices, transform)),
                "size {x} {y} {z}, transform {transform:?}"
            );
        }
    }
}

#[test]
fn vertices_refuse_what_is_not_a_finite_box() {
    let mut visits = 0;
    let mut refused = |segments: i32, size: Vector3, radius: f64| {
        RoundedCornerBox::visit_vertices(segments, size, radius, |_| visits += 1).is_none()
    };
    let unit = Vector3::new(1.0, 1.0, 1.0);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(cube_vertices(bad, 1.0, 1.0).is_none());
        assert!(cube_vertices_vector(Vector3::new(1.0, 1.0, bad)).is_none());
        assert!(refused(9, Vector3::new(1.0, bad, 1.0), 0.1));
        assert!(refused(1, Vector3::new(1.0, bad, 1.0), 0.1));
        assert!(refused(9, unit, bad));
    }
    assert!(refused(0, unit, 0.1));
    assert!(refused(-3, unit, 0.1));
    assert!(refused(9, unit, -0.1));
    assert!(refused(9, Vector3::new(1.0, -1.0, 1.0), 0.1));
    assert_eq!(visits, 0, "a refused box visits nothing");
}

#[test]
fn vertices_stop_at_the_most_segments_the_builder_can_make() {
    let size = Vector3::new(20.0, 20.0, 20.0);
    let most = RoundedCornerBox::MAX_SEGMENTS;
    // With no rounding every grid point of the largest box is one of its eight corners, so the
    // walk over all of them stays cheap.
    let mut corners = Vec::new();
    let count = RoundedCornerBox::visit_vertices(most, size, 0.0, |vertex| corners.push(vertex));
    assert_eq!(count, Some(8), "{most} segments answer");
    assert!(corners
        .iter()
        .all(|corner| [corner.x, corner.y, corner.z].map(f32::abs) == [10.0; 3]));
    let visits = |segments: i32| {
        let mut visits = 0;
        let count = RoundedCornerBox::visit_vertices(segments, size, 2.0, |_| visits += 1);
        (count, visits)
    };
    for segments in [most + 1, 1000, i32::MAX, 0, -1, i32::MIN] {
        assert_eq!(
            visits(segments),
            (None, 0),
            "{segments} segments are refused"
        );
        assert!(RoundedCornerBox::bounds(segments, size, 2.0).is_none());
        // the builder makes an empty mesh for the same counts, rather than overflowing
        let built = RoundedCornerBox::create(segments, size, 2.0);
        assert!(
            built.vertices.is_empty() && built.faces.is_empty(),
            "{segments}"
        );
    }
}
