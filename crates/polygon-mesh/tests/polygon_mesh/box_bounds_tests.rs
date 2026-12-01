//! The bounds `cube_bounds` and `RoundedCornerBox::bounds` report without building a mesh, held
//! bit for bit to the bounds of the mesh the builder returns, over a grid of sizes, segment counts
//! and radii; and the builders' meshes held to hashes recorded before they shared their vertex
//! placement with the bounds functions.

use solidmesh_math::{AxisAlignedBoundingBox, Vector3};
use solidmesh_mesh::solids::platonic_solids::{create_cube, cube_bounds, cube_bounds_vector};
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::Mesh;

/// FNV-1a over every vertex's f32 bits and every face's vertex indices, in order.
fn mesh_hash(mesh: &Mesh) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut eat = |bytes: &[u8]| {
        for &byte in bytes {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for vertex in &mesh.vertices {
        for value in [vertex.x, vertex.y, vertex.z] {
            eat(&value.to_bits().to_le_bytes());
        }
    }
    for face in mesh.faces.iter() {
        for index in [face.v0, face.v1, face.v2] {
            eat(&index.to_le_bytes());
        }
    }
    hash
}

#[test]
fn builders_meshes_are_unchanged() {
    let boxes = [
        (create_cube(20.0, 20.1, 123.456), 0x8990a1da6e239575),
        (create_cube(0.0, 1.0, 2.0), 0x5a3c0555b1e02945),
        (
            RoundedCornerBox::create(1, Vector3::new(10.0, 20.0, 30.0), 2.0),
            0x3005ace8cde65d95,
        ),
        (
            RoundedCornerBox::create(9, Vector3::new(20.0, 20.0, 20.0), 2.0),
            0xec2b36992b0e2c21,
        ),
        (
            RoundedCornerBox::create(30, Vector3::new(20.0, 20.1, 123.456), 7.5),
            0x5dae434511edecb5,
        ),
        (
            RoundedCornerBox::create(3, Vector3::new(4.0, 10.0, 10.0), 9.0),
            0xcc2dd7c93d5d1975,
        ),
        (
            RoundedCornerBox::create(4, Vector3::new(10.0, 10.0, 10.0), 0.0),
            0x0aa2a4bc03053c05,
        ),
    ];
    for (index, (mesh, expected)) in boxes.iter().enumerate() {
        assert_eq!(mesh_hash(mesh), *expected, "box {index}");
    }
}

/// The six numbers of a box as bits, so -0 and +0 differ.
fn bits(bounds: AxisAlignedBoundingBox) -> [u64; 6] {
    let (low, high) = (bounds.min_xyz, bounds.max_xyz);
    [low.x, low.y, low.z, high.x, high.y, high.z].map(f64::to_bits)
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
fn rounded_box_bounds_are_the_built_meshes_bounds() {
    let mut answered = 0;
    let mut unanswered = Vec::new();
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
        for segments in [1, 2, 3, 9, 30, 90] {
            for radius in radii {
                let built = RoundedCornerBox::create(segments, size, radius);
                let negative_zero_side = [size.x, size.y, size.z]
                    .iter()
                    .any(|side| side.to_bits() == (-0.0f64).to_bits());
                if negative_zero_side && segments > 1 {
                    assert!(
                        RoundedCornerBox::bounds(segments, size, radius).is_none(),
                        "segments {segments}, size {size:?}, radius {radius}: a -0 side is refused"
                    );
                }
                match RoundedCornerBox::bounds(segments, size, radius) {
                    Some(bounds) => {
                        answered += 1;
                        assert_eq!(
                            bits(bounds),
                            bits(built.get_axis_aligned_bounding_box()),
                            "segments {segments}, size {size:?}, radius {radius}: {bounds:?} vs {:?}",
                            built.get_axis_aligned_bounding_box()
                        );
                    }
                    None => unanswered.push((segments, size, radius)),
                }
            }
        }
    }
    println!("{answered} answered, {} unanswered:", unanswered.len());
    for (segments, size, radius) in &unanswered {
        println!("  segments {segments}, size {size:?}, radius {radius}");
    }
    // the inputs a user types every day are answered
    for (segments, size, radius) in [
        (9, Vector3::new(20.0, 20.0, 20.0), 2.0),
        (1, Vector3::new(20.0, 20.0, 20.0), 2.0),
        (30, Vector3::new(20.0, 20.1, 123.456), 2.0),
        (90, Vector3::new(1.0, 1.0, 1.0), 0.5),
        (3, Vector3::new(20.0, 20.0, 20.0), 0.0),
    ] {
        assert!(
            !unanswered.contains(&(segments, size, radius)),
            "segments {segments}, size {size:?}, radius {radius} has no answer"
        );
    }
}

#[test]
fn cube_bounds_are_the_built_meshes_bounds() {
    let mut sizes: Vec<[f64; 3]> = SIZES.to_vec();
    sizes.extend([[-1.0, 2.0, 3.0], [0.1, 0.2, 0.3], [1e300, 3e-300, 7.0]]);
    for [x, y, z] in sizes {
        let built = create_cube(x, y, z).get_axis_aligned_bounding_box();
        let bounds = cube_bounds(x, y, z).expect("a finite size has bounds");
        assert_eq!(bits(bounds), bits(built), "size {x} {y} {z}");
        let bounds = cube_bounds_vector(Vector3::new(x, y, z)).expect("a finite size has bounds");
        assert_eq!(bits(bounds), bits(built), "size {x} {y} {z}");
    }
}

#[test]
fn bounds_refuse_what_is_not_a_finite_box() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(cube_bounds(bad, 1.0, 1.0).is_none());
        let size = Vector3::new(1.0, bad, 1.0);
        assert!(RoundedCornerBox::bounds(9, size, 0.1).is_none());
        let size = Vector3::new(1.0, 1.0, 1.0);
        assert!(RoundedCornerBox::bounds(9, size, bad).is_none());
    }
    let size = Vector3::new(1.0, 1.0, 1.0);
    assert!(RoundedCornerBox::bounds(0, size, 0.1).is_none());
    assert!(RoundedCornerBox::bounds(9, size, -0.1).is_none());
}
