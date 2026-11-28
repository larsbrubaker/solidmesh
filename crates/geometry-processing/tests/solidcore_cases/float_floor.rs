//! How far storing a body's vertices in f32 can move the volume `grade.rs` reads from it: the
//! float floor every graded volume is allowed beyond its case's `tol`.
//!
//! A mesh keeps f32 positions, so each vertex coordinate sits up to half an f32 ulp (at that
//! coordinate's own magnitude) from the f64 value the code computed. The volume is
//! `sum over faces of p0 . (p1 x p2) / 6`; moving vertex `i` by `d` changes it by `g_i . d` to
//! first order, where `g_i`, the volume's gradient at `i`, is `sum (p_j x p_k) / 6` over the faces
//! around it (`j`, `k` the face's next two corners in winding order).
//!
//! Only the final f32 storage is modelled: whatever an earlier step rounded (a boolean's, a
//! bevel's or a placement's own arithmetic, a body read back from f32 and built on) is inherited
//! in the positions the mesh holds and not counted here.
//!
//! Equal values round equally. A coordinate value shared by many vertices (a prism's top and
//! bottom rings share every x and y, seams split by index share whole positions) is rounded
//! once, and a value's negative is rounded to the exact negative (mirrored copies about the
//! origin). So the rounding is accumulated per axis and per magnitude: for each axis, the
//! gradient components of every vertex whose coordinate has the same `|value|` are summed, each
//! times the sign of its value, before the sum is squared, and those roundings add coherently.
//! Distinct magnitudes round independently: their errors are spread evenly over `[-u/2, u/2]`
//! (variance `u^2 / 12`, `u` that magnitude's ulp). The volume error is then near-normal with
//! `sigma^2 = sum over axes and magnitudes of G^2 u^2 / 12`, `G` the signed sum, and grows as the
//! square root of the count of distinct values rather than with it. The floor is `3 sigma`: a
//! body's real f32 error passes it about once in 370. Summing the worst case instead (every
//! coordinate rounded its full half ulp the way that adds volume) bounds what never happens and
//! runs hundreds of times over what is measured.
//!
//! A coordinate stored exactly carries no rounding: one on the 1 µm outline grid whose f32 value
//! is that grid value exactly (a box corner at 60, an extrude cap at z = 5, any multiple of 1/8
//! mm), which is where those points were placed. Such a coordinate counts with `u = 0`.
//!
//! Measured on a 60 x 30 x 5 plate extruded around a round hole (r 4 at 24 sides, r 12 at 192
//! and at 96), against its exact grid polygon's area times height, f32 storage moved the volume
//! by 1.0e-5, 1.0e-6 and 1.5e-5 mm^3; this floor reads 3.2e-5, 3.8e-5 and 5.3e-5 there, about
//! three times the typical draw (the 1.0e-6 is a small one), where half an ulp at the largest
//! coordinate times the area stands 500 to 8000 times over. The test at the end of this file
//! re-measures them.

use std::collections::HashMap;

use solidmesh::math::Vector3;
use solidmesh::mesh::Mesh;

use solidmesh::clipper::DEFAULT_SCALING;

/// Standard deviations of the f32 rounding's volume error the floor allows.
const SIGMAS: f64 = 3.0;

/// The ulp of an f32 coordinate, or zero where it is stored exactly on the 1 µm outline grid.
fn rounding_ulp(coordinate: f32) -> f64 {
    let value = f64::from(coordinate);
    let on_grid = (value * DEFAULT_SCALING).round_ties_even() / DEFAULT_SCALING;
    if on_grid == value {
        return 0.0;
    }
    let magnitude = coordinate.abs();
    f64::from(f32::from_bits(magnitude.to_bits() + 1) - magnitude)
}

/// The float floor of `mesh`'s volume (mm^3): see the header.
pub fn float_floor(mesh: &Mesh) -> f64 {
    let at = |index: i32| Vector3::from_vector3_float(mesh.vertices[index as usize]);
    // Per axis, the signed gradient sum of each coordinate magnitude, in first-seen order so the
    // sum is deterministic.
    let mut slot: HashMap<(usize, u32), usize> = HashMap::new();
    let mut sums: Vec<(f32, f64)> = Vec::new();
    for face in mesh.faces.iter() {
        let corners = [face.v0, face.v1, face.v2];
        for turn in 0..3 {
            let (i, j, k) = (
                corners[turn],
                corners[(turn + 1) % 3],
                corners[(turn + 2) % 3],
            );
            let p = mesh.vertices[i as usize];
            let g = at(j).cross(at(k)) * (1.0 / 6.0);
            for (axis, value, component) in [(0, p.x, g.x), (1, p.y, g.y), (2, p.z, g.z)] {
                let magnitude = value.abs();
                let next = sums.len();
                let index = *slot.entry((axis, magnitude.to_bits())).or_insert(next);
                if index == next {
                    sums.push((magnitude, 0.0));
                }
                let sign = if value < 0.0 { -1.0 } else { 1.0 };
                sums[index].1 += sign * component;
            }
        }
    }
    let variance: f64 = sums
        .iter()
        .map(|(magnitude, sum)| {
            let u = rounding_ulp(*magnitude);
            (sum * u) * (sum * u)
        })
        .sum::<f64>()
        / 12.0;
    SIGMAS * variance.sqrt()
}

/// A 60 x 30 x 5 plate extruded around a round hole of `radius` at `sides`: the volume f32
/// storage moved it by (against its exact grid polygon's area times height) and its float floor.
fn plate_with_hole(radius: f64, sides: usize) -> (f64, f64) {
    use solidmesh::math::Vector2;
    use solidmesh::mesh::processors::outline_to_mesh::{contours_to_polygons, extrude_contours};
    let outer = vec![
        Vector2::new(0.0, 0.0),
        Vector2::new(60.0, 0.0),
        Vector2::new(60.0, 30.0),
        Vector2::new(0.0, 30.0),
    ];
    let hole: Vec<Vector2> = (0..sides)
        .rev()
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / sides as f64;
            Vector2::new(30.0 + radius * libm::cos(a), 15.0 + radius * libm::sin(a))
        })
        .collect();
    let outline = vec![outer, hole];
    // Twice the grid polygons' area, exact in integers.
    let twice: i128 = contours_to_polygons(&outline)
        .iter()
        .map(|p| {
            (0..p.len())
                .map(|i| {
                    let (a, b) = (p[i], p[(i + 1) % p.len()]);
                    i128::from(a.x) * i128::from(b.y) - i128::from(b.x) * i128::from(a.y)
                })
                .sum::<i128>()
        })
        .sum();
    // `as` is exact here: the doubled area is far inside f64's exact integers.
    let area = twice as f64 / 2.0 / (DEFAULT_SCALING * DEFAULT_SCALING);
    let mesh = extrude_contours(&outline, 5.0).expect("extruded the plate");
    let moved = (crate::mesh_measurements::signed_volume(&mesh) - area * 5.0).abs();
    (moved, float_floor(&mesh))
}

/// The floor covers what f32 storage really moves a plate's volume by, without standing far
/// over it.
#[test]
fn the_float_floor_covers_what_f32_storage_moves_a_plate_by() {
    for (radius, sides) in [(4.0, 24), (12.0, 192), (12.0, 96)] {
        let (moved, floor) = plate_with_hole(radius, sides);
        println!("r {radius} at {sides} sides: f32 moved {moved:.3e}, floor {floor:.3e}");
        assert!(
            moved <= floor,
            "f32 moved {moved:.3e} past the floor {floor:.3e}"
        );
    }
}
