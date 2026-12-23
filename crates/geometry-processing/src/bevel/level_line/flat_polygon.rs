//! The best triangulation of a polygon in a plane: of every way to cut it into triangles that all
//! turn the polygon's own way, the one whose triangles cost the least by the caller's measure
//! ([`least_triangulation`]). No vertex is added, and none can fold. The corner patches that lie on a
//! plane, or on a round unrolled into one, are laid by it (`corner_strip_patch`,
//! `flip_corner_seam`).

// `!(x > y)` refuses a NaN as well.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use solidmesh_math::{ieee_math, Vector3};

/// The most vertices a polygon is triangulated over; the work grows with their cube. A corner's has
/// a few dozen.
const MOST_VERTICES: usize = 200;

/// The height of a triangle over its longest edge; 0 where it has no area.
pub(super) fn height_of([a, b, c]: [Vector3; 3]) -> f64 {
    let longest = [b - a, c - b, a - c]
        .iter()
        .map(|e| e.length())
        .fold(0.0, ieee_math::max_f64);
    (b - a).cross(c - a).length() / longest
}

/// The triangles of the counterclockwise polygon `flat` whose costs sum to the least, as positions
/// in it, each turning the polygon's way and of at least half `flattest` in area. `None` where there
/// is no such triangulation, the polygon crosses itself or it has too few vertices or too many.
pub(super) fn least_triangulation(
    flat: &[(f64, f64)],
    flattest: f64,
    cost: impl Fn(usize, usize, usize) -> f64,
) -> Option<Vec<[usize; 3]>> {
    let n = flat.len();
    if !(3..=MOST_VERTICES).contains(&n) {
        return None;
    }

    let turn = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
        ((b.0 - a.0) * (c.1 - a.1)) - ((b.1 - a.1) * (c.0 - a.0))
    };
    for i in 0..n {
        for j in i + 2..n {
            let (a, b, c, d) = (flat[i], flat[i + 1], flat[j], flat[(j + 1) % n]);
            if (j + 1) % n != i
                && turn(a, b, c) * turn(a, b, d) < 0.0
                && turn(c, d, a) * turn(c, d, b) < 0.0
            {
                return None;
            }
        }
    }

    // The least cost over the vertices i..=j, closed by the chord i-j, and the vertex the chord's
    // triangle stands on.
    let mut least: Vec<Option<(f64, usize)>> = vec![None; n * n];
    for i in 0..n - 1 {
        least[(i * n) + i + 1] = Some((0.0, i));
    }

    for span in 2..n {
        for i in 0..n - span {
            let j = i + span;
            for k in i + 1..j {
                let (Some(left), Some(right)) = (least[(i * n) + k], least[(k * n) + j]) else {
                    continue;
                };
                if !(turn(flat[i], flat[k], flat[j]) > flattest) {
                    continue;
                }

                let all = left.0 + right.0 + cost(i, k, j);
                if least[(i * n) + j].is_none_or(|(best, _)| all < best) {
                    least[(i * n) + j] = Some((all, k));
                }
            }
        }
    }

    let mut triangles = Vec::with_capacity(n - 2);
    let mut open = vec![(0, n - 1)];
    while let Some((i, j)) = open.pop() {
        if j - i < 2 {
            continue;
        }

        let k = least[(i * n) + j]?.1;
        triangles.push([i, k, j]);
        open.push((k, j));
        open.push((i, k));
    }

    Some(triangles)
}
