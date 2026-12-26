//! A ledge running round the inside of a wall's corner, built corner by corner with shared vertices: a
//! block standing round two sides of a notch, the notch's corner rounded, and at the foot of its wall a
//! ledge that narrows to a cusp at each end of the notch. Where the ledge is narrower than the planes
//! square to the wall take to meet, each of them leaves the ledge through the far side's edge, past the
//! other's. Its corners come from `libm`, as `hub_on_a_slab.rs`'s do.

use solidmesh_math::Vector3;

use crate::hub_on_a_slab::{clip_ears, BuiltHub};

/// How far each side of the notch runs from its corner to its cusp.
const LEG: f64 = 40.0;
/// The corners along a side of the notch stand this far apart.
const STEP: f64 = 2.5;
/// The segments of the notch's rounded corner.
const TURNS: usize = 8;

/// The part: the ledge's top at 22, the block's at 52. `widest` is how wide the ledge is along each wall
/// where its far edge turns, `corner` the radius of the wall's own corner, and `bend` that of the far
/// edge's, which is sharp at 0. The root on the ledge is `root`, and the ledge's far edge is `edge`.
pub(crate) fn ledge_in_a_corner(widest: f64, corner: f64, bend: f64) -> BuiltHub {
    // Each run from the cusp at (0, -LEG) to the one at (LEG, 0), which is the first turned over.
    let turned_over = |half: &[(f64, f64)]| -> Vec<(f64, f64)> {
        half.iter().rev().map(|&(x, y)| (-y, -x)).collect()
    };
    let along = |to: f64| {
        (0..)
            .map(|k| STEP * f64::from(k))
            .take_while(move |&s| s < to)
    };
    let leg: Vec<(f64, f64)> = along(LEG - corner - 0.5).map(|s| (0.0, s - LEG)).collect();
    let mut root = leg.clone();
    root.extend((0..=TURNS).map(|k| {
        let turn = std::f64::consts::FRAC_PI_2 * k as f64 / TURNS as f64;
        let (sine, cosine) = libm::sincos(turn);
        (corner - (corner * cosine), (corner * sine) - corner)
    }));
    root.extend(turned_over(&leg));
    let reach = LEG - widest - bend;
    let near: Vec<(f64, f64)> = along(reach - 0.5)
        .map(|s| (widest * (s / reach) * (s / reach), s - LEG))
        .collect();
    let mut edge = near.clone();
    if bend > 0.0 {
        edge.extend((0..=TURNS).map(|k| {
            let turn = std::f64::consts::FRAC_PI_2 * k as f64 / TURNS as f64;
            let (sine, cosine) = libm::sincos(turn);
            let off = widest + bend;
            (off - (bend * cosine), (bend * sine) - off)
        }));
    } else {
        edge.push((widest, -widest));
    }
    edge.extend(turned_over(&near));

    // The block's outline: the root, on along each wall past its cusp, and round the back.
    let mut block = root.clone();
    block.extend([
        (LEG + 10.0, 0.0),
        (LEG + 10.0, 20.0),
        (-20.0, 20.0),
        (-20.0, -LEG - 10.0),
        (0.0, -LEG - 10.0),
    ]);
    let at = |outline: &[(f64, f64)], z: f64| -> Vec<Vector3> {
        outline
            .iter()
            .map(|&(x, y)| Vector3::new(x, y, z))
            .collect()
    };
    let (n, last) = (block.len(), root.len() - 1);
    // Vertices: the block at the ledge's top, at its own top and on the ground, then what the ledge's
    // far edge has between the cusps, at its top and on the ground.
    let mut positions = at(&block, 22.0);
    positions.extend(at(&block, 52.0));
    positions.extend(at(&block, 0.0));
    let between = &edge[1..edge.len() - 1];
    let (high, low) = (positions.len(), positions.len() + between.len());
    positions.extend(at(between, 22.0));
    positions.extend(at(between, 0.0));

    let run = |from: usize, first: usize, end: usize| -> Vec<usize> {
        std::iter::once(from)
            .chain(first..first + between.len())
            .chain(std::iter::once(end))
            .collect()
    };
    let (above, below) = (run(0, high, last), run(2 * n, low, (2 * n) + last));
    let mut indices = Vec::new();
    let mut quad = |a: usize, b: usize, c: usize, d: usize| {
        indices.push((a as i32, b as i32, c as i32));
        indices.push((a as i32, c as i32, d as i32));
    };
    for i in 0..n {
        let j = (i + 1) % n;
        quad(i, j, n + j, n + i);
        if i >= last {
            quad((2 * n) + i, (2 * n) + j, j, i);
        }
    }
    for k in 1..above.len() {
        quad(below[k - 1], below[k], above[k], above[k - 1]);
    }
    let cap: Vec<usize> = (n..2 * n).collect();
    indices.extend(clip_ears(&positions, &cap));
    let top: Vec<usize> = above.iter().copied().chain((1..last).rev()).collect();
    indices.extend(clip_ears(&positions, &top));
    let ground: Vec<usize> = below
        .iter()
        .copied()
        .chain((2 * n) + last + 1..3 * n)
        .collect();
    indices.extend(
        clip_ears(&positions, &ground)
            .into_iter()
            .map(|(a, b, c)| (a, c, b)),
    );

    // The ground has no vertex under the root itself: what it would have been is dropped.
    let unused = (2 * n) + 1..(2 * n) + last;
    let moved = |v: i32| match v as usize >= unused.end {
        true => v - unused.len() as i32,
        false => v,
    };
    positions.drain(unused.clone());
    let of = |run: &[usize]| run.iter().map(|&v| moved(v as i32)).collect();
    BuiltHub {
        root: (0..=last as i32).collect(),
        edge: of(&above),
        post: Vec::new(),
        indices: indices
            .iter()
            .map(|&(a, b, c)| (moved(a), moved(b), moved(c)))
            .collect(),
        positions,
    }
}
