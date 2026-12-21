//! The three resolutions a case runs at, chosen where solidmesh's outline clean leaves every
//! curve point in place, and the clean distance that is the outline code's contract.
//!
//! `extrude_contours` and `revolve_contours` clean their profile first (clipper-library's
//! `get_corrected_winding`, through `clean_polygon`): a point within the clean distance of a
//! neighbour, or of the line through its neighbours, is merged away. The distance is
//! `curve_tolerance::for_size(DEFAULT_CLEAN_DISTANCE, size)` grid units, `size` the larger side
//! of the profile's bounds in mm: 1.415 µm up to a 300 mm profile, growing with it past that
//! ([`clean_distance_units`]). The clean bounds the surface change to the curve tolerance curves
//! are flattened to and keeps finely flattened text and large curves from growing without end,
//! so it is the outline code's contract, not a fault: `replay.rs` counts an outline point as lost
//! only where it lies farther than this from the outline the mesh was built on.
//!
//! A run whose clean merged curve points is still not the polygon its resolution claims, and its
//! volume falls off the `h^2` line the Richardson extrapolation in `grade.rs` reads. So a case's
//! finest run starts at [`FINEST_CIRCLE_SIDES`] to a turn and halves, its two coarser runs with
//! it (each run still halves the chord angle of the one before), while the clean could merge a
//! point of any outline curve at it, down to [`MIN_FINEST_CIRCLE_SIDES`]. A case whose curves
//! the clean leaves whole keeps 48, 96 and 192 sides; halving further than needed only coarsens
//! the extrapolation (its higher-order terms grow), so the rule stops at the first run it proves.
//!
//! - **An extruded outline's curves** are proved with the clean's own test on the
//!   points it is given: every point of a circle, and every point inside an arc, snapped to the
//!   1 µm grid as the outline code snaps it, must lie at least the clean distance from the line
//!   through its snapped neighbours (the clean merges a point closer than that). The clean's
//!   `slopes_near_collinear` measures whichever of the three points lies between the other two
//!   along their wider axis; at chords of 7.5 degrees or less that is always the middle point,
//!   the one tested here. An arc's end points meet other pieces and are left to the lost-point
//!   check.
//! - **A revolve's profile** is cleaned in its axis's frame, whose snapping this proof does not
//!   rebuild, so it is proved for any snapping by a bound: each curve's chord sagitta
//!   `r * (1 - cos(h / 2))` at least [`REVOLVE_SAGITTA_OVER_CLEAN`] clean distances. The offset the
//!   clean tests, `r * (1 - cos h)`, is `4 * cos^2(h / 4)` times the sagitta, over 3.99 times it
//!   at the finest run's chords (7.5 degrees or less); snapping moves the point and its
//!   neighbours' line by at most half a grid diagonal each, under 1.415 units together, at most
//!   one clean distance. So the offset stays at least `3.99 * 0.51 - 1 > 1` clean distance, and
//!   0.51 is the smallest round factor that proves it.
//!
//! Bevel rounds are not outlines and get 6, 12 and 24 segments per quarter turn.
//!
//! A case `grade.rs` cannot decide at its runs is refined ([`finer`]): every run's chords and
//! bevel segments doubled, the arcs' chord shares still taken from the case's first coarsest run
//! so every chord angle halves exactly, for as long as the finest run stays at or under
//! [`MAX_REFINED_CIRCLE_SIDES`] and the clean keeps every curve point at it.

use solidmesh::clipper::curve_tolerance;
use solidmesh::clipper::{DEFAULT_CLEAN_DISTANCE, DEFAULT_CLIPPER_UNITS_PER_UNIT};
use solidmesh::math::Vector2;

use crate::case_file::{Built, Case, Seg, Step};
use crate::profile::{arc_chords, arc_points, flatten_profile, sweep_of};
use crate::replay::{grid_key, Resolution};

/// The finest run's chords to a full turn where every curve allows it.
pub const FINEST_CIRCLE_SIDES: usize = 192;

/// The fewest chords to a full turn the finest run may come down to (its coarsest run then
/// chords a turn into 12).
pub const MIN_FINEST_CIRCLE_SIDES: usize = 48;

/// The most chords to a full turn a refined finest run may have.
pub const MAX_REFINED_CIRCLE_SIDES: usize = 768;

/// The smallest chord sagitta a revolve profile's curve may have at the finest run, in clean
/// distances (see the header).
pub const REVOLVE_SAGITTA_OVER_CLEAN: f64 = 0.51;

/// The bevel's segments per quarter turn at each of the three runs.
const BEVEL_SEGMENTS: [i32; 3] = [6, 12, 24];

/// The outline clean's distance, in grid units, for a profile `size` mm across (the larger side
/// of its bounds): what `get_corrected_winding` merges points within.
pub fn clean_distance_units(size: f64) -> f64 {
    curve_tolerance::for_size(DEFAULT_CLEAN_DISTANCE, size)
}

/// The case's three runs: see the header.
pub fn resolutions_for(case: &Case) -> [Resolution; 3] {
    let mut finest = FINEST_CIRCLE_SIDES;
    while finest > MIN_FINEST_CIRCLE_SIDES
        && !clean_keeps_every_curve_point(case, finest, finest / 4)
    {
        finest /= 2;
    }
    let base = finest / 4;
    let run = |level: usize| Resolution {
        circle_sides: base << level,
        bevel_segments: BEVEL_SEGMENTS[level],
        base_circle_sides: base,
    };
    [run(0), run(1), run(2)]
}

/// The triple one resolution finer than `runs`, or `None` where its finest run would pass
/// [`MAX_REFINED_CIRCLE_SIDES`] or chord a curve finer than the clean keeps (see the header).
pub fn finer(case: &Case, runs: [Resolution; 3]) -> Option<[Resolution; 3]> {
    let finest = runs[2].circle_sides * 2;
    let base = runs[2].base_circle_sides;
    if finest > MAX_REFINED_CIRCLE_SIDES || !clean_keeps_every_curve_point(case, finest, base) {
        return None;
    }
    Some(runs.map(|run| Resolution {
        circle_sides: run.circle_sides * 2,
        bevel_segments: run.bevel_segments * 2,
        base_circle_sides: base,
    }))
}

/// Whether the outline clean keeps every curve point of the case when the finest run chords a
/// turn into `finest`, arcs taking their share from `base` (see the header).
fn clean_keeps_every_curve_point(case: &Case, finest: usize, base: usize) -> bool {
    case.steps.iter().all(|step| match step {
        // A sampled cylinder is strictly convex and bypasses the grid.
        // The replay checks that it actually retained every station.
        Step::Built(Built::Cylinder { .. }) => true,
        Step::Built(Built::Extrude { profile, .. }) => {
            // A convex sampled extrusion can keep points the micron
            // clean would merge. Check the actual stored samples before
            // allowing the finer triple, including the short end edges.
            if let Ok(loops) = flatten_profile(profile, finest, base) {
                if let [ring] = loops.as_slice() {
                    if let Ok(m) =
                        solidmesh::mesh::processors::outline_to_mesh::extrude_sampled_contours(
                            &loops, 1.,
                        )
                    {
                        if ring.len() * 2 == m.vertices.len()
                            && ring.iter().all(|p| {
                                m.vertices
                                    .iter()
                                    .any(|v| v.x == p.x as f32 && v.y == p.y as f32)
                            })
                        {
                            return true;
                        }
                    }
                }
            }
            let clean = clean_distance_units(profile_size(profile, finest, base, false));
            profile
                .iter()
                .all(|seg| curve_passes_the_clean(seg, finest, base, clean))
        }
        Step::Built(Built::Revolve { profile, .. }) => {
            let clean = clean_distance_units(profile_size(profile, finest, base, true))
                / DEFAULT_CLIPPER_UNITS_PER_UNIT;
            profile.iter().all(|seg| {
                let Some((radius, chord_degrees)) = chord_of(seg, finest, base) else {
                    return true;
                };
                let sagitta = radius * (1.0 - libm::cos((chord_degrees / 2.0).to_radians()));
                sagitta >= REVOLVE_SAGITTA_OVER_CLEAN * clean
            })
        }
        _ => true,
    })
}

/// A curve piece's radius and chord angle (degrees) at `finest`; `None` for a straight piece.
fn chord_of(seg: &Seg, finest: usize, base: usize) -> Option<(f64, f64)> {
    match seg {
        Seg::Circle { radius, .. } => Some((*radius, 360.0 / finest as f64)),
        Seg::Arc {
            radius,
            start_deg,
            end_deg,
            ..
        } => {
            let sweep = sweep_of(*start_deg, *end_deg);
            Some((*radius, sweep / arc_chords(sweep, finest, base) as f64))
        }
        _ => None,
    }
}

/// The profile's size as its clean reads it (mm). A revolve's profile is cleaned turned into its
/// axis's frame, where its bounds differ; their diagonal is at least the larger side in any
/// frame, so the clean distance taken from it is no smaller than the real one.
fn profile_size(profile: &[Seg], finest: usize, base: usize, turned: bool) -> f64 {
    // A profile that does not flatten fails its replay, which reports it.
    let Ok(loops) = flatten_profile(profile, finest, base) else {
        return 0.0;
    };
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for point in loops.iter().flatten() {
        low = [low[0].min(point.x), low[1].min(point.y)];
        high = [high[0].max(point.x), high[1].max(point.y)];
    }
    let (width, height) = (high[0] - low[0], high[1] - low[1]);
    if turned {
        libm::hypot(width, height)
    } else {
        width.max(height)
    }
}

/// Whether the clean's merge test keeps every point of a circle, or every point inside an arc,
/// snapped to the grid, at `clean` grid units: each must be at least that far from the line
/// through its snapped neighbours. A straight piece passes.
fn curve_passes_the_clean(seg: &Seg, finest: usize, base: usize, clean: f64) -> bool {
    let (points, closed) = match seg {
        Seg::Circle { center, radius } => {
            let mut points = arc_points(*center, *radius, 0.0, 360.0, finest);
            points.pop();
            (points, true)
        }
        Seg::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => {
            let sweep = sweep_of(*start_deg, *end_deg);
            let chords = arc_chords(sweep, finest, base);
            (
                arc_points(*center, *radius, *start_deg, sweep, chords),
                false,
            )
        }
        _ => return true,
    };
    let snapped: Vec<(i64, i64)> = points.iter().map(|p| grid_key(p.x, p.y)).collect();
    let n = snapped.len();
    let inner = if closed { 0..n } else { 1..n.saturating_sub(1) };
    inner.into_iter().all(|i| {
        let (before, after) = (snapped[(i + n - 1) % n], snapped[(i + 1) % n]);
        offset_from_line(snapped[i], before, after) >= clean
    })
}

/// The distance, in grid units, from `p` to the line through `a` and `b`, as the clean measures
/// it.
fn offset_from_line(p: (i64, i64), a: (i64, i64), b: (i64, i64)) -> f64 {
    let f = |q: (i64, i64)| Vector2::new(q.0 as f64, q.1 as f64);
    let (p, a, b) = (f(p), f(a), f(b));
    let along = b - a;
    let across = along.x * (p.y - a.y) - along.y * (p.x - a.x);
    across.abs() / along.length()
}
