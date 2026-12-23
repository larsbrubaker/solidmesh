//! The band of a cove that rides an unpicked crease (`ridden_edge.rs`): the pick's one chain cut on
//! the ridden setbacks, its band ending on the crease.
//!
//! [`build`] is the way in, the build the caller tries after the plain one refused the pick by
//! size. The cut itself is `band_gap_build_within.rs`'s, handed the setbacks and the ridden
//! creases; it asks this file for the two readings a ridden crease changes:
//!
//! - **The sides** ([`hold_the_flood`]). The wall and the face past the ridden crease can be one
//!   smooth surface round the chain's end (the plate's side running tangent into the hub), so the
//!   side flood reaches that face from the wall. It is not the round's: the round touches it
//!   along the crease and nowhere else. The flood is taken back off it.
//! - **The room** ([`is_clear`]). A ridden setback is not in proportion to the size, so there is no
//!   largest size to read, only whether THIS size reaches any crease of its sides but the ones it
//!   rides. The allowances the plain room makes past the end of a crease (a neighbour the round
//!   may grow over, a run-out exemption at the chain's end) are not made at a ridden end: a crease
//!   within reach there refuses. What stands past the ridden crease needs no reading of its own:
//!   it can only meet the round on the crease, where it would give the crease a vertex other
//!   creases run into, and the ride ends at such a vertex.

use std::cell::RefCell;
use std::collections::{HashSet, VecDeque};
use std::rc::Rc;

use solidmesh_math::Vector3;

use super::band_gap::{chord_tolerance_of, BandGapBuildError, BuildWithinArgs};
use super::band_gap_build_fault::{defect, BuildFault};
use super::band_gap_build_within::build_from_the_setbacks;
use super::band_gap_entry_points::BandGapBuildOptions;
use super::band_gap_setback_fields::PassSetbacks;
use super::foreign_edge_room::meets_the_chain_at_an_end;
use super::level_line_routing;
use super::ridden_edge::{RiddenEdgeInput, RiddenEdges};
use super::seam_edges::FeatureEdgeTest;
use super::triangle_edges::{self, StandingMap};
use super::{
    BandGapResult, BandProfile, ChainField, LevelLineMesh, LevelLineWork, SeamEdges, WorkBudget,
    WorkError,
};

/// A ridden band as the fill takes it.
pub struct RiddenBand {
    /// The cut, its one chain the field on the ridden setbacks.
    pub gap: BandGapResult,
    /// What it rides.
    pub ridden: RiddenEdges,
    /// The ridden creases as segments.
    pub creases: Vec<(Vector3, Vector3)>,
    /// The chain's field on its plain setbacks, for the fill's stations: read against setbacks
    /// that fall toward the cusp, a rail point's nearest ball is centred up the chain from it.
    pub plain: Rc<ChainField>,
}

/// The pick's one open concave chain cut to ride an unpicked crease, or `None` where it rides
/// none, or the size reaches another crease, or the cut does not leave one run on each side: the
/// caller keeps the refusal it had. The one error is the caller's cancel. Fillets only, a chamfer having no circle to lay through the
/// crease.
#[allow(clippy::too_many_arguments)]
pub fn build(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    chain: &[i32],
    is_feature_edge: Option<FeatureEdgeTest>,
    size: f64,
    profile: BandProfile,
    options: &BandGapBuildOptions,
) -> Result<Option<RiddenBand>, BandGapBuildError> {
    if profile != BandProfile::Fillet || chain.len() < 2 {
        return Ok(None);
    }

    let budget = match &options.budget {
        Some(budget) => Rc::clone(budget),
        None => Rc::new(
            WorkBudget::new(WorkBudget::default_limit(indices.len() as i32))
                .expect("the default limit is a positive count of work"),
        ),
    };
    if budget.cancellation_token.is_cancelled() {
        return Err(BandGapBuildError::Cancelled);
    }

    let _scope = LevelLineWork::begin(Some(budget));
    match cut(
        positions,
        indices,
        chain,
        is_feature_edge,
        size,
        profile,
        options,
    ) {
        Ok(band) => Ok(band),
        Err(BuildFault::Work(WorkError::Cancelled)) => Err(BandGapBuildError::Cancelled),
        Err(BuildFault::Error(BandGapBuildError::Cancelled)) => Err(BandGapBuildError::Cancelled),
        // The ride is an offer after a refusal: a part it cannot read, the work running out or a
        // fault of its own leaves the pick that refusal, never a build that fails.
        Err(
            BuildFault::Work(WorkError::BudgetExceeded(_))
            | BuildFault::ChainEdge(_)
            | BuildFault::Error(_),
        ) => Ok(None),
    }
}

#[allow(clippy::too_many_arguments)]
fn cut(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    chain: &[i32],
    is_feature_edge: Option<FeatureEdgeTest>,
    size: f64,
    profile: BandProfile,
    options: &BandGapBuildOptions,
) -> Result<Option<RiddenBand>, BuildFault> {
    if level_line_routing::the_ride_fails() {
        return Err(defect("the ride was made to fail"));
    }

    let chains = [chain.to_vec()];
    let closed = [false];
    let is_feature_edge = SeamEdges::not_the_chains_seam(
        Some(positions),
        Some(&chains),
        Some(&closed),
        is_feature_edge,
        options.seam_epsilon,
    )
    .unwrap_or_else(|| Rc::new(|_: i32, _: i32| false));
    let mut plain = PassSetbacks::of(
        positions,
        indices,
        &chains,
        &closed,
        options.sharp_turn_degrees,
        profile,
        &*is_feature_edge,
    )?;
    let Some(ridden) = RiddenEdges::of(RiddenEdgeInput {
        positions,
        indices,
        chain,
        is_feature_edge: &*is_feature_edge,
        plain_units: &plain.unit_setbacks[0],
        size,
        sharp_turn_degrees: options.sharp_turn_degrees,
        tolerance: chord_tolerance_of(size, options.chord_tolerance),
    }) else {
        return Ok(None);
    };

    // A ridden end runs out to nothing at its vertex, so the flat stop a chain ending partway along
    // a crease takes is lifted there; an end that does not ride has to have one, the only other
    // end the fill closes beside a cusp. An end on an end face is neither.
    let (rays, bounds) = (plain.end_rays[0], &mut plain.end_ray_bounds[0]);
    for (rides, ray, bound) in [
        (ridden.ends[0], rays.0, &mut bounds.0),
        (ridden.ends[1], rays.1, &mut bounds.1),
    ] {
        let stops = bound.is_some_and(|bound| bound.stopped);
        if ray || (bound.is_some() && !stops) || (!rides && !stops) {
            return Ok(None);
        }
        if rides {
            *bound = None;
        }
    }

    let setbacks = plain.with_units_of_chain_0(ridden.units.clone());
    let no_corners = HashSet::new();
    let args = BuildWithinArgs {
        size,
        profile,
        chord_tolerance: options.chord_tolerance,
        snap: options.snap,
        known_room: None,
        topology_only: false,
        seam_epsilon: options.seam_epsilon,
        sharp_turn_degrees: options.sharp_turn_degrees,
        fillet_segments: options.fillet_segments,
        step_corners: &no_corners,
        handed_in_room: None,
        ridden: Some(&ridden),
    };
    let gap = build_from_the_setbacks(
        positions,
        indices,
        &chains,
        &closed,
        Some(is_feature_edge),
        &args,
        &mut None,
        &mut None,
        &setbacks,
    )?;
    if !gap.built() || !leaves_one_run_a_side(&gap, chain, ridden.ends) {
        return Ok(None);
    }

    Ok(Some(RiddenBand {
        gap,
        creases: ridden.segments(positions),
        ridden,
        plain: Rc::new(plain.field_of(0, size)?),
    }))
}

/// Whether the cut left one open run on each side, both running out at each ridden end's vertex.
fn leaves_one_run_a_side(gap: &BandGapResult, chain: &[i32], ends: [bool; 2]) -> bool {
    if gap.loops.len() != 2 || gap.loops.iter().any(|run| run.is_closed) {
        return false;
    }

    let run_on = |side: i32| gap.loops.iter().find(|run| run.side == side);
    let (Some(left), Some(right)) = (run_on(1), run_on(2)) else {
        return false;
    };
    let ends_of = |run: &super::GapLoop| [run.vertices[0], run.vertices[run.vertices.len() - 1]];
    let (left, right) = (ends_of(left), ends_of(right));
    (!ends[0] || (left[0] == chain[0] && right[1] == chain[0]))
        && (!ends[1] || (left[1] == chain[chain.len() - 1] && right[0] == chain[chain.len() - 1]))
}

/// Takes the side flood off the faces past the ridden creases: from the triangle across each crease
/// edge, over everything smooth that stands nowhere above the face the round would have landed on,
/// read against the crease edge nearest. A triangle that does stand above it, at a corner, is the
/// wall carrying on round the chain's end, where the ridden setback has fallen to nothing.
pub fn hold_the_flood(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    ridden: &RiddenEdges,
    is_feature_edge: &dyn Fn(i32, i32) -> bool,
    tags: &mut [i32],
) -> Result<(), WorkError> {
    let standing = triangle_edges::standing_map(indices);
    // How far a corner may stand off the face and still be on it, by the float the part is
    // stored in.
    let flat = 1e-6 * super::band_side_tagging::model_scale_of(positions);
    for crease in &ridden.creases {
        let edges: Vec<(Vector3, Vector3, Vector3)> = crease
            .vertices
            .windows(2)
            .zip(&crease.near)
            .map(|(edge, &near)| {
                (
                    positions[edge[0] as usize],
                    positions[edge[1] as usize],
                    triangle_edges::normal_an_edge_reads(positions, indices, &standing, near),
                )
            })
            .collect();
        let stands_above = |vertex: i32| {
            let p = positions[vertex as usize];
            let mut nearest = (f64::INFINITY, 0.0);
            for &(a, b, normal) in &edges {
                let on = ChainField::closest_on_segment(p, a, b);
                let distance = (p - on).length_squared();
                if distance < nearest.0 {
                    nearest = (distance, normal.dot(p - on));
                }
            }
            nearest.1 > flat
        };
        flood_back(
            indices,
            &standing,
            &crease.far,
            is_feature_edge,
            &stands_above,
            edges.len() as i64,
            tags,
        )?;
    }

    Ok(())
}

/// Untags `from` and everything smooth from it that `stands_above` names no corner of, a reading
/// costing `charge`.
fn flood_back(
    indices: &[(i32, i32, i32)],
    standing: &StandingMap,
    from: &[i32],
    is_feature_edge: &dyn Fn(i32, i32) -> bool,
    stands_above: &dyn Fn(i32) -> bool,
    charge: i64,
    tags: &mut [i32],
) -> Result<(), WorkError> {
    let mut seen: HashSet<i32> = from.iter().copied().collect();
    let mut pending: VecDeque<i32> = from.iter().copied().collect();
    while let Some(t) = pending.pop_front() {
        LevelLineWork::charge(charge)?;
        let corners = indices[t as usize];
        if [corners.0, corners.1, corners.2]
            .into_iter()
            .any(stands_above)
        {
            continue;
        }

        tags[t as usize] = 0;
        for (a, b) in triangle_edges::corners(corners) {
            if is_feature_edge(a, b) {
                continue;
            }
            for &next in standing
                .get(&triangle_edges::key(a, b))
                .map_or(&[][..], |on| on.as_slice())
            {
                if tags[next as usize] != 0 && seen.insert(next) {
                    pending.push_back(next);
                }
            }
        }
    }

    Ok(())
}

/// Whether the band on `field` reaches no crease bounding its sides but the ones it rides. Read on
/// the input mesh, tagged into its sides, before anything is cut.
///
/// A ridden crease is read too, from where its ride stops: there the face is as wide as the plain
/// setback, and it has to stay so. It may come back under by the chord `tolerance`, where the rail
/// follows the crease again on the same setback and leaves the round's radius by less than that.
#[allow(clippy::too_many_arguments)]
pub fn is_clear(
    mesh: &Rc<RefCell<LevelLineMesh>>,
    chain_edges: &[(i32, i32)],
    field: &ChainField,
    ridden: &RiddenEdges,
    is_feature_edge: &dyn Fn(i32, i32) -> bool,
    tolerance: f64,
    snap: f64,
) -> Result<bool, WorkError> {
    let mesh = mesh.borrow();
    let mut own: HashSet<(i32, i32)> = chain_edges
        .iter()
        .map(|&(from, to)| triangle_edges::key(from, to))
        .collect();
    for crease in &ridden.creases {
        for edge in crease.vertices.windows(2) {
            own.insert(triangle_edges::key(edge[0], edge[1]));
        }
    }

    for points in ridden.past_the_rides(|vertex| mesh.position(vertex)) {
        for ends in points.windows(2) {
            if field.min_along_segment(ends[0], ends[1])?.value < -tolerance {
                return Ok(false);
            }
        }
    }

    for edge in mesh.edges() {
        // A side also ends where the flood was held back, on no crease at all.
        if own.contains(&edge) || !is_feature_edge(edge.0, edge.1) {
            continue;
        }

        let standing = mesh.triangles_on(edge.0, edge.1);
        let tags = || standing.iter().map(|&t| mesh.triangles[t as usize].tag);
        if !tags().any(|tag| tag != 0) || !tags().any(|tag| tag == 0) {
            continue;
        }

        // The crease carrying on past an end the round stops flat at bounds nothing, as ever.
        if meets_the_chain_at_an_end(
            &mesh,
            chain_edges,
            edge,
            None,
            !ridden.ends[0],
            !ridden.ends[1],
        ) {
            continue;
        }

        let least = field.min_along_segment(mesh.position(edge.0), mesh.position(edge.1))?;
        // On the line is within two snaps, the width a kept strip needs to stand at all.
        if least.value.is_nan() || least.value <= 2.0 * snap {
            return Ok(false);
        }
    }

    Ok(true)
}
