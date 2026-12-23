// The level-line route's offer for a rim whose blend cannot be built at a cove-to-round corner:
// where the one-chain fill refused the rim because a rail ran backward next to a vertex where its
// crease flips between a cove and a round, the rim is built again cut into runs at THOSE flips
// only (`chain_on_the_mesh::sense_flips_near`, `WorkBudget::sense_flips_to_cut`), each run ending
// flush on the other's side face there (`flip_corner_clip`). Every other flip stays blended. Like
// the crest, the attempt is an offer, never a new way to fail: a fault anywhere in it leaves the
// one-chain refusal standing, only a cancel stops the pass, and its answer is taken only where it
// closes and does not cross itself. `level_line_build` asks it.
//
// A rim can also build as one chain and come out folded at such a corner, a facet there turned back
// over its neighbour (`folded_at_its_flips`). A closed rim folded that way, or refused at a flip, is
// first built cut at EVERY flip it has, with a flat seam at each (`seamed_at_its_flips`,
// `flip_corner_seam`), and only that: where one flip gets no seam the rim gets none, so a rim never
// mixes seams with faired corners. `rims_to_seam` says which rims of a pick are owed that and builds
// them.

use std::rc::Rc;

use indexmap::IndexMap;

use crate::bevel::level_line::band_gap::BandGapBuildError;
use crate::bevel::level_line::band_gap_entry_points::{build_pick, BandGapBuildOptions};
use crate::bevel::level_line::chain_on_the_mesh::{flips_cut_more, sense_flips_near};
use crate::bevel::level_line::gap_fill::{fill_with_budget, GapFillError};
use crate::bevel::level_line::seam_edges::FeatureEdgeTest;
use crate::bevel::level_line::{
    BandGapResult, BandProfile, GapFillRefusal, GapFillResult, WorkBudget,
};
use crate::bevel::part::answer_mesh::the_mesh_of;
use crate::bevel::part::self_intersection_check::the_answer_intersects_itself_where_the_source_did_not as crosses_itself;
use crate::bevel::surface::surface_mesh_closure;
use solidmesh_math::Vector3;
use solidmesh_mesh::{CancelToken, Mesh};

use super::level_line::LevelLineRouteError;
use super::level_line_kernel_handoff::the_kept_triangles;
use super::level_line_memo::THE_ROUTES_SNAP;

/// What the one-chain build left that the offer reads: its band and its refused fill.
pub struct TheOneChainRefusal<'a> {
    /// The one-chain band.
    pub gap: &'a BandGapResult,
    /// Its fill, refused.
    pub filled: &'a GapFillResult,
}

/// The pick the offer builds again.
pub struct ThePick<'a> {
    /// The part's positions.
    pub positions: &'a [Vector3],
    /// The part's triangles.
    pub indices: &'a [(i32, i32, i32)],
    /// The picked chains.
    pub chains: &'a [Vec<i32>],
    /// Whether each chain is closed.
    pub closed: &'a [bool],
    /// The part's feature edges.
    pub is_feature_edge: FeatureEdgeTest,
}

/// How the offer builds: what the one-chain build was asked for, and the pick's room where it is known,
/// which the build is handed and then reads none.
#[derive(Clone, Copy)]
pub struct TheBuild<'a> {
    pub size: f64,
    pub profile: BandProfile,
    pub fillet_segments: i32,
    pub seam_epsilon: f64,
    pub sharp_turn_degrees: f64,
    pub known_room: Option<f64>,
    pub cancellation_token: &'a CancelToken,
}

/// The flips next to where the one-chain fill refused the rim because a rail ran backward:
/// within the band's largest setback of the refusal's vertex. Empty for any other refusal, and
/// where the band's reading fails (it cannot, once the band built: every chain edge stands on
/// two triangles).
pub fn the_flips_to_cut(refused: &TheOneChainRefusal, pick: &ThePick) -> Vec<i32> {
    let (gap, filled) = (refused.gap, refused.filled);
    if filled.filled()
        || filled.refusal != GapFillRefusal::RailIsNotMonotone
        || !gap.built()
        || filled.offending_vertex < 0
    {
        return Vec::new();
    }

    let Some(at) = filled
        .mesh
        .as_ref()
        .map(|mesh| mesh.borrow().position(filled.offending_vertex))
    else {
        return Vec::new();
    };
    let reach = gap
        .chains
        .iter()
        .map(|chain| chain.max_setback)
        .fold(0.0, f64::max);
    sense_flips_near(
        pick.positions,
        pick.indices,
        pick.chains,
        pick.closed,
        Some(&*pick.is_feature_edge),
        at,
        reach,
    )
    .unwrap_or_default()
}

/// How near a flip, in the band's largest setback, a fill triangle is part of its corner.
const CORNER_REACH: f64 = 1.5;

/// The least height of a triangle, as a fraction of the round's size, whose normal is read: a thinner
/// one's is noise.
const READ_HEIGHT: f64 = 0.01;

/// Past this turn, in degrees, two triangles of a fill that share an edge are folded over each other.
const FOLDED_DEGREES: f64 = 90.0;

/// How far the one-chain fill turns at each of the rim's flips, in degrees, in the rim's order: the
/// most two of its triangles sharing an edge turn from each other, both with their middle in the
/// corner and neither too thin to read; 0 where no pair is. Empty where the rim is not closed, has no
/// flip or did not build.
pub fn turns_at_its_flips(
    gap: &BandGapResult,
    filled: &GapFillResult,
    pick: &ThePick,
    size: f64,
) -> Vec<(i32, f64)> {
    let Some(mesh) = filled.mesh.as_ref().filter(|_| filled.filled()) else {
        return Vec::new();
    };
    if !pick.closed.iter().any(|&closed| closed) {
        return Vec::new();
    }

    let rims: Vec<Vec<i32>> = (pick.chains.iter().zip(pick.closed))
        .filter(|(_, &closed)| closed)
        .map(|(chain, _)| chain.clone())
        .collect();
    let flips = every_flip_of(pick, &rims, &vec![true; rims.len()]);
    let reach = gap
        .chains
        .iter()
        .map(|chain| chain.max_setback)
        .fold(0.0, f64::max)
        * CORNER_REACH;

    let mesh = mesh.borrow();
    flips
        .into_iter()
        .map(|flip| {
            let corner = pick.positions[flip as usize];
            let mut on: IndexMap<(i32, i32), Vec<Vector3>> = IndexMap::new();
            for &t in &filled.added_triangles {
                let face = mesh.triangles()[t as usize];
                let ends = [0, 1, 2].map(|k| face.corner(k));
                let [a, b, c] = ends.map(|v| mesh.position(v));
                let square = (b - a).cross(c - a);
                let longest = [b - a, c - b, a - c]
                    .iter()
                    .map(|e| e.length())
                    .fold(0.0, f64::max);
                if mesh.is_removed(t)
                    || ((a + b + c) / 3.0 - corner).length() > reach
                    || square.length() < READ_HEIGHT * size * longest
                {
                    continue;
                }

                for k in 0..3 {
                    let (u, w) = (ends[k], ends[(k + 1) % 3]);
                    on.entry((u.min(w), u.max(w)))
                        .or_default()
                        .push(square.get_normal());
                }
            }

            let turn = on
                .values()
                .filter(|normals| normals.len() == 2)
                .map(|normals| normals[0].dot(normals[1]).clamp(-1.0, 1.0))
                .map(|cosine| libm::acos(cosine).to_degrees())
                .fold(0.0, f64::max);
            (flip, turn)
        })
        .collect()
}

/// The flips of a closed rim the one-chain fill came out folded at ([`turns_at_its_flips`]).
pub fn folded_at_its_flips(
    gap: &BandGapResult,
    filled: &GapFillResult,
    pick: &ThePick,
    size: f64,
) -> Vec<i32> {
    turns_at_its_flips(gap, filled, pick, size)
        .into_iter()
        .filter(|&(_, turn)| turn > FOLDED_DEGREES)
        .map(|(flip, _)| flip)
        .collect()
}

/// Every flip of `chains`, chains of the pick's part.
pub fn every_flip_of(pick: &ThePick, chains: &[Vec<i32>], closed: &[bool]) -> Vec<i32> {
    sense_flips_near(
        pick.positions,
        pick.indices,
        chains,
        closed,
        Some(&*pick.is_feature_edge),
        Vector3::ZERO,
        f64::INFINITY,
    )
    .unwrap_or_default()
}

/// The run of the cut build a refusal at `at` stands on: the fill's offending chain where it names
/// one, else the run whose own (unclipped) value is least there; ties go to the lower index.
fn the_refused_run(runs: &BandGapResult, offending_chain: i32, at: Vector3) -> Option<usize> {
    if offending_chain >= 0 && (offending_chain as usize) < runs.chains.len() {
        return Some(offending_chain as usize);
    }

    let mut best: Option<(f64, usize)> = None;
    for (k, chain) in runs.chains.iter().enumerate() {
        let Ok(value) = chain.unclipped_value_at(at) else {
            continue;
        };
        // A NaN reading names no run: it never wins.
        if value.is_nan() {
            continue;
        }
        if best.is_none_or(|(least, _)| value < least) {
            best = Some((value, k));
        }
    }

    best.map(|(_, k)| k)
}

/// Of a refused run's two ends, the one nearer the refusal at `at` (the first end on a tie), where
/// it is one of the rim's flips (`candidates`, each with its position) not yet `cut`; `None` where
/// that end is no such flip, and for a closed run, whose first point is only where the pick
/// happened to start it, no end at all.
pub fn the_next_flip(
    run_points: &[Vector3],
    run_closed: bool,
    at: Vector3,
    candidates: &[(i32, Vector3)],
    cut: &[i32],
) -> Option<i32> {
    if run_closed || run_points.is_empty() {
        return None;
    }

    let (first, last) = (run_points[0], run_points[run_points.len() - 1]);
    let nearer = if (last - at).length() < (first - at).length() {
        last
    } else {
        first
    };
    candidates
        .iter()
        .find(|&&(flip, position)| position == nearer && !cut.contains(&flip))
        .map(|&(flip, _)| flip)
}

/// The pick cut at `flips` - none for the one-chain build - and filled, under `budget`: the band and its
/// fill, refused or not. `None` where the band refused or anything went wrong but a cancel.
pub fn cut_and_filled(
    pick: &ThePick,
    flips: &[i32],
    build: &TheBuild,
    budget: &Rc<WorkBudget>,
) -> Result<Option<(BandGapResult, GapFillResult)>, LevelLineRouteError> {
    *budget.sense_flips_to_cut.borrow_mut() = flips.to_vec();
    let runs = build_pick(
        pick.positions,
        pick.indices,
        pick.chains,
        pick.closed,
        Some(pick.is_feature_edge.clone()),
        build.size,
        build.profile,
        &BandGapBuildOptions {
            chord_tolerance: 0.0,
            snap: THE_ROUTES_SNAP,
            known_room: build.known_room,
            budget: Some(Rc::clone(budget)),
            seam_epsilon: build.seam_epsilon,
            sharp_turn_degrees: build.sharp_turn_degrees,
            fillet_segments: build.fillet_segments,
        },
    );
    let runs = match runs {
        Ok(runs) if runs.built() => runs,
        Ok(_) => return Ok(None),
        Err(BandGapBuildError::Cancelled) => return Err(LevelLineRouteError::Cancelled),
        Err(_) => return Ok(None),
    };
    match fill_with_budget(
        &runs,
        build.profile,
        build.fillet_segments,
        Some(Rc::clone(budget)),
    ) {
        Ok(filled) => Ok(Some((runs, filled))),
        Err(GapFillError::Cancelled) => Err(LevelLineRouteError::Cancelled),
        Err(_) => Ok(None),
    }
}

/// The pick cut at `flips` and filled; `None` where it does not, whatever went wrong but a cancel.
/// Where the cut build's fill refuses on a run whose end nearer the refusal is a flip not yet cut,
/// that flip is the next one the blend cannot be built at: it is added and the rim built again,
/// at most once per flip the rim has, and only while the new flips cut more than the last.
pub fn cut_until_it_fills(
    pick: &ThePick,
    mut flips: Vec<i32>,
    build: &TheBuild,
    budget: &Rc<WorkBudget>,
) -> Result<Option<GapFillResult>, LevelLineRouteError> {
    let all = every_flip_of(pick, pick.chains, pick.closed);
    // The flips the last build was cut at: none, before the first.
    let mut last: Vec<i32> = Vec::new();
    while !flips.is_empty() && flips.len() <= all.len() {
        // Cut at these flips, the pick as the build splits it: where they cut nothing more than the
        // last set did (a closed rim needs two cuts, so one named flip with no setback step cuts
        // nothing; a flip no crease runs into cuts nothing), the build would only repeat the last
        // one, so the offer ends here.
        if !flips_cut_more(
            pick.positions,
            pick.indices,
            pick.chains,
            pick.closed,
            build.profile,
            build.sharp_turn_degrees,
            Some(&*pick.is_feature_edge),
            &last,
            &flips,
        ) {
            return Ok(None);
        }
        let Some((runs, filled)) = cut_and_filled(pick, &flips, build, budget)? else {
            return Ok(None);
        };
        if filled.filled() {
            return Ok(Some(filled));
        }

        // The next flip the blend cannot be built at, read off the refusal's topology, not a
        // distance: the run the refusal stands on (named by the fill, or else the run whose
        // own value is least there) and the end of that run nearer the refusal, where it is a
        // flip not yet cut.
        let at = (filled.mesh.as_ref())
            .filter(|_| filled.offending_vertex >= 0)
            .map(|mesh| mesh.borrow().position(filled.offending_vertex));
        let candidates: Vec<(i32, Vector3)> = all
            .iter()
            .map(|&flip| (flip, pick.positions[flip as usize]))
            .collect();
        let next = at.and_then(|at| {
            the_refused_run(&runs, filled.offending_chain, at).and_then(|run| {
                let chain = &runs.chains[run];
                the_next_flip(chain.points(), chain.is_closed, at, &candidates, &flips)
            })
        });
        let Some(vertex) = next else {
            return Ok(None);
        };
        last = flips.clone();
        flips.push(vertex);
    }

    Ok(None)
}

/// The pick cut at `flips`, every flip its closed rims have, with a flat seam at each; `None` where a
/// flip got none or the build did not fill. No other flip is added: a corner that needs one to build is
/// a corner without a seam.
pub fn seamed_at_its_flips(
    pick: &ThePick,
    flips: &[i32],
    build: &TheBuild,
    budget: &Rc<WorkBudget>,
) -> Result<Option<GapFillResult>, LevelLineRouteError> {
    *budget.seams_at_the_flips.borrow_mut() = Some(Vec::new());
    let built = cut_and_filled(pick, flips, build, budget)?;
    let seamed = budget.seams_at_the_flips.borrow();
    let every_one = seamed
        .as_ref()
        .is_some_and(|seamed| flips.iter().all(|flip| seamed.contains(flip)));
    Ok(built
        .map(|(_, filled)| filled)
        .filter(|filled| filled.filled() && every_one))
}

/// `positions` and `triangles`, built from the part of `pick`, as a mesh; `None` where it does not close
/// or crosses itself.
pub fn sound_part(
    positions: &[Vector3],
    triangles: &[(i32, i32, i32)],
    pick: &ThePick,
    cancellation_token: &CancelToken,
) -> Result<Option<Mesh>, LevelLineRouteError> {
    let mut mesh = the_mesh_of(positions, triangles);
    let sound = surface_mesh_closure::finish(&mut mesh, &mut Vec::new()).0
        && !crosses_itself(&mesh, pick.positions, pick.indices, cancellation_token)?;
    Ok(sound.then_some(mesh))
}

/// The rim built again cut at `flips` ([`cut_until_it_fills`]): its answer where it closes and does not
/// cross itself; `None` otherwise, whatever went wrong but a cancel.
pub fn the_rim_cut_at_its_flips(
    pick: &ThePick,
    flips: Vec<i32>,
    build: &TheBuild,
    budget: Rc<WorkBudget>,
) -> Result<Option<Mesh>, LevelLineRouteError> {
    let Some(filled) = cut_until_it_fills(pick, flips, build, &budget)? else {
        return Ok(None);
    };
    let Some(mesh) = filled.mesh.as_ref() else {
        return Ok(None);
    };
    let mesh = mesh.borrow();
    sound_part(
        &mesh.vertices,
        &the_kept_triangles(&mesh),
        pick,
        build.cancellation_token,
    )
}
