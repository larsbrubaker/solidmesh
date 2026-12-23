// Which closed rims of a pick are owed flat seams at their cove-to-round corners, and the pick built
// with them (`cove_round_retry` says what a seam is owed for and builds one rim). `level_line_build`
// asks both.
//
// Each rim is judged by itself (`the_rims_to_seam`): one that is refused hides nothing about another,
// and is no reason to leave the other folded.
//
// The rims are then seamed one after another, each on the part the last one left (`the_rims_seamed`),
// as a pick that cannot be built at once is built a chain at a time (`band_gap_in_turn`). Cut all in
// one band they would share fields: two treads of a stair both reach the riser between them, so the
// fronts of the lower tread's two runs are read together on each face at its corner, and the corner is
// left with a hole no seam fits. A rim that takes no seam is left out of the turn and does not cost
// another its own; it is blended last, with every other chain of the pick, on the part the seamed rims
// left. Like the offer for one rim, the attempt never fails in a new way: where the pick does not come
// out whole there is no answer, and the pick's own stands.

use std::collections::HashSet;
use std::rc::Rc;

use crate::bevel::level_line::band_gap_in_turn::{
    chain_after_a_build, feature_edges_after_a_build, BudgetFor,
};
use crate::bevel::level_line::triangle_edges;
use crate::bevel::level_line::{BandGapResult, GapFillResult};
use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

use super::cove_round_retry::{
    cut_and_filled, cut_until_it_fills, every_flip_of, folded_at_its_flips, seamed_at_its_flips,
    sound_part, the_flips_to_cut, TheBuild, TheOneChainRefusal, ThePick,
};
use super::level_line::LevelLineRouteError;
use super::level_line_kernel_handoff::the_kept_triangles;

/// A closed rim of the pick that is owed seams.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RimToSeam {
    /// Its chain in the pick.
    pub chain: usize,
    /// Every flip it has.
    pub flips: Vec<i32>,
}

/// The closed rims whose blend folds or is refused at one of their flips. `one_chain` is the pick-wide
/// band and its fill, where that is how the pick was built: a fill that filled shows every rim, and one
/// that refused only the rim it stopped at, which holds one of `refused_at`. Every other rim is built
/// alone and read the same way.
pub fn the_rims_to_seam(
    one_chain: Option<(&BandGapResult, &GapFillResult)>,
    refused_at: &[i32],
    pick: &ThePick,
    build: &TheBuild,
    budget_for: BudgetFor<'_>,
) -> Result<Vec<RimToSeam>, LevelLineRouteError> {
    let folded = match one_chain {
        Some((gap, filled)) if filled.filled() => {
            Some(folded_at_its_flips(gap, filled, pick, build.size))
        }
        _ => None,
    };
    let mut rims = Vec::new();
    for chain in (0..pick.chains.len()).filter(|&k| pick.closed[k]) {
        let alone = ThePick {
            chains: &pick.chains[chain..=chain],
            closed: &pick.closed[chain..=chain],
            is_feature_edge: pick.is_feature_edge.clone(),
            ..*pick
        };
        let flips = every_flip_of(&alone, alone.chains, alone.closed);
        if flips.is_empty() {
            continue;
        }

        let owed = match &folded {
            Some(folded) => flips.iter().any(|flip| folded.contains(flip)),
            None if flips.iter().any(|flip| refused_at.contains(flip)) => true,
            // The one rim of its pick, refused somewhere else: alone is how it was built.
            None if one_chain.is_some() && pick.chains.len() == 1 => false,
            None => {
                let budget = budget_for(pick.indices.len() as i32);
                match cut_and_filled(&alone, &[], build, &budget)? {
                    Some((gap, filled)) if filled.filled() => {
                        !folded_at_its_flips(&gap, &filled, &alone, build.size).is_empty()
                    }
                    Some((gap, filled)) => {
                        let refused = TheOneChainRefusal {
                            gap: &gap,
                            filled: &filled,
                        };
                        !the_flips_to_cut(&refused, &alone).is_empty()
                    }
                    None => false,
                }
            }
        };
        if owed {
            rims.push(RimToSeam { chain, flips });
        }
    }
    Ok(rims)
}

/// The part as the rims built so far left it. A build only appends vertices, so the pick's own keep
/// their numbers.
struct Part {
    positions: Vec<Vector3>,
    triangles: Vec<(i32, i32, i32)>,
}

impl Part {
    /// What `filled` left; `None` where it carries no mesh, which a fill that filled does.
    fn left_by(filled: &GapFillResult) -> Option<Self> {
        let mesh = filled.mesh.as_ref()?.borrow();
        Some(Part {
            positions: mesh.vertices.clone(),
            triangles: the_kept_triangles(&mesh),
        })
    }

    /// Hands `build` the `chains` of `pick` as they run on this part.
    fn with<T>(&self, pick: &ThePick, chains: &[usize], build: impl FnOnce(&ThePick) -> T) -> T {
        let input_edges: HashSet<(i32, i32)> = (pick.indices.iter())
            .flat_map(|&t| triangle_edges::corners(t))
            .map(|(a, b)| triangle_edges::key(a, b))
            .collect();
        let carried: Vec<Vec<i32>> = chains
            .iter()
            .map(|&k| {
                chain_after_a_build(
                    &pick.chains[k],
                    pick.closed[k],
                    &self.positions,
                    &self.triangles,
                )
            })
            .collect();
        let closed: Vec<bool> = chains.iter().map(|&k| pick.closed[k]).collect();
        build(&ThePick {
            positions: &self.positions,
            indices: &self.triangles,
            chains: &carried,
            closed: &closed,
            is_feature_edge: feature_edges_after_a_build(
                self.positions.clone(),
                self.triangles.clone(),
                pick.positions.len() as i32,
                input_edges,
                pick.is_feature_edge.clone(),
            ),
        })
    }
}

/// The pick built with a seam at every flip of each of `rims` that takes them all, and the rest of it
/// blended: the part where it closes and does not cross itself. `None` where no rim took its seams or
/// the rest does not build on what they left, whatever went wrong but a cancel.
pub fn the_rims_seamed(
    pick: &ThePick,
    rims: &[RimToSeam],
    build: &TheBuild,
    budget_for: BudgetFor<'_>,
) -> Result<Option<Mesh>, LevelLineRouteError> {
    let mut part = Part {
        positions: pick.positions.to_vec(),
        triangles: pick.indices.to_vec(),
    };
    let mut blended: Vec<usize> = (0..pick.chains.len())
        .filter(|&k| rims.iter().all(|rim| rim.chain != k))
        .collect();
    let mut seamed = 0;
    for rim in rims {
        let budget = budget_for(part.triangles.len() as i32);
        let filled = part.with(pick, &[rim.chain], |alone| {
            seamed_at_its_flips(alone, &rim.flips, build, &budget)
        })?;
        match filled.as_ref().and_then(Part::left_by) {
            Some(left) => {
                part = left;
                seamed += 1;
            }
            None => blended.push(rim.chain),
        }
    }
    if seamed == 0 {
        return Ok(None);
    }

    if !blended.is_empty() {
        blended.sort_unstable();
        let filled = part.with(pick, &blended, |rest| {
            blended_or_cut(rest, build, budget_for)
        })?;
        match filled.as_ref().and_then(Part::left_by) {
            Some(left) => part = left,
            None => return Ok(None),
        }
    }
    sound_part(
        &part.positions,
        &part.triangles,
        pick,
        build.cancellation_token,
    )
}

/// The pick as it is built without seams: each chain one blend, and where a rim is refused at a flip,
/// cut there.
fn blended_or_cut(
    pick: &ThePick,
    build: &TheBuild,
    budget_for: BudgetFor<'_>,
) -> Result<Option<GapFillResult>, LevelLineRouteError> {
    let budget = || -> Rc<_> { budget_for(pick.indices.len() as i32) };
    let Some((gap, filled)) = cut_and_filled(pick, &[], build, &budget())? else {
        return Ok(None);
    };
    if filled.filled() {
        return Ok(Some(filled));
    }

    let refused = TheOneChainRefusal {
        gap: &gap,
        filled: &filled,
    };
    cut_until_it_fills(pick, the_flips_to_cut(&refused, pick), build, &budget())
}
