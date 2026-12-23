// The last offer to a pass nothing else built: a pick that is one open concave run into a cusp,
// rounded onto the unpicked crease the face narrows to (`bevel::level_line::ridden_edge`).
// `level_line_build` notes the pick ([`OpenPick`]); `try_together` asks here only once the level
// line and the existing construction have both come to no part, so every pick that builds without
// the ride keeps the part it had. A cusp stops them either way round: the level line refuses it by
// size where the crease stands just off the chain's end, and its fill refuses it where the two meet
// exactly. Held to the closure and the self-intersection check every other answer of the level line
// is; a pick that takes no ride, or whose ride fails them, keeps its refusal word for word.

use std::rc::Rc;

use crate::bevel::level_line::band_gap_entry_points::BandGapBuildOptions;
use crate::bevel::level_line::ridden_edge_fill;
use crate::bevel::level_line::seam_edges::FeatureEdgeTest;
use crate::bevel::level_line::{level_line_routing, BandProfile};
use crate::bevel::part::self_intersection_check::the_answer_intersects_itself_where_the_source_did_not as crosses_itself;
use crate::bevel::part::BevelProgressPhase;
use crate::bevel::surface::surface_mesh_closure;
use crate::bevel::BevelGroupResult;
use solidmesh_mesh::{CancelToken, Mesh};

use super::level_line::{check, LevelLineRouteError};
use super::level_line_build::the_answer_of;
use super::level_line_kernel_handoff::the_budget_for;
use super::level_line_memo::THE_ROUTES_SNAP;
use super::{BevelSurfacePartBuilder, RimLoop};

/// A pick of one open chain, as the level line's build read it.
#[derive(Clone)]
pub(super) struct OpenPick {
    pub chain: Vec<i32>,
    pub is_feature_edge: FeatureEdgeTest,
    pub profile: BandProfile,
    pub fillet_segments: i32,
}

impl BevelSurfacePartBuilder {
    /// The pass nothing else built, riding an unpicked crease, or `None` where it takes no ride.
    /// None either once the size search is out of its time.
    pub(super) fn the_round_that_rides_its_crease(
        &mut self,
        contributing: &[Rc<RimLoop>],
        results: &mut [Option<BevelGroupResult>],
        trial_size: f64,
        cancellation_token: &CancelToken,
    ) -> Result<Option<Mesh>, LevelLineRouteError> {
        let Some(pick) = self.the_open_pick_of_the_pass.clone() else {
            return Ok(None);
        };
        if self.the_ladder_is_asking
            && self
                .the_search_clock
                .is_some_and(|clock| self.out_of_search_time(clock))
        {
            return Ok(None);
        }

        check(cancellation_token)?;
        let (positions, indices) = self.the_kernels_mesh();
        let slice = self
            .bar
            .slice(Self::BUILD_ENDS_IN_THE_PASS, 1.0, move |phase| {
                BevelProgressPhase::Building { phase, loops: 1 }
            });
        let filled = ridden_edge_fill::build_and_fill(
            &positions,
            &indices,
            &pick.chain,
            Some(pick.is_feature_edge),
            trial_size,
            pick.profile,
            &BandGapBuildOptions {
                chord_tolerance: 0.0,
                snap: THE_ROUTES_SNAP,
                known_room: None,
                budget: Some(the_budget_for(
                    indices.len() as i32,
                    cancellation_token,
                    slice,
                )),
                seam_epsilon: self.the_seam_epsilon(),
                sharp_turn_degrees: self.the_sharp_turn_degrees,
                fillet_segments: pick.fillet_segments,
            },
        )?;
        check(cancellation_token)?;
        let Some(filled) = filled else {
            return Ok(None);
        };

        let mut mesh = the_answer_of(&filled);
        if !surface_mesh_closure::finish(&mut mesh, &mut Vec::new()).0
            || crosses_itself(&mesh, &positions, &indices, cancellation_token)?
        {
            return Ok(None);
        }

        level_line_routing::set_last_route(Some(format!(
            "{}: rides an unpicked crease",
            level_line_routing::LEVEL_LINE_ROUTE
        )));
        let stamp = self.the_stamp();
        let key = self.the_memo_key_of(&[pick.chain], &[false], pick.profile, THE_ROUTES_SNAP);
        self.memo
            .remember_a_size_that_built(stamp, &key, trial_size);
        self.carry_the_colours_over(&mut mesh, contributing);
        self.write_the_rows_that_built(contributing, results);
        Ok(Some(mesh))
    }
}
