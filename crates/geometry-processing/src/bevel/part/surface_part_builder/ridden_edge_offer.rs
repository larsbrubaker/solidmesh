// The two offers of the ride: a pick that is one open concave run into a cusp, rounded onto the
// unpicked crease the face narrows to (`bevel::level_line::ridden_edge`), which stays sharp and where it
// is. `level_line_build` notes the pick ([`OpenPick`]).
//
// - FIRST, by `level_line_build` before any build of its own, where the pick runs from cusp to cusp
//   beside a face narrower than the round, all along or only toward its ends
//   (`ridden_edge_band::rides_a_narrow_strip`). The other builds often do come to a part there, but one
//   that takes the face away where it is narrower and moves the crease.
// - LAST, by `try_together`, once the level line and the existing construction have both come to no
//   part. A cusp stops them either way round: the level line refuses it by size where the crease
//   stands just off the chain's end, and its fill refuses it where the two meet exactly.
//
// Every other pick that builds without the ride keeps the part it had. A ride is held to the closure
// and the self-intersection check every other answer of the level line is; a pick that takes no ride, or
// whose ride fails them, comes to what it does without one, its part or its refusal word for word.

use std::rc::Rc;

use crate::bevel::level_line::band_gap_entry_points::BandGapBuildOptions;
use crate::bevel::level_line::ridden_edge_band::RideReading;
use crate::bevel::level_line::ridden_edge_fill;
use crate::bevel::level_line::seam_edges::FeatureEdgeTest;
use crate::bevel::level_line::{
    level_line_routing, plain_readings, ridden_edge_band, BandProfile, WorkBudget,
};
use crate::bevel::part::self_intersection_check::the_answer_intersects_itself_where_the_source_did_not as crosses_itself;
use crate::bevel::part::BevelProgressPhase;
use crate::bevel::surface::surface_mesh_closure;
use crate::bevel::BevelGroupResult;
use solidmesh_math::Vector3;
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
    /// The size the first offer's ride was tried at and came to no part, so the last does not try
    /// that reading of it again. It still tries the other, which the first offer never does.
    pub did_not_ride_at: Option<f64>,
}

impl BevelSurfacePartBuilder {
    /// The first offer: the pass's one open chain ridden where the face beside it is narrower than
    /// the round, all along or toward its ends, or `None` where it is not or the ride comes to no
    /// part. None on the plain readings either, which ride nothing (`plain_readings`), nor once the
    /// size search is out of its time.
    pub(super) fn the_narrow_strip_ridden(
        &mut self,
        positions: &[Vector3],
        indices: &[(i32, i32, i32)],
        trial_size: f64,
        cancellation_token: &CancelToken,
    ) -> Result<Option<Mesh>, LevelLineRouteError> {
        if plain_readings::flow_reads_plainly() || self.the_search_is_out_of_time() {
            return Ok(None);
        }
        let Some(pick) = self.the_open_pick_of_the_pass.clone() else {
            return Ok(None);
        };

        // Asked of every open cove, so it says nothing on the bar.
        let budget = WorkBudget::with_cancellation(
            WorkBudget::default_limit(indices.len() as i32),
            cancellation_token.clone(),
            None,
        )
        .ok()
        .map(Rc::new);
        if !ridden_edge_band::rides_a_narrow_strip(
            positions,
            indices,
            &pick.chain,
            Some(pick.is_feature_edge.clone()),
            trial_size,
            pick.profile,
            &self.the_rides_options(&pick, budget),
        )? {
            return Ok(None);
        }

        let window = (Self::READING_ENDS_IN_THE_PASS, Self::BUILD_ENDS_IN_THE_PASS);
        let ridden = self.the_ride_of(
            &pick,
            positions,
            indices,
            trial_size,
            RideReading::PastTheAllowance,
            window,
            cancellation_token,
        )?;
        if ridden.is_some() {
            plain_readings::note_a_refinement();
        } else {
            self.the_open_pick_of_the_pass = Some(OpenPick {
                did_not_ride_at: Some(trial_size),
                ..pick
            });
        }
        Ok(ridden)
    }

    /// The last offer: the pass nothing else built, riding an unpicked crease, or `None` where it
    /// takes no ride. The creases are read both ways, one after the other (`ridden_edge_band`), so a
    /// ride that comes to no part by the one can still by the other. None either once the size search
    /// is out of its time.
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
        check(cancellation_token)?;
        let (positions, indices) = self.the_kernels_mesh();
        let window = (Self::BUILD_ENDS_IN_THE_PASS, 1.0);
        let mut ridden = None;
        for reading in [RideReading::PastTheAllowance, RideReading::AsTheBuildSees] {
            let was_tried = reading == RideReading::PastTheAllowance
                && pick.did_not_ride_at == Some(trial_size);
            if ridden.is_some() || was_tried {
                continue;
            }
            if self.the_search_is_out_of_time() {
                return Ok(None);
            }
            ridden = self.the_ride_of(
                &pick,
                &positions,
                &indices,
                trial_size,
                reading,
                window,
                cancellation_token,
            )?;
        }
        let Some(mut mesh) = ridden else {
            return Ok(None);
        };

        self.carry_the_colours_over(&mut mesh, contributing);
        self.write_the_rows_that_built(contributing, results);
        Ok(Some(mesh))
    }

    fn the_search_is_out_of_time(&self) -> bool {
        self.the_ladder_is_asking
            && self
                .the_search_clock
                .is_some_and(|clock| self.out_of_search_time(clock))
    }

    /// The pick ridden at the size by `reading` as a closed part that does not cross itself, or `None`;
    /// the bar moves through `window` of the pass.
    #[allow(clippy::too_many_arguments)]
    fn the_ride_of(
        &mut self,
        pick: &OpenPick,
        positions: &[Vector3],
        indices: &[(i32, i32, i32)],
        trial_size: f64,
        reading: RideReading,
        window: (f64, f64),
        cancellation_token: &CancelToken,
    ) -> Result<Option<Mesh>, LevelLineRouteError> {
        let slice = self.bar.slice(window.0, window.1, move |phase| {
            BevelProgressPhase::Building { phase, loops: 1 }
        });
        let budget = the_budget_for(indices.len() as i32, cancellation_token, slice);
        let filled = ridden_edge_fill::build_and_fill(
            positions,
            indices,
            &pick.chain,
            Some(pick.is_feature_edge.clone()),
            trial_size,
            pick.profile,
            &self.the_rides_options(pick, Some(budget)),
            reading,
        )?;
        check(cancellation_token)?;
        let Some(filled) = filled else {
            return Ok(None);
        };

        let mut mesh = the_answer_of(&filled);
        if !surface_mesh_closure::finish(&mut mesh, &mut Vec::new()).0
            || crosses_itself(&mesh, positions, indices, cancellation_token)?
        {
            return Ok(None);
        }

        level_line_routing::set_last_route(Some(format!(
            "{}: rides an unpicked crease",
            level_line_routing::LEVEL_LINE_ROUTE
        )));
        let stamp = self.the_stamp();
        let chains = std::slice::from_ref(&pick.chain);
        let key = self.the_memo_key_of(chains, &[false], pick.profile, THE_ROUTES_SNAP);
        self.memo
            .remember_a_size_that_built(stamp, &key, trial_size);
        Ok(Some(mesh))
    }

    fn the_rides_options(
        &mut self,
        pick: &OpenPick,
        budget: Option<Rc<WorkBudget>>,
    ) -> BandGapBuildOptions {
        BandGapBuildOptions {
            chord_tolerance: 0.0,
            snap: THE_ROUTES_SNAP,
            known_room: None,
            budget,
            seam_epsilon: self.the_seam_epsilon(),
            sharp_turn_degrees: self.the_sharp_turn_degrees,
            fillet_segments: pick.fillet_segments,
        }
    }
}
