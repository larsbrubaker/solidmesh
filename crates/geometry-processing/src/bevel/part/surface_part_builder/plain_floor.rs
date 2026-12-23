// The floor under a pass: no group is refused, and none left with fewer of its rim loops, that the pass
// builds on the plain readings (`plain_readings`). A refinement can let a rim take room another group of
// the pick needs, or have a refusal name another loop, so a pass that lost a group or a loop while one
// was at work is built again by a builder of its own that reads plainly. So is one that stopped at a fault,
// whether or not one was noted: the fault may have cut the note short, or stand in a build made only to
// offer a size, which notes nothing and which the plain pass does without. Where the plain pass builds more
// of any group, its part is the answer. A fault in the plain pass leaves what the first came to, a part or
// its own error; a cancel stops the pick, and a cancelled pick is asked nothing more. A pass that loses
// nothing, or that ends with no refinement noted, is never asked twice. The groups themselves are built in
// `build`.
//
// The floor is held for each group by itself: none is given fewer loops than the plain readings give it,
// even where that would let another group have more. So a pick never does worse at any edge for the
// refinements, at the price of a part that could now and then have had more in all. The groups the plain
// pass kept are not built again refined by themselves: that would be a part of its own, asked of a pick
// nobody made.

use solidmesh_mesh::{CancelToken, Mesh};

use crate::bevel::level_line::level_line_routing::{self, PlantedOutcome};
use crate::bevel::level_line::plain_readings::{
    flow_reads_plainly, note_a_refinement, read_plainly, watch_refinements,
};
use crate::bevel::{
    BevelAdvisory, BevelAdvisoryCode, BevelGroupResult, BevelLoopFailure, BevelResultGroup,
};

use super::build::{check, unless_a_fault};
use super::{BevelSurfacePartBuilder, SurfacePartBuildError};

/// How many of its rim loops group `index` was refused, having built the rest; `None` where it was
/// refused whole or has no row.
fn loops_lost(rows: &[Option<BevelGroupResult>], index: i32) -> Option<usize> {
    let row = rows[index as usize].as_ref().filter(|row| !row.failed())?;
    Some(row.loop_failures.as_ref().map_or(0, Vec::len))
}

/// Whether group `index` comes out of `rows` with as much of it built as out of `other`.
fn as_much(
    rows: &[Option<BevelGroupResult>],
    other: &[Option<BevelGroupResult>],
    index: i32,
) -> bool {
    match (loops_lost(rows, index), loops_lost(other, index)) {
        (_, None) => true,
        (None, Some(_)) => false,
        (Some(lost), Some(other)) => lost <= other,
    }
}

impl BevelSurfacePartBuilder {
    /// Every buildable group's rim loops built together (`the_groups_as_they_come`), with as much of each
    /// group built as the plain readings would build.
    pub fn build_the_groups_together(
        &mut self,
        building: &[i32],
        results: &mut [Option<BevelGroupResult>],
        cancellation_token: &CancelToken,
    ) -> Result<Option<Mesh>, SurfacePartBuildError> {
        let rows_before = results.to_vec();
        let [first, plain] = level_line_routing::take_what_is_planted_in_the_floor();
        // This may be the second half of another pass, which watches too.
        let watch = watch_refinements();
        let in_hand = self.a_pass_over(building, results, first, cancellation_token);
        let refined = watch.refined();
        drop(watch);
        let done = match &in_hand {
            Ok(_) => !refined || (building.iter()).all(|&one| loops_lost(results, one) == Some(0)),
            Err(error) => matches!(error, SurfacePartBuildError::Cancelled),
        };
        if done || flow_reads_plainly() {
            return in_hand;
        }
        check(cancellation_token)?;

        let mut plain_rows = rows_before;
        let plainly = read_plainly();
        let plain_mesh = self.a_builder_like_this().a_pass_over(
            building,
            &mut plain_rows,
            plain,
            cancellation_token,
        );
        drop(plainly);
        let Some(plain_mesh) = unless_a_fault(plain_mesh, cancellation_token)? else {
            return in_hand;
        };
        let stopped = in_hand.is_err();
        if !stopped && (building.iter()).all(|&one| as_much(results, &plain_rows, one)) {
            return in_hand;
        }

        for &one in building {
            let index = one as usize;
            // Where both refused a group, the first pass's refusal offers a size where it has one.
            let refused_by_both = !stopped
                && loops_lost(&plain_rows, one).is_none()
                && results[index].as_ref().is_some_and(|row| row.failed());
            if !refused_by_both {
                results[index] = plain_rows[index].clone();
            }
        }
        Ok(plain_mesh)
    }

    /// One pass (`the_groups_as_they_come`), or what a test planted in its place
    /// (`level_line_routing::plant_in_the_floor`), as if a refinement had brought it about.
    fn a_pass_over(
        &mut self,
        building: &[i32],
        rows: &mut [Option<BevelGroupResult>],
        planted: Option<PlantedOutcome>,
        cancellation_token: &CancelToken,
    ) -> Result<Option<Mesh>, SurfacePartBuildError> {
        let mut building = building.to_vec();
        if let Some(PlantedOutcome::Stopped(at)) = planted {
            return Err(at.into());
        }
        if planted.is_some() {
            note_a_refinement();
        }
        match planted {
            Some(PlantedOutcome::RefinedThenStopped(at)) => return Err(at.into()),
            Some(PlantedOutcome::Refused(group)) => building.retain(|&one| one != group),
            _ => {}
        }
        let mesh = self.the_groups_as_they_come(&building, rows, cancellation_token)?;
        let refusal = || BevelAdvisory::new(BevelAdvisoryCode::SurfaceConstructionNotBuilt, vec![]);
        match planted {
            Some(PlantedOutcome::Refused(group)) => {
                let index = group as usize;
                rows[index] = Some(BevelGroupResult::new(
                    group,
                    BevelResultGroup::Edge(self.groups[index].clone()),
                    self.resolutions[index].edges.len() as i32,
                    Some(refusal()),
                    Vec::new(),
                ));
            }
            Some(PlantedOutcome::LostLoops(group, lost)) => {
                if let Some(row) = rows[group as usize].as_mut() {
                    row.loop_failures = Some(vec![
                        BevelLoopFailure {
                            advisory: refusal(),
                            largest_size_that_fits: None,
                            edge_count: 1,
                        };
                        lost
                    ]);
                }
            }
            _ => {}
        }
        Ok(mesh)
    }

    /// A builder of the same pick on the same part, with nothing of this one's passes in it but the
    /// memo. It offers no size: the pass that asks for it has searched already.
    fn a_builder_like_this(&self) -> BevelSurfacePartBuilder {
        let mut like_this = BevelSurfacePartBuilder::new(
            self.groups.clone(),
            self.resolutions.clone(),
            self.offered.clone(),
            self.advisories.clone(),
            self.working_mesh.clone(),
            self.working_mesh_graph.clone(),
            self.size,
            self.segments,
            self.round_profile,
            self.item_matrix,
            self.source_color,
            self.barrier_faces.clone(),
            Some(self.bar.the_rest_up_to(Self::PASSES_END_ON_THE_BAR)),
            Some(self.memo.clone()),
        );
        like_this.offers_no_size = true;
        like_this.size_search_budget_ms = self.size_search_budget_ms;
        like_this.options = self.options;
        like_this.routing = self.routing;
        like_this
    }
}
