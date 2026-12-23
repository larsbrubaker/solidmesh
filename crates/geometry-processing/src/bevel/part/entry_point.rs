//! The default entry point for a whole part's fillet or chamfer: [`bevel_part`]. It routes a request
//! with any Point-mode group through the Point groups (`point_groups`, which hand the edge groups
//! to the surface construction first) and any other straight to the prologue and the surface
//! construction (`prologue::build_edges`).

use solidmesh_mesh::CancelToken;

use super::{
    point_groups, prologue, BevelPartError, BevelPartOutcome, BevelPartRequest, BevelProgressReport,
};
use crate::topology::BevelSelectionKind;

/// Select the construction independently of the intersection rule.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BevelGeometry {
    /// Preserve the original surface construction for saved designs.
    #[default]
    Legacy,
    /// Fit curved profiles and corner patches. Keep successful straight
    /// edge blends and try a swept cut only after a complete refusal.
    Fitted,
    /// Fit the same profiles and prefer swept cuts for straight edges.
    SweepFirst,
}

/// Behavior of opposing bevels meeting across a rectangular prism face.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BevelIntersection {
    /// Permit intersecting rounds and the normal search for a fitting size.
    #[default]
    AllowCrest,
    /// Stop at half the span and report that fit when it builds.
    StopAtTangency,
}

/// The default matches [`bevel_part`]. Persist both choices when
/// reproducibility across rebuilds matters.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BevelOptions {
    pub geometry: BevelGeometry,
    pub intersection: BevelIntersection,
}
impl BevelOptions {
    pub(super) fn enhanced(self) -> bool {
        self.geometry != BevelGeometry::Legacy
    }
    pub(super) fn stops_at_tangency(self) -> bool {
        self.intersection == BevelIntersection::StopAtTangency
    }
}

/// Bevels one part: every group of `request` built at its size in one pass where it fits, and
/// refused with a code - and, where one builds, the largest size that does - where it does not.
///
/// `cancel` is polled throughout; a cancelled build answers `Err(BevelPartError::Cancelled)`.
/// `progress` is told the build's phases ([`BevelProgress`](super::BevelProgress)) on one bar that
/// only moves forward, for the caller to word; `None` reports nothing.
///
/// A refusal is never an error: the outcome's rows say which groups built and why the others did
/// not, with no mesh where nothing built. The other errors mean the build could not run at all;
/// the rows to show for them are [`BevelPartOutcome::every_group_refused`].
pub fn bevel_part(
    request: BevelPartRequest,
    cancel: &CancelToken,
    progress: Option<BevelProgressReport>,
) -> Result<BevelPartOutcome, BevelPartError> {
    bevel_part_with_options(request, BevelOptions::default(), cancel, progress)
}

/// Like [`bevel_part`], but parallel cuts across a full side of an
/// axis-aligned rectangular prism stop at tangency. At half the width
/// the cuts meet. Beyond it the pair is refused with the checked fit,
/// even when a crest could be built. This mode also supports circular
/// contacts and swept right-angle cuts that run off a face. The latter
/// trim against the actual part, including pockets and holes. Unsupported
/// profiles fall back to the standard construction.
pub fn bevel_part_with_tangent_limit(
    request: BevelPartRequest,
    cancel: &CancelToken,
    progress: Option<BevelProgressReport>,
) -> Result<BevelPartOutcome, BevelPartError> {
    bevel_part_with_options(
        request,
        BevelOptions {
            geometry: BevelGeometry::SweepFirst,
            intersection: BevelIntersection::StopAtTangency,
        },
        cancel,
        progress,
    )
}

/// Build a part with explicit geometry and intersection rules. Point
/// groups pass both options to their edge construction.
pub fn bevel_part_with_options(
    request: BevelPartRequest,
    options: BevelOptions,
    cancel: &CancelToken,
    progress: Option<BevelProgressReport>,
) -> Result<BevelPartOutcome, BevelPartError> {
    let answer = if request
        .groups
        .iter()
        .any(|group| group.selection_kind == BevelSelectionKind::Point)
    {
        point_groups::build_part_policy(&request, cancel, progress, options)
    } else {
        prologue::build_edges_policy(&request, cancel, progress, options)
    };
    // Whatever was built by then, and a part refused with nothing built: no answer is one the caller
    // still wants.
    if cancel.is_cancelled() {
        return Err(BevelPartError::Cancelled);
    }
    answer
}
