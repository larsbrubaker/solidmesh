//! The fill of a cove that rides an unpicked crease (`ridden_edge.rs`): the band
//! `ridden_edge_band.rs` cut, closed row by row by the open fill (`open_gap_fill_fill.rs`).
//!
//! The runs are read square to the chain ([`square_to`]), each end is the cusp's one vertex or a
//! stop cut flat (`stopped_end_fill::cut_flat_at`), and a row landing on the crease is drawn about
//! [`control_point`], which makes it the circle the setbacks were read from. [`build_and_fill`] is
//! the band and the fill in one call.

use std::rc::Rc;

use solidmesh_math::Vector3;

use super::band_gap_entry_points::BandGapBuildOptions;
use super::band_gap_in_turn::BuildAndFillError;
use super::gap_fill::GapFillError;
use super::open_gap_fill_fill::{self, OpenFillEnds};
use super::ridden_edge_band::{self, RiddenBand, RideReading};
use super::seam_edges::FeatureEdgeTest;
use super::stopped_end_fill::{cut_flat_at, stopped_plane};
use super::{
    consumed_to_the_rim, BandProfile, ChainField, GapFillResult, GapLoop, LevelLineMesh,
    LevelLineMeshError, LevelLineWork, WorkError,
};

/// The pick's one open concave chain rounded onto the unpicked crease it rides by `reading`, or `None`
/// where it rides none or the ride does not build: the pick comes to what it does without the ride.
#[allow(clippy::too_many_arguments)]
pub fn build_and_fill(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    chain: &[i32],
    is_feature_edge: Option<FeatureEdgeTest>,
    size: f64,
    profile: BandProfile,
    options: &BandGapBuildOptions,
    reading: RideReading,
) -> Result<Option<GapFillResult>, BuildAndFillError> {
    let Some(band) = ridden_edge_band::build(
        positions,
        indices,
        chain,
        is_feature_edge,
        size,
        profile,
        options,
        reading,
    )?
    else {
        return Ok(None);
    };

    let _scope = LevelLineWork::begin(options.budget.clone());
    match fill(&band, profile, options.fillet_segments.max(1), options.snap) {
        Ok(filled) => Ok(filled.filter(GapFillResult::filled)),
        Err(LevelLineMeshError::Work(WorkError::Cancelled)) => Err(GapFillError::Cancelled.into()),
        // As the cut's: anything else that goes wrong is no ride.
        Err(_) => Ok(None),
    }
}

/// The strip between the band's two runs; `None` where an end that does not ride cannot be cut
/// flat.
fn fill(
    band: &RiddenBand,
    profile: BandProfile,
    fillet_segments: i32,
    snap: f64,
) -> Result<Option<GapFillResult>, LevelLineMeshError> {
    let Some(mesh) = band.gap.mesh.as_ref() else {
        return Ok(None);
    };
    let run_on = |side: i32| band.gap.loops.iter().find(|run| run.side == side);
    let (Some(left), Some(right)) = (run_on(1), run_on(2)) else {
        return Ok(None);
    };

    let (mut left, mut right) = {
        let mesh = mesh.borrow();
        (
            square_to(&band.plain, &mesh, left)?,
            square_to(&band.plain, &mesh, right)?,
        )
    };
    let mut end_runs: Vec<Vec<i32>> = Vec::with_capacity(2);
    for last in [false, true] {
        if band.ridden.ends[usize::from(last)] {
            // Both runs end on the cusp's vertex: the strip runs out to it and leaves no hole.
            let end = if last {
                right.vertices[0]
            } else {
                left.vertices[0]
            };
            end_runs.push(vec![end]);
            continue;
        }

        let Some(plane) = stopped_plane(&band.plain, last) else {
            return Ok(None);
        };
        let Some((cut_left, cut_right, run)) =
            cut_flat_at(&mesh.borrow(), &left, &right, plane, last)
        else {
            return Ok(None);
        };
        (left, right) = (cut_left, cut_right);
        end_runs.push(run);
    }

    open_gap_fill_fill::fill(
        mesh,
        &band.plain,
        &left,
        &right,
        profile,
        fillet_segments,
        &mut Vec::new(),
        OpenFillEnds {
            end_runs: Some(&end_runs),
            ridden: Some(RiddenRows {
                creases: &band.creases,
                snap,
            }),
            ..OpenFillEnds::default()
        },
    )
    .map(Some)
}

/// The run with every vertex read at the chain point nearest it.
fn square_to(
    plain: &Rc<ChainField>,
    mesh: &LevelLineMesh,
    run: &GapLoop,
) -> Result<GapLoop, WorkError> {
    let mut run = run.clone();
    for (parameter, &vertex) in run.parameters.iter_mut().zip(&run.vertices) {
        *parameter = plain.evaluate(mesh.position(vertex))?.parameter;
    }

    Ok(run)
}

/// The creases a fill's rows land on, and how near one a rail vertex on it stands.
#[derive(Debug, Clone, Copy)]
pub struct RiddenRows<'a> {
    pub creases: &'a [(Vector3, Vector3)],
    pub snap: f64,
}

impl RiddenRows<'_> {
    /// The control point of the row from `p` to `q` where one of them stands on a ridden crease:
    /// on the wall's own tangent, from the row's end on the wall toward the chain point `c`, as far
    /// from that end as from the crease. An arc drawn about it touches the wall there and passes
    /// through the crease, which is the one circle the ridden setback was read from. `None` for a
    /// row with neither end, or both, on a crease.
    pub fn control_point(&self, p: Vector3, c: Vector3, q: Vector3) -> Option<Vector3> {
        let on_a_crease =
            |at: Vector3| consumed_to_the_rim::lies_on_a_rim(self.creases, at, at, self.snap);
        let (wall, crease) = match (on_a_crease(p), on_a_crease(q)) {
            (false, true) => (p, q),
            (true, false) => (q, p),
            _ => return None,
        };
        let down = (c - wall).get_normal();
        let across = crease - wall;
        let along = down.dot(across);
        (along > 0.0).then(|| wall + (down * (across.length_squared() / (2.0 * along))))
    }
}
