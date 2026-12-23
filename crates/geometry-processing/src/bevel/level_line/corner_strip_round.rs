//! One of the two rounds a corner's hole is filled between (`corner_strip_patch.rs`): the circle of
//! its last row carried on past the row, with the two side faces it runs onto, as a surface that
//! unrolls into a plane.
//!
//! The circle is the row's own, its radius and the angle between its sides kept, whatever the edge
//! it rounds does past the corner. Its centre goes straight down the row's axis, or, where the kept
//! wall on its far side curves away down that axis, along the wall ([`Round::with_its_side`]). A
//! row on a tight hole's mouth is drawn a little oblique to it, so its circle starts with a normal up
//! to 14 degrees off the wall's (measured on a 1.2 mm round beside a hole in a real part), and a
//! facet between the two turns by that much more.

// `!(x > y)` refuses a NaN as well.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use solidmesh_math::{ieee_math, Vector3};

use super::corner_cap_hole_fill::triangle_normal;
use super::gap_fill::FILL_TAG;
use super::{CornerCapLastRow, LevelLineMesh};

/// One round and the two side faces it runs onto, unrolled: `round` is the way round from the end
/// the two rows share, `along` the way down its axis to the seam, 0 at its row's centre.
pub(super) struct Round {
    centre: Vector3,
    pub radius: f64,
    pub axis: Vector3,
    /// The unit directions from the centre to the shared end and to the row's far end: the outward
    /// normals of the two sides.
    to_shared: Vector3,
    pub to_far: Vector3,
    /// The unit direction square to `to_shared` and the axis, on the far end's side.
    across: Vector3,
    /// The angle between the two ends.
    pub whole: f64,
    shared: Vector3,
    pub far: Vector3,
    /// Where the round is carried along a wall that curves away down its axis: how far along each
    /// reading is and how far the round has moved there, in lengths of `bends`, the way off the far
    /// side that stays on the shared one ([`Round::with_its_side`]). Empty: straight.
    bend: Vec<(f64, f64)>,
    bends: Vector3,
    /// How far the far side stands off its flat, by how far round, where it curves round the axis.
    side: Vec<(f64, f64)>,
}

/// What readings `(place, value)`, in order of place, come to at `at`: straight between two, the
/// last's past them all, and 0 before the first.
fn between_the_readings(readings: &[(f64, f64)], at: f64) -> f64 {
    let next = readings.partition_point(|&(place, _)| place <= at);
    match (next.checked_sub(1).map(|i| readings[i]), readings.get(next)) {
        (Some(before), Some(&after)) => {
            before.1 + ((after.1 - before.1) * ((at - before.0) / (after.0 - before.0)))
        }
        (Some(last), None) => last.1,
        _ => 0.0,
    }
}

/// Where a point is read on a round: over which of its surfaces.
enum Over {
    SharedSide,
    Round,
    FarSide,
}

impl Round {
    /// The round of `row`, `None` where its arc has no opening.
    pub fn new(
        row: &CornerCapLastRow,
        shared: Vector3,
        far: Vector3,
        end: Vector3,
    ) -> Option<Self> {
        let mut axis = if row.axis.length_squared() > 0.0 {
            row.axis.get_normal()
        } else {
            row.plane_normal
        };
        if axis.length_squared() == 0.0 {
            return None;
        }

        if (end - row.centre).dot(axis) < 0.0 {
            axis *= -1.0;
        }

        let square = |w: Vector3| w - (axis * w.dot(axis));
        let to_shared = square(shared - row.centre).get_normal();
        let to_far = square(far - row.centre).get_normal();
        let across = (to_far - (to_shared * to_far.dot(to_shared))).get_normal();
        let whole = libm::acos(to_far.dot(to_shared).clamp(-1.0, 1.0));
        if across.length_squared() == 0.0 || !(libm::sin(whole) > 0.0) || !(row.radius > 0.0) {
            return None;
        }

        Some(Round {
            centre: row.centre,
            radius: row.radius,
            axis,
            to_shared,
            to_far,
            across,
            whole,
            shared,
            far,
            bend: Vec::new(),
            bends: across * (1.0 / libm::sin(whole)),
            side: Vec::new(),
        })
    }

    /// The round with its far side curved as the kept part's is: along `rim`, the hole's rim from the
    /// row's far end on. On the flat instead, the seam would leave the wall it has to run on, and the
    /// corner would end in a step.
    ///
    /// A kept face on the rim leans off the flat down the axis, round it, or both, and each rim edge's
    /// step off the flat is split between the two by the face's own slopes. What it leans round the
    /// axis is the side's curve and leaves the round straight: a bore's wall beside the round of an
    /// edge down it. What it leans down the axis takes the round with it, the row's circle carried on
    /// touching the wall: a hole's wall under the round of its own mouth.
    pub fn with_its_side(mut self, mesh: &LevelLineMesh, rim: &[i32]) -> Self {
        let on = self.on_the_far_side();
        let end = self.radius * self.whole;
        let (mut bent, mut stood) = (0.0, 0.0);
        let mut bend = vec![(0.0, 0.0)];
        let mut side = vec![(end, 0.0)];
        for edge in rim.windows(2) {
            let to = mesh.position(edge[1]);
            let step = to - mesh.position(edge[0]);
            if let Some(normal) = kept_face_on(mesh, edge[0], edge[1]) {
                let out = normal.dot(self.to_far);
                if out > 0.0 {
                    bent -= step.dot(self.axis) * normal.dot(self.axis) / out;
                    stood -= step.dot(on) * normal.dot(on) / out;
                }
            }

            bend.push(((to - self.centre).dot(self.axis), bent));
            side.push((end + (to - self.far).dot(on), stood));
        }

        bend.retain(|&(along, _)| along >= 0.0);
        side.retain(|&(round, _)| round >= end);
        for readings in [&mut bend, &mut side] {
            readings.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        }

        self.bend = bend;
        self.side = side;
        self
    }

    /// The unit direction the far side runs in, square to the axis, away from the round.
    fn on_the_far_side(&self) -> Vector3 {
        (self.across * libm::cos(self.whole)) - (self.to_shared * libm::sin(self.whole))
    }

    /// `q` as it would stand were the round straight down its axis.
    fn straightened(&self, q: Vector3) -> Vector3 {
        let along = (q - self.centre).dot(self.axis);
        q - (self.bends * between_the_readings(&self.bend, along))
    }

    /// The point `by` down the round from `q`, as far off it as `q` is.
    pub fn carried(&self, q: Vector3, by: f64) -> Vector3 {
        let along = (q - self.centre).dot(self.axis);
        let moved =
            between_the_readings(&self.bend, along + by) - between_the_readings(&self.bend, along);
        q + (self.axis * by) + (self.bends * moved)
    }

    /// The part of `q - centre` square to the axis, and its angle from the shared end, of a `q`
    /// already [`Round::straightened`].
    fn square_and_angle(&self, q: Vector3) -> (Vector3, f64) {
        let w = q - self.centre;
        let angle = libm::atan2(w.dot(self.across), w.dot(self.to_shared));
        (w - (self.axis * w.dot(self.axis)), angle)
    }

    /// Which of the round's surfaces is at `angle` round from the shared end.
    fn over(&self, angle: f64) -> Over {
        if angle < 0.0 {
            Over::SharedSide
        } else if angle <= self.whole {
            Over::Round
        } else {
            Over::FarSide
        }
    }

    /// `q` in the unrolled plane: how far round from the shared end, and how far toward the seam.
    pub fn unrolled(&self, q: Vector3) -> (f64, f64) {
        let q = self.straightened(q);
        let (square, angle) = self.square_and_angle(q);
        let round = match self.over(angle) {
            Over::SharedSide => square.dot(self.across),
            Over::Round => self.radius * angle,
            Over::FarSide => {
                (self.radius * self.whole) + (q - self.far).dot(self.on_the_far_side())
            }
        };
        (round, (q - self.centre).dot(self.axis))
    }

    /// How far `q` stands off the circle of the round's row, carried on straight.
    pub fn off_the_circle(&self, q: Vector3) -> f64 {
        (self.square_and_angle(q).0.length() - self.radius).abs()
    }

    /// How far `q` stands outside the round and its sides (negative inside).
    pub fn height(&self, q: Vector3) -> f64 {
        let stood = between_the_readings(&self.side, self.unrolled(q).0);
        let q = self.straightened(q);
        let (square, angle) = self.square_and_angle(q);
        let off_the_far = (q - self.far).dot(self.to_far);
        match self.over(angle) {
            Over::Round => square.length() - self.radius,
            Over::SharedSide => {
                ieee_math::max_f64((q - self.shared).dot(self.to_shared), off_the_far)
            }
            Over::FarSide => {
                ieee_math::max_f64((q - self.shared).dot(self.to_shared), off_the_far - stood)
            }
        }
    }

    /// The outward normal of the surface `q` is over, its side's curve and its bend left out.
    pub fn outward(&self, q: Vector3) -> Vector3 {
        let (square, angle) = self.square_and_angle(self.straightened(q));
        match self.over(angle) {
            Over::SharedSide => self.to_shared,
            Over::Round => square.get_normal(),
            Over::FarSide => self.to_far,
        }
    }
}

/// The outward normal of the kept face on edge `a b`; `None` where only filled or removed ones are.
pub(super) fn kept_face_on(mesh: &LevelLineMesh, a: i32, b: i32) -> Option<Vector3> {
    let kept = |t: &i32| !mesh.is_removed(*t) && mesh.triangles()[*t as usize].tag != FILL_TAG;
    mesh.triangles_on(a, b)
        .iter()
        .copied()
        .find(kept)
        .map(|t| triangle_normal(mesh, t))
}
