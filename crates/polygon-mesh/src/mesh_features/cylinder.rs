//! The cylinder round a picked face (`MeshFeatures::cylinder`): a hole's wall, a boss, a rounded
//! edge or a slot's round end, measured only where the mesh shows it beyond doubt.
//!
//! Guesses only propose; fixed tests judge. Each smooth neighbour of the picked face's facet
//! proposes an axis (across both normals, then along the facet's edge most nearly along that,
//! lengthened to the farthest-apart corners on the edge's line); the
//! cross-section is walked along it (`cross_section.rs`); every run of three facets through the
//! picked one whose four section points lie on one circle seeds an arc, lengthened at each end
//! by a doubling-then-halving search for the longest window whose points all stay on the circle
//! refitted through them ([`widest`]). The arc's faces then grow along the axis over
//! faces whose facets are chords of the same circle. Every test uses one tolerance `tau`: the
//! `f32` rounding of the region's vertices (16 units in the last place of their largest
//! coordinate, at least a trillionth of the mesh's size), never anything a guess computed.
//!
//! A region is accepted only when all of these hold:
//! - A1: every facet's section points lie within `tau` of the circle (the reported deviation);
//! - A2: a closed section has at least 11 facets; an open one at least 3, with its section
//!   points plus its ends tangent to flats at least 6;
//! - A3: each open end is sharp (turning more than [`CYLINDER_JOIN_DEGREES`]), an open border,
//!   or tangent to a real flat (`tangent`): the next facet is at least 3 times as wide as the
//!   arc's widest facet, the turn into it is half the arc's end facet's own turn `φ` (not the
//!   whole `φ` of a curve carrying on) within an allowance kept under `φ/4`, and its normal is
//!   along the circle's radius there; the allowance is 0.1 degrees or `8 tau` over the flat's
//!   width, whichever is larger, plus `2 tau` over that width for its slope; an end that fails
//!   this is refused as [`FeatureError::EndNotTangent`];
//! - A4: where the region ends along the axis into smoothly joined surface, it is at least as
//!   long as its radius (otherwise a doubly curved surface could pass for a short cylinder);
//! - A5: the radius is at most the mesh's size, and every face lies within 3 degrees of
//!   parallel to the axis;
//! - A6: every arc that passes agrees (radius within `4 tau`, axis within 0.01 degrees), or the
//!   pick is ambiguous.
//!
//! A seed whose facet is a flat beside rounds (many times wider than every facet it joins
//! smoothly: a rounded box's side) is refused as [`FeatureError::Flat`] before any axis is tried
//! (`surface_bend.rs`). A5's tilt is judged on an arc's own facets before its ends (A2, A3), so
//! an arc of facets leaning off its axis (a ball's row) is refused as curved two ways rather than
//! for its ends. A pick no arc passes for is refused with the reason found first, except that a
//! refusal as too narrow or not cylindrical, where the surface round the seed's facet bends about
//! two directions at once (a ball, by the bending across the facet's border, `surface_bend.rs`),
//! is refused as [`FeatureError::DoublyCurved`]: that is why no axis fits. So is an arc's end
//! that keeps turning (more than three quarters of its end facet's own turn) where the surface
//! bends two ways; an end turning into a flat too narrow to prove tangent stays
//! [`FeatureError::EndNotTangent`].
//!
//! A fit says whether it goes all the way round ([`CylinderFit::closed`]) and which way its
//! faces look ([`CylinderFit::inward`]: a hole's wall looks in), so a caller names a hole, a peg
//! and a rounded edge apart.

use super::cross_section::{Chord, EndKind, Facets, Section};
use super::solve::{across, canonical_direction, fit_circle_2d};
use super::{
    check_cancel, cylinder_join_cosine, finish_now, pace, FeatureError, MeshFeatures, NO_YIELD,
};
use crate::CancelToken;
use solidmesh_math::Vector3;
use std::future::Future;

/// The largest angle, in degrees, a face of a cylinder may tilt off parallel to its axis.
const CYLINDER_TILT_DEGREES: f64 = 3.0;

/// The largest angle, in degrees, between a tangent flat's normal and the circle's radius
/// where they meet.
const TANGENT_DEGREES: f64 = 0.1;

/// How many times wider than the arc's widest facet a tangent flat must be (A3).
const TANGENT_FLAT_WIDTHS: f64 = 3.0;

/// How many facets each way the first walk round a section takes; each later walk takes four
/// times more.
const WALK_START: usize = 16;

/// Axes closer than this many degrees are one.
const SAME_AXIS_DEGREES: f64 = 0.01;

/// A cylinder fitted to a region of faces. Only [`MeshFeatures::cylinder`] makes one, so what a
/// fit says can grow without breaking its callers.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct CylinderFit {
    /// The point on the axis level with the middle of the region along it.
    pub centre: Vector3,
    /// The unit direction of the axis, its largest component positive.
    pub axis: Vector3,
    pub radius: f64,
    /// The region's extent along the axis.
    pub length: f64,
    /// The largest distance any section point of the region lies from the circle.
    pub deviation: f64,
    /// The region's faces, in ascending order.
    pub faces: Vec<usize>,
    /// Whether the region goes all the way round its axis (a hole's wall, a peg) rather than
    /// part of the way (a rounded edge, a slot's end).
    pub closed: bool,
    /// Whether its faces look in towards the axis (a hole, an inside rounding) rather than out
    /// from it (a peg, a rounded outside edge).
    pub inward: bool,
}

/// A run of section points on one circle.
struct Arc {
    /// The first and one-past-last section point (indices into the section's points, which wrap
    /// when the section is closed).
    from: usize,
    to: usize,
    closed: bool,
}

impl MeshFeatures {
    /// The cylinder round face `seed`, or why the mesh there is not one beyond doubt: flat when
    /// the seed's facet has no smoothly joined neighbour or is a flat beside rounds (much wider
    /// than every neighbour it joins smoothly, `surface_bend.rs`), too narrow when its section has fewer
    /// than three facets, not cylindrical when no three facets through it lie on one circle,
    /// doubly curved or ambiguous by the tests in this file's header.
    pub fn cylinder(&self, seed: usize, cancel: &CancelToken) -> Result<CylinderFit, FeatureError> {
        finish_now(self.cylinder_async(seed, cancel, NO_YIELD))
    }

    /// [`MeshFeatures::cylinder`] for a job that hands the UI its thread back: the same answer to
    /// the bit, offering the host's `ui_yield` every [`super::FACES_PER_YIELD`] faces of each loop
    /// over a facet or a growing region (and through the facet table's reading, when it was not
    /// prepared). With a `Send + Sync` yield the future is `Send`.
    pub async fn cylinder_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        seed: usize,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<CylinderFit, FeatureError> {
        self.face_normal(seed)?;
        let facets = Facets::new(self.facet_table_async(cancel, ui_yield).await?);
        let seed_facet = facets.of(seed)?;
        if self
            .flat_beside_rounds(&facets, seed_facet, cancel, ui_yield)
            .await?
        {
            return Err(FeatureError::Flat);
        }
        let axes = self
            .proposed_axes(&facets, seed_facet, cancel, ui_yield)
            .await?;
        if axes.is_empty() {
            return Err(FeatureError::Flat);
        }
        // Why the pick is refused: an arc's own refusal says more than an axis along which no
        // arc was found, so it is reported first.
        let mut refusal: Option<FeatureError> = None;
        let mut arc_refusal: Option<FeatureError> = None;
        let mut passed: Vec<CylinderFit> = Vec::new();
        for axis in axes {
            let tau = self.cylinder_tolerance(facets.list[seed_facet].vertices.iter().copied());
            // Walk a few facets each way, and further only while an arc reaches the end of
            // what was walked, so a pick costs the arc it finds rather than the whole section.
            let mut limit = WALK_START;
            let (section, arcs) = loop {
                let Some(section) =
                    self.walk_section(&facets, seed_facet, axis, tau, limit, cancel)?
                else {
                    break (None, Vec::new());
                };
                let arcs = arcs_through(&section, tau);
                let last = section.points.len();
                let reaches = |arc: &Arc| {
                    !arc.closed
                        && ((arc.from == 0 && section.ends[0] == EndKind::Unwalked)
                            || (arc.to == last && section.ends[1] == EndKind::Unwalked))
                };
                let unwalked = section.ends.contains(&EndKind::Unwalked);
                if !unwalked || !arcs.iter().any(reaches) && section.facets.len() >= 3 {
                    break (Some(section), arcs);
                }
                limit = limit.saturating_mul(4);
            };
            let Some(section) = section else {
                continue;
            };
            if section.facets.len() < 3 {
                refusal.get_or_insert(FeatureError::TooNarrow);
                continue;
            }
            if arcs.is_empty() {
                refusal.get_or_insert(FeatureError::NotCylindrical {
                    deviation: f64::INFINITY,
                    tolerance: tau,
                });
                continue;
            }
            for arc in arcs {
                match self
                    .accept_arc(&facets, &section, &arc, axis, cancel, ui_yield)
                    .await?
                {
                    Ok(fit) => passed.push(fit),
                    Err(error) => {
                        arc_refusal.get_or_insert(error);
                    }
                }
            }
        }
        let Some(first) = passed.first() else {
            let refused = arc_refusal.or(refusal).unwrap_or(FeatureError::TooNarrow);
            // Round a surface that bends two ways at once, an axis may find no arc at all; the
            // reason that holds whichever axis is tried is that it bends two ways.
            let narrow = matches!(
                refused,
                FeatureError::TooNarrow | FeatureError::NotCylindrical { .. }
            );
            return Err(
                if narrow
                    && self
                        .bends_two_ways(&facets, seed_facet, cancel, ui_yield)
                        .await?
                {
                    FeatureError::DoublyCurved
                } else {
                    refused
                },
            );
        };
        let same_axis = libm::cos(SAME_AXIS_DEGREES.to_radians());
        for other in &passed[1..] {
            let tau = self.cylinder_tolerance(
                first
                    .faces
                    .iter()
                    .chain(&other.faces)
                    .filter_map(|&f| self.face_corners(f).ok())
                    .flatten(),
            );
            if (other.radius - first.radius).abs() > 4.0 * tau
                || other.axis.dot(first.axis).abs() < same_axis
            {
                return Err(FeatureError::Ambiguous);
            }
        }
        Ok(first.clone())
    }

    /// The axes the seed's facet and each smoothly joined neighbouring facet propose: across
    /// both normals, then along the seed facet's longest edge within a degree of that, ascending
    /// by neighbour face and with repeats within [`SAME_AXIS_DEGREES`] dropped.
    async fn proposed_axes<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        facets: &Facets<'_>,
        seed_facet: usize,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<Vec<Vector3>, FeatureError> {
        let join_cos = cylinder_join_cosine();
        let seed_normal = facets.list[seed_facet].normal;
        let mut neighbours = Vec::new();
        for (step, &face) in facets.list[seed_facet].faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            let corners = self.face_corners(face)?;
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                if a == b {
                    continue;
                }
                for other in self.faces_on(a, b) {
                    if facets.list[seed_facet].faces.binary_search(&other).is_err() {
                        neighbours.push(other);
                    }
                }
            }
        }
        neighbours.sort_unstable();
        neighbours.dedup();
        let same_axis = libm::cos(SAME_AXIS_DEGREES.to_radians());
        let near_axis = libm::cos(1.0f64.to_radians());
        let mut axes: Vec<Vector3> = Vec::new();
        for (step, neighbour) in neighbours.into_iter().enumerate() {
            check_cancel(step, cancel)?;
            let Ok(normal) = self.face_normal(neighbour) else {
                continue;
            };
            if normal.dot(seed_normal) < join_cos {
                continue;
            }
            let turn = seed_normal.cross(normal);
            if turn.length_squared() == 0.0 {
                continue;
            }
            let mut axis = canonical_direction(turn.get_normal());
            // The edge most nearly along the guess (the longer on a tie) gives the direction to
            // `f32` precision: a facet's ruling edges run exactly along its axis, while a
            // diagonal across a long, narrow facet is only nearly along it.
            let guess = axis;
            let mut best = (near_axis, 0.0);
            let mut best_edge: Option<(usize, f64)> = None;
            for &face in &facets.list[seed_facet].faces {
                let corners = self.face_corners(face)?;
                for side in 0..3 {
                    let edge =
                        self.positions[corners[(side + 1) % 3]] - self.positions[corners[side]];
                    let length = edge.length();
                    if length == 0.0 {
                        continue;
                    }
                    let along = (edge.dot(guess) / length).abs();
                    if along > best.0 || (along == best.0 && length > best.1) {
                        best = (along, length);
                        best_edge = Some((corners[side], length));
                        axis = canonical_direction(edge.get_normal());
                    }
                }
            }
            let axis = match best_edge {
                Some((start, length)) => {
                    self.lengthen_axis(&facets.list[seed_facet].vertices, axis, start, length)
                }
                None => axis,
            };
            if axes.iter().all(|held| held.dot(axis).abs() < same_axis) {
                axes.push(axis);
            }
        }
        Ok(axes)
    }

    /// `axis` (along the facet edge starting at corner `start`, `length` long) measured
    /// instead between the two farthest-apart corners of `vertices` on that edge's line, so a
    /// long facet made of short edges gives its direction to the precision of its whole length.
    fn lengthen_axis(
        &self,
        vertices: &[usize],
        axis: Vector3,
        start: usize,
        length: f64,
    ) -> Vector3 {
        let tau = self.cylinder_tolerance(vertices.iter().copied());
        let origin = self.positions[start];
        let (mut direction, mut baseline) = (axis, length);
        for _round in 0..3 {
            // Corners on the line, allowing for the direction's error over the baseline.
            let mut low: Option<(f64, usize)> = None;
            let mut high: Option<(f64, usize)> = None;
            for &vertex in vertices {
                let offset = self.positions[vertex] - origin;
                let along = offset.dot(direction);
                let off_line = (offset - direction * along).length();
                if off_line > 4.0 * tau * (1.0 + along.abs() / baseline) {
                    continue;
                }
                if low.is_none_or(|(t, v)| along < t || (along == t && vertex < v)) {
                    low = Some((along, vertex));
                }
                if high.is_none_or(|(t, v)| along > t || (along == t && vertex < v)) {
                    high = Some((along, vertex));
                }
            }
            let (Some((t0, v0)), Some((t1, v1))) = (low, high) else {
                break;
            };
            if t1 - t0 <= baseline {
                break;
            }
            baseline = t1 - t0;
            direction = (self.positions[v1] - self.positions[v0]).get_normal();
        }
        canonical_direction(direction)
    }

    /// Judges `arc` of `section` along `axis` by the tests in the header: the fit, or why it
    /// fails (the outer `Result` carries only cancellation).
    async fn accept_arc<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        facets: &Facets<'_>,
        section: &Section,
        arc: &Arc,
        axis: Vector3,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<Result<CylinderFit, FeatureError>, FeatureError> {
        let count = section.points.len();
        let arc_points: Vec<(f64, f64)> = (arc.from..arc.to)
            .map(|i| section.points[i % count])
            .collect();
        let facet_count = if arc.closed {
            count
        } else {
            arc_points.len() - 1
        };
        let arc_facets: Vec<usize> = (arc.from..arc.from + facet_count)
            .map(|i| section.facets[i % section.facets.len()])
            .collect();
        let Some((cx, cy, radius)) = fit_circle_2d(&arc_points) else {
            return Ok(Err(FeatureError::TooNarrow));
        };
        let tau = self.cylinder_tolerance(
            arc_facets
                .iter()
                .flat_map(|&f| facets.list[f].vertices.iter().copied()),
        );
        let outward = facet_side(facets, section, arc.from, (cx, cy), axis);
        // A5's tilt on the arc's own facets first: an arc of facets leaning off the axis lies on
        // a surface that curves along the axis too, whatever its ends look like.
        let tilt_limit = libm::sin(CYLINDER_TILT_DEGREES.to_radians());
        // a surface leaning off the axis is curved two ways only where it bends two ways (a
        // ball); one that bends one way (a cone) is not a cylinder
        let seed_facet = section.facets[section.seed];
        let leaning = |two_ways: bool| {
            if two_ways {
                FeatureError::DoublyCurved
            } else {
                FeatureError::NotCylindrical {
                    deviation: f64::INFINITY,
                    tolerance: tau,
                }
            }
        };
        if arc_facets
            .iter()
            .any(|&f| facets.list[f].normal.dot(axis).abs() > tilt_limit)
        {
            let two_ways = self
                .bends_two_ways(facets, seed_facet, cancel, ui_yield)
                .await?;
            return Ok(Err(leaning(two_ways)));
        }
        // A2 and A3 on the section.
        let mut tangent_ends = 0;
        if !arc.closed {
            if facet_count < 3 {
                return Ok(Err(FeatureError::TooNarrow));
            }
            // Each arc facet's width across the axis, to judge its ends by (A3).
            let mut chord_widths = Vec::with_capacity(facet_count);
            for &f in &arc_facets {
                match self.chord(&facets.list[f], axis, tau) {
                    Some(chord) => chord_widths.push(chord.width),
                    None => return Ok(Err(FeatureError::DoublyCurved)),
                }
            }
            let widest = chord_widths.iter().copied().fold(0.0, f64::max);
            let total = section.facets.len();
            // The facets just outside the arc, when the section goes on past it.
            let (before, after) = if section.closed {
                (
                    Some((arc.from + total - 1) % total),
                    Some((arc.to - 1) % total),
                )
            } else {
                (
                    arc.from.checked_sub(1),
                    (arc.to < count).then(|| arc.to - 1),
                )
            };
            for (end, point, next) in [
                (0, arc_points[0], before),
                (1, arc_points[arc_points.len() - 1], after),
            ] {
                let kind = match next {
                    Some(i) => {
                        let facet = &facets.list[section.facets[i]];
                        let chord = self.chord(facet, axis, tau);
                        EndKind::Smooth {
                            normal: facet.normal,
                            width: chord.map_or(0.0, |c: Chord| c.width),
                        }
                    }
                    None => section.ends[end].clone(),
                };
                let last = if end == 0 { 0 } else { facet_count - 1 };
                let inside = facets.list[arc_facets[last]].normal;
                match kind {
                    EndKind::Sharp | EndKind::Border => {}
                    EndKind::Unwalked => return Ok(Err(FeatureError::DoublyCurved)),
                    EndKind::Smooth { normal, width } => {
                        let end_at = EndAt {
                            point,
                            centre: (cx, cy),
                            radius,
                            axis,
                            outward,
                            end_width: chord_widths[last],
                            widest,
                        };
                        if !tangent(inside, normal, width, &end_at, tau) {
                            // A curve that keeps turning past the arc on a surface bending two
                            // ways (a ball's) is not a cylinder ending; one turning into a flat
                            // too narrow to prove tangent, or carrying on in one direction as
                            // another curve (an ellipse), may be, and says so.
                            let turn =
                                libm::atan2(inside.cross(normal).length(), inside.dot(normal));
                            let facet_turn =
                                2.0 * libm::asin((end_at.end_width / (2.0 * radius)).min(1.0));
                            if turn > 0.75 * facet_turn
                                && self
                                    .bends_two_ways(facets, seed_facet, cancel, ui_yield)
                                    .await?
                            {
                                return Ok(Err(FeatureError::DoublyCurved));
                            }
                            return Ok(Err(FeatureError::EndNotTangent));
                        }
                        tangent_ends += 1;
                    }
                }
            }
            if arc_points.len() + tangent_ends < 6 {
                return Ok(Err(FeatureError::TooNarrow));
            }
        } else if count < 11 {
            return Ok(Err(FeatureError::TooNarrow));
        }
        // Grow along the axis over faces whose facets are chords of this circle.
        let join_cos = cylinder_join_cosine();
        let seeds: Vec<usize> = arc_facets
            .iter()
            .flat_map(|&f| facets.list[f].faces.clone())
            .collect();
        let on_circle = |q: (f64, f64)| {
            let (dx, dy) = (q.0 - cx, q.1 - cy);
            ((dx * dx + dy * dy).sqrt() - radius).abs()
        };
        let mut grown_facets: Vec<usize> = arc_facets.clone();
        let along_circle = |from: usize, other: usize, _| {
            let (Ok(from_normal), Ok(normal)) = (self.face_normal(from), self.face_normal(other))
            else {
                return false;
            };
            if from_normal.dot(normal) < join_cos || normal.dot(axis).abs() > tilt_limit {
                return false;
            }
            let Ok(index) = facets.of(other) else {
                return false;
            };
            let Some(chord) = self.chord(&facets.list[index], axis, tau) else {
                return false;
            };
            let fits = chord.ends.iter().all(|&end| on_circle(end) <= tau);
            if fits && !grown_facets.contains(&index) {
                grown_facets.push(index);
            }
            fits
        };
        let faces = self
            .grow_across(&seeds, cancel, false, along_circle, ui_yield)
            .await?;
        // A1 and A5 on the whole region.
        let tau = self.cylinder_tolerance(
            faces
                .iter()
                .filter_map(|&f| self.face_corners(f).ok())
                .flatten(),
        );
        let mut deviation: f64 = 0.0;
        for &index in &grown_facets {
            let Some(chord) = self.chord(&facets.list[index], axis, tau) else {
                return Ok(Err(FeatureError::NotCylindrical {
                    deviation: f64::INFINITY,
                    tolerance: tau,
                }));
            };
            for end in chord.ends {
                deviation = deviation.max(on_circle(end));
            }
        }
        if deviation > tau {
            return Ok(Err(FeatureError::NotCylindrical {
                deviation,
                tolerance: tau,
            }));
        }
        if radius > self.size {
            return Ok(Err(FeatureError::NotCylindrical {
                deviation: radius,
                tolerance: self.size,
            }));
        }
        for (step, &face) in faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            if self.face_normal(face)?.dot(axis).abs() > tilt_limit {
                let two_ways = self
                    .bends_two_ways(facets, seed_facet, cancel, ui_yield)
                    .await?;
                return Ok(Err(leaning(two_ways)));
            }
        }
        // A4: ends along the axis into smoothly joined surface need a length of a radius.
        let (low, high) = faces
            .iter()
            .filter_map(|&f| self.face_corners(f).ok())
            .flatten()
            .map(|v| self.positions[v].dot(axis))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), t| {
                (l.min(t), h.max(t))
            });
        let length = high - low;
        if length < radius && self.ends_smoothly(&faces, axis, tau) {
            let two_ways = self
                .bends_two_ways(facets, seed_facet, cancel, ui_yield)
                .await?;
            return Ok(Err(leaning(two_ways)));
        }
        let (u, v) = across(axis);
        Ok(Ok(CylinderFit {
            centre: u * cx + v * cy + axis * ((low + high) / 2.0),
            axis,
            radius,
            length,
            deviation,
            faces,
            closed: arc.closed,
            inward: outward < 0.0,
        }))
    }

    /// Whether `faces` (ascending) border, across an edge running round `axis`, a face joined
    /// to them within the join limit.
    fn ends_smoothly(&self, faces: &[usize], axis: Vector3, tau: f64) -> bool {
        let join_cos = cylinder_join_cosine();
        faces.iter().any(|&face| {
            let (Ok(corners), Ok(normal)) = (self.face_corners(face), self.face_normal(face))
            else {
                return false;
            };
            (0..3).any(|side| {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                let edge = self.positions[b] - self.positions[a];
                let length = edge.length();
                if a == b || length == 0.0 {
                    return false;
                }
                let limit = 1e-4_f64.max(4.0 * tau / length);
                if (edge.dot(axis) / length).abs() >= libm::cos(limit) {
                    return false;
                }
                self.faces_on(a, b).any(|other| {
                    faces.binary_search(&other).is_err()
                        && self
                            .face_normal(other)
                            .is_ok_and(|n| n.dot(normal) >= join_cos)
                })
            })
        })
    }
}

/// Every arc of section points on one circle that holds a run of three facets through the
/// seed, each lengthened forward then back by [`widest`]'s doubling-then-halving search to the
/// longest window whose points all stay within `tau` of the circle refitted through them;
/// repeats dropped.
fn arcs_through(section: &Section, tau: f64) -> Vec<Arc> {
    let count = section.points.len();
    let facets = section.facets.len();
    let point = |i: usize| section.points[i % count];
    let fits = |from: usize, to: usize| -> bool {
        let points: Vec<(f64, f64)> = (from..to).map(point).collect();
        fit_circle_2d(&points).is_some_and(|(cx, cy, r)| {
            points.iter().all(|&(x, y)| {
                let (dx, dy) = (x - cx, y - cy);
                ((dx * dx + dy * dy).sqrt() - r).abs() <= tau
            })
        })
    };
    let mut arcs: Vec<Arc> = Vec::new();
    for back in 0..3 {
        // The window's first facet, `back` before the seed's.
        let start = if section.closed {
            (section.seed + facets - back) % facets
        } else {
            match section.seed.checked_sub(back) {
                Some(start) if start + 3 <= facets => start,
                _ => continue,
            }
        };
        if !fits(start, start + 4) {
            continue;
        }
        let (mut from, mut to) = (start, start + 4);
        if section.closed {
            to = from + widest(4, count, |len| fits(from, from + len));
            if to - from >= count {
                arcs.retain(|held| !held.closed);
                if arcs.iter().all(|held| !held.closed) {
                    arcs.push(Arc {
                        from: 0,
                        to: count,
                        closed: true,
                    });
                }
                continue;
            }
            // An open arc on a closed section is not followed round past its start.
            from += count;
            to += count;
            from = to - widest(to - from, count - 1, |len| fits(to - len, to));
        } else {
            to = from + widest(to - from, count - from, |len| fits(from, from + len));
            from = to - widest(to - from, to, |len| fits(to - len, to));
        }
        if !arcs.iter().any(|held| held.from == from && held.to == to) {
            arcs.push(Arc {
                from,
                to,
                closed: false,
            });
        }
    }
    arcs
}

/// The longest window length in `held..=most` that `fits`, given that `held` fits: lengths are
/// tried doubling the step, then halved back to the last that fits, so a long arc grows in
/// O(log n) fits instead of one per point (sections run to thousands of facets). The search
/// takes a window that fails to stay failed as points are added; where a longer one would fit
/// again, the arc found is shorter and its ends sit mid-curve, beside facets of that same curve
/// rather than flats three times its facets' width, which A3 does not take for tangent: the
/// search can lose an answer but does not by itself give a wrong one.
fn widest(held: usize, most: usize, fits: impl Fn(usize) -> bool) -> usize {
    let mut good = held;
    let mut step = 1;
    // The shortest length known not to fit (or one past the most allowed).
    let mut bad = most + 1;
    while good < most {
        let next = (good + step).min(most);
        if fits(next) {
            good = next;
            step *= 2;
        } else {
            bad = next;
            break;
        }
    }
    while bad - good > 1 {
        let mid = good + (bad - good) / 2;
        if fits(mid) {
            good = mid;
        } else {
            bad = mid;
        }
    }
    good
}

/// +1 when the facets of the arc face away from the circle's centre (a boss), -1 toward it (a
/// hole), judged at facet `index` of the section.
fn facet_side(
    facets: &Facets<'_>,
    section: &Section,
    index: usize,
    centre: (f64, f64),
    axis: Vector3,
) -> f64 {
    let count = section.points.len();
    let a = section.points[index % count];
    let b = section.points[(index + 1) % count];
    let mid = ((a.0 + b.0) / 2.0 - centre.0, (a.1 + b.1) / 2.0 - centre.1);
    let normal = facets.list[section.facets[index % section.facets.len()]].normal;
    let (u, v) = across(axis);
    if normal.dot(u) * mid.0 + normal.dot(v) * mid.1 >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// Where an arc ends: its last section point on the circle of `radius` round `centre` across
/// `axis`, and which way its facets face (+1 away from the centre).
struct EndAt {
    point: (f64, f64),
    centre: (f64, f64),
    radius: f64,
    axis: Vector3,
    outward: f64,
    /// The width across the axis of the arc's facet at this end.
    end_width: f64,
    /// The widest of the arc's facets across the axis.
    widest: f64,
}

/// Whether the facet of `normal`, `width` wide across the axis, just past the arc's last facet
/// (of normal `inside`) meets the circle at the arc's end as a tangent flat. Each test stands
/// on the facets' own sizes, not on how small `tau` is:
/// - the flat is at least [`TANGENT_FLAT_WIDTHS`] times as wide as the arc's widest facet, so a
///   narrow facet of a curve that keeps turning (an ellipse, a change of radius) never counts;
/// - the turn into it is about half the arc's end facet's own turn (`φ`, from that facet's
///   chord), as a tangent flat's is, where a curve carrying on turns a whole `φ`: the turn lies
///   within `limit` plus the flat's slope uncertainty (`2 tau` over its width) of `φ/2`, and
///   that window stays under `φ/4`, the midpoint of the gap, or the end refuses. The end facet's
///   own slope term (`2 tau` over its width) is left out: at the full `tau` it refused every
///   finely divided rounding on the bed (64 segments), and the width rule above already keeps
///   a curve that carries on from passing as tangent;
/// - its normal is along the circle's radius at the arc's end, within `limit`: 0.1 degrees, or
///   `8 tau` over its width when that is larger.
fn tangent(inside: Vector3, normal: Vector3, width: f64, end: &EndAt, tau: f64) -> bool {
    if width <= 0.0 || end.radius <= 0.0 || end.end_width <= 0.0 {
        return false;
    }
    if width < TANGENT_FLAT_WIDTHS * end.widest {
        return false;
    }
    let limit = TANGENT_DEGREES.to_radians().max(8.0 * tau / width);
    let window = limit + 2.0 * tau / width;
    let facet_turn = 2.0 * libm::asin((end.end_width / (2.0 * end.radius)).min(1.0));
    if window >= facet_turn / 4.0 {
        return false;
    }
    let turn = libm::atan2(inside.cross(normal).length(), inside.dot(normal));
    if (turn - facet_turn / 2.0).abs() > window {
        return false;
    }
    let (u, v) = across(end.axis);
    let flat = (normal.dot(u), normal.dot(v));
    let flat_length = (flat.0 * flat.0 + flat.1 * flat.1).sqrt();
    if flat_length == 0.0 {
        return false;
    }
    let radial = (
        end.outward * (end.point.0 - end.centre.0) / end.radius,
        end.outward * (end.point.1 - end.centre.1) / end.radius,
    );
    let cos = (flat.0 * radial.0 + flat.1 * radial.1) / flat_length;
    cos >= libm::cos(limit)
}
