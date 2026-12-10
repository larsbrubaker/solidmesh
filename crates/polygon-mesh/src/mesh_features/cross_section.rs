//! The cross-section of a faceted cylinder, which `cylinder.rs` measures. A facet is a run of
//! connected faces on one plane: each face's corners within 16 `f32` units in the last place of
//! the plane of the face it joins, and its normal turned from that face's by no more than three
//! units in the last place over each face's least height (what rounding can do). The facets are
//! found for the whole mesh on the first question, or up front (`prepare_cylinders`, with a form
//! that offers the UI its turn as it goes), and kept beside it (`FacetTable`), so a pick
//! under the pointer costs only its own walk. Seen along a cylinder's axis, each facet
//! of its wall collapses onto one chord of the circle, whose two ends are the facet's ruling
//! lines. From the picked face's facet the cross-section is walked both ways, across edges
//! parallel to the axis, to the next facet turning the same way by at most
//! [`CYLINDER_JOIN_DEGREES`](super::CYLINDER_JOIN_DEGREES): the ordered facets and the section
//! points between them, and why each end stopped.

use super::solve::across;
use super::{
    check_cancel, cylinder_join_cosine, finish_now, offer_turn, FeatureError, MeshFeatures,
    FACES_PER_YIELD, NO_YIELD,
};
use crate::CancelToken;
use solidmesh_math::Vector3;
use std::future::Future;

/// Connected faces on one plane.
#[derive(Debug, Clone)]
pub(super) struct Facet {
    /// The faces, ascending.
    pub faces: Vec<usize>,
    /// The distinct welded corners, ascending.
    pub vertices: Vec<usize>,
    pub normal: Vector3,
}

/// A facet seen along an axis: one chord of the cross-section.
#[derive(Debug, Clone)]
pub(super) struct Chord {
    /// The section points at the chord's two ends, in the plane across the axis.
    pub ends: [(f64, f64); 2],
    /// The facet's corners at each end (on its ruling lines).
    pub end_vertices: [Vec<usize>; 2],
    /// The chord's length.
    pub width: f64,
}

/// Why a walk round the cross-section stopped at one end.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum EndKind {
    /// The surface turns more than the join limit there.
    Sharp,
    /// The surface ends there (an open border).
    Border,
    /// The surface carries on smoothly into a facet that is not the next facet of this
    /// section: its normal and its width across the axis.
    Smooth { normal: Vector3, width: f64 },
    /// The walk took as many steps as it was allowed; the section may go on.
    Unwalked,
}

/// The cross-section walked from the picked facet.
#[derive(Debug, Clone)]
pub(super) struct Section {
    /// The facets in order round the section (indices into the facet cache).
    pub facets: Vec<usize>,
    /// The section points: facet `i` runs from point `i` to point `i + 1` (to point 0 after the
    /// last when closed).
    pub points: Vec<(f64, f64)>,
    /// The position of the picked facet in `facets`.
    pub seed: usize,
    pub closed: bool,
    /// Why the section stopped before its first facet and after its last (unused when closed).
    pub ends: [EndKind; 2],
}

/// Every facet of a mesh, found once ([`MeshFeatures::facet_table`]) and kept beside it.
#[derive(Debug, Clone)]
pub(crate) struct FacetTable {
    /// Each face's facet, [`NO_FACET`] for a face of no area.
    of_face: Vec<usize>,
    list: Vec<Facet>,
}

/// The facet of a face that has none (no area, or a missing corner).
const NO_FACET: usize = usize::MAX;

/// The mesh's facets, as the cylinder search reads them.
pub(super) struct Facets<'a> {
    of_face: &'a [usize],
    pub list: &'a [Facet],
}

impl<'a> Facets<'a> {
    pub fn new(table: &'a FacetTable) -> Self {
        Self {
            of_face: &table.of_face,
            list: &table.list,
        }
    }

    /// The index of the facet holding `face`.
    pub fn of(&self, face: usize) -> Result<usize, FeatureError> {
        match self.of_face.get(face) {
            None => Err(FeatureError::NoSuchFace(face)),
            Some(&NO_FACET) => Err(FeatureError::DegenerateFace(face)),
            Some(&index) => Ok(index),
        }
    }
}

impl MeshFeatures {
    /// The mesh's facets, found on the first call (in face order, so the same every time) and
    /// kept for every later one; stops with [`FeatureError::Cancelled`] once `cancel` is set,
    /// keeping nothing.
    pub(super) fn facet_table(&self, cancel: &CancelToken) -> Result<&FacetTable, FeatureError> {
        finish_now(self.facet_table_async(cancel, NO_YIELD))
    }

    /// Finds the facets [`MeshFeatures::cylinder`] walks now rather than on its first call, so a
    /// host can find them off its UI's frame and every pick costs the same. Answers
    /// [`FeatureError::Cancelled`] once `cancel` is set, keeping nothing.
    pub fn prepare_cylinders(&self, cancel: &CancelToken) -> Result<(), FeatureError> {
        self.facet_table(cancel).map(|_| ())
    }

    /// [`MeshFeatures::prepare_cylinders`] for a job that hands the UI its thread back: the same
    /// facets, offering the host's `ui_yield` every [`FACES_PER_YIELD`] faces. With a
    /// `Send + Sync` yield the future is `Send`.
    pub async fn prepare_cylinders_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<(), FeatureError> {
        self.facet_table_async(cancel, ui_yield).await.map(|_| ())
    }

    pub(super) async fn facet_table_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<&FacetTable, FeatureError> {
        if let Some(table) = self.facets.get() {
            return Ok(table);
        }
        let table = self.find_facets(cancel, ui_yield).await?;
        Ok(self.facets.get_or_init(|| table))
    }

    async fn find_facets<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<FacetTable, FeatureError> {
        if cancel.is_cancelled() {
            return Err(FeatureError::Cancelled);
        }
        let count = self.corners_of.len();
        let mut of_face = vec![NO_FACET; count];
        let mut list = Vec::new();
        let mut queue = Vec::new();
        let mut step = 0;
        for seed in 0..count {
            if of_face[seed] != NO_FACET {
                continue;
            }
            let Ok(normal) = self.face_normal(seed) else {
                continue;
            };
            let index = list.len();
            of_face[seed] = index;
            queue.clear();
            queue.push(seed);
            let mut next = 0;
            while next < queue.len() {
                step += 1;
                check_cancel(step, cancel)?;
                if step.is_multiple_of(FACES_PER_YIELD) {
                    offer_turn(ui_yield, cancel).await?;
                }
                let face = queue[next];
                next += 1;
                let Ok(corners) = self.face_corners(face) else {
                    continue;
                };
                for side in 0..3 {
                    let (a, b) = (corners[side], corners[(side + 1) % 3]);
                    if a == b {
                        continue;
                    }
                    for other in self.faces_on(a, b) {
                        if of_face[other] == NO_FACET && self.one_facet(face, other) {
                            of_face[other] = index;
                            queue.push(other);
                        }
                    }
                }
            }
            let mut faces = queue.clone();
            faces.sort_unstable();
            let mut vertices: Vec<usize> = faces
                .iter()
                .filter_map(|&f| self.face_corners(f).ok())
                .flatten()
                .collect();
            vertices.sort_unstable();
            vertices.dedup();
            list.push(Facet {
                faces,
                vertices,
                normal,
            });
        }
        Ok(FacetTable { of_face, list })
    }

    /// Whether face `other` lies on face `from`'s plane: every corner within
    /// [`CYLINDER_ULPS`] units in the last place of it, and the two normals no further apart
    /// than `f32` rounding can turn them (three units in the last place over each face's
    /// least height), so a narrow face turned a fraction of a degree, whose corners a distance
    /// test far from the origin would still pass, is a facet of its own.
    fn one_facet(&self, from: usize, other: usize) -> bool {
        let (Ok(from_normal), Ok(normal)) = (self.face_normal(from), self.face_normal(other))
        else {
            return false;
        };
        let (Ok(from_corners), Ok(corners)) = (self.face_corners(from), self.face_corners(other))
        else {
            return false;
        };
        let points: Vec<Vector3> = from_corners
            .iter()
            .chain(corners.iter())
            .map(|&v| self.positions[v])
            .collect();
        let unit = self.rounding_at(&points, 1.0);
        let turn_limit =
            3.0 * unit * (1.0 / self.least_height(from) + 1.0 / self.least_height(other));
        from_normal.dot(normal) > 0.0
            && from_normal.cross(normal).length() <= turn_limit
            && self.on_face_plane(from, other, CYLINDER_ULPS)
    }

    /// The least height of face `face` (twice its area over its longest side), 0 for none.
    fn least_height(&self, face: usize) -> f64 {
        let Ok([a, b, c]) = self.face_corners(face) else {
            return 0.0;
        };
        let p = &self.positions;
        let longest = (p[b] - p[a])
            .length()
            .max((p[c] - p[b]).length())
            .max((p[a] - p[c]).length());
        if longest == 0.0 {
            return 0.0;
        }
        (p[b] - p[a]).cross(p[c] - p[a]).length() / longest
    }
}

/// One way round a cross-section: each facet reached with its far section point, why the walk
/// stopped, and whether it came back to where it began.
type Walk = (Vec<(usize, (f64, f64))>, EndKind, bool);

/// How many units in the last place of the largest coordinate the cylinder's tests allow.
pub(super) const CYLINDER_ULPS: f64 = 16.0;

impl MeshFeatures {
    /// How far `f32` rounding can move the corners `vertices`: [`CYLINDER_ULPS`] units in the
    /// last place at their largest coordinate, at least a trillionth of the mesh's size.
    pub(super) fn cylinder_tolerance(&self, vertices: impl Iterator<Item = usize>) -> f64 {
        let magnitude = vertices
            .map(|v| {
                let p = self.positions[v];
                p.x.abs().max(p.y.abs()).max(p.z.abs())
            })
            .fold(0.0, f64::max);
        (CYLINDER_ULPS * f64::from(f32::EPSILON) * magnitude).max(self.size * 1e-12)
    }

    /// `facet` seen along unit `axis`, when its corners all lie within `tau` of one chord. The
    /// chord's line runs through its two extreme section points, so a facet's normal (good only
    /// to the rounding over one small face) never tilts it.
    pub(super) fn chord(&self, facet: &Facet, axis: Vector3, tau: f64) -> Option<Chord> {
        let flat = facet.normal - axis * facet.normal.dot(axis);
        if flat.length_squared() == 0.0 {
            return None;
        }
        let along = axis.cross(flat.get_normal());
        let (u, v) = across(axis);
        let rough = (along.dot(u), along.dot(v));
        let at = |vertex: usize| {
            let p = self.positions[vertex];
            (p.dot(u), p.dot(v))
        };
        let order = |q: (f64, f64)| q.0 * rough.0 + q.1 * rough.1;
        let mut low = (f64::INFINITY, *facet.vertices.first()?);
        let mut high = (f64::NEG_INFINITY, low.1);
        for &vertex in &facet.vertices {
            let t = order(at(vertex));
            if t < low.0 {
                low = (t, vertex);
            }
            if t > high.0 {
                high = (t, vertex);
            }
        }
        let (start, end) = (at(low.1), at(high.1));
        let (dx, dy) = (end.0 - start.0, end.1 - start.1);
        let width = (dx * dx + dy * dy).sqrt();
        if width <= tau {
            return None;
        }
        let direction = (dx / width, dy / width);
        let mut ends: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
        for &vertex in &facet.vertices {
            let q = at(vertex);
            let (ox, oy) = (q.0 - start.0, q.1 - start.1);
            if (ox * direction.1 - oy * direction.0).abs() > tau {
                return None;
            }
            let t = ox * direction.0 + oy * direction.1;
            if t.abs() <= tau {
                ends[0].push(vertex);
            } else if (t - width).abs() <= tau {
                ends[1].push(vertex);
            }
        }
        Some(Chord {
            ends: [start, end],
            end_vertices: ends,
            width,
        })
    }

    /// The cross-section along unit `axis` from facet `seed` (an index into `facets`), when the
    /// seed's facet is a chord along it, walked at most `limit` facets each way.
    pub(super) fn walk_section(
        &self,
        facets: &Facets<'_>,
        seed: usize,
        axis: Vector3,
        tau: f64,
        limit: usize,
        cancel: &CancelToken,
    ) -> Result<Option<Section>, FeatureError> {
        let Some(seed_chord) = self.chord(&facets.list[seed], axis, tau) else {
            return Ok(None);
        };
        // Walk from the chord's far end, then from its near end.
        let (forward, forward_end, closed) =
            self.walk_one_way(facets, seed, &seed_chord, 1, axis, tau, limit, cancel)?;
        if closed {
            let mut points = vec![seed_chord.ends[0], seed_chord.ends[1]];
            let mut order = vec![seed];
            for (facet, far) in &forward {
                order.push(*facet);
                points.push(*far);
            }
            // The last far point is the seed's near end again.
            points.pop();
            return Ok(Some(Section {
                facets: order,
                points,
                seed: 0,
                closed: true,
                ends: [EndKind::Border, EndKind::Border],
            }));
        }
        let (backward, backward_end, _) =
            self.walk_one_way(facets, seed, &seed_chord, 0, axis, tau, limit, cancel)?;
        let mut order: Vec<usize> = backward.iter().rev().map(|(facet, _)| *facet).collect();
        let mut points: Vec<(f64, f64)> = backward.iter().rev().map(|(_, far)| *far).collect();
        let seed_at = order.len();
        order.push(seed);
        points.push(seed_chord.ends[0]);
        points.push(seed_chord.ends[1]);
        for (facet, far) in &forward {
            order.push(*facet);
            points.push(*far);
        }
        Ok(Some(Section {
            facets: order,
            points,
            seed: seed_at,
            closed: false,
            ends: [backward_end, forward_end],
        }))
    }

    /// The facets and their far section points from `seed` out of its chord's end `side`; why
    /// the walk stopped, and whether it came back to the seed.
    #[allow(clippy::too_many_arguments)]
    fn walk_one_way(
        &self,
        facets: &Facets<'_>,
        seed: usize,
        seed_chord: &Chord,
        side: usize,
        axis: Vector3,
        tau: f64,
        limit: usize,
        cancel: &CancelToken,
    ) -> Result<Walk, FeatureError> {
        let join_cos = cylinder_join_cosine();
        let mut found = Vec::new();
        let (mut current, mut chord, mut out) = (seed, seed_chord.clone(), side);
        let mut turn_sign = 0.0;
        for step in 0..limit {
            check_cancel(step, cancel)?;
            let (next_face, kind) =
                self.across_ruling(facets, current, &chord.end_vertices[out], axis, tau);
            let Some(next_face) = next_face else {
                return Ok((found, kind, false));
            };
            let next = facets.of(next_face)?;
            let (from_normal, to_normal) = (facets.list[current].normal, facets.list[next].normal);
            let width_of = |chord: Option<&Chord>| chord.map_or(0.0, |c| c.width);
            let smooth = |facets: &Facets<'_>| {
                let chord = self.chord(&facets.list[next], axis, tau);
                EndKind::Smooth {
                    normal: facets.list[next].normal,
                    width: width_of(chord.as_ref()),
                }
            };
            if from_normal.dot(to_normal) < join_cos {
                return Ok((found, EndKind::Sharp, false));
            }
            let sign = from_normal.cross(to_normal).dot(axis);
            if sign == 0.0 || (turn_sign != 0.0 && sign * turn_sign < 0.0) {
                return Ok((found, smooth(facets), false));
            }
            turn_sign = sign;
            if next == seed {
                return Ok((found, EndKind::Border, true));
            }
            let Some(next_chord) = self.chord(&facets.list[next], axis, tau) else {
                return Ok((found, smooth(facets), false));
            };
            let point = chord.ends[out];
            let near = |q: (f64, f64)| {
                let (dx, dy) = (q.0 - point.0, q.1 - point.1);
                (dx * dx + dy * dy).sqrt() <= tau
            };
            let Some(joined) = (0..2).find(|&end| near(next_chord.ends[end])) else {
                return Ok((found, smooth(facets), false));
            };
            if found.iter().any(|(facet, _)| *facet == next) {
                return Ok((found, smooth(facets), false));
            }
            out = 1 - joined;
            found.push((next, next_chord.ends[out]));
            current = next;
            chord = next_chord;
        }
        Ok((found, EndKind::Unwalked, false))
    }

    /// The face across an edge parallel to `axis` between two of `end_vertices` from facet
    /// `facet`, or why there is none.
    fn across_ruling(
        &self,
        facets: &Facets<'_>,
        facet: usize,
        end_vertices: &[usize],
        axis: Vector3,
        tau: f64,
    ) -> (Option<usize>, EndKind) {
        let mut border = false;
        let mut found: Option<usize> = None;
        for &face in &facets.list[facet].faces {
            let Ok(corners) = self.face_corners(face) else {
                continue;
            };
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                if a == b
                    || end_vertices.binary_search(&a).is_err()
                    || end_vertices.binary_search(&b).is_err()
                {
                    continue;
                }
                let edge = self.positions[b] - self.positions[a];
                let length = edge.length();
                let limit = 1e-4_f64.max(4.0 * tau / length);
                if edge.dot(axis).abs() / length < libm::cos(limit) {
                    continue;
                }
                let others: Vec<usize> = self.faces_on(a, b).filter(|&f| f != face).collect();
                match others.as_slice() {
                    [] => border = true,
                    [other] if facets.list[facet].faces.binary_search(other).is_err() => {
                        found = Some(found.map_or(*other, |held: usize| held.min(*other)));
                    }
                    _ => {}
                }
            }
        }
        match found {
            Some(face) => (Some(face), EndKind::Border),
            None if border => (None, EndKind::Border),
            None => (None, EndKind::Sharp),
        }
    }
}
