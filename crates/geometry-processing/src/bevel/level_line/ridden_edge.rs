//! The unpicked crease a cove RIDES: where the picked concave chain runs into a cusp, the face on
//! one side of it narrows to nothing between the chain and a convex crease nobody picked, and the
//! round has no room to land on that face. The crease stays sharp and where it is, and the round
//! lands ON it: its section is the circle of the asked radius tangent to the other face (the
//! WALL) through the crease, which stands lower and lower on the wall toward the cusp.
//!
//! This file reads that off the input mesh ([`RiddenEdges::of`]): which ends ride, along which
//! crease, and the setback at each chain vertex. `ridden_edge_band.rs` cuts the band to it and
//! reads its room, `ridden_edge_fill.rs` fills it.
//!
//! **Which crease.** An end rides where exactly two creases meet at the chain's end vertex, the
//! chain's own and one other of the opposite sense, and the face between them there is the
//! narrower of the two round that vertex. The ride follows the crease from vertex to vertex while
//! nothing else runs into it, and stops at the first chain vertex whose face is as wide as the
//! plain setback; a crease met on the way ends the ride, and what is left of the face's boundary
//! is then a foreign crease like any other, for the room to read.
//!
//! **The setback.** In the plane square to the chain at a chain vertex, the face is `w` wide and
//! opens from the wall by the angle `t`. The circle of radius `r` tangent to the wall through the
//! crease touches the wall at `h = w cos t + sqrt(w sin t (2 r - w sin t))` from the chain
//! ([`height_on_the_wall`]), which is the plain setback `r / tan(t / 2)` where `w` is, and falls to
//! nothing with `w`. The chain's field is the union of balls round it, so the setback handed to it
//! is not `h` itself but the distance from the chain vertex to the wall's rail `h`: a ball of
//! radius `h` on a ramp would reach past the rail.
//!
//! **What it declines**, leaving the pick what it comes to without the ride: a rail steeper than
//! [`STEEPEST_RAIL`], and a rail the straight run between two chain vertices leaves by more than
//! the build's chord tolerance. Both are what a face that comes to a POINT rather than a cusp
//! gives (`h` runs as the square root of the distance there, so its slope has no bound). And one
//! crease ridden from both ends whose rides stop past each other on it: round a corner of the wall
//! tighter than the face is wide, the planes square to the chain meet short of the crease, and where
//! they leave the face says nothing of where the round does.

use std::collections::HashMap;

use solidmesh_math::{ieee_math, Vector3};

use super::triangle_edges::{self, StandingMap};
use super::{chain_on_the_mesh, end_face_sense};

/// The steepest rail, as its rise over its run along the chain, a ride takes. The union of balls
/// needs a rise below 1 to have a boundary at all; at one half a ball's own touch on the rail
/// already stands half its radius along the chain from its centre, and a row square to the chain
/// no longer lands where its section says.
pub const STEEPEST_RAIL: f64 = 0.5;

/// How far under a right angle a ridden crease has to turn to be gentle, as the cosine between the
/// faces' normals: a degree. The faces of a strip run thin into a cusp, and on a part standing at an
/// angle single precision turns a face that thin by a good part of that.
pub const LEAST_GENTLENESS: f64 = 0.0175;

/// One crease ridden from a chain end.
#[derive(Debug, Clone, PartialEq)]
pub struct RiddenCrease {
    /// The crease's vertices from the chain's end on, as far as nothing else runs into it.
    pub vertices: Vec<i32>,
    /// Per crease edge, the triangle on the face the round would have landed on.
    pub near: Vec<i32>,
    /// Per crease edge, the triangle across it, on the face the round never touches.
    pub far: Vec<i32>,
    /// Where the ride stops, as (the crease edge's index, the point on it); `None` where the face
    /// never gets as wide as the plain setback.
    pub stops_at: Option<(usize, Vector3)>,
}

/// The creases one open concave chain rides at a size, and the setbacks that ride them.
#[derive(Debug, Clone, PartialEq)]
pub struct RiddenEdges {
    /// The setback at each chain vertex per unit of size.
    pub units: Vec<f64>,
    /// The ridden creases, the first end's before the last's.
    pub creases: Vec<RiddenCrease>,
    /// Whether the chain's first and last ends are cusps the round fades into.
    pub ends: [bool; 2],
    /// Whether every ridden crease stands farther off the chain than the part's seam allowance beside
    /// some chain vertex. One that does not may be the chain's own crease, doubled by a ribbon microns
    /// wide (`seam_edges`), and no far edge of a face.
    pub opens: bool,
}

/// What the reading is made on: the pick's mesh and one open chain of it.
#[derive(Clone, Copy)]
pub struct RiddenEdgeInput<'a> {
    pub positions: &'a [Vector3],
    pub indices: &'a [(i32, i32, i32)],
    pub chain: &'a [i32],
    pub is_feature_edge: &'a dyn Fn(i32, i32) -> bool,
    /// The plain setback at each chain vertex per unit of size.
    pub plain_units: &'a [f64],
    pub size: f64,
    /// The turn, in degrees, past which a chain vertex is a corner and not a facet of a curve.
    pub sharp_turn_degrees: f64,
    /// How far the rail read between chain vertices may leave the straight run.
    pub tolerance: f64,
    /// How far a crease may stand from the chain and still be the chain's own, doubled
    /// (`seam_edges`), for [`RiddenEdges::opens`].
    pub seam_epsilon: f64,
}

/// Whether the chain could ride at all: it is open, its first edge is concave, and at one of its ends
/// exactly one other crease meets it, a convex one. One pass over the triangles, to be asked before
/// anything dearer is read of a pick that may well be nowhere near a cusp.
pub fn could_ride(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    chain: &[i32],
    is_feature_edge: &dyn Fn(i32, i32) -> bool,
) -> bool {
    let (&[first, second, ..], &[.., before_last, last]) = (chain, chain) else {
        return false;
    };
    if first == last {
        return false;
    }

    let mut around = [Vec::new(), Vec::new()];
    for &t in indices {
        let corners = [t.0, t.1, t.2];
        for (end, on) in [first, last].into_iter().zip(&mut around) {
            if corners.contains(&end) {
                on.push(t);
            }
        }
    }

    // Convex or concave; `None` for an edge without its two triangles.
    let is_convex = |on: &[(i32, i32, i32)], end: i32, to: i32| {
        let mut faces = on.iter().filter(|t| [t.0, t.1, t.2].contains(&to));
        match (faces.next(), faces.next(), faces.next()) {
            (Some(&one), Some(&other), None) => {
                Some(end_face_sense::is_convex(positions, one, other, end))
            }
            _ => None,
        }
    };
    if is_convex(&around[0], first, second) != Some(false) {
        return false;
    }

    [(first, second), (last, before_last)]
        .into_iter()
        .zip(&around)
        .any(|((end, next), on)| {
            let mut others: Vec<i32> = on.iter().flat_map(|t| [t.0, t.1, t.2]).collect();
            others.sort_unstable();
            others.dedup();
            others.retain(|&v| v != end && v != next && is_feature_edge(end, v));
            matches!(others.as_slice(), &[only] if is_convex(on, end, only) == Some(true))
        })
}

/// Where the circle of radius `r` tangent to the wall through a crease `w` away touches the wall,
/// from the chain: `sine` and `cosine` are of the angle the face opens from the wall by. Only for
/// `w` up to the plain setback `r / tan(angle / 2)`, where it is that setback.
pub fn height_on_the_wall(w: f64, sine: f64, cosine: f64, r: f64) -> f64 {
    let across = w * sine;
    (w * cosine) + ieee_math::max_f64(across * ((2.0 * r) - across), 0.0).sqrt()
}

/// A face's width at one place on the chain.
struct Width {
    w: f64,
    sine: f64,
    cosine: f64,
    /// The crease edge met, and where.
    at: (usize, Vector3),
}

/// The chain read as a run of points with the wall's direction at each edge.
struct Reader<'a> {
    input: RiddenEdgeInput<'a>,
    points: Vec<Vector3>,
    /// Per chain edge, its unit direction.
    along: Vec<Vector3>,
}

impl RiddenEdges {
    /// The creases the chain rides at the size, or `None` where it rides none it can.
    pub fn of(input: RiddenEdgeInput<'_>) -> Option<RiddenEdges> {
        let chain = input.chain;
        if chain.len() < 2
            || chain[0] == chain[chain.len() - 1]
            || input.size.is_nan()
            || input.size <= 0.0
        {
            return None;
        }

        let standing = triangle_edges::standing_map(input.indices);
        let edges = chain_on_the_mesh::chain_edges(chain, false);
        let convex =
            chain_on_the_mesh::per_edge_convexity(input.positions, input.indices, &edges).ok()?;
        if convex.contains(&true) {
            return None;
        }

        let points: Vec<Vector3> = chain.iter().map(|&v| input.positions[v as usize]).collect();
        let along: Vec<Vector3> = points
            .windows(2)
            .map(|p| (p[1] - p[0]).get_normal())
            .collect();
        let reader = Reader {
            input,
            points,
            along,
        };
        let creases = creases_at_vertices(input.indices, input.is_feature_edge);
        let count = chain.len();
        let plain = |i: usize| input.plain_units[i] * input.size;
        let mut heights: Vec<f64> = (0..count).map(plain).collect();
        let mut ridden = vec![false; count];
        let mut found = RiddenEdges {
            units: Vec::new(),
            creases: Vec::new(),
            ends: [false, false],
            opens: false,
        };

        let mut opens = true;
        for last in [false, true] {
            if ridden[if last { count - 1 } else { 0 }] {
                // The other end's ride came all the way round: one crease, ridden whole.
                found.ends[usize::from(last)] = found.creases[0].vertices.last() == chain.last();
                continue;
            }

            let Some((mut crease, wall)) = reader.crease_from(&standing, &edges, &creases, last)
            else {
                continue;
            };
            let on_the_wall = reader.wall_directions(&standing, &edges, wall)?;
            // Beside every chain vertex, not only the ones ridden: a face opens slowly from a cusp, and
            // what tells it from a doubled crease is that it opens at all.
            opens &= (0..count).any(|i| {
                reader
                    .width_at_vertex(i, &on_the_wall, &crease)
                    .is_some_and(|width| width.w > input.seam_epsilon)
            });
            let mut read = Vec::new();
            for step in 0..count {
                let i = if last { count - 1 - step } else { step };
                let Some(width) = reader.width_at_vertex(i, &on_the_wall, &crease) else {
                    break;
                };
                if width.w >= plain(i) {
                    crease.stops_at = Some(width.at);
                    break;
                }
                if ridden[i] {
                    // Two rides that overlap are two creases closing on one stretch of the chain.
                    return None;
                }

                read.push((
                    i,
                    height_on_the_wall(width.w, width.sine, width.cosine, input.size),
                ));
            }
            if read.is_empty() {
                continue;
            }

            let mut of_this_ride = vec![false; count];
            for (i, height) in read {
                heights[i] = height;
                ridden[i] = true;
                of_this_ride[i] = true;
            }

            if !reader.follows_the_rail(&heights, &of_this_ride, &on_the_wall, &crease) {
                return None;
            }

            found.ends[usize::from(last)] = true;
            found.creases.push(crease);
        }

        if found.creases.is_empty() || found.rides_stop_past_each_other(input.size) {
            return None;
        }

        found.units = reader.units_for(&heights);
        found.opens = opens;
        Some(found)
    }

    /// Whether both rides follow one crease, from its two ends.
    fn rides_one_crease(&self) -> bool {
        match self.creases.as_slice() {
            [first, last] => first.vertices.iter().eq(last.vertices.iter().rev()),
            _ => false,
        }
    }

    /// Whether two rides on one crease stop past each other: the last end's stop comes before the first
    /// end's along it. Two rides stopped by one chain vertex stop at one point, which a rounding can put
    /// on either of the edges it stands between; that is no crossing.
    fn rides_stop_past_each_other(&self, size: f64) -> bool {
        let [first, last] = self.creases.as_slice() else {
            return false;
        };
        let (Some((from, stop)), Some((edge, other))) = (first.stops_at, last.stops_at) else {
            return false;
        };
        self.rides_one_crease()
            && from + edge >= first.near.len()
            && (stop - other).length() > 1e-6 * size
    }

    /// Whether a ridden crease turns by less than a right angle (past [`LEAST_GENTLENESS`]) anywhere the
    /// round rides it, up to where the ride stops: past that the round lands on the face, and how the
    /// crease turns is nothing to it. The band of a face narrower than the setback flows on over such a
    /// crease onto the face past it (`narrow_face_flow`).
    pub fn turns_gently(&self, positions: &[Vector3], indices: &[(i32, i32, i32)]) -> bool {
        let standing = triangle_edges::standing_map(indices);
        let normal =
            |t: i32| triangle_edges::normal_an_edge_reads(positions, indices, &standing, t);
        self.creases
            .iter()
            .flat_map(|crease| {
                let ridden = crease
                    .stops_at
                    .map_or(crease.near.len(), |(edge, _)| edge + 1);
                crease.near.iter().zip(&crease.far).take(ridden)
            })
            .any(|(&near, &far)| normal(near).dot(normal(far)) > LEAST_GENTLENESS)
    }

    /// The stretches of the ridden creases past where their rides stop, as points. One crease
    /// ridden from both of the chain's ends is one stretch, between the two stops.
    pub fn past_the_rides(&self, position: impl Fn(i32) -> Vector3) -> Vec<Vec<Vector3>> {
        let one_crease = self.rides_one_crease();
        let mut stretches = Vec::new();
        for crease in &self.creases[..if one_crease { 1 } else { self.creases.len() }] {
            let Some((from, at)) = crease.stops_at else {
                continue;
            };
            let mut points = vec![at];
            let other_stop = self.creases[self.creases.len() - 1]
                .stops_at
                .filter(|_| one_crease);
            match other_stop {
                // The other ride counts the crease's edges from its far end.
                Some((edge, at)) => {
                    // None between two stops at one point, whichever edges they are read on.
                    let to = crease.near.len() - edge;
                    let between = crease.vertices.get(from + 1..to).unwrap_or_default();
                    points.extend(between.iter().map(|&v| position(v)));
                    points.push(at);
                }
                None => points.extend(crease.vertices[from + 1..].iter().map(|&v| position(v))),
            }
            stretches.push(points);
        }

        stretches
    }

    /// The ridden creases as segments, whole crease edges each.
    pub fn segments(&self, positions: &[Vector3]) -> Vec<(Vector3, Vector3)> {
        self.creases
            .iter()
            .flat_map(|crease| crease.vertices.windows(2))
            .map(|edge| (positions[edge[0] as usize], positions[edge[1] as usize]))
            .collect()
    }
}

/// Each vertex's creases, as the vertices at their other ends, ascending.
fn creases_at_vertices(
    indices: &[(i32, i32, i32)],
    is_feature_edge: &dyn Fn(i32, i32) -> bool,
) -> HashMap<i32, Vec<i32>> {
    let mut at: HashMap<i32, Vec<i32>> = HashMap::new();
    for &t in indices {
        for (a, b) in triangle_edges::corners(t) {
            // Each edge once: its two triangles run it opposite ways.
            if a < b && is_feature_edge(a, b) {
                at.entry(a).or_default().push(b);
                at.entry(b).or_default().push(a);
            }
        }
    }

    for others in at.values_mut() {
        others.sort_unstable();
        others.dedup();
    }

    at
}

/// The one crease at `vertex` besides the one to `from`; `None` where there is none or a choice.
fn the_only_other(creases: &HashMap<i32, Vec<i32>>, vertex: i32, from: i32) -> Option<i32> {
    let mut others = creases.get(&vertex)?.iter().filter(|&&v| v != from);
    match (others.next(), others.next()) {
        (Some(&only), None) => Some(only),
        _ => None,
    }
}

impl Reader<'_> {
    fn position(&self, vertex: i32) -> Vector3 {
        self.input.positions[vertex as usize]
    }

    /// The crease ridden from one end, and whether the WALL is the chain's left side.
    fn crease_from(
        &self,
        standing: &StandingMap,
        edges: &[(i32, i32)],
        creases: &HashMap<i32, Vec<i32>>,
        last: bool,
    ) -> Option<(RiddenCrease, bool)> {
        let indices = self.input.indices;
        let edge = edges[if last { edges.len() - 1 } else { 0 }];
        let (end, next) = if last { (edge.1, edge.0) } else { edge };
        let first = the_only_other(creases, end, next)?;
        let (left, right) = chain_on_the_mesh::sides_of(indices, standing, edge.0, edge.1).ok()?;
        let of_left = self.fan(standing, end, next, left, first)?;
        let of_right = self.fan(standing, end, next, right, first)?;
        let wall_is_left = of_left.0 > of_right.0;
        let (opens, mut near) = if wall_is_left { of_right } else { of_left };
        if opens >= std::f64::consts::FRAC_PI_2 {
            return None;
        }

        let mut crease = RiddenCrease {
            vertices: vec![end],
            near: Vec::new(),
            far: Vec::new(),
            stops_at: None,
        };
        // The near face lies on the same hand of every edge of its boundary.
        let near_runs_out = triangle_edges::traverses(indices[near as usize], end, first);
        let (mut at, mut to) = (end, first);
        loop {
            let on = standing.get(&triangle_edges::key(at, to))?;
            let &[one, other] = on.as_slice() else {
                break;
            };
            near = if triangle_edges::traverses(indices[one as usize], at, to) == near_runs_out {
                one
            } else {
                other
            };
            let far = if near == one { other } else { one };
            if !end_face_sense::is_convex(
                self.input.positions,
                indices[near as usize],
                indices[far as usize],
                at,
            ) {
                break;
            }

            crease.vertices.push(to);
            crease.near.push(near);
            crease.far.push(far);
            if self.input.chain.contains(&to) || crease.vertices.len() > indices.len() {
                break;
            }

            let Some(after) = the_only_other(creases, to, at) else {
                break;
            };
            (at, to) = (to, after);
        }

        (!crease.near.is_empty()).then_some((crease, wall_is_left))
    }

    /// The angle round `end` from the edge to `from` to the edge to `to`, through triangle `t`,
    /// and the triangle it ends on; `None` where the walk leaves the surface.
    fn fan(
        &self,
        standing: &StandingMap,
        end: i32,
        mut from: i32,
        mut t: i32,
        to: i32,
    ) -> Option<(f64, i32)> {
        let at = self.position(end);
        let mut angle = 0.0;
        for _ in 0..self.input.indices.len() {
            let corners = self.input.indices[t as usize];
            let other = [corners.0, corners.1, corners.2]
                .into_iter()
                .find(|&v| v != end && v != from)?;
            let (a, b) = (self.position(from) - at, self.position(other) - at);
            angle += libm::atan2(a.cross(b).length(), a.dot(b));
            if other == to {
                return Some((angle, t));
            }

            t = standing
                .get(&triangle_edges::key(end, other))
                .filter(|on| on.len() == 2)?
                .iter()
                .copied()
                .find(|&on| on != t)?;
            from = other;
        }

        None
    }

    /// Per chain edge, the direction the wall leaves the chain in, square to the edge.
    fn wall_directions(
        &self,
        standing: &StandingMap,
        edges: &[(i32, i32)],
        wall_is_left: bool,
    ) -> Option<Vec<Vector3>> {
        let mut directions = Vec::with_capacity(edges.len());
        for (k, &(from, to)) in edges.iter().enumerate() {
            let (left, right) =
                chain_on_the_mesh::sides_of(self.input.indices, standing, from, to).ok()?;
            let normal = triangle_edges::normal_an_edge_reads(
                self.input.positions,
                self.input.indices,
                standing,
                if wall_is_left { left } else { right },
            );
            // The left triangle runs the edge the chain's way, so it lies to the left of it.
            let into = normal.cross(self.along[k]);
            directions.push(if wall_is_left { into } else { into * -1.0 });
        }

        Some(directions)
    }

    fn width_at_vertex(&self, i: usize, wall: &[Vector3], crease: &RiddenCrease) -> Option<Width> {
        let before = i.saturating_sub(1).min(self.along.len() - 1);
        let after = i.min(self.along.len() - 1);
        self.width_at(
            self.points[i],
            (self.along[before] + self.along[after]).get_normal(),
            wall[before] + wall[after],
            crease,
        )
    }

    /// The face's width in the plane through `point` square to `along`: the nearest crossing of
    /// the crease. The wall leaves the chain toward `wall`, read square to `along`.
    fn width_at(
        &self,
        point: Vector3,
        along: Vector3,
        wall: Vector3,
        crease: &RiddenCrease,
    ) -> Option<Width> {
        let up = (wall - (along * wall.dot(along))).get_normal();
        let mut nearest: Option<Width> = None;
        for (k, edge) in crease.vertices.windows(2).enumerate() {
            let (a, b) = (self.position(edge[0]), self.position(edge[1]));
            let (da, db) = ((a - point).dot(along), (b - point).dot(along));
            if (da > 0.0 && db > 0.0) || (da < 0.0 && db < 0.0) {
                continue;
            }

            let q = if da == db {
                a
            } else {
                a + ((b - a) * (da / (da - db)))
            };
            let w = (q - point).length();
            if nearest.as_ref().is_some_and(|best| best.w <= w) {
                continue;
            }

            let across = if w > 0.0 {
                (q - point) * (1.0 / w)
            } else {
                Vector3::ZERO
            };
            nearest = Some(Width {
                w,
                sine: up.cross(across).length(),
                cosine: up.dot(across),
                at: (k, q),
            });
        }

        nearest
    }

    /// Whether the rail read in the middle of every ridden chain edge is the straight run between
    /// its ends, and no steeper than [`STEEPEST_RAIL`].
    ///
    /// A chain edge that is one facet of a curve stands inside the curve by the facet's own rise,
    /// and near a cusp that rise is as wide as the face. So the middle is read for the widths a
    /// rise either side of the facet's: the rail has to be the straight run for one of the shapes
    /// the facets stand for, not for the flat of the facet itself.
    fn follows_the_rail(
        &self,
        heights: &[f64],
        ridden: &[bool],
        wall: &[Vector3],
        crease: &RiddenCrease,
    ) -> bool {
        let sharp = self.input.sharp_turn_degrees * std::f64::consts::PI / 180.0;
        let turn_at = |i: usize| {
            if i == 0 || i >= self.along.len() {
                return 0.0;
            }
            let (a, b) = (self.along[i - 1], self.along[i]);
            let turn = libm::atan2(a.cross(b).length(), a.dot(b));
            if turn < sharp {
                turn
            } else {
                0.0
            }
        };
        for i in 0..self.along.len() {
            if !ridden[i] && !ridden[i + 1] {
                continue;
            }

            let run = (self.points[i + 1] - self.points[i]).length();
            if (heights[i + 1] - heights[i]).abs() > STEEPEST_RAIL * run {
                return false;
            }

            let middle = (self.points[i] + self.points[i + 1]) * 0.5;
            let plain =
                0.5 * (self.input.plain_units[i] + self.input.plain_units[i + 1]) * self.input.size;
            let Some(width) = self.width_at(middle, self.along[i], wall[i], crease) else {
                continue;
            };
            let rise = run * ieee_math::max_f64(turn_at(i), turn_at(i + 1)) / 8.0;
            let rail = |w: f64| {
                if w >= plain {
                    plain
                } else {
                    height_on_the_wall(
                        ieee_math::max_f64(w, 0.0),
                        width.sine,
                        width.cosine,
                        self.input.size,
                    )
                }
            };
            let straight = 0.5 * (heights[i] + heights[i + 1]);
            if straight < rail(width.w - rise) - self.input.tolerance
                || straight > rail(width.w + rise) + self.input.tolerance
            {
                return false;
            }
        }

        true
    }

    /// The setback at each chain vertex per unit of size: its distance to the wall's rail, the
    /// rail being `heights` over the chain's own length, and never more than the plain setback.
    fn units_for(&self, heights: &[f64]) -> Vec<f64> {
        let mut at = vec![0.0];
        for i in 0..self.along.len() {
            at.push(at[i] + (self.points[i + 1] - self.points[i]).length());
        }

        let distance = |i: usize, j: usize| {
            let (x, y) = (at[j] - at[i], heights[j]);
            let (dx, dy) = (at[j + 1] - at[j], heights[j + 1] - heights[j]);
            let squared = (dx * dx) + (dy * dy);
            let t = if squared > 0.0 {
                (-((x * dx) + (y * dy)) / squared).clamp(0.0, 1.0)
            } else {
                0.0
            };
            libm::hypot(x + (dx * t), y + (dy * t))
        };
        (0..heights.len())
            .map(|i| {
                let mut nearest = heights[i];
                // Outward both ways, only as far as the rail could still be nearer.
                for j in (0..i).rev() {
                    nearest = ieee_math::min_f64(nearest, distance(i, j));
                    if at[i] - at[j] > nearest {
                        break;
                    }
                }
                for j in i..self.along.len() {
                    nearest = ieee_math::min_f64(nearest, distance(i, j));
                    if at[j + 1] - at[i] > nearest {
                        break;
                    }
                }

                ieee_math::min_f64(nearest / self.input.size, self.input.plain_units[i])
            })
            .collect()
    }
}
