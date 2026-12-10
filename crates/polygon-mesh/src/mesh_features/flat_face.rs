//! The flat face round a picked triangle (`MeshFeatures::flat_face`): the connected faces on one
//! plane, never across a sharp edge; its plane, area and outline loops, and the outline's two side
//! lengths when it is a rectangle.
//!
//! "On one plane" allows only what `f32` rounding of the vertices explains: eight units in the
//! last place at the faces' largest coordinate (`plane_tolerance`), so the nearly flat first
//! facets of a finely divided rounding never join. The region grows twice: first each face must
//! lie on the plane of the face it is reached from, then on the least-squares plane through the
//! whole region's corners, regrown until it stops changing. A face more than [`FLAT_DEGREES`] off
//! the seed is never tried.

use super::solve::symmetric_eigen;
use super::{finish_now, pace, FeatureError, MeshFeatures, NO_YIELD};
use crate::CancelToken;
use solidmesh_math::Vector3;
use std::future::Future;

/// The largest angle, in degrees, between a flat face's triangles and its seed.
pub const FLAT_DEGREES: f64 = 1.0;

/// The most, in degrees, a rectangle's corner may be off a right angle however short its sides.
const SQUARE_DEGREES: f64 = 0.1;

/// The largest turn, in degrees, at an outline point that still counts as going straight on
/// (the point only divides a side).
const STRAIGHT_DEGREES: f64 = 0.01;

/// One closed outline of a flat face.
#[derive(Debug, Clone, PartialEq)]
pub struct OutlineLoop {
    /// The welded vertices round the loop, the first not repeated at the end.
    pub vertices: Vec<usize>,
    pub points: Vec<Vector3>,
    /// The loop's length.
    pub length: f64,
}

/// A flat region of a mesh.
#[derive(Debug, Clone, PartialEq)]
pub struct FlatFace {
    /// The region's faces, in ascending order.
    pub faces: Vec<usize>,
    /// The plane's unit normal, the side the faces face.
    pub normal: Vector3,
    /// The plane's offset: `normal.dot(p)` for a point `p` on it.
    pub offset: f64,
    pub area: f64,
    /// The outer outline, counterclockwise seen from the side `normal` points to.
    pub outer: OutlineLoop,
    /// The outlines of the holes in it, clockwise seen from that side, largest first.
    pub holes: Vec<OutlineLoop>,
    /// The outer outline's two side lengths, the longer first, when it is a rectangle (holes or
    /// not).
    pub rectangle: Option<[f64; 2]>,
}

impl MeshFeatures {
    /// The flat face round face `seed`.
    pub fn flat_face(&self, seed: usize, cancel: &CancelToken) -> Result<FlatFace, FeatureError> {
        finish_now(self.flat_face_async(seed, cancel, NO_YIELD))
    }

    /// [`MeshFeatures::flat_face`] for a job that hands the UI its thread back: the same face to
    /// the bit, offering the host's `ui_yield` every [`super::FACES_PER_YIELD`] faces of each loop
    /// over the region. With a `Send + Sync` yield the future is `Send`.
    pub async fn flat_face_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        seed: usize,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<FlatFace, FeatureError> {
        let seed_normal = self.face_normal(seed)?;
        let cos_limit = libm::cos(FLAT_DEGREES.to_radians());
        let near_seed = |other: usize| {
            self.face_normal(other)
                .is_ok_and(|normal| normal.dot(seed_normal) >= cos_limit)
        };
        // Pass one: each face joins when its corners lie on the plane of the face it is reached
        // from, so a run of faces that bends a little at every edge stops at the first bend.
        let mut faces = self
            .grow_across(
                &[seed],
                cancel,
                true,
                |from, other, _| near_seed(other) && self.on_face_plane(from, other, 8.0),
                ui_yield,
            )
            .await?;
        // Pass two: the plane through all the region's corners, the region grown again on it,
        // until it stops changing.
        let mut plane = self.corner_plane(&faces, seed_normal);
        for _round in 0..3 {
            let (normal, offset) = plane;
            let on_plane = |_, other: usize, _| {
                near_seed(other)
                    && self.face_corners(other).is_ok_and(|corners| {
                        let points = corners.map(|v| self.positions[v]);
                        let tau = self.plane_tolerance(&points);
                        points
                            .iter()
                            .all(|p| (normal.dot(*p) - offset).abs() <= tau)
                    })
            };
            let regrown = self
                .grow_across(&[seed], cancel, true, on_plane, ui_yield)
                .await?;
            let stable = regrown == faces;
            faces = regrown;
            plane = self.corner_plane(&faces, seed_normal);
            if stable {
                break;
            }
        }
        let (normal, offset) = plane;
        let mut area = 0.0;
        for (step, &face) in faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            area += self.face_area(face)?;
        }
        let mut loops = self.outline_loops(&faces, cancel, ui_yield).await?;
        // Outer first: the loop going round the most area the faces' way (the earliest on a
        // tie); then the holes, the largest area first (the earliest on a tie).
        let signed: Vec<f64> = loops
            .iter()
            .map(|outline| signed_area(&outline.points, normal))
            .collect();
        let mut order: Vec<usize> = (0..loops.len()).collect();
        if let Some(outer) =
            (0..loops.len()).reduce(|best, i| if signed[i] > signed[best] { i } else { best })
        {
            order.retain(|&i| i != outer);
            order.sort_by(|&l, &r| signed[r].abs().total_cmp(&signed[l].abs()).then(l.cmp(&r)));
            order.insert(0, outer);
        }
        let mut sorted: Vec<OutlineLoop> = Vec::with_capacity(loops.len());
        for index in order {
            sorted.push(std::mem::replace(
                &mut loops[index],
                OutlineLoop {
                    vertices: Vec::new(),
                    points: Vec::new(),
                    length: 0.0,
                },
            ));
        }
        let mut sorted = sorted.into_iter();
        let outer = sorted.next().ok_or(FeatureError::DegenerateFace(seed))?;
        let holes: Vec<OutlineLoop> = sorted.collect();
        let rectangle = rectangle_sides(&outer.points);
        Ok(FlatFace {
            faces,
            normal,
            offset,
            area,
            outer,
            holes,
            rectangle,
        })
    }

    /// The closed loops of the region's border edges (the sides no other face of the region
    /// shares), each followed in its faces' direction, starting from its lowest vertex.
    async fn outline_loops<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        faces: &[usize],
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<Vec<OutlineLoop>, FeatureError> {
        let mut directed: Vec<(usize, usize)> = Vec::with_capacity(faces.len() * 3);
        for (step, &face) in faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            let corners = self.face_corners(face)?;
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                if a != b {
                    directed.push((a, b));
                }
            }
        }
        let mut keys: Vec<(usize, usize)> = directed
            .iter()
            .map(|&(a, b)| (a.min(b), a.max(b)))
            .collect();
        keys.sort_unstable();
        let count = |a: usize, b: usize| {
            let key = (a.min(b), a.max(b));
            keys.partition_point(|k| *k <= key) - keys.partition_point(|k| *k < key)
        };
        let mut border: Vec<(usize, usize)> = directed
            .iter()
            .copied()
            .filter(|&(a, b)| count(a, b) == 1)
            .collect();
        border.sort_unstable();
        let mut used = vec![false; border.len()];
        let mut loops = Vec::new();
        for start in 0..border.len() {
            if used[start] {
                continue;
            }
            used[start] = true;
            let first = border[start].0;
            let mut vertices = vec![first];
            let mut current = border[start].1;
            let mut step = 0;
            while current != first {
                step += 1;
                pace(step, cancel, ui_yield).await?;
                vertices.push(current);
                let from = border.partition_point(|e| e.0 < current);
                let to = border.partition_point(|e| e.0 <= current);
                let Some(next) = (from..to).find(|&i| !used[i]) else {
                    break;
                };
                used[next] = true;
                current = border[next].1;
            }
            let points: Vec<Vector3> = vertices.iter().map(|&v| self.positions[v]).collect();
            let mut length = 0.0;
            for (i, p) in points.iter().enumerate() {
                length += (points[(i + 1) % points.len()] - *p).length();
            }
            loops.push(OutlineLoop {
                vertices,
                points,
                length,
            });
        }
        Ok(loops)
    }
}

/// The area `points` go round, counterclockwise about `normal` positive.
fn signed_area(points: &[Vector3], normal: Vector3) -> f64 {
    let Some(origin) = points.first() else {
        return 0.0;
    };
    let mut turning = Vector3::new(0.0, 0.0, 0.0);
    for i in 1..points.len().saturating_sub(1) {
        turning += (points[i] - *origin).cross(points[i + 1] - *origin);
    }
    turning.dot(normal) / 2.0
}

/// The two side lengths, the longer first, when the loop's corners (the points where it turns)
/// are four right angles.
fn rectangle_sides(points: &[Vector3]) -> Option<[f64; 2]> {
    let straight_cos = libm::cos(STRAIGHT_DEGREES.to_radians());
    let count = points.len();
    let corners: Vec<Vector3> = (0..count)
        .filter(|&i| {
            let incoming = (points[i] - points[(i + count - 1) % count]).get_normal();
            let outgoing = (points[(i + 1) % count] - points[i]).get_normal();
            incoming.dot(outgoing) < straight_cos
        })
        .map(|i| points[i])
        .collect();
    if corners.len() != 4 {
        return None;
    }
    let sides: Vec<Vector3> = (0..4).map(|i| corners[(i + 1) % 4] - corners[i]).collect();
    // How far the `f32` rounding of the vertices, at the loop's distance from the origin, can
    // move a corner.
    let magnitude = corners
        .iter()
        .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
        .fold(0.0, f64::max);
    let rounding = 8.0 * f64::from(f32::EPSILON) * magnitude;
    let shortest = sides
        .iter()
        .map(|side| side.length())
        .fold(f64::INFINITY, f64::min);
    // A right angle may be off by the turn that rounding gives the shortest side, but never by
    // more than `SQUARE_DEGREES`, so a thin parallelogram is not taken for a rectangle.
    let square_limit = (libm::sin(STRAIGHT_DEGREES.to_radians()) + rounding / shortest)
        .min(libm::sin(SQUARE_DEGREES.to_radians()));
    for i in 0..4 {
        let turn = sides[i].get_normal().dot(sides[(i + 1) % 4].get_normal());
        if turn.abs() > square_limit {
            return None;
        }
    }
    // Opposite sides agree to within the rounding of the `f32` vertices at the loop's distance
    // from the origin; each side reads as the mean of the pair.
    let lengths: Vec<f64> = sides.iter().map(|side| side.length()).collect();
    if (lengths[0] - lengths[2]).abs() > rounding || (lengths[1] - lengths[3]).abs() > rounding {
        return None;
    }
    let (first, second) = (
        (lengths[0] + lengths[2]) / 2.0,
        (lengths[1] + lengths[3]) / 2.0,
    );
    Some([first.max(second), first.min(second)])
}

impl MeshFeatures {
    /// How far off a plane `f32` rounding can put points with coordinates as large as
    /// `points`' largest: eight units in the last place there, at least a trillionth of the
    /// mesh's size.
    pub(crate) fn plane_tolerance(&self, points: &[Vector3]) -> f64 {
        self.rounding_at(points, 8.0)
    }

    /// `ulps` units in the last place of `f32` at `points`' largest coordinate, at least a
    /// trillionth of the mesh's size.
    pub(crate) fn rounding_at(&self, points: &[Vector3], ulps: f64) -> f64 {
        let magnitude = points
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
            .fold(0.0, f64::max);
        (ulps * f64::from(f32::EPSILON) * magnitude).max(self.size * 1e-12)
    }

    /// Whether every corner of face `other` lies on the plane of face `from`, within `ulps`
    /// units in the last place at the two faces' largest coordinate ([`Self::rounding_at`]).
    pub(crate) fn on_face_plane(&self, from: usize, other: usize, ulps: f64) -> bool {
        let (Ok(normal), Ok(base), Ok(corners)) = (
            self.face_normal(from),
            self.face_corners(from),
            self.face_corners(other),
        ) else {
            return false;
        };
        let points: Vec<Vector3> = base
            .iter()
            .chain(corners.iter())
            .map(|&v| self.positions[v])
            .collect();
        let tau = self.rounding_at(&points, ulps);
        let origin = self.positions[base[0]];
        corners
            .iter()
            .all(|&v| normal.dot(self.positions[v] - origin).abs() <= tau)
    }

    /// The least-squares plane through the distinct corners of `faces`, as (unit normal turned
    /// to `facing`'s side, offset).
    fn corner_plane(&self, faces: &[usize], facing: Vector3) -> (Vector3, f64) {
        let mut vertices: Vec<usize> = faces
            .iter()
            .filter_map(|&face| self.face_corners(face).ok())
            .flatten()
            .collect();
        vertices.sort_unstable();
        vertices.dedup();
        let count = vertices.len() as f64;
        let mut mean = Vector3::new(0.0, 0.0, 0.0);
        for &v in &vertices {
            mean += self.positions[v];
        }
        mean /= count.max(1.0);
        let mut spread = [[0.0; 3]; 3];
        for &v in &vertices {
            let d = self.positions[v] - mean;
            let d = [d.x, d.y, d.z];
            for i in 0..3 {
                for j in 0..3 {
                    spread[i][j] += d[i] * d[j];
                }
            }
        }
        let mut normal = symmetric_eigen(spread)[0].1.get_normal();
        if normal.dot(facing) < 0.0 {
            normal *= -1.0;
        }
        if !normal.is_valid() || normal.length_squared() == 0.0 {
            normal = facing;
        }
        (normal, normal.dot(mean))
    }
}
