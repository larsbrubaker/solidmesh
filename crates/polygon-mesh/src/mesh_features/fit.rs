//! Circles fitted to a mesh's holes: [`fit_circle`] for a closed chain of points such as a
//! hole's rim (`chain.rs` finds it), reporting how far the points stray from the circle, so a
//! caller can tell an exact primitive (its facet corners lie on the true circle and stray
//! nothing) from an approximate one. `circle_across` fits a circle to points seen along an
//! axis; `cylinder.rs` fits its section points with `solve.rs`'s `fit_circle_2d`, which both
//! stand on.

use super::solve::{across, canonical_direction, fit_circle_2d};
use super::{FeatureError, MeshFeatures};
use solidmesh_math::Vector3;

/// A circle in space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CircleFit {
    pub centre: Vector3,
    /// The unit normal of the circle's plane, its largest component positive, so a chain read
    /// either way round gives the same axis.
    pub axis: Vector3,
    pub radius: f64,
    /// The largest distance any fitted point lies from the circle.
    pub deviation: f64,
}

/// The circle through a closed chain of `points` (in order round it, at least three, not on one
/// line): the plane from the chain's turning, the circle in that plane by least squares.
pub fn fit_circle(points: &[Vector3]) -> Result<CircleFit, FeatureError> {
    if points.len() < 3 {
        return Err(FeatureError::TooFewPoints);
    }
    let count = points.len() as f64;
    let mut mean = Vector3::new(0.0, 0.0, 0.0);
    for p in points {
        mean += *p;
    }
    mean /= count;
    // The chain's turning about its mean gives its plane's normal, with the chain's sense.
    let mut turning = Vector3::new(0.0, 0.0, 0.0);
    for (i, p) in points.iter().enumerate() {
        let next = points[(i + 1) % points.len()];
        turning += (*p - mean).cross(next - mean);
    }
    if turning.length_squared() == 0.0 || !turning.is_valid() {
        return Err(FeatureError::TooFewPoints);
    }
    let axis = canonical_direction(turning.get_normal());
    let (centre, radius) = circle_across(axis, points).ok_or(FeatureError::TooFewPoints)?;
    let deviation = points
        .iter()
        .map(|p| distance_to_circle(*p, centre, axis, radius))
        .fold(0.0, f64::max);
    Ok(CircleFit {
        centre,
        axis,
        radius,
        deviation,
    })
}

impl MeshFeatures {
    /// The area of face `face`.
    pub(crate) fn face_area(&self, face: usize) -> Result<f64, FeatureError> {
        let [a, b, c] = self.face_corners(face)?;
        let p = &self.positions;
        Ok((p[b] - p[a]).cross(p[c] - p[a]).length() / 2.0)
    }
}

/// The circle best fitting `points` seen along unit `axis`: its centre (in the plane through the
/// points' mean, across the axis) and radius.
pub(super) fn circle_across(axis: Vector3, points: &[Vector3]) -> Option<(Vector3, f64)> {
    let count = points.len() as f64;
    let mut mean = Vector3::new(0.0, 0.0, 0.0);
    for p in points {
        mean += *p;
    }
    mean /= count;
    let (u, v) = across(axis);
    let flat: Vec<(f64, f64)> = points
        .iter()
        .map(|p| {
            let offset = *p - mean;
            (offset.dot(u), offset.dot(v))
        })
        .collect();
    let (x, y, radius) = fit_circle_2d(&flat)?;
    Some((mean + u * x + v * y, radius))
}

/// The distance from `p` to the circle of `radius` round `centre` across unit `axis`.
pub(super) fn distance_to_circle(p: Vector3, centre: Vector3, axis: Vector3, radius: f64) -> f64 {
    let offset = p - centre;
    let height = offset.dot(axis);
    let radial = (offset - axis * height).length() - radius;
    (height * height + radial * radial).sqrt()
}
