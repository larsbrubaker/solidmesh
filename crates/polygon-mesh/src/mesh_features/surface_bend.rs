//! How the surface round a picked face's facet bends, for [`MeshFeatures::cylinder`]
//! (`cylinder.rs`): whether the facet is a flat beside rounds rather than a facet of one, and
//! whether the surface there bends two ways at once (a ball), which is why no axis fits.
//!
//! A facet of a round is about as wide, across the edge it shares with each smoothly joined
//! neighbour, as that neighbour: a polygon's sides are alike. A flat beside rounds (a rounded
//! box's side, a slot's straight side) is many times wider than every round facet it joins, so
//! it is a flat, never the round beside it nor a surface curved two ways
//! ([`FLAT_WIDER`]). Each smoothly joined neighbouring facet is measured once, so the cost is the
//! facet's size and its neighbours'.
//!
//! A facet is flat, so the surface bends only across its border: each border edge turns it by
//! the angle to the smoothly joined face beyond, about the edge's own direction, along the edge's
//! length. Summed over the border as a tensor, the directions within the facet's plane it bends
//! about most and least come out as the tensor's two eigenvalues there; the surface bends two
//! ways when the lesser is at least [`TWO_WAYS_SHARE`] of the greater. Weighing each turn by its
//! edge's length keeps it to what is near: a long strip of a rounded edge meets a box's corner
//! patch only at its short ends.

use super::cross_section::Facets;
use super::solve::across;
use super::{check_cancel, cylinder_join_cosine, pace, FeatureError, MeshFeatures};
use crate::CancelToken;
use solidmesh_math::Vector3;
use std::future::Future;

/// How strongly, as a share of the way it bends most, a surface must bend the other way round
/// the seed's facet to bend two ways: a ball bends both ways alike (a share near 1); a
/// rounded edge turns into a box's corner patch only at its short ends (a share under a
/// tenth), and a pipe bent round a wide ring bends along it far less than round it.
const TWO_WAYS_SHARE: f64 = 0.3;

/// How many times wider than every round facet it joins smoothly, across the edge they share, a
/// facet must be to be a flat beside rounds. A round's facets are alike (an even one's equal, a
/// stretched one's a little apart); a flat beside a rounding is tens of times its facets' width.
const FLAT_WIDER: f64 = 3.0;

impl MeshFeatures {
    /// Whether the seed's facet is a flat beside rounds: it joins at least one facet smoothly, and
    /// across the edge each such facet shares with it, the seed's facet is more than
    /// [`FLAT_WIDER`] times as wide as that facet.
    pub(super) async fn flat_beside_rounds<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        facets: &Facets<'_>,
        seed_facet: usize,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<bool, FeatureError> {
        let join_cos = cylinder_join_cosine();
        let seed = &facets.list[seed_facet];
        // each smoothly joined neighbouring facet once, with the direction of an edge it shares
        let mut joined: Vec<(usize, Vector3)> = Vec::new();
        for (step, &face) in seed.faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            let Ok(corners) = self.face_corners(face) else {
                continue;
            };
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                let (Some(from), Some(to)) = (self.position(a), self.position(b)) else {
                    continue;
                };
                if from == to {
                    continue;
                }
                for other in self.faces_on(a, b) {
                    let Ok(facet) = facets.of(other) else {
                        continue;
                    };
                    if facet == seed_facet
                        || facets.list[facet].normal.dot(seed.normal) < join_cos
                        || joined.iter().any(|&(held, _)| held == facet)
                    {
                        continue;
                    }
                    joined.push((facet, (to - from).get_normal()));
                }
            }
        }
        if joined.is_empty() {
            return Ok(false);
        }
        for (step, &(facet, edge)) in joined.iter().enumerate() {
            check_cancel(step, cancel)?;
            let other = &facets.list[facet];
            let width = |vertices: &[usize], across: Vector3| {
                let along = vertices
                    .iter()
                    .filter_map(|&v| self.position(v))
                    .map(|p| p.dot(across));
                let (low, high) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| {
                    (l.min(x), h.max(x))
                });
                high - low
            };
            let own = width(&seed.vertices, seed.normal.cross(edge).get_normal());
            let theirs = width(&other.vertices, other.normal.cross(edge).get_normal());
            if own <= FLAT_WIDER * theirs {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether the surface round the seed's facet bends about two directions at once. A facet is
    /// flat, so the surface bends only across its border: each border edge turns it by the angle
    /// `turn` to the smoothly joined face beyond, about the edge's own direction `e`, along the
    /// edge's length `l`. Summed as `turn * l * e e^T` over the border (the surface's bending
    /// round the facet, as a tensor), the two directions within the facet's plane it bends about
    /// most and least come out as the tensor's two eigenvalues there; the surface bends two ways
    /// when the lesser is at least [`TWO_WAYS_SHARE`] of the greater. Weighing each turn by its
    /// edge's length keeps it to what is near: a long strip of a rounded edge meets a box's
    /// corner patch only at its short ends. Each face of the facet is looked at once, so the
    /// cost is the facet's size.
    pub(super) async fn bends_two_ways<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        facets: &Facets<'_>,
        seed_facet: usize,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<bool, FeatureError> {
        let join_cos = cylinder_join_cosine();
        let seed = &facets.list[seed_facet];
        let (u, v) = across(seed.normal);
        // the tensor within the facet's plane: [uu, uv; uv, vv]
        let (mut uu, mut uv, mut vv) = (0.0, 0.0, 0.0);
        for (step, &face) in seed.faces.iter().enumerate() {
            pace(step, cancel, ui_yield).await?;
            let Ok(corners) = self.face_corners(face) else {
                continue;
            };
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                let (Some(from), Some(to)) = (self.position(a), self.position(b)) else {
                    continue;
                };
                let edge = to - from;
                let length = edge.length();
                if length == 0.0 {
                    continue;
                }
                for other in self.faces_on(a, b) {
                    if facets.of(other).ok() == Some(seed_facet) {
                        continue;
                    }
                    let Ok(normal) = self.face_normal(other) else {
                        continue;
                    };
                    let cos = normal.dot(seed.normal);
                    if cos < join_cos {
                        continue;
                    }
                    let turn = libm::atan2(normal.cross(seed.normal).length(), cos);
                    let (eu, ev) = (edge.dot(u) / length, edge.dot(v) / length);
                    let weight = turn * length;
                    uu += weight * eu * eu;
                    uv += weight * eu * ev;
                    vv += weight * ev * ev;
                }
            }
        }
        let middle = (uu + vv) / 2.0;
        let spread = libm::sqrt(((uu - vv) / 2.0) * ((uu - vv) / 2.0) + uv * uv);
        let (most, least) = (middle + spread, middle - spread);
        Ok(most > 0.0 && least >= TWO_WAYS_SHARE * most)
    }
}
