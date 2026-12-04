//! The chain of sharp edges through a picked edge (`MeshFeatures::edge_chain`): from the picked
//! edge it follows the sharp edges on both sides across every vertex where exactly two meet
//! without a corner (`mod.rs` holds the rule), stopping at corners, so a box's edge reads from
//! corner to corner and a finely divided hole's rim reads as one closed loop.

use super::{check_cancel, FeatureError, MeshFeatures};
use crate::CancelToken;
use solidmesh_math::Vector3;

/// A run of sharp edges, in order along it.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeChain {
    /// The welded vertices along the chain; a closed chain does not repeat its first vertex.
    pub vertices: Vec<usize>,
    /// The vertices' positions, in the same order.
    pub points: Vec<Vector3>,
    /// Whether the chain closes into a loop (its last vertex joins its first).
    pub closed: bool,
    /// The chain's length, the closing edge included for a loop.
    pub length: f64,
}

impl MeshFeatures {
    /// The chain of sharp edges through the edge between vertices `a` and `b` (any copies at
    /// their positions), which must be a sharp edge of the mesh. The chain starts at the end
    /// reached from `b` going back through `a`, so for an open chain `a` comes before `b`.
    pub fn edge_chain(
        &self,
        a: usize,
        b: usize,
        cancel: &CancelToken,
    ) -> Result<EdgeChain, FeatureError> {
        let (picked_a, picked_b) = (a, b);
        let (Some(a), Some(b)) = (self.weld(a), self.weld(b)) else {
            return Err(FeatureError::NoSuchEdge(picked_a, picked_b));
        };
        if a == b || self.faces_on(a, b).next().is_none() {
            return Err(FeatureError::NoSuchEdge(picked_a, picked_b));
        }
        if !self.is_sharp(a, b) {
            return Err(FeatureError::NotSharp(picked_a, picked_b));
        }
        let (forward, closed) = self.walk(a, b, cancel)?;
        let mut vertices = if closed {
            forward
        } else {
            let (mut backward, _) = self.walk(b, a, cancel)?;
            // `backward` runs b, a and on past a; reversed it ends a, b, which `forward` starts
            // with.
            backward.reverse();
            backward.truncate(backward.len().saturating_sub(2));
            let mut joined = backward;
            joined.extend(forward);
            joined
        };
        if closed {
            // Start a loop at its lowest vertex so the same loop reads the same from any pick.
            if let Some(lowest) = (0..vertices.len()).min_by_key(|&i| vertices[i]) {
                vertices.rotate_left(lowest);
            }
        }
        let points: Vec<Vector3> = vertices.iter().map(|&v| self.positions[v]).collect();
        let mut length = 0.0;
        for pair in points.windows(2) {
            length += (pair[1] - pair[0]).length();
        }
        if closed && points.len() > 1 {
            length += (points[0] - points[points.len() - 1]).length();
        }
        Ok(EdgeChain {
            vertices,
            points,
            closed,
            length,
        })
    }

    /// The vertices from `from` through `to` and on along the sharp edges until a corner, an end
    /// or `from` again; whether it came back to `from`.
    fn walk(
        &self,
        from: usize,
        to: usize,
        cancel: &CancelToken,
    ) -> Result<(Vec<usize>, bool), FeatureError> {
        let mut vertices = vec![from, to];
        let (mut previous, mut current) = (from, to);
        // Each step uses one sharp edge, so a walk can take no more steps than there are.
        for step in 0..self.sharp_edges().len() {
            check_cancel(step, cancel)?;
            if current == from {
                vertices.pop();
                return Ok((vertices, true));
            }
            if self.corners().binary_search(&current).is_ok() {
                break;
            }
            let leaving = self.sharp_edges_at(current);
            if leaving.len() != 2 {
                break;
            }
            let next = if leaving[0].1 == previous {
                leaving[1].1
            } else {
                leaving[0].1
            };
            vertices.push(next);
            (previous, current) = (current, next);
        }
        Ok((vertices, false))
    }
}
