//! A TinyBVH point index over saved face centroids ([`CentroidColor`]s) answering "the colour of the nearest
//! one" exactly as [`Mesh::find_nearest_centroid_color`]'s scan does, for
//! [`Mesh::restore_face_colors_from_centroids`] in `face_data.rs`: a rebuilt mesh of a hundred
//! thousand faces asks once per face, and the scan over every saved centroid made that quadratic.
//!
//! Same answer, bit for bit, as the scan:
//! - each candidate's distance is the scan's own `(point - centroid).length_squared()`;
//! - the winner is the smallest distance, ties going to the lowest saved-list index, and nothing
//!   wins unless it is under `f64::MAX` (the scan's starting best), so an empty list, or one
//!   whose every distance overflows, gives [`Mesh::UNKNOWN_FACE_COLOR`];
//! - a subtree is skipped only when its lower bound is strictly greater than the best distance
//!   so far, so an equally near centroid with a lower index is still visited. The bound is the
//!   squared gap from the point to the subtree's box, built from its members' own coordinates
//!   and summed in the same order as `length_squared`: rounding is monotonic, so it never
//!   exceeds the distance computed for any member. A NaN bound never prunes.

use solidmesh_math::{Color, Vector3};
use tinybvh_rust::double::{BoundsBvh, Bvh, Node};

use crate::face_data::CentroidColor;
use crate::mesh::Mesh;

/// Each point is a zero-extent box. The primitive IDs index the original
/// saved list so colour ties stay independent of the traversal order.
pub(crate) struct CentroidColorIndex<'a> {
    saved: &'a [CentroidColor],
    tree: Option<BoundsBvh>,
}

/// The best candidate so far, under the scan's rule.
struct Best {
    dist_sq: f64,
    index: Option<usize>,
}

impl Best {
    fn offer(&mut self, dist_sq: f64, index: usize) {
        let better = match self.index {
            None => dist_sq < self.dist_sq,
            Some(best_index) => {
                dist_sq < self.dist_sq || (dist_sq == self.dist_sq && index < best_index)
            }
        };
        if better {
            self.dist_sq = dist_sq;
            self.index = Some(index);
        }
    }

    /// Whether nothing at or beyond `lower_bound` can win.
    fn rules_out(&self, lower_bound: f64) -> bool {
        lower_bound > self.dist_sq
    }
}

impl<'a> CentroidColorIndex<'a> {
    pub(crate) fn new(saved: &'a [CentroidColor]) -> Self {
        let tree = (!saved.is_empty()).then(|| {
            // Nonfinite coordinates can never win the squared-distance scan.
            // Use a finite box for them and still test the original point in a leaf.
            let boxes: Vec<_> = saved
                .iter()
                .map(|(p, _)| {
                    let point = p.to_array();
                    if point.iter().all(|x| x.is_finite()) {
                        [point; 2]
                    } else {
                        [[0.0; 3]; 2]
                    }
                })
                .collect();
            let mut tree = Bvh::build_aabb(&boxes);
            if tree.nodes().iter().any(|n| n.tri_count > 8) {
                tree.fit_leaves(8);
            }
            tree
        });
        Self { saved, tree }
    }

    /// The colour [`Mesh::find_nearest_centroid_color`] gives for `point` over the same list.
    pub(crate) fn nearest_color(&self, point: Vector3) -> Color {
        let mut best = Best {
            dist_sq: f64::MAX,
            index: None,
        };
        if let Some(tree) = &self.tree {
            self.search(tree, 0, point, &mut best);
        }
        best.index
            .map_or(Mesh::UNKNOWN_FACE_COLOR, |index| self.saved[index].1)
    }

    fn search(&self, tree: &BoundsBvh, index: usize, point: Vector3, best: &mut Best) {
        let nodes = tree.nodes();
        let node = &nodes[index];
        let low = node.left_first as usize;
        if node.is_leaf() {
            for &id in &tree.primitive_indices()[low..low + node.tri_count as usize] {
                let index = id as usize;
                best.offer((point - self.saved[index].0).length_squared(), index);
            }
        } else {
            let high = low + 1;
            let low_bound = lower_bound_sq(&nodes[low], point);
            let high_bound = lower_bound_sq(&nodes[high], point);
            // Nearer half first so the farther one is more often skipped; the answer does
            // not depend on the order.
            let (first, first_bound, second, second_bound) = if high_bound < low_bound {
                (high, high_bound, low, low_bound)
            } else {
                (low, low_bound, high, high_bound)
            };
            if !best.rules_out(first_bound) {
                self.search(tree, first, point, best);
            }
            if !best.rules_out(second_bound) {
                self.search(tree, second, point, best);
            }
        }
    }
}

/// A lower bound on the scan's squared distance from `point` to any centroid in `node`: the
/// gap to its box on each axis, squared and summed as `length_squared` sums. Each gap is the
/// rounded difference to the box face, never more than the rounded difference to a member.
fn lower_bound_sq(node: &Node, point: Vector3) -> f64 {
    let gap = |p: f64, axis: usize| {
        if p > node.max[axis] {
            p - node.max[axis]
        } else if p < node.min[axis] {
            node.min[axis] - p
        } else {
            0.0
        }
    };
    let gx = gap(point.x, 0);
    let gy = gap(point.y, 1);
    let gz = gap(point.z, 2);
    gx * gx + gy * gy + gz * gz
}
