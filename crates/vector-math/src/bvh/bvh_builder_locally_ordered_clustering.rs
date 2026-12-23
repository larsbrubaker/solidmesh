//! The flat node format used by callers of the original clustering API.
//! TinyBVH chooses every split and assigns the primitive permutation.

use crate::AxisAlignedBoundingBox;
use tinybvh_rust::double::{BoundsBvh, Bvh};
use tinybvh_rust::BuildSettings;

/// Build a double-precision TinyBVH over boxes with one original box index per leaf.
/// Empty input has no root. Coincident centers use TinyBVH's balanced forced split.
pub fn build_bounds(aabbs: impl IntoIterator<Item = AxisAlignedBoundingBox>) -> Option<BoundsBvh> {
    let boxes: Vec<_> = aabbs
        .into_iter()
        .map(|b| [b.min_xyz.to_array(), b.max_xyz.to_array()])
        .collect();
    if boxes.is_empty() {
        return None;
    }
    let mut tree = Bvh::build_aabb_configured(
        &boxes,
        BuildSettings {
            keep_splitting: true,
            ..Default::default()
        },
    );
    // TinyBVH may stop splitting when its deferred-node stack fills.
    if tree.nodes().iter().any(|node| node.tri_count > 1) {
        tree.fit_leaves(1);
    }
    Some(tree)
}

/// A node of the flat tree. A leaf repeats its original box index in both fields.
/// A branch contains the indices of its two children.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct BvhNode {
    pub left: i32,
    pub right: i32,
}

impl BvhNode {
    pub fn is_leaf(&self) -> bool {
        self.left == self.right
    }
}

/// Compatibility entry point for the flat tree format.
pub struct BvhBuilderLocallyOrderedClustering;

impl BvhBuilderLocallyOrderedClustering {
    /// The flat tree over `aabbs` with root 0 and `2 * n - 1` nodes for nonempty input.
    pub fn build_bvh(aabbs: &[AxisAlignedBoundingBox]) -> Vec<BvhNode> {
        let Some(tree) = build_bounds(aabbs.iter().copied()) else {
            return Vec::new();
        };
        // Skip TinyBVH's reserved node 1. Every child index is at least 2.
        tree.nodes()
            .iter()
            .enumerate()
            .filter(|(index, _)| *index != 1)
            .map(|(_, node)| {
                if node.is_leaf() {
                    let id = tree.primitive_indices()[node.left_first as usize];
                    let item = i32::try_from(id).expect("box index exceeds the flat i32 format");
                    BvhNode {
                        left: item,
                        right: item,
                    }
                } else {
                    let right = i32::try_from(node.left_first)
                        .expect("child index exceeds the flat i32 format");
                    BvhNode {
                        left: right - 1,
                        right,
                    }
                }
            })
            .collect()
    }
}
