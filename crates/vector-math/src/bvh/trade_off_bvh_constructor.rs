//! Convert TinyBVH's double-precision SAH hierarchy to the owned item tree.
//! TinyBVH has one intersection cost per build, so heterogeneous items use
//! their arithmetic mean. The caller's size threshold limits leaf merging.
//! A recursion limit truncates the view without reordering the primitives.

use super::{BvhTree, BvhTreeItemData, Intersectable};
use crate::AxisAlignedBoundingBox;
use tinybvh_rust::double::{BoundsBvh, Bvh};
use tinybvh_rust::{BuildSettings, SahCosts};

/// Rotates the traversal axis for large groups whose child centers coincide.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SortingAccelerator {
    pub next_axis_for_big_groups: usize,
}

impl Default for SortingAccelerator {
    fn default() -> Self {
        SortingAccelerator {
            next_axis_for_big_groups: 2,
        }
    }
}

impl SortingAccelerator {
    pub fn new() -> Self {
        Self::default()
    }

    /// Advances to and returns the next axis.
    pub fn next_axis(&mut self) -> usize {
        self.next_axis_for_big_groups = (self.next_axis_for_big_groups + 1) % 3;
        self.next_axis_for_big_groups
    }
}

/// The builder.
pub struct TradeOffBvhConstructor;

impl TradeOffBvhConstructor {
    /// The default `max_recursion`: no depth limit.
    pub const DEFAULT_MAX_RECURSION: i32 = i32::MAX;
    /// The default `do_simple_sort_size`: maximum size of a merged leaf.
    pub const DEFAULT_DO_SIMPLE_SORT_SIZE: usize = 5000;

    /// Builds a tree over items that each cost one bounds test; `None` for no items. Usual
    /// arguments: `max_recursion` [`Self::DEFAULT_MAX_RECURSION`], `recursion_depth` 0,
    /// `accelerator` a new one, `do_simple_sort_size` [`Self::DEFAULT_DO_SIMPLE_SORT_SIZE`].
    pub fn create_new_hierarchy<T>(
        items_to_add: Vec<BvhTreeItemData<T>>,
        max_recursion: i32,
        recursion_depth: i32,
        accelerator: Option<&mut SortingAccelerator>,
        do_simple_sort_size: usize,
    ) -> Option<BvhTree<T>> {
        let mut new_accelerator = SortingAccelerator::new();
        let accelerator = accelerator.unwrap_or(&mut new_accelerator);
        build(
            items_to_add,
            max_recursion,
            recursion_depth,
            accelerator,
            do_simple_sort_size,
            &|_| AxisAlignedBoundingBox::get_intersect_cost(),
        )
    }

    /// [`Self::create_new_hierarchy`] for items that know their own intersect cost.
    pub fn create_new_hierarchy_intersectable<T: Intersectable>(
        items_to_add: Vec<BvhTreeItemData<T>>,
        max_recursion: i32,
        recursion_depth: i32,
        accelerator: Option<&mut SortingAccelerator>,
        do_simple_sort_size: usize,
    ) -> Option<BvhTree<T>> {
        let mut new_accelerator = SortingAccelerator::new();
        let accelerator = accelerator.unwrap_or(&mut new_accelerator);
        build(
            items_to_add,
            max_recursion,
            recursion_depth,
            accelerator,
            do_simple_sort_size,
            &|item: &T| item.get_intersect_cost(),
        )
    }
}

fn build<T>(
    items: Vec<BvhTreeItemData<T>>,
    max_recursion: i32,
    recursion_depth: i32,
    accelerator: &mut SortingAccelerator,
    leaf_limit: usize,
    item_cost: &dyn Fn(&T) -> f64,
) -> Option<BvhTree<T>> {
    if items.is_empty() {
        return None;
    }
    if items.len() == 1 || recursion_depth >= max_recursion {
        return Some(BvhTree::from_items(items));
    }
    let boxes: Vec<_> = items
        .iter()
        .map(|item| [item.aabb.min_xyz.to_array(), item.aabb.max_xyz.to_array()])
        .collect();
    let cost = items
        .iter()
        .map(|entry| item_cost(&entry.item))
        .sum::<f64>()
        / items.len() as f64;
    let leaf_limit = leaf_limit.max(1);
    let force = items.len() > leaf_limit;
    let mut tree = Bvh::build_aabb_configured(
        &boxes,
        BuildSettings {
            costs: SahCosts {
                traversal: 2.0,
                intersection: cost as f32,
            },
            keep_splitting: force,
            ..Default::default()
        },
    );
    if force && leaf_limit > 1 {
        tree.merge_leaves(leaf_limit as u64);
    }
    let mut items: Vec<_> = items.into_iter().map(Some).collect();
    Some(adapt(
        &tree,
        0,
        &mut items,
        max_recursion.abs_diff(recursion_depth),
        accelerator,
    ))
}

// BuildAABB and MergeLeaves keep each subtree in a contiguous primitive span.
// At a depth limit, find its endpoints without allocating child views.
fn span(tree: &BoundsBvh, index: usize) -> std::ops::Range<usize> {
    let mut first = tree.nodes()[index];
    let mut last = first;
    while !first.is_leaf() {
        first = tree.nodes()[first.left_first as usize];
    }
    while !last.is_leaf() {
        last = tree.nodes()[last.left_first as usize + 1];
    }
    first.left_first as usize..(last.left_first + last.tri_count) as usize
}

fn adapt<T>(
    tree: &BoundsBvh,
    index: usize,
    items: &mut [Option<BvhTreeItemData<T>>],
    remaining: u32,
    accelerator: &mut SortingAccelerator,
) -> BvhTree<T> {
    let node = tree.nodes()[index];
    if node.is_leaf() || remaining == 0 {
        return BvhTree::from_items(tree.primitive_indices()[span(tree, index)].iter().map(
            |&id| {
                items[id as usize]
                    .take()
                    .expect("each TinyBVH box occurs exactly once")
            },
        ));
    }
    let child = node.left_first as usize;
    let a = adapt(tree, child, items, remaining - 1, accelerator);
    let b = adapt(tree, child + 1, items, remaining - 1, accelerator);
    // TinyBVH stores child indices without a traversal axis. Use the greatest
    // separation of their centers, rotating the hint for tied centers.
    let delta = (b.aabb().center() - a.aabb().center()).abs();
    let axis = if delta.x == 0.0 && delta.y == 0.0 && delta.z == 0.0 {
        accelerator.next_axis()
    } else {
        AxisAlignedBoundingBox::new(crate::Vector3::ZERO, delta).get_largest_axis()
    };
    BvhTree::from_nodes(a, b, axis)
}
