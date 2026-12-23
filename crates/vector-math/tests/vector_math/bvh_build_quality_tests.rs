// Both public tree formats must preserve TinyBVH's primitive coverage, spatial
// grouping and f64 precision, even when the caller limits depth or leaf size.

use solidmesh_math::bvh::{
    BvhBuilderLocallyOrderedClustering, BvhNode, BvhTree, BvhTreeItemData, TradeOffBvhConstructor,
};
use solidmesh_math::{AxisAlignedBoundingBox, Vector3};

fn unit_box_at(x: f64, y: f64) -> AxisAlignedBoundingBox {
    AxisAlignedBoundingBox::new(Vector3::new(x, y, 0.0), Vector3::new(x + 1.0, y + 1.0, 1.0))
}

#[test]
fn tree_item_center_is_the_bounds_center() {
    let bounds = unit_box_at(4.0, -2.0);
    assert_eq!(BvhTreeItemData::new(0, bounds).center, bounds.center());
}

#[test]
fn trade_off_tree_separates_two_distant_clusters_at_the_root() {
    // Interleave the two clusters so only sorting by center can separate them.
    let items: Vec<BvhTreeItemData<usize>> = (0..16)
        .map(|i| {
            let x = if i % 2 == 0 { 0.0 } else { 100.0 };
            BvhTreeItemData::new(i, unit_box_at(x, (i / 2) as f64 * 1.5))
        })
        .collect();
    let tree = TradeOffBvhConstructor::create_new_hierarchy(
        items,
        TradeOffBvhConstructor::DEFAULT_MAX_RECURSION,
        0,
        None,
        TradeOffBvhConstructor::DEFAULT_DO_SIMPLE_SORT_SIZE,
    )
    .expect("16 items make a tree");

    let (Some(a), Some(b)) = tree.nodes() else {
        panic!("the root splits the two clusters");
    };
    for side in [a, b] {
        let bounds = side.aabb();
        assert!(
            bounds.max_xyz.x < 50.0 || bounds.min_xyz.x > 50.0,
            "a child spans both clusters: {bounds:?}"
        );
    }
}

#[test]
fn simple_sort_size_limits_merging_below_the_root() {
    // Identical boxes never pay off under the surface-area cost, so TinyBVH must force
    // splits to honor the requested single-item leaves.
    let items: Vec<BvhTreeItemData<usize>> = (0..8)
        .map(|i| BvhTreeItemData::new(i, unit_box_at(0.0, 0.0)))
        .collect();
    let tree: BvhTree<usize> = TradeOffBvhConstructor::create_new_hierarchy(
        items,
        TradeOffBvhConstructor::DEFAULT_MAX_RECURSION,
        0,
        None,
        1,
    )
    .expect("8 items make a tree");
    // Balanced splits all the way down: 8 leaves and 7 branches.
    assert_eq!(tree.count_branches(), 15);
}

fn leaves_under(nodes: &[BvhNode], index: usize, out: &mut Vec<i32>) {
    let node = nodes[index];
    if node.is_leaf() {
        out.push(node.left);
    } else {
        leaves_under(nodes, node.left as usize, out);
        leaves_under(nodes, node.right as usize, out);
    }
}

#[test]
fn flat_tree_places_box_zero_by_its_own_center() {
    // Box 0 sits with box 3 on the far right; the joint bounds' center is on the left half.
    let boxes = [
        unit_box_at(100.0, 0.0),
        unit_box_at(0.0, 0.0),
        unit_box_at(0.5, 0.0),
        unit_box_at(100.5, 0.0),
    ];
    let nodes = BvhBuilderLocallyOrderedClustering::build_bvh(&boxes);
    let root = nodes[0];
    let mut left = Vec::new();
    leaves_under(&nodes, root.left as usize, &mut left);
    let mut right = Vec::new();
    leaves_under(&nodes, root.right as usize, &mut right);
    left.sort();
    right.sort();
    assert_eq!(left, vec![1, 2]);
    assert_eq!(right, vec![0, 3]);
}

#[test]
fn flat_nodes_cover_the_tinybvh_permutation_without_losing_precision() {
    use solidmesh_math::bvh::build_bounds;
    assert!(build_bounds([]).is_none());
    for n in [1, 2, 3, 257] {
        // Distinct centers and box widths disappear when rounded to f32 at this scale.
        let boxes: Vec<_> = (0..n)
            .map(|i| unit_box_at(1e12 + (i * 17 % n) as f64 * 2.0, 0.0))
            .collect();
        let tree = build_bounds(boxes.iter().copied()).expect("nonempty");
        let flat = BvhBuilderLocallyOrderedClustering::build_bvh(&boxes);
        assert_eq!(flat.len(), 2 * n - 1);
        let mut stack = vec![(0, 0)];
        let mut found = Vec::new();
        while let Some((f, t)) = stack.pop() {
            let node = tree.nodes()[t];
            assert_eq!(flat[f].is_leaf(), node.is_leaf());
            if node.is_leaf() {
                assert_eq!(node.tri_count, 1);
                let id = tree.primitive_indices()[node.left_first as usize] as usize;
                assert_eq!(flat[f].left as usize, id);
                assert_eq!(node.min, boxes[id].min_xyz.to_array());
                assert_eq!(node.max, boxes[id].max_xyz.to_array());
                found.push(id);
            } else {
                stack.push((flat[f].left as usize, node.left_first as usize));
                stack.push((flat[f].right as usize, node.left_first as usize + 1));
            }
        }
        found.sort_unstable();
        assert_eq!(found, (0..n).collect::<Vec<_>>());
    }
}

#[test]
fn depth_limited_tree_keeps_every_item_and_returns_the_same_box_hits() {
    let boxes: Vec<_> = (0..157)
        .map(|i| unit_box_at((i * 17 % 31) as f64, (i % 7) as f64))
        .collect();
    for max_depth in [0, 1, 3, i32::MAX] {
        let items = boxes
            .iter()
            .enumerate()
            .map(|(i, &b)| BvhTreeItemData::new(i, b))
            .collect();
        let tree = TradeOffBvhConstructor::create_new_hierarchy(items, max_depth, 0, None, 5)
            .expect("nonempty");
        let mut all = Vec::new();
        tree.all(&mut all);
        all.sort_unstable();
        assert!(all.into_iter().copied().eq(0..boxes.len()));
        if max_depth < i32::MAX {
            assert!(tree.count_branches() < 1 << (max_depth + 1));
        }
        for i in 0..47 {
            let query = unit_box_at((i * 13 % 31) as f64 + 0.1, (i % 7) as f64);
            let mut hits = Vec::new();
            tree.search_bounds(&query, &mut hits);
            hits.sort_unstable();
            assert!(hits
                .into_iter()
                .copied()
                .eq((0..boxes.len()).filter(|&i| boxes[i].intersects(&query))));
        }
    }
}
