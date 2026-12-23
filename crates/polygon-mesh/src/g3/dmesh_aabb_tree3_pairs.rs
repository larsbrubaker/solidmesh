//! Nearest triangle pairs over two TinyBVH bounds trees. Descend alternating
//! sides so both boxes shrink before the exact triangle pair test.

use super::dist_triangle3_triangle3::dist_triangle3_triangle3;
use super::dmesh3::AxisAlignedBox3d;
use super::dmesh_aabb_tree3::DMeshAABBTree3;

impl DMeshAABBTree3<'_> {
    pub(crate) fn find_nearest_triangles(
        &self,
        other: &DMeshAABBTree3<'_>,
    ) -> Option<((i32, i32), f64)> {
        self.tree.as_ref()?;
        other.tree.as_ref()?;
        let mut best = None;
        let mut limit = f64::MAX;
        self.nearest_pair(0, other, 0, true, &mut limit, &mut best);
        best.map(|pair| (pair, limit.sqrt()))
    }

    fn nearest_pair(
        &self,
        i: usize,
        other: &DMeshAABBTree3<'_>,
        j: usize,
        turn: bool,
        limit: &mut f64,
        best: &mut Option<(i32, i32)>,
    ) {
        let a = self.leaf(i);
        let b = other.leaf(j);
        if let (Some(lhs), Some(rhs)) = (&a, &b) {
            for tj in rhs.clone() {
                let right = other.mesh.get_tri_vertices(tj as usize);
                for ti in lhs.clone() {
                    let left = self.mesh.get_tri_vertices(ti as usize);
                    let d = dist_triangle3_triangle3(&right, &left).distance_squared;
                    if d < *limit {
                        *limit = d;
                        *best = Some((ti, tj));
                    }
                }
            }
            return;
        }
        let descend_other = a.is_some() || (turn && b.is_none());
        let mut children = if descend_other {
            let bounds = self.bounds(i);
            other
                .children(j)
                .map(|c| (box_box_distance_sqr(&other.bounds(c), &bounds), i, c))
        } else {
            let bounds = other.bounds(j);
            self.children(i)
                .map(|c| (box_box_distance_sqr(&self.bounds(c), &bounds), c, j))
        };
        if children[1].0 < children[0].0 {
            children.swap(0, 1);
        }
        for (d, l, r) in children {
            if d < *limit {
                self.nearest_pair(l, other, r, !turn, limit, best);
            }
        }
    }
}
/// Per-axis separation of closed intervals. Comparing the endpoints
/// directly avoids cancellation for thin boxes far from the origin.
fn box_box_distance_sqr(a: &AxisAlignedBox3d, b: &AxisAlignedBox3d) -> f64 {
    let delta = |k: usize| (b.min[k] - a.max[k]).max(a.min[k] - b.max[k]).max(0.);
    let (x, y, z) = (delta(0), delta(1), delta(2));
    x * x + y * y + z * z
}
