//! Geometry queries over TinyBVH's compact bounds tree. Leaves hold one live triangle
//! (including zero-width segments) or a pair on the reducer’s original surface. Mesh editing
//! leaves gaps in triangle numbering, so primitive slots map back to mesh IDs.
//! Fast winding and pair distances walk the same nodes and primitive permutation.
//! Only the narrow phase depends on the mesh's triangle and ray conventions.

use super::dmesh3::{tri_bounds, tri_distance_sqr, AxisAlignedBox3d, DMesh3};
use super::ray_intersection::{is_normalized, ray_box_intersect_t, ray_triangle_intersects, Ray3d};
use super::triangle_table::TreeMesh;
use tinybvh_rust::{BoundsBvh, Bvh};

const BOX_EPS: f64 = 50.0 * f32::EPSILON as f64;
// Keep even weighted surface areas finite in the compact builder. A
// saturated outer endpoint means the query must leave that side open.
const CLIP: f32 = 1e14;
const RAY_EPS: f64 = 1e-6f32 as f64;

/// The optional tree represents an empty mesh without adding a dummy primitive.
pub(crate) struct DMeshAABBTree3<'a, M = DMesh3> {
    pub(crate) mesh: &'a M,
    pub(super) tree: Option<BoundsBvh>,
    pub(super) ids: Vec<i32>,
    group: usize,
}

impl<'a, M: TreeMesh> DMeshAABBTree3<'a, M> {
    pub(crate) fn new(mesh: &'a M) -> Self {
        Self::build(mesh, 1)
    }

    /// The reducer holds the original and changing surfaces together. Pack
    /// two consecutive triangles per primitive on its original to halve
    /// node storage while preserving both independent distance tests.
    pub(super) fn for_reduction(mesh: &'a M) -> Self {
        Self::build(mesh, 2)
    }

    fn build(mesh: &'a M, group: usize) -> Self {
        let mut ids = Vec::with_capacity(mesh.triangle_count());
        let mut boxes: Vec<[[f32; 3]; 2]> =
            Vec::with_capacity(mesh.triangle_count().div_ceil(group));
        for id in mesh.triangle_indices() {
            let triangle = mesh.get_tri_vertices(id as usize);
            if triangle.iter().flatten().all(|v| v.is_finite()) {
                let b = tri_bounds(triangle);
                // Keep the broad phase in float to fit the reducer's working
                // set. Round outwards so distant geometry cannot be pruned
                // before its double-precision triangle test.
                let bounds = [
                    b.min.map(|v| {
                        let x = (v as f32).clamp(-CLIP, CLIP);
                        if x > -CLIP && f64::from(x) > v {
                            x.next_down()
                        } else {
                            x
                        }
                    }),
                    b.max.map(|v| {
                        let x = (v as f32).clamp(-CLIP, CLIP);
                        if x < CLIP && f64::from(x) < v {
                            x.next_up()
                        } else {
                            x
                        }
                    }),
                ];
                let slot = ids.len() / group;
                if slot == boxes.len() {
                    boxes.push(bounds);
                } else {
                    for k in 0..3 {
                        boxes[slot][0][k] = boxes[slot][0][k].min(bounds[0][k]);
                        boxes[slot][1][k] = boxes[slot][1][k].max(bounds[1][k]);
                    }
                }
                ids.push(id);
            }
        }
        // Fans can have thousands of overlapping boxes. Stopping at SAH's
        // preferred leaf size would make every corner read an entire run.
        let tree = (!boxes.is_empty()).then(|| {
            Bvh::build_aabb_configured(
                &boxes,
                tinybvh_rust::BuildSettings {
                    keep_splitting: true,
                    ..Default::default()
                },
            )
        });
        Self {
            mesh,
            tree,
            ids,
            group,
        }
    }

    /// An empty root is a leaf with no primitives.
    #[inline(always)]
    pub(super) fn leaf(&self, index: usize) -> Option<impl Iterator<Item = i32> + Clone + '_> {
        let slots = if let Some(tree) = &self.tree {
            let node = &tree.nodes()[index];
            if !node.is_leaf() {
                return None;
            }
            let first = node.left_first as usize;
            &tree.primitive_indices()[first..first + node.tri_count as usize]
        } else {
            &[][..]
        };
        let group = self.group;
        let ids = self.ids.as_slice();
        Some(slots.iter().flat_map(move |&slot| {
            let first = slot as usize * group;
            ids[first..(first + group).min(ids.len())].iter().copied()
        }))
    }

    #[inline(always)]
    pub(super) fn children(&self, index: usize) -> [usize; 2] {
        let Some(tree) = &self.tree else {
            unreachable!("empty root has no children")
        };
        let first = tree.nodes()[index].left_first as usize;
        [first, first + 1]
    }

    #[inline(always)]
    pub(super) fn bounds(&self, index: usize) -> AxisAlignedBox3d {
        let Some(tree) = &self.tree else {
            unreachable!("empty root has no bounds")
        };
        let node = &tree.nodes()[index];
        AxisAlignedBox3d {
            min: node.min.map(|v| {
                if v == -CLIP {
                    -f64::MAX
                } else {
                    f64::from(v) - BOX_EPS
                }
            }),
            max: node.max.map(|v| {
                if v == CLIP {
                    f64::MAX
                } else {
                    f64::from(v) + BOX_EPS
                }
            }),
        }
    }

    /// Traverse nearer candidates first, visiting the right child first on
    /// equal box distances for strict nearest queries. A negative limit ends
    /// the search, including the rest of a partially visited leaf.
    fn visit(
        &self,
        index: usize,
        limit: &mut f64,
        right_on_tie: bool,
        distance: &impl Fn(AxisAlignedBox3d) -> f64,
        test: &mut impl FnMut(i32, f64) -> f64,
    ) {
        if let Some(ids) = self.leaf(index) {
            for id in ids {
                *limit = test(id, *limit);
                if *limit < 0. {
                    break;
                }
            }
        } else {
            let [left, right] = self.children(index);
            let dl = distance(self.bounds(left));
            let dr = distance(self.bounds(right));
            let (first, second) = if dr < dl || (right_on_tie && dl == dr) {
                ((dr, right), (dl, left))
            } else {
                ((dl, left), (dr, right))
            };
            if first.0 <= *limit {
                self.visit(first.1, limit, right_on_tie, distance, test);
            }
            if second.0 <= *limit {
                self.visit(second.1, limit, right_on_tie, distance, test);
            }
        }
    }

    /// The nearest triangle strictly within the limit, or -1.
    pub(crate) fn find_nearest_triangle(&self, p: [f64; 3], max_dist: f64) -> i32 {
        self.nearest(p, max_dist, |_| true)
    }

    pub(crate) fn find_nearest_triangle_where(
        &self,
        p: [f64; 3],
        max_dist: f64,
        filter: &dyn Fn(i32) -> bool,
    ) -> i32 {
        self.nearest(p, max_dist, filter)
    }

    fn nearest(&self, p: [f64; 3], max_dist: f64, filter: impl Fn(i32) -> bool) -> i32 {
        let mut best = -1;
        let mut limit = (max_dist * max_dist).min(f64::MAX);
        self.visit(
            0,
            &mut limit,
            true,
            &|b| b.distance_squared(p),
            &mut |id, bound| {
                if filter(id) {
                    let d = tri_distance_sqr(&self.mesh.get_tri_vertices(id as usize), p);
                    if d < bound {
                        best = id;
                        // Strict improvement is impossible once a point lies on a face.
                        return if d == 0. { -1. } else { d };
                    }
                }
                bound
            },
        );
        best
    }

    pub(crate) fn any_triangle_within(&self, p: [f64; 3], radius: f64) -> bool {
        self.any_triangle_within_where(p, radius, |_| true)
    }

    pub(crate) fn any_triangle_within_where(
        &self,
        p: [f64; 3],
        radius: f64,
        filter: impl Fn(i32) -> bool,
    ) -> bool {
        let mut found = false;
        self.visit_triangles_within(p, radius, &mut |id, _| {
            found = filter(id);
            if found {
                -1.
            } else {
                f64::INFINITY
            }
        });
        found
    }

    /// The visitor can shrink the squared distance for subsequent candidates.
    pub(crate) fn visit_triangles_within(
        &self,
        p: [f64; 3],
        radius: f64,
        visit: &mut impl FnMut(i32, f64) -> f64,
    ) {
        self.visit(
            0,
            &mut (radius * radius),
            false,
            &|b| b.distance_squared(p),
            &mut |id, bound| {
                let d = tri_distance_sqr(&self.mesh.get_tri_vertices(id as usize), p);
                if d <= bound {
                    bound.min(visit(id, d))
                } else {
                    bound
                }
            },
        );
    }

    /// An unnormalized ray returns None. A valid ray that misses returns -1.
    pub(crate) fn find_nearest_hit_triangle(
        &self,
        ray: &Ray3d,
        max_dist: f64,
        filter: Option<&dyn Fn(i32) -> bool>,
    ) -> Option<i32> {
        if !is_normalized(ray.direction) {
            return None;
        }
        let mut best = -1;
        let mut limit = if max_dist < f64::MAX {
            max_dist
        } else {
            f32::MAX as f64
        };
        self.visit(
            0,
            &mut limit,
            true,
            &|b| {
                if b.min.contains(&-f64::MAX) || b.max.contains(&f64::MAX) {
                    0.
                } else {
                    ray_box_intersect_t(ray, &b).unwrap_or(f64::MAX) - RAY_EPS
                }
            },
            &mut |id, bound| {
                if filter.is_some_and(|f| !f(id)) {
                    return bound;
                }
                let [a, b, c] = self.mesh.get_tri_vertices(id as usize);
                if let Some(t) = ray_triangle_intersects(ray, a, b, c) {
                    if t < bound {
                        best = id;
                        return t;
                    }
                }
                bound
            },
        );
        Some(best)
    }
}
