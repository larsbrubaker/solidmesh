//! The part of geometry3Sharp's `DMeshAABBTree3` the signed distance grid and the mesh repair
//! reach: the default top-down midpoint build, `FindNearestTriangle`, and `FindNearestHitTriangle`
//! with its `TriangleFilterF`, plus `any_triangle_within`, a yes/no search that stops at the first
//! triangle within a radius, and `visit_triangles_within`, which hands over every one its caller
//! still wants. The fast winding number over the same tree is `fast_winding`.
//!
//! The build and the searches read a mesh only through `TreeMesh` (`triangle_table.rs`): its
//! live triangle ids, corners, centroids and bounds. A tree is over a `DMesh3` unless it says
//! otherwise. The reducer builds one over a `TriangleTable` of the original, which answers
//! exactly as the `DMesh3` it was taken from, so the tree is the same to the bit; the face colors
//! (`face_color_surfaces.rs`) build theirs over a table of a `Mesh`'s faces or edges. The nearest
//! pair search (`dmesh_aabb_tree3_pairs.rs`) and the fast winding number stay over `DMesh3`.
//!
//! The layout is g3's: float box centres and extents per box, `box_to_index` into one
//! `index_list` whose leading part holds the leaf triangle lists (`[N t1 .. tN]`) and whose tail
//! holds the internal nodes (one child as `-(child + 1)`, two as `child + 1` pairs). The query
//! reads the boxes padded by g3's `box_eps`, so it prunes exactly where g3 does. That padding is
//! less than the rounding of a box a few hundred units from the origin, so a search there can miss
//! a triangle by that much; `visit_triangles_within` pads by the rounding too and misses none.

use super::dmesh3::{tri_distance_sqr, AxisAlignedBox3d, DMesh3};
use super::ray_intersection::{is_normalized, ray_box_intersect_t, ray_triangle_intersects, Ray3d};
use super::triangle_table::TreeMesh;

/// g3 `MathUtil.ZeroTolerance`.
const ZERO_TOLERANCE: f64 = 1e-08;
/// g3 `MathUtil.ZeroTolerancef`, an f32 constant widened to f64 where it meets a double.
const ZERO_TOLERANCE_F: f64 = 1e-6f32 as f64;
/// g3 `MathUtil.Epsilonf`.
const EPSILON_F: f32 = 1.192_092_9e-7;
/// g3 `box_eps`: `50.0f * MathUtil.Epsilonf`.
pub(super) const BOX_EPS: f32 = 50.0 * EPSILON_F;
/// g3 `TopDownLeafMaxTriCount` (a leaf holds fewer than this many triangles).
const TOP_DOWN_LEAF_MAX_TRI_COUNT: usize = 4;

/// g3 `AxisAlignedBox3f`, the subset the build needs.
#[derive(Debug, Clone, Copy)]
struct Box3f {
    min: [f32; 3],
    max: [f32; 3],
}

impl Box3f {
    const EMPTY: Box3f = Box3f {
        min: [f32::MAX; 3],
        max: [f32::MIN; 3],
    };

    /// Grows this box to contain `other` (double boxes are narrowed to f32 first).
    fn contain(&mut self, other: &Box3f) {
        for a in 0..3 {
            self.min[a] = self.min[a].min(other.min[a]);
            self.max[a] = self.max[a].max(other.max[a]);
        }
    }

    fn center(&self) -> [f32; 3] {
        std::array::from_fn(|a| (0.5 * (self.min[a] + self.max[a]) as f64) as f32)
    }

    fn extents(&self) -> [f32; 3] {
        std::array::from_fn(|a| ((self.max[a] - self.min[a]) as f64 * 0.5) as f32)
    }
}

fn narrow(b: &AxisAlignedBox3d) -> Box3f {
    Box3f {
        min: b.min.map(|v| v as f32),
        max: b.max.map(|v| v as f32),
    }
}

/// g3 `boxes_set`.
#[derive(Default)]
struct BoxesSet {
    box_to_index: Vec<i32>,
    box_centers: Vec<[f32; 3]>,
    box_extents: Vec<[f32; 3]>,
    index_list: Vec<i32>,
}

/// g3 `DMeshAABBTree3`, built with `TopDownMidpoint`, over a `DMesh3` or any other
/// [`TreeMesh`] (the reducer's [`super::triangle_table::TriangleTable`]). The fields are visible
/// to `fast_winding`, which walks the same layout.
pub(crate) struct DMeshAABBTree3<'a, M = DMesh3> {
    pub(crate) mesh: &'a M,
    pub(super) box_to_index: Vec<i32>,
    pub(super) box_centers: Vec<[f32; 3]>,
    pub(super) box_extents: Vec<[f32; 3]>,
    pub(super) index_list: Vec<i32>,
    pub(super) triangles_end: i32,
    pub(super) root_index: i32,
}

impl<'a, M: TreeMesh> DMeshAABBTree3<'a, M> {
    /// `build_top_down(false)`.
    pub(crate) fn new(mesh: &'a M) -> Self {
        let count = mesh.triangle_count();
        // Invalid (non-finite) triangles are skipped but the split still runs over `count`
        // entries, as in g3; the unused tail stays zero.
        let mut triangles = vec![0i32; count];
        let mut centers = vec![[0.0f64; 3]; count];
        let mut i = 0;
        for ti in mesh.triangle_indices() {
            let ti = ti as usize;
            let centroid = mesh.get_tri_centroid(ti);
            let d2 =
                centroid[0] * centroid[0] + centroid[1] * centroid[1] + centroid[2] * centroid[2];
            if d2.is_finite() {
                triangles[i] = ti as i32;
                centers[i] = centroid;
                i += 1;
            }
        }

        let mut tris = BoxesSet::default();
        let mut nodes = BoxesSet::default();
        let mut builder = Builder {
            mesh,
            triangles: &mut triangles,
            centers: &mut centers,
            tris: &mut tris,
            nodes: &mut nodes,
        };
        let (rootnode, _) = builder.split_tri_set_midpoint(0, count, 0);

        // The split's working lists are spent: freed before the tables are joined.
        drop(triangles);
        drop(centers);
        let triangles_end = tris.index_list.len() as i32;
        let index_shift = triangles_end;
        let box_shift = tris.box_to_index.len() as i32;
        let mut box_to_index = tris.box_to_index;
        let mut box_centers = tris.box_centers;
        let mut box_extents = tris.box_extents;
        let mut index_list = tris.index_list;
        // The node boxes and entries go after the triangle ones: reserved to the exact total,
        // so the joined tables hold no doubling slack.
        let node_boxes = nodes.box_to_index.len();
        box_to_index.reserve_exact(node_boxes);
        box_centers.reserve_exact(node_boxes);
        box_extents.reserve_exact(node_boxes);
        index_list.reserve_exact(nodes.index_list.len());
        for b in 0..nodes.box_to_index.len() {
            box_centers.push(nodes.box_centers[b]);
            box_extents.push(nodes.box_extents[b]);
            box_to_index.push(index_shift + nodes.box_to_index[b]);
        }
        for &entry in &nodes.index_list {
            let child_box = if entry < 0 {
                -entry - 1
            } else {
                entry + box_shift
            };
            index_list.push(child_box + 1);
        }

        DMeshAABBTree3 {
            mesh,
            box_to_index,
            box_centers,
            box_extents,
            index_list,
            triangles_end,
            root_index: rootnode + box_shift,
        }
    }

    /// The nearest triangle strictly within `max_dist` (`f64::MAX` for no limit), or -1.
    pub(crate) fn find_nearest_triangle(&self, p: [f64; 3], max_dist: f64) -> i32 {
        let mut nearest_sqr = if max_dist < f64::MAX {
            max_dist * max_dist
        } else {
            f64::MAX
        };
        let mut tid = -1;
        self.find_nearest_tri(self.root_index, p, &mut nearest_sqr, &mut tid);
        tid
    }

    fn find_nearest_tri(&self, i_box: i32, p: [f64; 3], nearest_sqr: &mut f64, tid: &mut i32) {
        let idx = self.box_to_index[i_box as usize];
        if idx < self.triangles_end {
            let idx = idx as usize;
            let num_tris = self.index_list[idx] as usize;
            for i in 1..=num_tris {
                let ti = self.index_list[idx + i];
                let dist_sqr = tri_distance_sqr(&self.mesh.get_tri_vertices(ti as usize), p);
                if dist_sqr < *nearest_sqr {
                    *nearest_sqr = dist_sqr;
                    *tid = ti;
                }
            }
        } else {
            let idx = idx as usize;
            let child1 = self.index_list[idx];
            if child1 < 0 {
                let child1 = -child1 - 1;
                if self.box_distance_sqr(child1, p) <= *nearest_sqr {
                    self.find_nearest_tri(child1, p, nearest_sqr, tid);
                }
            } else {
                let child1 = child1 - 1;
                let child2 = self.index_list[idx + 1] - 1;
                let dist1 = self.box_distance_sqr(child1, p);
                let dist2 = self.box_distance_sqr(child2, p);
                let (first, first_dist, second, second_dist) = if dist1 < dist2 {
                    (child1, dist1, child2, dist2)
                } else {
                    (child2, dist2, child1, dist1)
                };
                if first_dist < *nearest_sqr {
                    self.find_nearest_tri(first, p, nearest_sqr, tid);
                    if second_dist < *nearest_sqr {
                        self.find_nearest_tri(second, p, nearest_sqr, tid);
                    }
                }
            }
        }
    }

    /// Whether some triangle lies within `radius` of `p` (at or inside it). It stops at the
    /// first such triangle rather than finding the nearest, so a yes is cheap; the reducer's
    /// distance guard (`reducer_guard.rs`) asks it many times per collapse.
    pub(crate) fn any_triangle_within(&self, p: [f64; 3], radius: f64) -> bool {
        self.any_within(self.root_index, p, radius * radius)
    }

    fn any_within(&self, i_box: i32, p: [f64; 3], radius_sqr: f64) -> bool {
        let idx = self.box_to_index[i_box as usize];
        if idx < self.triangles_end {
            let idx = idx as usize;
            let num_tris = self.index_list[idx] as usize;
            return (1..=num_tris).any(|i| {
                let ti = self.index_list[idx + i];
                tri_distance_sqr(&self.mesh.get_tri_vertices(ti as usize), p) <= radius_sqr
            });
        }
        let idx = idx as usize;
        let child1 = self.index_list[idx];
        if child1 < 0 {
            let child1 = -child1 - 1;
            return self.box_distance_sqr(child1, p) <= radius_sqr
                && self.any_within(child1, p, radius_sqr);
        }
        let child1 = child1 - 1;
        let child2 = self.index_list[idx + 1] - 1;
        let dist1 = self.box_distance_sqr(child1, p);
        let dist2 = self.box_distance_sqr(child2, p);
        let (first, first_dist, second, second_dist) = if dist1 <= dist2 {
            (child1, dist1, child2, dist2)
        } else {
            (child2, dist2, child1, dist1)
        };
        (first_dist <= radius_sqr && self.any_within(first, p, radius_sqr))
            || (second_dist <= radius_sqr && self.any_within(second, p, radius_sqr))
    }

    /// Calls `visit` with the triangles at or within `radius` of `p` and their squared distances,
    /// nearer boxes first. `visit` answers the squared distance still worth looking to, which only
    /// ever draws the search in: the largest so far keeps every triangle coming, the best distance
    /// found keeps those as near or nearer, and a negative one ends the search. A caller choosing
    /// among equally near triangles sees them all here, however far from the origin the mesh is,
    /// where the nearest searches keep whichever they met first.
    pub(crate) fn visit_triangles_within(
        &self,
        p: [f64; 3],
        radius: f64,
        visit: &mut impl FnMut(i32, f64) -> f64,
    ) {
        self.visit_within(self.root_index, p, &mut (radius * radius), visit);
    }

    /// [`Self::any_triangle_within`] for the triangles `filter` accepts, right however far from
    /// the origin the mesh is.
    pub(crate) fn any_triangle_within_where(
        &self,
        p: [f64; 3],
        radius: f64,
        filter: impl Fn(i32) -> bool,
    ) -> bool {
        let mut found = false;
        self.visit_triangles_within(p, radius, &mut |tid, _| {
            found = found || filter(tid);
            if found {
                -1.0
            } else {
                f64::INFINITY
            }
        });
        found
    }

    fn visit_within(
        &self,
        i_box: i32,
        p: [f64; 3],
        reach_sqr: &mut f64,
        visit: &mut impl FnMut(i32, f64) -> f64,
    ) {
        let idx = self.box_to_index[i_box as usize] as usize;
        if (idx as i32) < self.triangles_end {
            let num_tris = self.index_list[idx] as usize;
            for &ti in &self.index_list[idx + 1..=idx + num_tris] {
                if *reach_sqr < 0.0 {
                    return;
                }
                let dist_sqr = tri_distance_sqr(&self.mesh.get_tri_vertices(ti as usize), p);
                if dist_sqr <= *reach_sqr {
                    *reach_sqr = reach_sqr.min(visit(ti, dist_sqr));
                }
            }
            return;
        }
        let child1 = self.index_list[idx];
        if child1 < 0 {
            let child1 = -child1 - 1;
            if self.whole_box_distance_sqr(child1, p) <= *reach_sqr {
                self.visit_within(child1, p, reach_sqr, visit);
            }
            return;
        }
        let child1 = child1 - 1;
        let child2 = self.index_list[idx + 1] - 1;
        let mut children = [
            (self.whole_box_distance_sqr(child1, p), child1),
            (self.whole_box_distance_sqr(child2, p), child2),
        ];
        if children[1].0 < children[0].0 {
            children.swap(0, 1);
        }
        for (distance_sqr, child) in children {
            if distance_sqr <= *reach_sqr {
                self.visit_within(child, p, reach_sqr, visit);
            }
        }
    }

    /// The nearest triangle `filter` accepts strictly within `max_dist` (`f64::MAX` for no
    /// limit), or -1. A caller that must stay on one sheet of a thin wall filters out the facing
    /// sheet here rather than taking whatever is nearest.
    pub(crate) fn find_nearest_triangle_where(
        &self,
        p: [f64; 3],
        max_dist: f64,
        filter: &dyn Fn(i32) -> bool,
    ) -> i32 {
        let mut nearest_sqr = if max_dist < f64::MAX {
            max_dist * max_dist
        } else {
            f64::MAX
        };
        let mut tid = -1;
        self.find_nearest_tri_where(self.root_index, p, &mut nearest_sqr, &mut tid, filter);
        tid
    }

    fn find_nearest_tri_where(
        &self,
        i_box: i32,
        p: [f64; 3],
        nearest_sqr: &mut f64,
        tid: &mut i32,
        filter: &dyn Fn(i32) -> bool,
    ) {
        let idx = self.box_to_index[i_box as usize];
        if idx < self.triangles_end {
            let idx = idx as usize;
            let num_tris = self.index_list[idx] as usize;
            for i in 1..=num_tris {
                let ti = self.index_list[idx + i];
                if !filter(ti) {
                    continue;
                }
                let dist_sqr = tri_distance_sqr(&self.mesh.get_tri_vertices(ti as usize), p);
                if dist_sqr < *nearest_sqr {
                    *nearest_sqr = dist_sqr;
                    *tid = ti;
                }
            }
        } else {
            let idx = idx as usize;
            let child1 = self.index_list[idx];
            if child1 < 0 {
                let child1 = -child1 - 1;
                if self.box_distance_sqr(child1, p) <= *nearest_sqr {
                    self.find_nearest_tri_where(child1, p, nearest_sqr, tid, filter);
                }
            } else {
                let child1 = child1 - 1;
                let child2 = self.index_list[idx + 1] - 1;
                let dist1 = self.box_distance_sqr(child1, p);
                let dist2 = self.box_distance_sqr(child2, p);
                let (first, first_dist, second, second_dist) = if dist1 < dist2 {
                    (child1, dist1, child2, dist2)
                } else {
                    (child2, dist2, child1, dist1)
                };
                if first_dist < *nearest_sqr {
                    self.find_nearest_tri_where(first, p, nearest_sqr, tid, filter);
                    if second_dist < *nearest_sqr {
                        self.find_nearest_tri_where(second, p, nearest_sqr, tid, filter);
                    }
                }
            }
        }
    }

    /// The nearest triangle the ray hits (only those `filter` accepts), or -1. `None` for a ray
    /// whose direction is not normalized.
    pub(crate) fn find_nearest_hit_triangle(
        &self,
        ray: &Ray3d,
        max_dist: f64,
        filter: Option<&dyn Fn(i32) -> bool>,
    ) -> Option<i32> {
        if !is_normalized(ray.direction) {
            return None;
        }
        // [RMS] note: using float.MaxValue here because we need to use <= to compare box hit
        //   to fNearestT, and box hit returns double.MaxValue on no-hit. So, if we set
        //   nearestT to double.MaxValue, then we will test all boxes (!)
        let mut nearest_t = if max_dist < f64::MAX {
            max_dist
        } else {
            f32::MAX as f64
        };
        let mut tid = -1;
        self.find_hit_triangle(self.root_index, ray, &mut nearest_t, &mut tid, filter);
        Some(tid)
    }

    fn find_hit_triangle(
        &self,
        i_box: i32,
        ray: &Ray3d,
        nearest_t: &mut f64,
        tid: &mut i32,
        filter: Option<&dyn Fn(i32) -> bool>,
    ) {
        let idx = self.box_to_index[i_box as usize];
        if idx < self.triangles_end {
            // triange-list case, array is [N t1 t2 ... tN]
            let idx = idx as usize;
            let num_tris = self.index_list[idx] as usize;
            for i in 1..=num_tris {
                let ti = self.index_list[idx + i];
                if filter.is_some_and(|f| !f(ti)) {
                    continue;
                }
                let [v0, v1, v2] = self.mesh.get_tri_vertices(ti as usize);
                if let Some(ray_t) = ray_triangle_intersects(ray, v0, v1, v2) {
                    if ray_t < *nearest_t {
                        *nearest_t = ray_t;
                        *tid = ti;
                    }
                }
            }
        } else {
            // internal node, either 1 or 2 child boxes
            let e = ZERO_TOLERANCE_F;
            let idx = idx as usize;
            let child1 = self.index_list[idx];
            if child1 < 0 {
                // 1 child, descend if nearer than cur min-dist
                let child1 = -child1 - 1;
                let child1_t = self.box_ray_intersect_t(child1, ray);
                if child1_t <= *nearest_t + e {
                    self.find_hit_triangle(child1, ray, nearest_t, tid, filter);
                }
            } else {
                // 2 children, descend closest first
                let child1 = child1 - 1;
                let child2 = self.index_list[idx + 1] - 1;
                let child1_t = self.box_ray_intersect_t(child1, ray);
                let child2_t = self.box_ray_intersect_t(child2, ray);
                let (first, first_t, second, second_t) = if child1_t < child2_t {
                    (child1, child1_t, child2, child2_t)
                } else {
                    (child2, child2_t, child1, child1_t)
                };
                if first_t <= *nearest_t + e {
                    self.find_hit_triangle(first, ray, nearest_t, tid, filter);
                    if second_t <= *nearest_t + e {
                        self.find_hit_triangle(second, ray, nearest_t, tid, filter);
                    }
                }
            }
        }
    }

    /// The box widened by `box_eps` (in float), `f64::MAX` on a miss.
    fn box_ray_intersect_t(&self, i_box: i32, ray: &Ray3d) -> f64 {
        let c = self.box_centers[i_box as usize];
        let e = self.box_extents[i_box as usize];
        let half: [f64; 3] = std::array::from_fn(|a| (e[a] + BOX_EPS) as f64);
        let bx = AxisAlignedBox3d {
            min: std::array::from_fn(|a| c[a] as f64 - half[a]),
            max: std::array::from_fn(|a| c[a] as f64 + half[a]),
        };
        ray_box_intersect_t(ray, &bx).unwrap_or(f64::MAX)
    }

    /// The distance to the box widened by its own rounding as well as `box_eps`, so it is never
    /// more than the distance to anything inside. The centre, the extent and their sum are each
    /// rounded to within half an `f32` step of the box's largest coordinate; four steps cover it.
    fn whole_box_distance_sqr(&self, i_box: i32, p: [f64; 3]) -> f64 {
        let c = self.box_centers[i_box as usize].map(f64::from);
        let e = self.box_extents[i_box as usize].map(f64::from);
        let half: [f64; 3] = std::array::from_fn(|a| {
            e[a] + f64::from(BOX_EPS) + 4.0 * f64::from(EPSILON_F) * (c[a].abs() + e[a])
        });
        let bx = AxisAlignedBox3d {
            min: std::array::from_fn(|a| c[a] - half[a]),
            max: std::array::from_fn(|a| c[a] + half[a]),
        };
        bx.distance_squared(p)
    }

    /// The box widened by `box_eps` in float, then measured in double.
    fn box_distance_sqr(&self, i_box: i32, p: [f64; 3]) -> f64 {
        let c = self.box_centers[i_box as usize];
        let e = self.box_extents[i_box as usize];
        let half: [f64; 3] = std::array::from_fn(|a| (e[a] + BOX_EPS) as f64);
        let bx = AxisAlignedBox3d {
            min: std::array::from_fn(|a| c[a] as f64 - half[a]),
            max: std::array::from_fn(|a| c[a] as f64 + half[a]),
        };
        bx.distance_squared(p)
    }
}

struct Builder<'b, M> {
    mesh: &'b M,
    triangles: &'b mut [i32],
    centers: &'b mut [[f64; 3]],
    tris: &'b mut BoxesSet,
    nodes: &'b mut BoxesSet,
}

impl<M: TreeMesh> Builder<'_, M> {
    /// Returns the box id (a leaf as `-(id + 1)`) and its box.
    fn split_tri_set_midpoint(&mut self, start: usize, count: usize, depth: usize) -> (i32, Box3f) {
        let mut bx = Box3f::EMPTY;
        if count < TOP_DOWN_LEAF_MAX_TRI_COUNT {
            let i_box = self.tris.box_to_index.len() as i32;
            self.tris
                .box_to_index
                .push(self.tris.index_list.len() as i32);
            self.tris.index_list.push(count as i32);
            for i in 0..count {
                let t = self.triangles[start + i];
                self.tris.index_list.push(t);
                bx.contain(&narrow(&self.mesh.get_tri_bounds(t as usize)));
            }
            self.tris.box_centers.push(bx.center());
            self.tris.box_extents.push(bx.extents());
            return (-(i_box + 1), bx);
        }

        let axis = depth % 3;
        let (mut lo, mut hi) = (f64::MAX, -f64::MAX);
        for i in 0..count {
            let d = self.centers[start + i][axis];
            if d < lo {
                lo = d;
            }
            if d > hi {
                hi = d;
            }
        }
        let midpoint = (hi + lo) * 0.5;

        let (n0, n1);
        if (lo - hi).abs() > ZERO_TOLERANCE {
            // Walk in from each side, swapping out-of-order pairs, so centres <= midpoint come
            // first.
            let mut l = 0usize;
            let mut r = count - 1;
            while l < r {
                while self.centers[start + l][axis] <= midpoint {
                    l += 1;
                }
                while self.centers[start + r][axis] > midpoint {
                    r -= 1;
                }
                if l >= r {
                    break;
                }
                self.centers.swap(start + l, start + r);
                self.triangles.swap(start + l, start + r);
            }
            n0 = l;
            n1 = count - n0;
        } else {
            n0 = count / 2;
            n1 = count - n0;
        }

        let (child0, box0) = self.split_tri_set_midpoint(start, n0, depth + 1);
        let (child1, box1) = self.split_tri_set_midpoint(start + n0, n1, depth + 1);
        bx = box0;
        bx.contain(&box1);

        let i_box = self.nodes.box_to_index.len() as i32;
        self.nodes
            .box_to_index
            .push(self.nodes.index_list.len() as i32);
        self.nodes.index_list.push(child0);
        self.nodes.index_list.push(child1);
        self.nodes.box_centers.push(bx.center());
        self.nodes.box_extents.push(bx.extents());
        (i_box, bx)
    }
}
