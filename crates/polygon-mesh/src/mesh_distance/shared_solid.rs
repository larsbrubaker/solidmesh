//! Whether two meshes whose surfaces meet share solid that coordinate rounding cannot explain:
//! `mesh_distance::between_with_contact_tolerance` calls [`surfaces_cross`] once it has found
//! the surfaces within `CONTACT_TOLERANCE` of each other, and uses the answer as the result's
//! `overlap`.
//!
//! The rule: the solids overlap when their shared solid holds a ball wider than rounding can
//! make. Two faces meant to lie in one plane can cross by as much as their corners were rounded,
//! `contact_tolerance`, so a touch leaves a shared slab at most that thick, and the widest ball
//! in it is no wider: its radius is at most half the tolerance. Where the touch is in an inside corner (a box set into the corner of a
//! floor and two walls), the slabs meet and the ball centred on the corner's diagonal is wider:
//! with slabs `t` thick the ball's radius is `t * √3 / (1 + √3)`, about 0.634 `t` rather than the
//! slab's 0.5 `t`. So the radius that proves an overlap is more than [`CORNER_RADIUS_SHARE`] of
//! the tolerance. Width, not volume, area or average thickness, is what tells a touch from a
//! crossing: a small real sink beside a broad touch (a peg under a lid, a tab pushed into a
//! post) holds a ball as wide as its sink however much thin slab surrounds it, and two identical
//! parts, or a part flush inside another, hold a ball as wide as the part, though every point of
//! their shared surface lies on both surfaces.
//!
//! The ball is found from the shared solid's own surface, the boolean intersection of the two
//! meshes: from points spread over each face, a ray goes straight inward to where it leaves the
//! shared solid, and the middle of that chord is a candidate centre. A slab's chord is its
//! thickness, so a candidate there is no deeper than half of it and is passed over without a
//! distance query; a deeper candidate is checked against both meshes. The answer rests only on
//! that check: a candidate proves an overlap when it lies inside both solids (their winding
//! numbers) and farther than the radius from both surfaces, so a ball that wide lies in both.
//! The boolean and the rays only choose where to look, and a shared solid with no ball that
//! wide can never read as overlapping. Points are spread so that every face is sampled inside
//! (the centroid of each cell of an even subdivision), at least once and about every
//! `spacing` over the whole surface, with [`DEPTH_SAMPLES`] cells in all. Where two parts are
//! pushed into each other, the shared solid is a block or lens as thick as the push, and a
//! chord across it from any sample on its broad faces runs through the middle; a curved
//! crossing is a cone or lens whose widest ball sits on the chord from its flat face.
//!
//! Before the boolean, chords from up to [`QUICK_FACES`] of each mesh's own faces are tried
//! the same way: parts that share most of their solid (duplicates, a part inside another) show
//! a ball at once, and the boolean, the costly step, is skipped. Winding numbers are built only
//! for a candidate that is inside the box both meshes span and far enough from both surfaces,
//! which a touch rarely gives.

use crate::csg::{boolean_processing, BooleanError, BooleanOptions, CsgModes};
use crate::g3::dmesh3::{tri_distance_sqr, AxisAlignedBox3d, DMesh3};
use crate::g3::dmesh_aabb_tree3::DMeshAABBTree3;
use crate::g3::fast_winding::FastWinding;
use crate::g3::ray_intersection::Ray3d;
use crate::{CancelToken, Mesh};
use solidmesh_math::Matrix4X4;
use std::cell::OnceCell;

/// The share of the contact tolerance a ball's radius in the shared solid must exceed to prove
/// an overlap: `√3 / (1 + √3)`, the radius of the widest ball where three slabs of the
/// tolerance's thickness meet in an inside corner (see the module header).
const CORNER_RADIUS_SHARE: f64 = 0.633_974_596_215_561_4;

/// About how many points of the shared solid's surface the rays start from, spread evenly over
/// its area; every face has at least one whatever its size.
const DEPTH_SAMPLES: usize = 4096;

/// Faces of each mesh [`quick_witness`] starts a chord from before the boolean runs.
const QUICK_FACES: usize = 64;

/// Candidates checked between looks at the cancel token.
const CANCEL_STRIDE: usize = 256;

/// Whether `a` and `b`, whose surfaces meet, share a ball of solid wider than
/// `contact_tolerance` allows (module header). `trees` are `[a, b]`'s AABB trees. A NaN
/// tolerance allows no depth, so any shared solid overlaps. A mesh the boolean kernel refuses
/// cannot be told apart, so meeting counts as overlap; a cancelled token is `Err(Cancelled)`.
pub(super) fn surfaces_cross(
    a: &Mesh,
    b: &Mesh,
    trees: [&DMeshAABBTree3; 2],
    contact_tolerance: f64,
    cancel: &CancelToken,
) -> Result<bool, BooleanError> {
    if cancel.is_cancelled() {
        return Err(BooleanError::Cancelled);
    }
    let radius = CORNER_RADIUS_SHARE * contact_tolerance;
    let witness = Witness {
        radius,
        both: common_box(trees),
        trees,
        windings: OnceCell::new(),
    };
    // Parts that share much of their solid (duplicates, a part inside another) show it from
    // their own faces, without the boolean.
    for tree in trees {
        if quick_witness(tree, &witness) {
            return Ok(true);
        }
    }

    let shared = boolean_processing::do_array(
        &[(a, Matrix4X4::IDENTITY), (b, Matrix4X4::IDENTITY)],
        CsgModes::Intersect,
        cancel,
        &BooleanOptions::default(),
    );
    let shared = match shared {
        Ok(shared) => shared,
        Err(BooleanError::Cancelled) => return Err(BooleanError::Cancelled),
        Err(_) => return Ok(true),
    };
    if shared.faces.is_empty() {
        return Ok(false);
    }
    // No depth is within a NaN tolerance, so any shared solid overlaps.
    if contact_tolerance.is_nan() {
        return Ok(true);
    }

    let soup = super::triangle_soup(&shared);
    let tree = DMeshAABBTree3::new(&soup);
    let spacing = sample_spacing(&soup);
    let mut checked = 0usize;
    for tid in 0..soup.triangle_count() {
        let tri = soup.get_tri_vertices(tid);
        let Some(inward) = inward_unit_normal(&tri) else {
            continue;
        };
        for point in face_interior_points(&tri, spacing) {
            checked += 1;
            if checked.is_multiple_of(CANCEL_STRIDE) && cancel.is_cancelled() {
                return Err(BooleanError::Cancelled);
            }
            if let Some(centre) = chord_middle(&tree, tid, point, inward, radius) {
                if witness.proves_overlap(centre) {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// Whether the middles of chords from up to [`QUICK_FACES`] of `tree`'s faces, spread through
/// its face order, prove an overlap. Each chord runs inward from a face's centroid across the
/// solid `tree` bounds, so its middle is a candidate centre whenever the other solid holds it too.
fn quick_witness(tree: &DMeshAABBTree3, witness: &Witness) -> bool {
    let count = tree.mesh.triangle_count();
    let stride = (count / QUICK_FACES).max(1);
    for tid in (0..count).step_by(stride) {
        let tri = tree.mesh.get_tri_vertices(tid);
        let Some(inward) = inward_unit_normal(&tri) else {
            continue;
        };
        let centroid =
            std::array::from_fn(|axis| (tri[0][axis] + tri[1][axis] + tri[2][axis]) / 3.0);
        if let Some(centre) = chord_middle(tree, tid, centroid, inward, witness.radius) {
            if witness.proves_overlap(centre) {
                return true;
            }
        }
    }
    false
}

/// The middle of the chord from `point` on triangle `tid` of `tree`'s surface straight along
/// `inward` to where it leaves the solid, or `None` when the ray leaves nowhere or the middle
/// cannot be deeper than `radius`: it is half the chord from the surface it started on.
fn chord_middle(
    tree: &DMeshAABBTree3,
    tid: usize,
    point: [f64; 3],
    inward: [f64; 3],
    radius: f64,
) -> Option<[f64; 3]> {
    let ray = Ray3d::new(point, inward);
    let own = tid as i32;
    let not_own = |other: i32| other != own;
    let hit = tree.find_nearest_hit_triangle(&ray, f64::MAX, Some(&not_own))?;
    if hit < 0 {
        return None;
    }
    let half = 0.5 * ray_parameter(&ray, &tree.mesh.get_tri_vertices(hit as usize))?;
    if half.is_nan() || half <= radius {
        return None;
    }
    Some([
        point[0] + half * inward[0],
        point[1] + half * inward[1],
        point[2] + half * inward[2],
    ])
}

/// What proves an overlap: a ball of `radius` inside both solids, which lies in `both`, the box
/// the two meshes' bounding boxes share.
struct Witness<'t, 'm> {
    radius: f64,
    both: AxisAlignedBox3d,
    trees: [&'t DMeshAABBTree3<'m>; 2],
    /// Built on the first candidate that passes the cheaper checks: most touches never need it.
    windings: OnceCell<[FastWinding<'t, 'm>; 2]>,
}

impl Witness<'_, '_> {
    /// Whether a ball of `radius` about `centre` lies inside both solids: the centre is inside
    /// each (winding number over one half) and farther than `radius` from each surface. The
    /// shared box and the distances come first, as they are cheaper than a winding number.
    fn proves_overlap(&self, centre: [f64; 3]) -> bool {
        let in_box = (0..3).all(|axis| {
            centre[axis] - self.radius >= self.both.min[axis]
                && centre[axis] + self.radius <= self.both.max[axis]
        });
        in_box
            && self
                .trees
                .iter()
                .all(|tree| distance_to_surface(tree, centre) > self.radius)
            && self
                .windings
                .get_or_init(|| self.trees.map(FastWinding::new))
                .iter()
                .all(|winding| winding.fast_winding_number(centre) > 0.5)
    }
}

/// The box both meshes' bounding boxes cover (empty, min past max, when they do not meet).
fn common_box(trees: [&DMeshAABBTree3; 2]) -> AxisAlignedBox3d {
    let [a, b] = trees.map(|tree| tree.mesh.cached_bounds());
    AxisAlignedBox3d {
        min: std::array::from_fn(|axis| a.min[axis].max(b.min[axis])),
        max: std::array::from_fn(|axis| a.max[axis].min(b.max[axis])),
    }
}

/// The distance from `point` to the nearest triangle of `tree`'s surface.
fn distance_to_surface(tree: &DMeshAABBTree3, point: [f64; 3]) -> f64 {
    let tid = tree.find_nearest_triangle(point, f64::MAX);
    if tid < 0 {
        return f64::MAX;
    }
    tri_distance_sqr(&tree.mesh.get_tri_vertices(tid as usize), point).sqrt()
}

/// The parameter at which `ray` meets the plane of `tri` (the hit the tree found lies in it).
fn ray_parameter(ray: &Ray3d, tri: &[[f64; 3]; 3]) -> Option<f64> {
    let normal = cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]));
    let along = dot(ray.direction, normal);
    if along == 0.0 {
        return None;
    }
    Some(dot(sub(tri[0], ray.origin), normal) / along)
}

/// The unit normal pointing into the solid a triangle bounds (its winding is outward), `None`
/// for a triangle with no area.
fn inward_unit_normal(tri: &[[f64; 3]; 3]) -> Option<[f64; 3]> {
    let normal = cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]));
    let length = dot(normal, normal).sqrt();
    if length == 0.0 || !length.is_finite() {
        return None;
    }
    Some([
        -normal[0] / length,
        -normal[1] / length,
        -normal[2] / length,
    ])
}

/// The cell size at which [`DEPTH_SAMPLES`] cells cover `soup`'s area (infinite for no area,
/// so every face gets its centroid alone).
fn sample_spacing(soup: &DMesh3) -> f64 {
    let mut area = 0.0f64;
    for tid in 0..soup.triangle_count() {
        let tri = soup.get_tri_vertices(tid);
        area += 0.5 * dot_self(cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]))).sqrt();
    }
    if area > 0.0 && area.is_finite() {
        (2.0 * area / DEPTH_SAMPLES as f64).sqrt()
    } else {
        f64::INFINITY
    }
}

/// The centroids of the cells of `tri` divided evenly into `steps²` triangles, with `steps`
/// the number of `spacing` lengths in its longest edge (1 to 64): every point is strictly inside
/// the face, so a ray from it leaves through some other face. In cell order, so the same faces
/// give the same points.
fn face_interior_points(tri: &[[f64; 3]; 3], spacing: f64) -> Vec<[f64; 3]> {
    let longest = dot_self(sub(tri[1], tri[0]))
        .max(dot_self(sub(tri[2], tri[1])))
        .max(dot_self(sub(tri[0], tri[2])))
        .sqrt();
    // A ratio past 64 (or a NaN) clamps; 64² points are already finer than the budget asks.
    let steps = if spacing.is_finite() {
        ((longest / spacing).ceil() as usize).clamp(1, 64)
    } else {
        1
    };
    let n = steps as f64;
    let at = |u: f64, v: f64| {
        let w = 1.0 - u - v;
        std::array::from_fn(|axis| w * tri[0][axis] + u * tri[1][axis] + v * tri[2][axis])
    };
    let mut points = Vec::with_capacity(steps * steps);
    for i in 0..steps {
        for j in 0..steps - i {
            let (i, j) = (i as f64, j as f64);
            points.push(at((i + 1.0 / 3.0) / n, (j + 1.0 / 3.0) / n));
        }
    }
    for i in 0..steps.saturating_sub(1) {
        for j in 0..steps - 1 - i {
            let (i, j) = (i as f64, j as f64);
            points.push(at((i + 2.0 / 3.0) / n, (j + 2.0 / 3.0) / n));
        }
    }
    points
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn dot_self(a: [f64; 3]) -> f64 {
    dot(a, a)
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
