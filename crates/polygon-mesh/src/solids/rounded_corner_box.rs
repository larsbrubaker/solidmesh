//! A box with rounded edges and corners, centred on the origin. One segment bevels every edge
//! and corner flat; more segments project a grid on each face onto spheres around the eight
//! inner corners. Either way every vertex is created once, under the name of the point it is (a
//! bevel corner, or a point of the grid), and every face is made of those vertices, so the box is
//! closed by construction. Points that a zero radius, or a radius using up a whole side, puts in
//! one place are given one name, and the faces that would have no area there are left out.
//!
//! [`RoundedCornerBox::bounds`] answers the bounds the built mesh will have without building it.
//! It places the vertices that can be outermost through the same functions the builder places
//! every vertex with (the clamped radius, the inset face, the grid step, a face's grid point and
//! its push out onto the corner sphere), so the two cannot drift apart.
//! [`RoundedCornerBox::visit_vertices`] hands over every vertex the built mesh holds, without its
//! faces, so a caller can measure the box through a transform of its own. It walks the very loops
//! the builder places vertices in (the single-segment box's polygons, the multi-segment box's face
//! grids) and names each point as the builder does, so it visits the same vertices in the same
//! order.

use std::collections::HashMap;

use solidmesh_math::ieee_math::{max_f64, min_f64};
use solidmesh_math::{AxisAlignedBoundingBox, Vector3, Vector3Float};

use crate::mesh::Mesh;

/// The vertex and index lists a rounded box is built into.
pub struct RoundedCornerBox {
    indices: Vec<i32>,
    index_to_verts: HashMap<i32, i32>,
    /// Where the multi-segment build's grid points are and what each is named.
    grid: MultiSegmentGrid,
    normals: Vec<Vector3>,
    vertices: Vec<Vector3>,
}

impl RoundedCornerBox {
    /// The box as a mesh.
    pub fn create(segments: i32, size_xyz: Vector3, radius: f64) -> Mesh {
        let round_box = RoundedCornerBox::new(segments, size_xyz, radius);
        Mesh::from_vector3_list_and_indices(&round_box.vertices, &round_box.indices)
    }

    /// The box's vertex and index lists for `segments` segments per rounded edge; empty for a
    /// count outside `1..=`[`RoundedCornerBox::MAX_SEGMENTS`].
    pub fn new(segments: i32, size_xyz: Vector3, radius: f64) -> Self {
        let mut round_box = RoundedCornerBox {
            indices: Vec::new(),
            index_to_verts: HashMap::new(),
            grid: MultiSegmentGrid::default(),
            normals: Vec::new(),
            vertices: Vec::new(),
        };
        if !(1..=Self::MAX_SEGMENTS).contains(&segments) {
            return round_box;
        }
        if segments == 1 {
            round_box.build_single_segment_box(size_xyz, radius);
        } else {
            round_box.build_multi_segment_box(segments - 1, size_xyz, radius);
        }
        round_box
    }

    /// The vertex normals the multi-segment build records ([`RoundedCornerBox::create`] does
    /// not use them).
    pub fn normals(&self) -> &[Vector3] {
        &self.normals
    }

    fn build_single_segment_box(&mut self, size_xyz: Vector3, radius: f64) {
        self.vertices = Vec::new();
        self.indices = Vec::new();

        let (half, r) = single_segment_extent(size_xyz, radius);
        let mut placed: HashMap<BevelCorner, i32> = HashMap::new();
        single_segment_polygons(|corners| self.add_bevel_polygon(corners, half, r, &mut placed));
    }

    /// Adds one face of the single segment box, wound outward, each corner the one vertex its
    /// [`BevelCorner`] names. Corners that are the same point once the radius has used up a side
    /// (or is zero) are the same vertex, so such a face loses them and adds what is left, if that
    /// still has area.
    fn add_bevel_polygon(
        &mut self,
        corners: &[BevelCorner],
        half: [f64; 3],
        r: f64,
        placed: &mut HashMap<BevelCorner, i32>,
    ) {
        // the winding comes from a box with room for every corner, where the faces are the
        // same polygons, so a face that shrinks keeps its outward winding
        let roomy = corners.iter().map(|corner| corner.position([2.0; 3], 1.0));
        let points: Vec<Vector3> = roomy.collect();
        let mut normal = Vector3::new(0.0, 0.0, 0.0);
        let mut center = Vector3::new(0.0, 0.0, 0.0);
        for (i, &point) in points.iter().enumerate() {
            normal += point.cross(points[(i + 1) % points.len()]);
            center += point;
        }
        let outward = normal.dot(center) > 0.0;

        let mut indices: Vec<i32> = Vec::with_capacity(corners.len());
        for corner in corners {
            let corner = corner.collapsed(half, r);
            let index = *placed.entry(corner).or_insert_with(|| {
                self.vertices.push(corner.position(half, r));
                self.vertices.len() as i32 - 1
            });
            if !indices.contains(&index) {
                indices.push(index);
            }
        }
        if !outward {
            indices.reverse();
        }
        for k in 1..indices.len().saturating_sub(1) {
            self.indices
                .extend_from_slice(&[indices[0], indices[k], indices[k + 1]]);
        }
    }

    /// Builds nothing where the grid cannot be named in `i32` (see [`MultiSegmentGrid::new`]),
    /// which [`RoundedCornerBox::new`]'s segment range already rules out.
    fn build_multi_segment_box(&mut self, segments: i32, size_xyz: Vector3, radius_in: f64) {
        let Some(grid) = MultiSegmentGrid::new(segments, size_xyz, radius_in) else {
            return;
        };
        self.grid = grid;
        self.index_to_verts = HashMap::with_capacity(self.grid.placements as usize);
        for (axes, inversed_kid) in GRID_PLANES {
            self.add_grid_plane(segments, axes, inversed_kid);
        }
    }

    /// The two parallel faces normal to `axes[2]`. The three pairs differ only in which axes the
    /// grid's `i`/`j` run along (`axes[0]`/`axes[1]`) and which of the pair is wound inward
    /// (`inversed_kid`).
    fn add_grid_plane(&mut self, segments: i32, axes: [usize; 3], inversed_kid: usize) {
        let [a, b, fixed] = axes;
        let ks = [0, segments * 2 + 1];
        let s = segments;

        // a grid point (i along a, j along b, k along the fixed axis) as (x, y, z) indices
        let grid = |i: i32, j: i32, k: i32| {
            let mut g = [0; 3];
            g[a] = i;
            g[b] = j;
            g[fixed] = k;
            g
        };

        for (kid, &k) in ks.iter().enumerate() {
            let inversed = kid == inversed_kid;
            let (grid_points, index_to_verts) = (&self.grid, &mut self.index_to_verts);
            let (vertices, normals) = (&mut self.vertices, &mut self.normals);
            grid_points.face_points(axes, kid, |name, pos, base| {
                if index_to_verts.contains_key(&name) {
                    return;
                }
                index_to_verts.insert(name, vertices.len() as i32);
                let (vertex, normal) = rounded_vertex(pos, base, grid_points.radius);
                vertices.push(vertex);
                normals.push(normal);
            });

            // a grid cell (i, j)-(i + 1, j + 1) as two triangles
            let cell = |this: &mut Self, i: i32, j: i32| {
                let t = |this: &Self, i: i32, j: i32| this.translate_indices(grid(i, j, k));
                let (p00, p11, p01, p10) = (
                    t(this, i, j),
                    t(this, i + 1, j + 1),
                    t(this, i, j + 1),
                    t(this, i + 1, j),
                );
                this.add_face(p00, p11, p01, inversed);
                this.add_face(p00, p10, p11, inversed);
            };

            // corners
            for j in 0..s {
                for i in 0..s {
                    cell(self, i, j);
                    cell(self, i, j + s + 1);
                    cell(self, i + s + 1, j + s + 1);
                    cell(self, i + s + 1, j);
                }
            }

            // sides
            for i in 0..s {
                cell(self, i, s);
                cell(self, s, i);
                cell(self, i + s + 1, s);
                cell(self, s, i + s + 1);
            }

            // central
            cell(self, s, s);
        }
    }

    /// Adds a grid triangle, unless two of its corners are the same point (see `grid_lines`).
    fn add_face(&mut self, i: i32, j: i32, k: i32, inversed: bool) {
        if i == j || j == k || k == i {
            return;
        }
        if inversed {
            self.indices.extend_from_slice(&[i, k, j]);
        } else {
            self.indices.extend_from_slice(&[i, j, k]);
        }
    }

    fn translate_indices(&self, ijk: [i32; 3]) -> i32 {
        self.index_to_verts[&self.grid.name(ijk)]
    }
}

impl RoundedCornerBox {
    /// Hands `visit` every vertex [`RoundedCornerBox::create`] gives the mesh it builds from the
    /// same arguments, bit for bit as the mesh stores them (f32) and in the order it stores them,
    /// without building the mesh or its faces, and returns how many there were. Measuring the
    /// visited positions through any transform gives exactly what measuring the built mesh's
    /// vertices through it gives.
    ///
    /// `None`, visiting nothing, for the inputs [`RoundedCornerBox::bounds`] refuses as not a box:
    /// a size or radius that is not finite, a negative size or radius, or a segment count outside
    /// `1..=`[`RoundedCornerBox::MAX_SEGMENTS`], for which the builder makes an empty mesh. Every
    /// other input answers, a side of -0 and the finest rounding included.
    ///
    /// It costs what placing the mesh's vertices costs, and a bit per name the grid has, the cube
    /// of twice the segment count (about 0.7 MB at 90 segments, 270 MB at the most);
    /// [`RoundedCornerBox::bounds`] answers the untransformed bounds far faster.
    pub fn visit_vertices(
        segments: i32,
        size_xyz: Vector3,
        radius: f64,
        mut visit: impl FnMut(Vector3Float),
    ) -> Option<usize> {
        let finite = size_xyz.x.is_finite() && size_xyz.y.is_finite() && size_xyz.z.is_finite();
        let negative = size_xyz.x < 0.0 || size_xyz.y < 0.0 || size_xyz.z < 0.0 || radius < 0.0;
        if !finite
            || !radius.is_finite()
            || negative
            || !(1..=Self::MAX_SEGMENTS).contains(&segments)
        {
            return None;
        }
        let mut count = 0;
        if segments == 1 {
            let (half, r) = single_segment_extent(size_xyz, radius);
            let mut placed: Vec<BevelCorner> = Vec::new();
            single_segment_polygons(|corners| {
                for corner in corners {
                    let corner = corner.collapsed(half, r);
                    if !placed.contains(&corner) {
                        placed.push(corner);
                        visit(Vector3Float::from_vector3(corner.position(half, r)));
                        count += 1;
                    }
                }
            });
        } else {
            let grid = MultiSegmentGrid::new(segments - 1, size_xyz, radius)?;
            let mut named = NamesPlaced::new(grid.names);
            for (axes, _) in GRID_PLANES {
                for kid in 0..2 {
                    grid.face_points(axes, kid, |name, pos, base| {
                        if named.place(name) {
                            let vertex = rounded_vertex(pos, base, grid.radius).0;
                            visit(Vector3Float::from_vector3(vertex));
                            count += 1;
                        }
                    });
                }
            }
        }
        Some(count)
    }
}

impl RoundedCornerBox {
    /// The bounds [`RoundedCornerBox::create`] gives the mesh it builds from the same arguments,
    /// bit for bit on all six numbers (as [`Mesh::get_axis_aligned_bounding_box`] reports them,
    /// from the f32 positions the mesh stores), without building it.
    ///
    /// `None` for a size or radius that is not finite, a negative size or radius, a segment count
    /// outside `1..=`[`RoundedCornerBox::MAX_SEGMENTS`] (the builder makes an empty mesh), a box of
    /// more than one segment flat in a direction whose side or radius is -0
    /// (the sign of that zero then depends on the build), and a rounding so small against the box
    /// that its outermost vertices cannot be proved without building it: a radius below roughly
    /// `32 * (segments - 1)^2 * f64::EPSILON` times half the box's longest side (under a nanometre
    /// on a 20 mm box at 90 segments). A one-segment box answers for a side of -0 too.
    pub fn bounds(segments: i32, size_xyz: Vector3, radius: f64) -> Option<AxisAlignedBoundingBox> {
        let finite = size_xyz.x.is_finite() && size_xyz.y.is_finite() && size_xyz.z.is_finite();
        let negative = size_xyz.x < 0.0 || size_xyz.y < 0.0 || size_xyz.z < 0.0 || radius < 0.0;
        if !finite
            || !radius.is_finite()
            || negative
            || !(1..=Self::MAX_SEGMENTS).contains(&segments)
        {
            return None;
        }
        let (low, high) = if segments == 1 {
            // Every single segment vertex is a sign times either half the side or half the side
            // less the clamped radius (at most half the smallest side), and each face's corners
            // sit at plus and minus half its side. Ordered per axis, so a side of -0 measures from
            // -0 to +0 as the mesh does (its corners are -1 * -0 and +1 * -0).
            let half = Vector3::new(size_xyz.x / 2.0, size_xyz.y / 2.0, size_xyz.z / 2.0);
            let axis = |a: usize| (min_f64(-half[a], half[a]), max_f64(-half[a], half[a]));
            let [(x0, x1), (y0, y1), (z0, z1)] = [axis(0), axis(1), axis(2)];
            (Vector3::new(x0, y0, z0), Vector3::new(x1, y1, z1))
        } else {
            multi_segment_extents(segments - 1, size_xyz, radius)?
        };
        let stored = |v: Vector3| Vector3::from_vector3_float(Vector3Float::from_vector3(v));
        Some(AxisAlignedBoundingBox::new(stored(low), stored(high)))
    }
}

/// The single segment box's half size per axis and the radius it bevels with, at most half its
/// smallest side.
fn single_segment_extent(size_xyz: Vector3, radius: f64) -> ([f64; 3], f64) {
    let min_size = size_xyz.x.min(size_xyz.y.min(size_xyz.z));
    let r = radius.min(min_size / 2.0);
    let half = [size_xyz.x / 2.0, size_xyz.y / 2.0, size_xyz.z / 2.0];
    (half, r)
}

/// The single segment box's polygons as the corners each is made of, in the order the build adds
/// them; every vertex of the box is a corner of one of them.
fn single_segment_polygons(mut each: impl FnMut(&[BevelCorner])) {
    // 1) the six faces, inset by the radius
    for axis in 0..3 {
        for sign in [-1, 1] {
            let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
            let corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)].map(|(sb, sc)| {
                let mut signs = [0; 3];
                (signs[axis], signs[b], signs[c]) = (sign, sb, sc);
                BevelCorner::new(signs, Some(axis))
            });
            each(&corners);
        }
    }

    // 2) the flat bevel along each of the twelve edges, between the two faces it joins
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        let c = 3 - a - b;
        for (sa, sb) in [(-1, -1), (1, -1), (1, 1), (-1, 1)] {
            let on = |face: usize, sc: i8| {
                let mut signs = [0; 3];
                (signs[a], signs[b], signs[c]) = (sa, sb, sc);
                BevelCorner::new(signs, Some(face))
            };
            each(&[on(a, -1), on(a, 1), on(b, 1), on(b, -1)]);
        }
    }

    // 3) the triangle cutting off each of the eight corners
    for sx in [-1, 1] {
        for sy in [-1, 1] {
            for sz in [-1, 1] {
                each(&[0, 1, 2].map(|face| BevelCorner::new([sx, sy, sz], Some(face))));
            }
        }
    }
}

impl RoundedCornerBox {
    /// The most segments [`RoundedCornerBox::create`] can build; past it (and below one) it makes
    /// an empty mesh. A build of `n` segments names its grid points with `i32` numbers below
    /// `(2n)^3` ([`MultiSegmentGrid::new`]), which fits up to 645 segments. Its vertex and face
    /// counts stay far below that.
    pub const MAX_SEGMENTS: i32 = 645;
}

/// Which of a grid's names have been placed: one bit per name, set the first time.
struct NamesPlaced(Vec<u64>);

impl NamesPlaced {
    /// Room for names `0..names`.
    fn new(names: i32) -> Self {
        // `names` is at least 0: `MultiSegmentGrid::new` refuses a grid with fewer
        NamesPlaced(vec![0; (names as usize).div_ceil(64)])
    }

    /// Marks `name` placed, and whether it was not yet.
    fn place(&mut self, name: i32) -> bool {
        let name = name as usize;
        let (word, bit) = (name / 64, 1u64 << (name % 64));
        let new = self.0[word] & bit == 0;
        self.0[word] |= bit;
        new
    }
}

/// The multi-segment build's three face pairs, in the order it adds them: the axes their grids
/// run along (`i`, `j`, then the axis they are normal to), and which of the pair is wound inward
/// (the xy-planes' bottom, the xz-planes' back, the yz-planes' left).
const GRID_PLANES: [([usize; 3], usize); 3] = [([0, 1, 2], 0), ([0, 2, 1], 1), ([1, 2, 0], 0)];

/// The grid a multi-segment build of `segments` grid steps per rounded side places its points on,
/// and the name each point goes by: points a zero radius or a used-up side puts in one place
/// share a name and are one vertex, the first placed.
#[derive(Default)]
struct MultiSegmentGrid {
    segments: i32,
    /// The clamped radius every point is rounded with.
    radius: f64,
    dx: f64,
    face_xyz: Vector3,
    edge_count: i32,
    /// How many names the grid has: [`MultiSegmentGrid::name`] numbers every point below it.
    names: i32,
    /// How many points the six faces place, each face `edge_count` squared: every vertex is the
    /// first point placed under its name, so the build never holds more vertices than this.
    placements: i32,
    /// Per axis, the grid line each grid line is: lines a zero radius or a used-up side puts in one
    /// place are one line.
    grid_lines: [Vec<i32>; 3],
}

impl MultiSegmentGrid {
    /// The grid of `segments` grid steps per rounded side (one less than the box's segments), or
    /// `None` where its line, name or placement counts do not fit `i32` (past
    /// [`RoundedCornerBox::MAX_SEGMENTS`] segments) or there are fewer than none.
    fn new(segments: i32, size_xyz: Vector3, radius_in: f64) -> Option<Self> {
        let edge_count = segments.checked_add(1)?.checked_mul(2)?;
        let names = edge_count
            .checked_mul(edge_count)?
            .checked_mul(edge_count)?;
        let placements = edge_count.checked_mul(edge_count)?.checked_mul(6)?;
        if edge_count < 0 {
            return None;
        }
        // A radius past half the smallest side cannot fit; the face inset, the grid step and the
        // corner spheres all use the clamped one, so the rounded edges meet the flat faces.
        let radius = clamped_radius(size_xyz, radius_in);
        let face_xyz = inset_face(size_xyz, radius);
        let grid_lines = [0, 1, 2].map(|axis| {
            (0..edge_count)
                .map(|i| grid_line(i, segments, radius, face_xyz[axis]))
                .collect()
        });
        Some(MultiSegmentGrid {
            segments,
            radius,
            dx: grid_step(segments, radius),
            face_xyz,
            edge_count,
            names,
            placements,
            grid_lines,
        })
    }

    /// The name of grid point (x, y, z indices) `ijk`.
    fn name(&self, ijk: [i32; 3]) -> i32 {
        let [i, j, k] = [0, 1, 2].map(|axis| self.grid_lines[axis][ijk[axis] as usize]);
        k * self.edge_count * self.edge_count + j * self.edge_count + i
    }

    /// Every point of the face normal to `axes[2]` (`kid` 0 the low one, 1 the high one) in the
    /// order the build places them: its name, where it lies before rounding, and the inset corner
    /// it is rounded about.
    fn face_points(
        &self,
        axes: [usize; 3],
        kid: usize,
        mut place: impl FnMut(i32, Vector3, Vector3),
    ) {
        let [a, b, fixed] = axes;
        let s = self.segments;
        let k = [0, s * 2 + 1][kid];
        let face = FaceGrid::new(s, self.face_xyz, self.radius, self.dx, axes, kid);
        for j in 0..=s {
            for i in 0..=s {
                for quadrant in 0..4 {
                    let point = face.point(i, j, quadrant);
                    let mut ijk = [0; 3];
                    (ijk[a], ijk[b], ijk[fixed]) = (point.i, point.j, k);
                    place(self.name(ijk), point.pos, point.base);
                }
            }
        }
    }
}

/// The radius the multi-segment build rounds with: a radius past half the smallest side cannot
/// fit, and the face inset, the grid step and the corner spheres all use the clamped one, so the
/// rounded edges meet the flat faces.
fn clamped_radius(size_xyz: Vector3, radius_in: f64) -> f64 {
    let min_size = size_xyz.x.min(size_xyz.y.min(size_xyz.z));
    if radius_in > min_size / 2.0 {
        min_size / 2.0
    } else {
        radius_in
    }
}

/// Half the box less the radius on each axis: the corners of the flat part of each face.
fn inset_face(size_xyz: Vector3, radius: f64) -> Vector3 {
    (size_xyz / 2.0) - Vector3::new(radius, radius, radius)
}

/// The distance between grid lines across a rounded side of `segments` grid steps.
fn grid_step(segments: i32, radius: f64) -> f64 {
    if segments > 0 {
        radius / segments as f64
    } else {
        0.0
    }
}

/// The grid line that grid line `i` along an axis is. Line i is at -face - radius + i * dx for i
/// up to `segments` (where it reaches -face), and the next `segments + 1` lines mirror those from
/// +face out; lines a zero radius or a flat face of no width puts in one place are one line.
fn grid_line(i: i32, segments: i32, radius: f64, face: f64) -> i32 {
    let low = i <= segments;
    if radius == 0.0 {
        // every line of a rounded side is on the flat face's edge
        if low || face == 0.0 {
            segments
        } else {
            segments + 1
        }
    } else if face == 0.0 && i == segments + 1 {
        // the flat face has no width: its two edges are one line
        segments
    } else {
        i
    }
}

/// Where a grid point at `pos` is placed, and its normal: pushed out from `base`, the inset face
/// corner it rounds about, to the radius along the direction from that corner. A point on its
/// corner stays where it is.
fn rounded_vertex(pos: Vector3, base: Vector3, radius: f64) -> (Vector3, Vector3) {
    let mut dir = pos - base;
    if dir.length_squared() > 0.0 {
        dir.normalize();
        (base + dir * radius, dir)
    } else {
        (pos, pos.get_normal())
    }
}

/// One face of the pair normal to `axes[2]` (`kid` 0 the low one, 1 the high one) as a grid of
/// points before they are rounded: four quadrants of `segments + 1` by `segments + 1` points, one
/// around each corner of the flat part of the face.
struct FaceGrid {
    axes: [usize; 3],
    segments: i32,
    face_xyz: Vector3,
    dx: f64,
    origin: Vector3,
    base_fixed: f64,
    far_a: f64,
    far_b: f64,
}

/// A point of a [`FaceGrid`]: its grid indices along the face's two axes, where it lies before
/// rounding, and the inset corner it is rounded about.
struct GridPoint {
    i: i32,
    j: i32,
    pos: Vector3,
    base: Vector3,
}

impl FaceGrid {
    fn new(
        segments: i32,
        face_xyz: Vector3,
        radius: f64,
        dx: f64,
        axes: [usize; 3],
        kid: usize,
    ) -> Self {
        let [a, b, fixed] = axes;
        let sign = [-1.0, 1.0];
        let mut grid = FaceGrid {
            axes,
            segments,
            face_xyz,
            dx,
            origin: Vector3::new(0.0, 0.0, 0.0),
            base_fixed: face_xyz[fixed] * sign[kid],
            far_a: 2.0 * face_xyz[a] + radius,
            far_b: 2.0 * face_xyz[b] + radius,
        };
        grid.origin = grid.vector(
            -face_xyz[a] - radius,
            -face_xyz[b] - radius,
            (face_xyz[fixed] + radius) * sign[kid],
        );
        grid
    }

    /// A vector from its parts along the face's two axes and the axis the face is normal to.
    fn vector(&self, va: f64, vb: f64, vf: f64) -> Vector3 {
        let [a, b, fixed] = self.axes;
        let mut v = Vector3::new(0.0, 0.0, 0.0);
        v[a] = va;
        v[b] = vb;
        v[fixed] = vf;
        v
    }

    /// Point (i, j) of quadrant 0 (low a, low b), 1 (high a, low b), 2 (high a, high b) or 3
    /// (low a, high b).
    fn point(&self, i: i32, j: i32, quadrant: usize) -> GridPoint {
        let [a, b, _] = self.axes;
        let (s, face) = (self.segments, self.face_xyz);
        let (di, dj) = (self.dx * i as f64, self.dx * j as f64);
        let (i, j, along_a, along_b, side_a, side_b) = match quadrant {
            0 => (i, j, di, dj, -face[a], -face[b]),
            1 => (i + s + 1, j, di + self.far_a, dj, face[a], -face[b]),
            2 => (
                i + s + 1,
                j + s + 1,
                di + self.far_a,
                dj + self.far_b,
                face[a],
                face[b],
            ),
            _ => (i, j + s + 1, di, dj + self.far_b, -face[a], face[b]),
        };
        GridPoint {
            i,
            j,
            pos: self.origin + self.vector(along_a, along_b, 0.0),
            base: self.vector(side_a, side_b, self.base_fixed),
        }
    }
}

/// The least and greatest coordinates of the vertices a multi-segment build of `segments` grid
/// steps per rounded side places, as f64 before the mesh stores them.
///
/// With no rounding left every vertex is a corner of the box, exactly plus or minus the inset
/// face. With a radius, the outermost vertices along each axis are among the four in the middle
/// of the faces normal to it (the corners of their flat part, pushed straight out by the radius),
/// which land within a few f64 steps of half the side, not on it. Those four are placed here as
/// the build places them, the first of two that share a grid line kept as the build keeps it, and
/// [`outer_margin_holds`] proves every other vertex lies strictly inside them.
fn multi_segment_extents(
    segments: i32,
    size_xyz: Vector3,
    radius_in: f64,
) -> Option<(Vector3, Vector3)> {
    let radius = clamped_radius(size_xyz, radius_in);
    let face_xyz = inset_face(size_xyz, radius);
    if radius == 0.0 {
        let (mut low, mut high) = (-face_xyz, face_xyz);
        for axis in 0..3 {
            if face_xyz[axis] == 0.0 {
                // A side of zero: every grid point on it is a sum ending in +0, so the build puts
                // all of them at +0, when the side and the radius are +0. A -0 among them could
                // come out either way.
                let positive_zero = |value: f64| value.to_bits() == 0;
                if !(positive_zero(size_xyz[axis]) && positive_zero(radius)) {
                    return None;
                }
                (low[axis], high[axis]) = (0.0, 0.0);
            }
        }
        return Some((low, high));
    }
    let dx = grid_step(segments, radius);
    let s = segments;
    let mut low = Vector3::new(0.0, 0.0, 0.0);
    let mut high = Vector3::new(0.0, 0.0, 0.0);
    // the build's three face pairs, by which axes their grids run along
    for axes in [[0, 1, 2], [0, 2, 1], [1, 2, 0]] {
        let [a, b, fixed] = axes;
        let mut middle = [0.0; 2];
        for (kid, extreme) in middle.iter_mut().enumerate() {
            let face = FaceGrid::new(segments, face_xyz, radius, dx, axes, kid);
            // The middle four in the order the build's loops reach them: grid point (s+1, s+1)
            // from quadrant 2 at (0, 0), (s, s+1) from quadrant 3 at (s, 0), (s+1, s) from
            // quadrant 1 at (0, s) and (s, s) from quadrant 0 at (s, s).
            let mut seen: [Option<(i32, i32)>; 4] = [None; 4];
            let mut outermost: Option<f64> = None;
            let middle_four = [(0, 0, 2), (s, 0, 3), (0, s, 1), (s, s, 0)];
            for (n, (i, j, quadrant)) in middle_four.into_iter().enumerate() {
                let point = face.point(i, j, quadrant);
                let key = (
                    grid_line(point.i, s, radius, face_xyz[a]),
                    grid_line(point.j, s, radius, face_xyz[b]),
                );
                if seen.contains(&Some(key)) {
                    continue;
                }
                seen[n] = Some(key);
                let coordinate = rounded_vertex(point.pos, point.base, radius).0[fixed];
                outermost = Some(match outermost {
                    None => coordinate,
                    Some(was) if kid == 0 => min_f64(was, coordinate),
                    Some(was) => max_f64(was, coordinate),
                });
            }
            *extreme = outermost?;
        }
        if !(middle[0].is_finite() && middle[1].is_finite())
            || !outer_margin_holds(face_xyz, radius, dx, axes, middle)
        {
            return None;
        }
        low[fixed] = middle[0];
        high[fixed] = middle[1];
    }
    Some((low, high))
}

/// Whether every vertex other than the middle four of the faces normal to `axes[2]` is proved to
/// lie strictly inside `middle`, the least and greatest coordinates of those along that axis.
///
/// Every vertex is an inset corner (at most `face` out along the axis) pushed by the radius along
/// a direction. A push pointing inward along the axis leaves the vertex no further out than its
/// corner. A push pointing outward has a part along the axis of at most the radius (plus
/// rounding), and for every vertex but the middle four a part across it of at least one grid step
/// `dx` (less rounding): on the face's own grid every other point is at least one step off its
/// corner across, and the points of the other faces' grids are a whole radius off. So it reaches
/// at most `face + radius * cos`, the cosine of the least tilt, plus rounding. The rounding
/// allowances are several times the most the handful of f64 operations that place a vertex can
/// drift on numbers this size.
fn outer_margin_holds(
    face_xyz: Vector3,
    radius: f64,
    dx: f64,
    axes: [usize; 3],
    middle: [f64; 2],
) -> bool {
    let [a, b, fixed] = axes;
    let eps = f64::EPSILON;
    let along = face_xyz[fixed];
    let across = face_xyz[a].max(face_xyz[b]);
    let most_along = radius + 8.0 * eps * (along + radius);
    let least_across = dx - 16.0 * eps * (across + radius);
    if least_across <= 0.0 {
        return false;
    }
    let cos = most_along / (most_along * most_along + least_across * least_across).sqrt();
    let reach = along + radius * cos + 16.0 * eps * (along + radius);
    reach < -middle[0] && reach < middle[1]
}

/// A corner of the single segment box's faces: the octant it is in (a sign per axis) and the
/// face it is on (`None` once the radius is zero and the faces meeting at a box corner share it).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct BevelCorner {
    signs: [i8; 3],
    face: Option<usize>,
}

impl BevelCorner {
    fn new(signs: [i8; 3], face: Option<usize>) -> Self {
        BevelCorner { signs, face }
    }

    /// The name of the point this corner is for a box of `half` its size with radius `r`: on an
    /// axis where the radius uses up the whole side the sign no longer moves the point, and with a
    /// zero radius the face no longer does.
    fn collapsed(self, half: [f64; 3], r: f64) -> Self {
        let mut signs = self.signs;
        for (axis, sign) in signs.iter_mut().enumerate() {
            if self.face != Some(axis) && half[axis] - r == 0.0 {
                *sign = 1;
            }
        }
        let face = if r == 0.0 { None } else { self.face };
        BevelCorner { signs, face }
    }

    /// Where the corner is: out to the side on the axis of its face, in by the radius on the
    /// others.
    fn position(self, half: [f64; 3], r: f64) -> Vector3 {
        let coordinate = |axis: usize| {
            let extent = if self.face == Some(axis) || self.face.is_none() {
                half[axis]
            } else {
                half[axis] - r
            };
            f64::from(self.signs[axis]) * extent
        };
        Vector3::new(coordinate(0), coordinate(1), coordinate(2))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_closed_and_outward(mesh: &Mesh, expected_volume_at_most: f64) -> f64 {
        let volume = mesh.get_volume();
        assert!(
            volume > 0.0 && volume <= expected_volume_at_most + 1e-6,
            "volume {volume}"
        );
        assert!(mesh.is_manifold(), "not closed");
        volume
    }

    #[test]
    fn the_most_segments_are_the_most_a_grid_can_name() {
        let size = Vector3::new(20.0, 20.0, 20.0);
        // the grid has one step fewer per rounded side than the box has segments
        let most = RoundedCornerBox::MAX_SEGMENTS;
        assert!(MultiSegmentGrid::new(most - 1, size, 2.0).is_some());
        assert!(MultiSegmentGrid::new(most, size, 2.0).is_none());
    }

    #[test]
    fn rust_only_single_segment_box_is_closed_and_bevelled() {
        let mesh = RoundedCornerBox::create(1, Vector3::new(10.0, 20.0, 30.0), 2.0);
        let bounds = mesh.get_axis_aligned_bounding_box();
        assert_eq!(bounds.min_xyz, Vector3::new(-5.0, -10.0, -15.0));
        assert_eq!(bounds.max_xyz, Vector3::new(5.0, 10.0, 15.0));
        let volume = is_closed_and_outward(&mesh, 6000.0);
        assert!(volume < 6000.0);
    }

    #[test]
    fn rust_only_multi_segment_box_is_closed_and_rounded() {
        let mesh = RoundedCornerBox::create(4, Vector3::new(10.0, 10.0, 10.0), 2.0);
        let bounds = mesh.get_axis_aligned_bounding_box();
        assert!((bounds.max_xyz.x - 5.0).abs() < 1e-5);
        assert!((bounds.min_xyz.z + 5.0).abs() < 1e-5);
        let volume = is_closed_and_outward(&mesh, 1000.0);
        assert!(volume > 900.0, "volume {volume}");
    }
}
