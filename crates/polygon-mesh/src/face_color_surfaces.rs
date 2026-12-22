//! Putting a mesh's face colors back after an operation rebuilt its face list, by the SURFACE
//! each rebuilt face lies on: [`Mesh::restore_face_colors_from_surfaces`] (a repair) and
//! [`Mesh::restore_face_colors_from_surfaces_and_edges`] (a fillet or chamfer).
//!
//! A rebuilt face lies on a source surface when its centroid and its three corners are all on
//! source triangles that face its way. The distance is to the whole triangle, never to its
//! centroid: a flat side is often a few long thin triangles whose centroids are far apart, and a
//! small wall beside it has centroids nearer than any of them. The facing keeps a face from taking
//! the color of a wall it only meets at an edge, or of the other side of a plate. The corners keep
//! out the first strip of a round, whose centroid is closer to the wall than its far corners are.
//! The color is that of the triangle nearest the centroid, then the lowest source face index.
//!
//! "On" is one of two things ([`Fit`]). Either the points are there to within the rounding of
//! `f32` positions, whichever way the two face within 45 degrees; or they are a little farther off
//! and the two face almost exactly alike. The second is a face the build tipped by moving one
//! corner: a bevel re-tiles a wall through the corner of a sliver beside it, which can stand
//! 1/20,000 of the bevel's size off the wall. A round's first strip is as close as that, but tips
//! by half a step of the round, many times the angle allowed here.
//!
//! A face lying on source faces that look the other way was turned over (a repair rewinds
//! inside-out shells) and keeps its color. That is asked before whether the face was tipped, so
//! in a sheet thinner than a tipped face can be off, a turned face finds the side it was exactly
//! on and not the other side, which now faces its way.
//!
//! A face on no source surface was made by the operation, and what it is decides its color:
//! - A bevel's face belongs to the edge it replaces, so it takes the color of the two faces the
//!   nearest cut edge joins. Where those differ it takes the color that covers more area of the
//!   source (equal areas: the color worn by the lowest face index in the whole source). Both
//!   questions are about the color and not the two triangles, so the answer is the same all the
//!   way along a rim, not a striped one.
//! - A repair's cap is part of the side it closes. Color spreads into it from the faces that have
//!   a source, face to face and one ring at a time: over everything level with a colored face
//!   first, then one ring round a gentle bend ([`FACING`]), and only when neither is left one ring
//!   across a sharp edge, going back to level ground after each. So a cap triangle that touches
//!   only the wall of a bore still gets the color of the flat side it is in. A face takes the
//!   color of the face beside it that looks most nearly its way (then the lowest index). One no
//!   color can reach takes the nearest source triangle's.
//!
//! Every search goes through the AABB tree (`g3::dmesh_aabb_tree3`) and stops as soon as its
//! answer is settled: the nearest search looks no farther than the best it has, and a corner needs
//! only one triangle to be on, so a face at the hub of a fan does not read the whole fan. The cost
//! grows about as the face count, with one exception: the triangles of a fan are long and their
//! boxes overlap, so the nearest search still reads about a tenth of a fan's triangles for each
//! of its faces. Only `face_colors` is written.

use std::collections::HashMap;

use solidmesh_math::{Color, Vector3};

use crate::g3::dmesh_aabb_tree3::DMeshAABBTree3;
use crate::g3::triangle_table::{TreeMesh, TriangleTable};
use crate::mesh::Mesh;
use crate::mesh_edge_graph::MeshEdgeGraph;

/// How near a rebuilt face's points must be to a source triangle, and how nearly the two must
/// face alike, for the face to lie on it.
#[derive(Clone, Copy)]
struct Fit {
    distance: f64,
    /// The least cosine between the two normals.
    facing: f64,
}

/// How far rounding alone puts a point off its triangle, in `f32` steps of the source's largest
/// coordinate: a step or two for the corners of each face, with room to spare. Kept small because
/// the far corners of a small round's first strip are only tens of steps off the wall.
const ROUNDING_STEPS: f64 = 8.0;

/// How far off a face the build tipped can be, as a fraction of the source's largest extent. A
/// bevel moves a corner by up to 1/20,000 of its size (`level_line::band_gap::needle_floor_of`),
/// and a bevel is no larger than its part.
const TIPPED_FRACTION: f64 = 1e-4;

/// The least cosine between two normals that face the same way (45 degrees).
const FACING: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// The least cosine between a tipped face's normal and its old one: 0.2 degrees. A round's first
/// strip tips by half a step, which is more than this up to 225 steps a quarter turn.
const TIPPED_FACING: f64 = 0.999_993_9;

/// How a color gets from one face to a face beside it, the order to try them in.
#[derive(Clone, Copy)]
enum Step {
    /// The two are one flat side.
    Level,
    /// The two are one curved side, or the edge between them is a shallow one.
    Bend,
    /// The two are different sides.
    Edge,
}

impl Step {
    /// The step between two faces whose normals have the cosine `facing`.
    fn between(facing: f64) -> Self {
        if facing >= TIPPED_FACING {
            Self::Level
        } else if facing >= FACING {
            Self::Bend
        } else {
            Self::Edge
        }
    }
}

/// A face sharing an edge with another, and the cosine between their normals.
struct Beside {
    face: i32,
    facing: f64,
}

/// The source mesh's painted faces, ready to be asked which one a point lies on.
struct PaintedSurfaces<'a> {
    source: &'a Mesh,
    colors: &'a [Color],
    triangles: TriangleTable,
    /// Each source face's unit normal; zero for a face with no area.
    normals: Vec<Vector3>,
    /// On the surface to within rounding, and tipped a little off it.
    fits: [Fit; 2],
}

impl<'a> PaintedSurfaces<'a> {
    fn of(source: &'a Mesh, colors: &'a [Color]) -> Self {
        let (mut low, mut high) = ([f64::MAX; 3], [f64::MIN; 3]);
        for v in &source.vertices {
            for (axis, value) in [v.x, v.y, v.z].into_iter().enumerate() {
                low[axis] = low[axis].min(f64::from(value));
                high[axis] = high[axis].max(f64::from(value));
            }
        }
        let largest_of = |of: &dyn Fn(usize) -> f64| (0..3).map(of).fold(0.0, f64::max);
        let coordinate = largest_of(&|axis| low[axis].abs().max(high[axis].abs()));
        let extent = largest_of(&|axis| high[axis] - low[axis]);
        Self {
            source,
            colors,
            triangles: TriangleTable::of_faces(source),
            normals: (0..source.faces.len())
                .map(|face| unit_normal(&corners(source, face)))
                .collect(),
            fits: [
                Fit {
                    distance: ROUNDING_STEPS * f64::from(f32::EPSILON) * coordinate,
                    facing: FACING,
                },
                Fit {
                    distance: TIPPED_FRACTION * extent,
                    facing: TIPPED_FACING,
                },
            ],
        }
    }

    fn color(&self, face: i32) -> Color {
        self.colors
            .get(face as usize)
            .copied()
            .unwrap_or(Mesh::UNKNOWN_FACE_COLOR)
    }

    /// The color of the source face each of `mesh`'s faces lies on, or `None` where it lies on
    /// none.
    fn colors_lain_on<M: TreeMesh>(
        &self,
        mesh: &Mesh,
        tree: &DMeshAABBTree3<M>,
    ) -> Vec<Option<Color>> {
        (0..mesh.faces.len())
            .map(|face| {
                let at = corners(mesh, face);
                let normal = unit_normal(&at);
                // Exactly in place, facing its way or turned over, before nearly in place.
                self.fits
                    .into_iter()
                    .flat_map(|fit| [(normal, fit), (normal * -1.0, fit)])
                    .find_map(|(normal, fit)| self.lain_on(tree, &at, normal, fit))
                    .map(|tid| self.color(tid))
            })
            .collect()
    }

    /// The source triangle nearest the middle of the face with corners `at`, where the face lies
    /// on the source under `fit`: its middle and each corner on some triangle facing `normal`'s
    /// way. The corners may be on others than the middle, as a face can span several.
    fn lain_on<M: TreeMesh>(
        &self,
        tree: &DMeshAABBTree3<M>,
        at: &[Vector3; 3],
        normal: Vector3,
        fit: Fit,
    ) -> Option<i32> {
        // A face with no area faces nowhere, so any surface it is on will do.
        let faces_alike = |tid: i32| {
            normal == Vector3::ZERO || normal.dot(self.normals[tid as usize]) >= fit.facing
        };
        let middle = nearest_within(tree, centroid(at), fit.distance, faces_alike)?;
        at.iter()
            .all(|p| tree.any_triangle_within_where([p.x, p.y, p.z], fit.distance, faces_alike))
            .then_some(middle)
    }

    /// The color a bevel's faces take from each of `edges`, `None` for an edge no face uses.
    fn colors_joined_by(&self, graph: &MeshEdgeGraph, edges: &[i32]) -> Vec<Option<Color>> {
        // Each color's area and the lowest face wearing it. Only looked up, never iterated.
        let mut worn: HashMap<[u8; 4], (f64, usize)> = HashMap::new();
        let key = |c: Color| [c.red, c.green, c.blue, c.alpha];
        for face in 0..self.source.faces.len() {
            let [a, b, c] = corners(self.source, face);
            worn.entry(key(self.color(face as i32)))
                .or_insert((0.0, face))
                .0 += (b - a).cross(c - a).length() / 2.0;
        }
        edges
            .iter()
            .map(|&edge| {
                let mut best: Option<((f64, usize), Color)> = None;
                for &face in graph.get_faces(edge) {
                    let color = self.color(face);
                    let (area, lowest) = worn[&key(color)];
                    if best.is_none_or(|((most, first), _)| {
                        area > most || (area == most && lowest < first)
                    }) {
                        best = Some(((area, lowest), color));
                    }
                }
                best.map(|(_, color)| color)
            })
            .collect()
    }
}

fn corners(mesh: &Mesh, face: usize) -> [Vector3; 3] {
    let f = mesh.faces[face];
    [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize].as_vector3())
}

fn centroid([a, b, c]: &[Vector3; 3]) -> [f64; 3] {
    let sum = *a + *b + *c;
    [sum.x / 3.0, sum.y / 3.0, sum.z / 3.0]
}

/// The normal from the corner positions, zero for a triangle with no area.
fn unit_normal([a, b, c]: &[Vector3; 3]) -> Vector3 {
    let normal = (*b - *a).cross(*c - *a);
    let length = normal.length();
    if length > 0.0 {
        normal / length
    } else {
        Vector3::ZERO
    }
}

impl Mesh {
    /// Paints this mesh, which an operation rebuilt from `source`, with `source`'s face colors:
    /// each face takes the color of the source surface it lies on, and a face the operation added
    /// (a cap over a hole) the color of the faces beside it. The file header has the exact rule.
    /// Both meshes must be in the same space. Does nothing when `source` has no face colors.
    pub fn restore_face_colors_from_surfaces(&mut self, source: &Mesh) {
        self.restore_from_surfaces(source, None);
    }

    /// [`Mesh::restore_face_colors_from_surfaces`] for a mesh made by cutting along edges of
    /// `source` (a fillet or a chamfer): a face the operation added takes the color of the
    /// surfaces the nearest of `cut_edges` joins, or where those two differ, of the one whose
    /// color covers more of `source` (for equal areas, the color on `source`'s lowest face).
    /// `cut_edges` are edge indices into `source_graph`, `source`'s own edge graph, in any order.
    pub fn restore_face_colors_from_surfaces_and_edges(
        &mut self,
        source: &Mesh,
        source_graph: &MeshEdgeGraph,
        cut_edges: &[i32],
    ) {
        self.restore_from_surfaces(source, Some((source_graph, cut_edges)));
    }

    fn restore_from_surfaces(&mut self, source: &Mesh, cut: Option<(&MeshEdgeGraph, &[i32])>) {
        let Some(source_colors) = source.face_colors.as_deref() else {
            return;
        };
        if source.faces.is_empty() {
            self.face_colors = Some(vec![Self::UNKNOWN_FACE_COLOR; self.faces.len()]);
            return;
        }
        let surfaces = PaintedSurfaces::of(source, source_colors);
        let tree = DMeshAABBTree3::new(&surfaces.triangles);
        let mut colors = surfaces.colors_lain_on(self, &tree);
        if let Some((graph, edges)) = cut {
            self.color_from_edges(&mut colors, &surfaces, graph, edges);
        }
        self.color_from_neighbors(&mut colors);
        self.face_colors = Some(
            colors
                .into_iter()
                .enumerate()
                .map(|(face, color)| {
                    color.unwrap_or_else(|| {
                        let at = centroid(&corners(self, face));
                        nearest(&tree, at)
                            .map_or(Self::UNKNOWN_FACE_COLOR, |tid| surfaces.color(tid))
                    })
                })
                .collect(),
        );
    }

    /// Gives every face still without a color the one its nearest cut edge carries.
    fn color_from_edges(
        &self,
        colors: &mut [Option<Color>],
        surfaces: &PaintedSurfaces,
        graph: &MeshEdgeGraph,
        cut_edges: &[i32],
    ) {
        let mut edges = cut_edges.to_vec();
        edges.sort_unstable();
        edges.dedup();
        if edges.is_empty() || colors.iter().all(Option::is_some) {
            return;
        }
        let joined = surfaces.colors_joined_by(graph, &edges);
        let segments = TriangleTable::of_segments(
            surfaces.source,
            edges
                .iter()
                .map(|&edge| [graph.get_vertex0(edge), graph.get_vertex1(edge)]),
        );
        let tree = DMeshAABBTree3::new(&segments);
        for (face, color) in colors.iter_mut().enumerate() {
            if color.is_none() {
                *color = nearest(&tree, centroid(&corners(self, face)))
                    .and_then(|index| joined[index as usize]);
            }
        }
    }

    /// Fills the faces still without a color from the colored faces they share an edge with.
    fn color_from_neighbors(&self, colors: &mut [Option<Color>]) {
        if colors.iter().all(Option::is_some) {
            return;
        }
        let graph = MeshEdgeGraph::create(self);
        let mut beside: Vec<Vec<Beside>> = Vec::new();
        beside.resize_with(colors.len(), Vec::new);
        for edge in 0..graph.edge_count() {
            let faces = graph.get_faces(edge);
            for &face in faces {
                if colors[face as usize].is_some() {
                    continue;
                }
                let normal = unit_normal(&corners(self, face as usize));
                for &other in faces.iter().filter(|&&other| other != face) {
                    beside[face as usize].push(Beside {
                        face: other,
                        facing: normal.dot(unit_normal(&corners(self, other as usize))),
                    });
                }
            }
        }
        spread(colors, |face| &beside[face as usize]);
    }
}

/// Spreads color over the faces that have none, in the order the file header gives. `beside`
/// lists the faces beside one that has no color yet.
///
/// Each face is looked up three times at most, whatever its place in the gap: for the colored
/// faces beside it at the start, to choose its color, and to pass that color on. A face waits in
/// the queue of each step that could color it, so no round looks for its faces among the rest.
fn spread<'a>(colors: &mut [Option<Color>], beside: impl Fn(i32) -> &'a [Beside]) {
    let mut queues: [Vec<i32>; 3] = Default::default();
    for face in 0..colors.len() as i32 {
        if colors[face as usize].is_none() {
            for other in beside(face) {
                if colors[other.face as usize].is_some() {
                    queues[Step::between(other.facing) as usize].push(face);
                }
            }
        }
    }
    while let Some(queue) = queues.iter_mut().find(|queue| !queue.is_empty()) {
        let mut waiting = std::mem::take(queue);
        waiting.retain(|&face| colors[face as usize].is_none());
        waiting.sort_unstable();
        waiting.dedup();
        // Every choice is made off the colors as the last round left them, so the order within a
        // round does not matter.
        let round: Vec<(i32, Color)> = waiting
            .into_iter()
            .filter_map(|face| Some((face, best_color(beside(face), colors)?)))
            .collect();
        for &(face, color) in &round {
            colors[face as usize] = Some(color);
        }
        for &(face, _) in &round {
            for other in beside(face) {
                if colors[other.face as usize].is_none() {
                    queues[Step::between(other.facing) as usize].push(other.face);
                }
            }
        }
    }
}

/// The color of the colored face that looks most nearly the way of the face `beside` is about,
/// the lowest index of equally near ones.
fn best_color(beside: &[Beside], colors: &[Option<Color>]) -> Option<Color> {
    let mut best: Option<(&Beside, Color)> = None;
    for other in beside {
        if let Some(color) = colors[other.face as usize] {
            if best.is_none_or(|(b, _)| {
                other.facing > b.facing || (other.facing == b.facing && other.face < b.face)
            }) {
                best = Some((other, color));
            }
        }
    }
    best.map(|(_, color)| color)
}

/// The triangle nearest `point`, the lowest index of equally near ones; `None` for a point that
/// is not finite.
fn nearest(tree: &DMeshAABBTree3<TriangleTable>, point: [f64; 3]) -> Option<i32> {
    nearest_within(tree, point, f64::INFINITY, |_| true)
}

/// The triangle nearest `point` of those `filter` accepts at or within `distance`, the lowest
/// index of equally near ones, whatever order the tree meets them in.
fn nearest_within<M: TreeMesh>(
    tree: &DMeshAABBTree3<M>,
    point: [f64; 3],
    distance: f64,
    filter: impl Fn(i32) -> bool,
) -> Option<i32> {
    let mut nearest: Option<(f64, i32)> = None;
    tree.visit_triangles_within(point, distance, &mut |tid, distance_sqr| {
        if filter(tid)
            && nearest.is_none_or(|(d, t)| distance_sqr < d || (distance_sqr == d && tid < t))
        {
            nearest = Some((distance_sqr, tid));
        }
        // As far as the best so far and no farther: an equally near one is still met. A distance
        // of zero can compute as just under it, and a negative answer would end the search.
        nearest.map_or(f64::INFINITY, |(d, _)| d.max(0.0))
    });
    nearest.map(|(_, tid)| tid)
}

#[cfg(test)]
#[path = "face_color_surfaces_tests.rs"]
mod tests;
