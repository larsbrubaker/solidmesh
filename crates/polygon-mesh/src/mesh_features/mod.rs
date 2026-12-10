//! Recognising the features a person measures on a triangle mesh: sharp edges and the chains they
//! form, the flat face round a picked triangle, and the circle or cylinder of a hole.
//!
//! [`MeshFeatures::new`] reads a mesh once (sorting its vertices and edges, so milliseconds for a
//! big one, and cancellable) and answers the questions from what it kept:
//!
//! - an edge is sharp when its faces' normals differ by more than [`SHARP_DEGREES`], or when it
//!   has one face (an open border); a corner is a vertex where two sharp edges meet without one
//!   simply carrying on as the other, or where three or more meet. A vertex where a lone sharp
//!   edge ends (a crease fading into a smooth surface) is not a corner, only the chain's end
//!   ([`MeshFeatures::sharp_edges`], [`MeshFeatures::corners`]);
//! - [`MeshFeatures::edge_chain`] follows the sharp edges through a picked one, from corner to
//!   corner or round a loop (`chain.rs`);
//! - [`MeshFeatures::flat_face`] grows the flat region round a seed face and gives its plane,
//!   area and outline (`flat_face.rs`);
//! - [`fit_circle`] fits a hole's rim chain (`fit.rs`) and [`MeshFeatures::cylinder`] the
//!   curved region round a seed face, stopping where flats run on tangent to it (`cylinder.rs`,
//!   which asks `surface_bend.rs` whether the seed's facet is a flat beside rounds or the
//!   surface there bends two ways), both on the small linear algebra of `solve.rs`. The facets the cylinder search walks are
//!   found once, on its first call or up front with [`MeshFeatures::prepare_cylinders`].
//!
//! A host whose UI shares the thread (the web) reads a big mesh with
//! [`MeshFeatures::new_async`] and [`MeshFeatures::prepare_cylinders_async`], and a picked face
//! with [`MeshFeatures::flat_face_async`] and [`MeshFeatures::cylinder_async`]: the same work,
//! the UI offered its turn every [`FACES_PER_YIELD`] faces of each loop over faces ([`pace`]);
//! each sort still runs whole. The plain calls run the same code with no turns offered
//! ([`finish_now`]), so both give the same answer to the bit.
//!
//! Vertices at one position count as one (a mesh read from an STL may hold a separate copy for
//! every face), named by the lowest of their indices, so every answer gives those lowest indices.
//! Everything is in the mesh's own space and in `f64`, and every order that reaches an answer is
//! fixed by vertex or face index.

mod chain;
mod cross_section;
mod cylinder;
mod fit;
mod flat_face;
mod solve;
mod surface_bend;

pub use chain::EdgeChain;
pub use cylinder::CylinderFit;
pub use fit::{fit_circle, CircleFit};
pub use flat_face::{FlatFace, OutlineLoop};

use crate::{CancelToken, Cancelled, Mesh};
use solidmesh_math::Vector3;
use std::future::Future;
use std::task::{Context, Poll, Waker};

/// The least angle, in degrees, the surface turns over a sharp edge, and the least a run of two
/// sharp edges turns at a corner.
pub const SHARP_DEGREES: f64 = 30.0;

/// The cosine of [`SHARP_DEGREES`], as the sharp-edge test compares it (from `libm`, so the
/// same on every platform): faces whose unit normals' dot product is below it meet at a sharp
/// edge.
pub fn sharp_cosine() -> f64 {
    libm::cos(SHARP_DEGREES.to_radians())
}

/// The most, in degrees, the surface may turn between two facets of one cylinder: a cylinder of
/// eleven facets (32.7 degrees each) is measured, one of ten (36) is not.
pub const CYLINDER_JOIN_DEGREES: f64 = 35.0;

/// The cosine of [`CYLINDER_JOIN_DEGREES`] (from `libm`, so the same on every platform).
pub fn cylinder_join_cosine() -> f64 {
    libm::cos(CYLINDER_JOIN_DEGREES.to_radians())
}

/// How many items a loop handles between looks at the cancel token.
pub(crate) const CANCEL_STRIDE: usize = 4096;

/// Why a feature could not be found.
#[derive(Debug, Clone, PartialEq)]
pub enum FeatureError {
    /// The caller cancelled the work.
    Cancelled,
    /// The face index is past the mesh's faces, or the face names a vertex the mesh lacks.
    NoSuchFace(usize),
    /// The face has no area, so it has no direction to grow from.
    DegenerateFace(usize),
    /// The two vertices are not the ends of one edge of the mesh.
    NoSuchEdge(usize, usize),
    /// The edge is not sharp, so it belongs to no chain.
    NotSharp(usize, usize),
    /// A circle needs at least three points that are not all on one line.
    TooFewPoints,
    /// The region is flat, so it has no axis.
    Flat,
    /// The curved region round the face spans fewer than three facets round its axis, too few
    /// to tell a cylinder.
    TooNarrow,
    /// The surface round the face curves across the direction of any one cylinder's axis.
    DoublyCurved,
    /// The face could belong to more than one cylinder, and they disagree.
    Ambiguous,
    /// The curve round the face stops beside surface that does not show it ends there: a
    /// neighbour narrower than three of its facets, or one that keeps turning, so the curve
    /// might go on as some other shape and its radius is not measured.
    EndNotTangent,
    /// The region is not a cylinder: some part of it strays `deviation` from the best cylinder,
    /// more than the `tolerance` allowed.
    NotCylindrical { deviation: f64, tolerance: f64 },
}

impl std::fmt::Display for FeatureError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Cancelled => write!(f, "the search was cancelled"),
            Self::NoSuchFace(face) => write!(f, "face {face} is not a face of the mesh"),
            Self::DegenerateFace(face) => write!(f, "face {face} has no area"),
            Self::NoSuchEdge(a, b) => write!(f, "vertices {a} and {b} share no edge"),
            Self::NotSharp(a, b) => write!(f, "the edge from vertex {a} to {b} is not sharp"),
            Self::TooFewPoints => {
                write!(f, "a circle needs three points that are not on one line")
            }
            Self::Flat => write!(f, "the region is flat, so it has no axis"),
            Self::Ambiguous => write!(
                f,
                "the face could belong to more than one cylinder, so none is measured"
            ),
            Self::EndNotTangent => write!(
                f,
                "the curve stops beside a surface that does not show where it ends, so its \
                 radius is not measured"
            ),
            Self::DoublyCurved => write!(
                f,
                "the surface curves in more than one direction, so it is not a cylinder"
            ),
            Self::TooNarrow => write!(
                f,
                "the curved region spans fewer than three facets, too few to tell a cylinder"
            ),
            Self::NotCylindrical {
                deviation,
                tolerance,
            } => write!(
                f,
                "the region strays {deviation} from the nearest cylinder, more than {tolerance}"
            ),
        }
    }
}

impl std::error::Error for FeatureError {}

impl From<Cancelled> for FeatureError {
    fn from(_: Cancelled) -> Self {
        Self::Cancelled
    }
}

/// [`check_cancel`] at step `step` of a loop over faces, and every [`FACES_PER_YIELD`]th step
/// after the first, the UI offered its turn through `ui_yield` (when there is one).
pub(crate) async fn pace<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
    step: usize,
    cancel: &CancelToken,
    ui_yield: Option<&Y>,
) -> Result<(), FeatureError> {
    check_cancel(step, cancel)?;
    if step > 0 && step.is_multiple_of(FACES_PER_YIELD) {
        offer_turn(ui_yield, cancel).await?;
    }
    Ok(())
}

/// Fails with [`FeatureError::Cancelled`] every [`CANCEL_STRIDE`]th step once `cancel` is set.
pub(crate) fn check_cancel(step: usize, cancel: &CancelToken) -> Result<(), FeatureError> {
    if step.is_multiple_of(CANCEL_STRIDE) && cancel.is_cancelled() {
        return Err(FeatureError::Cancelled);
    }
    Ok(())
}

/// A mesh's welded vertices, faces, edges and sharp features, read once for many questions.
#[derive(Debug, Clone)]
pub struct MeshFeatures {
    /// Every vertex's position in `f64`.
    pub(crate) positions: Vec<Vector3>,
    /// For each vertex, the lowest index of a vertex at its exact position.
    pub(crate) welded: Vec<usize>,
    /// Each face's three welded corners, `None` for a face naming a vertex the mesh lacks.
    pub(crate) corners_of: Vec<Option<[usize; 3]>>,
    /// Each face's unit normal, `None` for a face of no area or a missing corner.
    pub(crate) normals: Vec<Option<Vector3>>,
    /// Every face's sides as (low vertex, high vertex, face), sorted, so an edge's faces sit
    /// together.
    pub(crate) sides: Vec<(usize, usize, usize)>,
    /// Each sharp edge's two welded vertices, the lower first, sorted.
    sharp: Vec<(usize, usize)>,
    /// Each sharp edge from both its vertices, (vertex, other vertex), sorted.
    ends: Vec<(usize, usize)>,
    /// The corners, sorted.
    corners: Vec<usize>,
    /// The diagonal of the mesh's bounds, which scales the distance tolerances.
    pub(crate) size: f64,
    /// The mesh's facets, found the first time the cylinder search needs them.
    pub(crate) facets: std::sync::OnceLock<cross_section::FacetTable>,
}

/// How many faces a reading of a mesh ([`MeshFeatures::new_async`]) or its facet table
/// ([`MeshFeatures::prepare_cylinders_async`]) goes through between offers of the UI's turn.
pub const FACES_PER_YIELD: usize = 16384;

/// Runs `future` to its end at once: a reading given no UI yield never waits on anything
/// outside itself, so it is ready on its first poll.
pub(crate) fn finish_now<F: Future>(future: F) -> F::Output {
    let mut future = std::pin::pin!(future);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
    }
}

/// The UI yield of a reading run at once ([`finish_now`]): none.
pub(crate) const NO_YIELD: Option<&fn() -> std::future::Ready<()>> = None;

/// Offers the UI its turn through `ui_yield` (when there is one), then fails with [`Cancelled`]
/// once `cancel` is set.
pub(crate) async fn offer_turn<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
    ui_yield: Option<&Y>,
    cancel: &CancelToken,
) -> Result<(), Cancelled> {
    if let Some(ui_yield) = ui_yield {
        ui_yield().await;
    }
    if cancel.is_cancelled() {
        return Err(Cancelled);
    }
    Ok(())
}

impl MeshFeatures {
    /// Reads `mesh`, finding its sharp edges and corners; stops with [`Cancelled`] once `cancel`
    /// is set.
    pub fn new(mesh: &Mesh, cancel: &CancelToken) -> Result<Self, Cancelled> {
        finish_now(Self::read(mesh, cancel, NO_YIELD))
    }

    /// [`MeshFeatures::new`] for a job that hands the UI its thread back: the same reading,
    /// giving the same answers, offering the host's `ui_yield` after the vertices are welded,
    /// every [`FACES_PER_YIELD`] faces, and between its sorts. Each sort runs whole between two
    /// offers. A cancelled reading answers [`Cancelled`]; with a `Send + Sync` yield the future
    /// is `Send`.
    pub async fn new_async<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        mesh: &Mesh,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<Self, Cancelled> {
        Self::read(mesh, cancel, ui_yield).await
    }

    /// The one reading behind [`MeshFeatures::new`] and [`MeshFeatures::new_async`].
    async fn read<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        mesh: &Mesh,
        cancel: &CancelToken,
        ui_yield: Option<&Y>,
    ) -> Result<Self, Cancelled> {
        let fail = |step: usize| check_cancel(step, cancel).map_err(|_| Cancelled);
        let positions: Vec<Vector3> = mesh.vertices.iter().map(|v| v.as_vector3()).collect();
        let welded = first_at_each_position(mesh);
        offer_turn(ui_yield, cancel).await?;
        let sharp_cos = sharp_cosine();
        let mut sides = Vec::with_capacity(mesh.faces.len() * 3);
        let mut normals = Vec::with_capacity(mesh.faces.len());
        let mut corners_of = Vec::with_capacity(mesh.faces.len());
        for (index, face) in mesh.faces.iter().enumerate() {
            fail(index)?;
            if index > 0 && index.is_multiple_of(FACES_PER_YIELD) {
                offer_turn(ui_yield, cancel).await?;
            }
            let corners = [face.v0, face.v1, face.v2]
                .map(|i| usize::try_from(i).ok().and_then(|i| welded.get(i).copied()));
            let [Some(a), Some(b), Some(c)] = corners else {
                normals.push(None);
                corners_of.push(None);
                continue;
            };
            corners_of.push(Some([a, b, c]));
            let across = (positions[b] - positions[a]).cross(positions[c] - positions[a]);
            // A face of no area has no direction to compare, but still closes its edges.
            normals.push((across.length_squared() > 0.0).then(|| across.get_normal()));
            for (from, to) in [(a, b), (b, c), (c, a)] {
                if from != to {
                    sides.push((from.min(to), from.max(to), index));
                }
            }
        }
        offer_turn(ui_yield, cancel).await?;
        sides.sort_unstable();
        offer_turn(ui_yield, cancel).await?;
        let sharp: Vec<(usize, usize)> = sides
            .chunk_by(|l, r| (l.0, l.1) == (r.0, r.1))
            .filter(|faces| {
                faces.len() == 1
                    || pairs(faces).any(|(l, r)| match (normals[l.2], normals[r.2]) {
                        (Some(l), Some(r)) => l.dot(r) < sharp_cos,
                        _ => false,
                    })
            })
            .map(|faces| (faces[0].0, faces[0].1))
            .collect();
        let mut ends: Vec<(usize, usize)> =
            sharp.iter().flat_map(|&(a, b)| [(a, b), (b, a)]).collect();
        offer_turn(ui_yield, cancel).await?;
        ends.sort_unstable();
        let corners = ends
            .chunk_by(|l, r| l.0 == r.0)
            .filter(|leaving| match leaving {
                [_] => false,
                [l, r] => {
                    let direction =
                        |end: &(usize, usize)| (positions[end.1] - positions[end.0]).get_normal();
                    // Straight on is -1: the two leave the vertex opposite ways.
                    direction(l).dot(direction(r)) > -sharp_cos
                }
                _ => true,
            })
            .map(|leaving| leaving[0].0)
            .collect();
        let size = bounds_diagonal(&positions);
        Ok(Self {
            positions,
            welded,
            corners_of,
            normals,
            sides,
            sharp,
            ends,
            corners,
            size,
            facets: std::sync::OnceLock::new(),
        })
    }

    /// Each sharp edge's two vertices (welded: the lowest index at each position), the lower
    /// first, in ascending order.
    pub fn sharp_edges(&self) -> &[(usize, usize)] {
        &self.sharp
    }

    /// The corners (welded vertex indices) in ascending order.
    pub fn corners(&self) -> &[usize] {
        &self.corners
    }

    /// The sharp edges leaving welded `vertex`, as (vertex, other vertex).
    pub fn sharp_edges_at(&self, vertex: usize) -> &[(usize, usize)] {
        let from = self.ends.partition_point(|end| end.0 < vertex);
        let to = self.ends.partition_point(|end| end.0 <= vertex);
        &self.ends[from..to]
    }

    /// Whether the edge between vertices `a` and `b` (any copies) is sharp.
    pub fn is_sharp(&self, a: usize, b: usize) -> bool {
        match (self.weld(a), self.weld(b)) {
            (Some(a), Some(b)) => self.sharp.binary_search(&(a.min(b), a.max(b))).is_ok(),
            _ => false,
        }
    }

    /// The welded vertex (lowest index at its position) for vertex `vertex`, `None` past the end.
    pub fn weld(&self, vertex: usize) -> Option<usize> {
        self.welded.get(vertex).copied()
    }

    /// The position of vertex `vertex` in `f64`, `None` past the end.
    pub fn position(&self, vertex: usize) -> Option<Vector3> {
        self.positions.get(vertex).copied()
    }

    /// Side `side` (0, 1 or 2: from corner `side` to the next) of face `face`, as its two welded
    /// vertices.
    pub fn face_edge(&self, face: usize, side: usize) -> Result<(usize, usize), FeatureError> {
        let corners = self.face_corners(face)?;
        let side = side % 3;
        Ok((corners[side], corners[(side + 1) % 3]))
    }

    /// The faces on the edge between welded vertices `a` and `b`, in ascending order.
    pub(crate) fn faces_on(&self, a: usize, b: usize) -> impl Iterator<Item = usize> + '_ {
        let key = (a.min(b), a.max(b));
        let from = self.sides.partition_point(|s| (s.0, s.1) < key);
        let to = self.sides.partition_point(|s| (s.0, s.1) <= key);
        self.sides[from..to].iter().map(|s| s.2)
    }

    pub(crate) fn face_corners(&self, face: usize) -> Result<[usize; 3], FeatureError> {
        self.corners_of
            .get(face)
            .copied()
            .flatten()
            .ok_or(FeatureError::NoSuchFace(face))
    }

    pub(crate) fn face_normal(&self, face: usize) -> Result<Vector3, FeatureError> {
        self.face_corners(face)?;
        self.normals
            .get(face)
            .copied()
            .flatten()
            .ok_or(FeatureError::DegenerateFace(face))
    }

    /// Grows a region of faces from `seeds` across edges with exactly two faces that `joins`
    /// accepts (given the face it leaves, the face it reaches and the edge's welded vertices),
    /// breadth first, never across a sharp edge when `stop_at_sharp` (the cylinder judges its
    /// own join limit); the faces in ascending order. The UI is offered its turn through
    /// `ui_yield` as the region grows ([`pace`]).
    pub(crate) async fn grow_across<F: Future<Output = ()>, Y: Fn() -> F + ?Sized>(
        &self,
        seeds: &[usize],
        cancel: &CancelToken,
        stop_at_sharp: bool,
        mut joins: impl FnMut(usize, usize, (usize, usize)) -> bool,
        ui_yield: Option<&Y>,
    ) -> Result<Vec<usize>, FeatureError> {
        let mut inside = vec![false; self.corners_of.len()];
        let mut region = Vec::with_capacity(seeds.len());
        for &seed in seeds {
            if seed < inside.len() && !inside[seed] {
                inside[seed] = true;
                region.push(seed);
            }
        }
        let mut next = 0;
        while next < region.len() {
            pace(next, cancel, ui_yield).await?;
            let face = region[next];
            next += 1;
            let Ok(corners) = self.face_corners(face) else {
                continue;
            };
            for side in 0..3 {
                let (a, b) = (corners[side], corners[(side + 1) % 3]);
                if a == b || (stop_at_sharp && self.is_sharp(a, b)) {
                    continue;
                }
                let mut faces = self.faces_on(a, b);
                let (Some(first), Some(second), None) = (faces.next(), faces.next(), faces.next())
                else {
                    continue;
                };
                let other = if first == face { second } else { first };
                if !inside[other] && joins(face, other, (a, b)) {
                    inside[other] = true;
                    region.push(other);
                }
            }
        }
        region.sort_unstable();
        Ok(region)
    }
}

/// Every two different items of `items`.
fn pairs<T>(items: &[T]) -> impl Iterator<Item = (&T, &T)> {
    items
        .iter()
        .enumerate()
        .flat_map(|(i, l)| items[i + 1..].iter().map(move |r| (l, r)))
}

/// For each vertex, the lowest index of a vertex at its exact position.
fn first_at_each_position(mesh: &Mesh) -> Vec<usize> {
    // Adding zero makes -0 and 0 one position.
    let key = |i: usize| {
        let v = &mesh.vertices[i];
        [v.x + 0.0, v.y + 0.0, v.z + 0.0].map(f32::to_bits)
    };
    let mut order: Vec<([u32; 3], usize)> = (0..mesh.vertices.len()).map(|i| (key(i), i)).collect();
    order.sort_unstable();
    let mut first = vec![0; order.len()];
    for same in order.chunk_by(|l, r| l.0 == r.0) {
        for &(_, i) in same {
            first[i] = same[0].1;
        }
    }
    first
}

/// The length of the diagonal of the box round `positions`, 0 for none.
fn bounds_diagonal(positions: &[Vector3]) -> f64 {
    let Some(first) = positions.first() else {
        return 0.0;
    };
    let (mut low, mut high) = (*first, *first);
    for p in positions {
        low = Vector3::component_min(low, *p);
        high = Vector3::component_max(high, *p);
    }
    (high - low).length()
}
