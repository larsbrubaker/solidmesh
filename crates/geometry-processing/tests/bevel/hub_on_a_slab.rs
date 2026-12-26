//! A hub standing in the end of a slab, built corner by corner with shared vertices: a many-sided
//! prism (or a tapering one) about the Z axis, and at its foot a slab running from it along +x. The
//! slab's outline leaves the hub at (0, -r) and comes back to it at (0, r); where it leaves along the
//! hub's own tangent, the slab's top narrows to a cusp there. The outline is the caller's, so the
//! same hub takes straight sides, sides at an angle, a nose hugging the hub, or a side with a notch.
//!
//! Its corners come from `libm`, as library code's do, never from std's trig, which differs in the last
//! bits between systems. The part mirrors itself, so its flat faces are cut into triangles between ears
//! that tie, and one last bit there is another mesh; and tests pin what these parts are rounded to.

use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

/// The part, in the frame above.
#[derive(Debug, Clone)]
pub(crate) struct HubOnASlab {
    pub radius: f64,
    /// The hub's sides, a multiple of 4.
    pub sides: usize,
    /// The slab's height, and the hub's above it.
    pub slab: f64,
    pub rise: f64,
    /// How far the hub leans in as it rises, in radians.
    pub lean: f64,
    /// The slab's outline from the hub at (0, -r) round to the hub at (0, r), neither named.
    pub outline: Vec<(f64, f64)>,
    /// A round post standing on the slab as tall as the hub, its axis at (x, 0), and its radius.
    pub post: Option<(f64, f64)>,
}

/// The post's sides.
const POST_SIDES: usize = 48;

/// A part as the kernel reads it, with what the tests pick on it.
pub(crate) struct BuiltHub {
    pub positions: Vec<Vector3>,
    pub indices: Vec<(i32, i32, i32)>,
    /// The hub's root on the slab from (0, -r) round to (0, r), its top on the left's far side.
    pub root: Vec<i32>,
    /// The slab's top edge, the same way round and with the same ends.
    pub edge: Vec<i32>,
    /// The post's root on the slab, clockwise from above from the side nearest the hub and back to
    /// it; empty where there is none.
    pub post: Vec<i32>,
}

impl HubOnASlab {
    /// A plumb hub of radius 40 with 128 sides on a slab whose straight sides are tangent to it.
    pub fn tangent() -> HubOnASlab {
        HubOnASlab {
            radius: 40.0,
            sides: 128,
            slab: 22.0,
            rise: 30.0,
            lean: 0.0,
            outline: vec![(120.0, -40.0), (120.0, 40.0)],
            post: None,
        }
    }

    /// The same hub on a slab hugging it: the outline is half an ellipse tangent to the hub at both
    /// cusps, with a corner beside each of the hub's, so the top is a strip `width` wide at its widest.
    pub fn strip(width: f64) -> HubOnASlab {
        HubOnASlab {
            outline: (1..64)
                .map(|k| {
                    let (sine, cosine) = libm::sincos(std::f64::consts::PI * k as f64 / 64.0);
                    ((40.0 + width) * sine, -40.0 * cosine)
                })
                .collect(),
            ..HubOnASlab::tangent()
        }
    }

    pub fn build(&self) -> BuiltHub {
        let n = self.sides;
        let quarter = n / 4;
        let ring = |radius: f64, z: f64| -> Vec<Vector3> {
            (0..n)
                .map(|i| {
                    // The quarter points exactly, so the slab's sides are tangent there.
                    let (sine, cosine) = match (i % quarter, i / quarter) {
                        (0, 0) => (0.0, 1.0),
                        (0, 1) => (1.0, 0.0),
                        (0, 2) => (0.0, -1.0),
                        (0, 3) => (-1.0, 0.0),
                        _ => libm::sincos(std::f64::consts::TAU * i as f64 / n as f64),
                    };
                    Vector3::new(radius * cosine, radius * sine, z)
                })
                .collect()
        };
        // Vertices: the hub's ring at the slab's top, its ring at the hub's top, the hub's far half
        // on the ground, then the slab's outline on the ground and at its top.
        let mut positions = ring(self.radius, self.slab);
        positions.extend(ring(
            self.radius - (self.rise * libm::tan(self.lean)),
            self.slab + self.rise,
        ));
        let far_half: Vec<usize> = (quarter..=3 * quarter).collect();
        let ground = positions.len();
        let on_the_ground: Vec<Vector3> = far_half
            .iter()
            .map(|&i| Vector3::new(positions[i].x, positions[i].y, 0.0))
            .collect();
        positions.extend(on_the_ground);
        let low = positions.len();
        positions.extend(self.outline.iter().map(|&(x, y)| Vector3::new(x, y, 0.0)));
        let high = positions.len();
        positions.extend(
            self.outline
                .iter()
                .map(|&(x, y)| Vector3::new(x, y, self.slab)),
        );

        let foot = positions.len();
        if let Some((x, radius)) = self.post {
            for z in [self.slab, self.slab + self.rise] {
                positions.extend((0..POST_SIDES).map(|i| {
                    let turned = std::f64::consts::TAU * i as f64 / POST_SIDES as f64;
                    let (sine, cosine) = libm::sincos(turned);
                    Vector3::new(x - (radius * cosine), radius * sine, z)
                }));
            }
        }
        // Both rings run clockwise from above, from the side nearest the hub.
        let post: Vec<usize> = match self.post {
            Some(_) => (0..=POST_SIDES).map(|i| foot + (i % POST_SIDES)).collect(),
            None => Vec::new(),
        };

        let mut indices = Vec::new();
        let mut quad = |a: usize, b: usize, c: usize, d: usize| {
            indices.push((a as i32, b as i32, c as i32));
            indices.push((a as i32, c as i32, d as i32));
        };
        for i in 0..n {
            let j = (i + 1) % n;
            quad(i, j, n + j, n + i);
        }
        let mut below: Vec<usize> = (0..far_half.len()).map(|k| ground + k).collect();
        let mut above: Vec<usize> = far_half.clone();
        below.extend((0..self.outline.len()).map(|k| low + k));
        above.extend((0..self.outline.len()).map(|k| high + k));
        for k in 0..below.len() {
            let l = (k + 1) % below.len();
            quad(below[k], below[l], above[l], above[k]);
        }

        for side in post.windows(2) {
            quad(side[1], side[0], side[0] + POST_SIDES, side[1] + POST_SIDES);
        }
        if self.post.is_some() {
            let cap: Vec<usize> = (0..POST_SIDES)
                .rev()
                .map(|i| foot + POST_SIDES + i)
                .collect();
            indices.extend(clip_ears(&positions, &cap));
        }

        let cap: Vec<usize> = (n..2 * n).collect();
        indices.extend(clip_ears(&positions, &cap));
        indices.extend(
            clip_ears(&positions, &below)
                .into_iter()
                .map(|(a, b, c)| (a, c, b)),
        );
        // The slab's top: out along its outline, back round the hub's near half, with a cut from the
        // hub's nearest side round the post and back.
        let root: Vec<usize> = (3 * quarter..=n + quarter).map(|i| i % n).collect();
        let edge: Vec<usize> = std::iter::once(root[0])
            .chain((0..self.outline.len()).map(|k| high + k))
            .chain(std::iter::once(root[root.len() - 1]))
            .collect();
        let mut top = edge.clone();
        for &v in root[1..root.len() - 1].iter().rev() {
            top.push(v);
            if v == 0 && !post.is_empty() {
                top.extend(&post);
                top.push(v);
            }
        }
        indices.extend(clip_ears(&positions, &top));

        let of = |run: &[usize]| run.iter().map(|&v| v as i32).collect();
        BuiltHub {
            positions,
            indices,
            root: of(&root),
            edge: of(&edge),
            post: of(&post),
        }
    }
}

impl BuiltHub {
    /// The part with a ridge `width` wide on the slab's top along the middle half of the root, as far
    /// from the root as it is wide and half as high. The ridge's three creases run beside the root and
    /// meet at its two ends, each on the root and neither at an end of it.
    pub fn with_a_ridge_beside_the_root(mut self, width: f64) -> BuiltHub {
        let count = self.root.len();
        let root = self.root[count / 4..=count * 3 / 4].to_vec();
        let level = self.positions[root[0] as usize].z;
        let between = 1..root.len() - 1;
        // From the root out: the ridge's near foot, its crest and its far foot.
        let mut rows = vec![root.clone(); 4];
        for (row, out, up) in [(1, 1.0, 0.0), (2, 1.5, 0.5), (3, 2.0, 0.0)] {
            for k in between.clone() {
                let p = self.positions[root[k] as usize];
                let grown = 1.0 + (out * width / libm::hypot(p.x, p.y));
                rows[row][k] = self.positions.len() as i32;
                self.positions
                    .push(Vector3::new(p.x * grown, p.y * grown, level + (up * width)));
            }
        }
        // What is left of the slab's top, the triangles lying wholly at its height, starts past them.
        for t in &mut self.indices {
            let on_top = [t.0, t.1, t.2]
                .iter()
                .all(|&v| self.positions[v as usize].z == level);
            for v in [&mut t.0, &mut t.1, &mut t.2] {
                if let Some(k) = between.clone().find(|&k| on_top && root[k] == *v) {
                    *v = rows[3][k];
                }
            }
        }
        for pair in rows.windows(2) {
            for k in 1..root.len() {
                self.indices.extend(
                    [
                        (pair[0][k - 1], pair[1][k - 1], pair[1][k]),
                        (pair[0][k - 1], pair[1][k], pair[0][k]),
                    ]
                    .into_iter()
                    .filter(|t| t.0 != t.1 && t.1 != t.2),
                );
            }
        }
        self
    }

    /// The part carried by `place`, the winding turned over where it mirrors.
    pub fn mesh(&self, place: impl Fn(Vector3) -> Vector3, mirrors: bool) -> Mesh {
        let vertices: Vec<f64> = self
            .positions
            .iter()
            .flat_map(|&p| {
                let p = place(p);
                [p.x, p.y, p.z]
            })
            .collect();
        let faces: Vec<i32> = self
            .indices
            .iter()
            .flat_map(|&(a, b, c)| if mirrors { [a, c, b] } else { [a, b, c] })
            .collect();
        Mesh::from_arrays(&vertices, &faces)
    }

    /// The pick of root edge `k`, carried by `place`: the edge alone, or the whole run it lies in.
    pub fn pick(
        &self,
        k: usize,
        kind: BevelSelectionKind,
        place: impl Fn(Vector3) -> Vector3,
    ) -> BevelEdgeGroup {
        self.pick_of((self.root[k], self.root[k + 1]), kind, place)
    }

    /// The pick of any edge of the slab's top, by its ends.
    pub fn pick_of(
        &self,
        ends: (i32, i32),
        kind: BevelSelectionKind,
        place: impl Fn(Vector3) -> Vector3,
    ) -> BevelEdgeGroup {
        let at = |v: i32| place(self.positions[v as usize]);
        let (a, b) = (at(ends.0), at(ends.1));
        let faces = self.indices.iter().filter(|t| {
            let on = [t.0, t.1, t.2];
            on.contains(&ends.0) && on.contains(&ends.1)
        });
        // Out of the part whichever way the carried winding runs: a point just inside the slab, on the
        // way to the axis of what stands on it there.
        let axis = if self.post.contains(&ends.0) {
            let ring = &self.post[1..];
            ring.iter()
                .map(|&v| self.positions[v as usize])
                .fold(Vector3::ZERO, |sum, p| sum + p)
                / ring.len() as f64
        } else {
            Vector3::ZERO
        };
        let inside = place(
            ((self.positions[ends.0 as usize] + self.positions[ends.1 as usize]) * 0.5)
                - Vector3::new(0.0, 0.0, 1.0)
                - ((self.positions[ends.0 as usize] - axis) * 1e-2),
        );
        let normals: Vec<Vector3> = faces
            .map(|t| {
                let normal = (at(t.1) - at(t.0)).cross(at(t.2) - at(t.0)).get_normal();
                if normal.dot(inside - a) > 0.0 {
                    normal * -1.0
                } else {
                    normal
                }
            })
            .collect();
        let middle = (a + b) * 0.5;
        BevelEdgeGroup {
            selection_kind: kind,
            anchor_midpoint: middle,
            anchor_direction: (b - a).get_normal(),
            anchor_normal0: normals[0],
            anchor_plane_distance0: normals[0].dot(middle),
            anchor_normal1: normals[1],
            anchor_plane_distance1: normals[1].dot(middle),
            ..BevelEdgeGroup::default()
        }
    }

    /// The slab's top edge as segments.
    pub fn edge_segments(&self) -> Vec<(Vector3, Vector3)> {
        self.edge
            .windows(2)
            .map(|e| (self.positions[e[0] as usize], self.positions[e[1] as usize]))
            .collect()
    }
}

/// A polygon in a plane of constant z, counterclockwise from above, as triangles on its corners.
pub(crate) fn clip_ears(positions: &[Vector3], polygon: &[usize]) -> Vec<(i32, i32, i32)> {
    let area = |a: usize, b: usize, c: usize| {
        let (a, b, c) = (positions[a], positions[b], positions[c]);
        ((b.x - a.x) * (c.y - a.y)) - ((b.y - a.y) * (c.x - a.x))
    };
    let mut left = polygon.to_vec();
    let mut triangles = Vec::new();
    while left.len() > 3 {
        let count = left.len();
        // The fattest ear, so no run of slivers is left for the end.
        let ear = (0..count)
            .filter_map(|i| {
                let (a, b, c) = (
                    left[(i + count - 1) % count],
                    left[i],
                    left[(i + 1) % count],
                );
                let turn = area(a, b, c);
                let empty = left.iter().all(|&p| {
                    p == a
                        || p == b
                        || p == c
                        || area(a, b, p) < 0.0
                        || area(b, c, p) < 0.0
                        || area(c, a, p) < 0.0
                });
                let across = positions[c] - positions[a];
                (turn > 1e-9 && empty).then(|| (turn / across.length_squared(), i))
            })
            .max_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)))
            .expect("a simple polygon has an ear")
            .1;
        triangles.push((
            left[(ear + count - 1) % count] as i32,
            left[ear] as i32,
            left[(ear + 1) % count] as i32,
        ));
        left.remove(ear);
    }
    triangles.push((left[0] as i32, left[1] as i32, left[2] as i32));
    triangles
}
