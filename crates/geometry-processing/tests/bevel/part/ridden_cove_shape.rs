//! The shape owed to a cove round the root of a hub standing in the end of a slab whose sides are
//! tangent to it, and what a built part comes to against it (`part_slot_mount_tests.rs`,
//! `part_ridden_crease_tests.rs`).
//!
//! The hub stands on the slab's top about the Z axis, plumb or tapering, and the slab runs from it
//! along +x between sides y = -d and y = d. Toward x = 0 the top narrows to nothing between the
//! hub and the slab's edge, so the cove has no room to land on it. The edge was not picked: it stays
//! where it is and sharp, and in every plane through the axis the cove is the circle of the asked
//! radius tangent to the hub THROUGH the edge, which stands lower on the hub the narrower the top,
//! down to nothing at x = 0. Where the top is wide enough it is the plain cove, tangent to both.

use std::collections::HashMap;

use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

/// The parts of the hub and slab the cove is drawn between, in the frame above.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RiddenCove {
    /// The hub's radius at the slab's top.
    pub hub: f64,
    /// How far the slab reaches along +x where its outline is half an ellipse, tangent to the hub
    /// at x = 0; `None` where it runs on between two straight sides.
    pub nose: Option<f64>,
    /// The height of the slab's top.
    pub top: f64,
    /// How far the hub leans in as it rises, in radians: 0 where it is plumb.
    pub lean: f64,
    /// The cove's radius.
    pub radius: f64,
    /// How far the part's own corners stand off its faces at the most.
    pub loose: f64,
}

/// What a built part comes to against the shape owed. Angles are in degrees.
#[derive(Debug)]
pub(crate) struct Measured {
    /// How many corners the cove's facets have.
    pub corners: usize,
    /// The farthest one stands off the shape, and where.
    pub off: (f64, Vector3),
    /// The most a facet of the cove faces off the shape's own normal at its middle, and where.
    pub faces_off: (f64, Vector3),
    /// The sharpest turn between two facets, either of them the cove's, but across the slab's
    /// edge, and where. Where the round runs down into a cusp the shape itself turns along the
    /// slab's edge, by more a facet the coarser the hub's facets are.
    pub turn: (f64, Vector3),
    /// The most two such facets turn past what the shape turns between their middles, and where: a
    /// fold.
    pub fold: (f64, Vector3),
    /// How many facets lie in a side of the slab and reach above its top.
    pub above_the_top: usize,
    /// How much of the slab's top edge, both sides, is not in the part as a line of edges.
    pub edge_lost: f64,
}

type Facet = [Vector3; 3];

impl RiddenCove {
    /// How wide the slab's top is in the plane through the axis and `p`.
    fn width(&self, p: Vector3) -> f64 {
        if p.x <= 0.0 {
            return 0.0;
        }
        (self.outline(p) - self.hub).max(0.0)
    }

    /// How far from the axis the slab's outline stands in that plane.
    fn outline(&self, p: Vector3) -> f64 {
        let (cosine, sine) = (p.x / p.x.hypot(p.y), p.y.abs() / p.x.hypot(p.y));
        match self.nose {
            Some(nose) => (cosine / nose).hypot(sine / self.hub).recip(),
            None => self.hub / sine,
        }
    }

    /// How far up the hub from its root the cove stands in that plane.
    fn setback(&self, p: Vector3) -> f64 {
        let plain = self.radius
            * (std::f64::consts::FRAC_PI_4 + (self.lean / 2.0))
                .tan()
                .recip();
        let w = self.width(p);
        if w >= plain {
            return plain;
        }
        // Tangent to the hub a distance h up it, the centre a radius off the hub, through the edge:
        // |edge - centre| = radius, solved for h.
        let (up, out) = (w * self.lean.sin(), w * self.lean.cos());
        (out * (2.0 * self.radius - out)).sqrt() - up
    }

    /// The signed distance of `p` from the cove's circle in the plane through the axis and `p`,
    /// positive inside the part.
    pub fn off(&self, p: Vector3) -> f64 {
        let h = self.setback(p);
        let (sine, cosine) = self.lean.sin_cos();
        let centre = (
            self.hub - (h * sine) + (self.radius * cosine),
            self.top + (h * cosine) + (self.radius * sine),
        );
        (p.x.hypot(p.y) - centre.0).hypot(p.z - centre.1) - self.radius
    }

    /// The way the shape faces at `p`, out of the part.
    fn normal(&self, p: Vector3) -> Vector3 {
        let step = 1e-5;
        let slope = |d: Vector3| self.off(p - d * step) - self.off(p + d * step);
        Vector3::new(
            slope(Vector3::new(1.0, 0.0, 0.0)),
            slope(Vector3::new(0.0, 1.0, 0.0)),
            slope(Vector3::new(0.0, 0.0, 1.0)),
        )
        .get_normal()
    }

    /// The way the shape faces in the middle of a facet: the hub's or the slab's own face where the
    /// facet is not the cove's.
    fn faces(&self, facet: &Facet) -> Vector3 {
        let middle = middle_of(facet);
        if self.is_the_coves(facet) {
            return self.normal(middle);
        }
        if facet.iter().all(|p| p.z < self.top + 1e-4) {
            return Vector3::new(0.0, 0.0, 1.0);
        }
        let out = Vector3::new(middle.x, middle.y, 0.0).get_normal() * self.lean.cos();
        Vector3::new(out.x, out.y, self.lean.sin())
    }

    fn on_the_hub(&self, p: Vector3) -> bool {
        p.x.hypot(p.y) <= self.hub - ((p.z - self.top) * self.lean.tan()) + 2e-5
    }

    fn on_a_side(&self, p: Vector3) -> bool {
        p.x > -1e-4 && (p.x.hypot(p.y) - self.outline(p)).abs() < self.loose + 1e-4
    }

    /// Whether the facet is the cove's: in the ring it is drawn in, and on none of the part's own
    /// faces.
    fn is_the_coves(&self, facet: &Facet) -> bool {
        let middle = middle_of(facet);
        let reach = self.radius * 1.1;
        middle.x > 0.0
            && middle.z < self.top + reach
            && middle.x.hypot(middle.y) < self.hub + reach
            && facet.iter().all(|p| p.z > self.top - 1e-4)
            && !facet.iter().all(|p| p.z < self.top + 1e-4)
            && !facet.iter().all(|&p| self.on_the_hub(p))
            && !facet.iter().all(|&p| self.on_a_side(p))
    }

    /// The cove's facets.
    pub fn facets(&self, mesh: &Mesh) -> Vec<Facet> {
        facets_of(mesh)
            .into_iter()
            .filter(|facet| self.is_the_coves(facet))
            .collect()
    }

    /// The part against the shape owed; `edge` is the slab's top edge, as segments.
    pub fn measure(&self, mesh: &Mesh, edge: &[(Vector3, Vector3)]) -> Measured {
        let all = facets_of(mesh);
        let coves: Vec<bool> = all.iter().map(|facet| self.is_the_coves(facet)).collect();
        let own: Vec<&Facet> = all
            .iter()
            .zip(&coves)
            .filter(|(_, &own)| own)
            .map(|(facet, _)| facet)
            .collect();
        let farthest = |a: (f64, Vector3), b: (f64, Vector3)| if b.0 > a.0 { b } else { a };
        let none = (0.0, Vector3::ZERO);
        let off = own
            .iter()
            .flat_map(|facet| facet.iter())
            .map(|&p| (self.off(p).abs(), p))
            .fold(none, farthest);
        let faces_off = own
            .iter()
            .filter(|facet| !is_a_sliver(facet))
            .map(|facet| {
                let at = middle_of(facet);
                (angle(normal_of(facet), self.normal(at)), at)
            })
            .fold(none, farthest);

        let bits = |p: Vector3| [p.x, p.y, p.z].map(|c| ((c + 0.0) as f32).to_bits());
        let mut on: HashMap<[[u32; 3]; 2], Vec<usize>> = HashMap::new();
        for (i, facet) in all.iter().enumerate() {
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let mut key = [bits(facet[a]), bits(facet[b])];
                key.sort_unstable();
                on.entry(key).or_default().push(i);
            }
        }
        let in_a_side = |i: usize| {
            all[i].iter().all(|&p| self.on_a_side(p)) && !all[i].iter().all(|&p| self.on_the_hub(p))
        };
        let under_the_edge = |i: usize| all[i].iter().any(|p| p.z < self.top - 1e-3);
        // The facet across an edge, or past the slivers on it.
        let across = |mut from: usize, mut edge: (usize, usize)| {
            for _ in 0..8 {
                let mut key = [bits(all[from][edge.0]), bits(all[from][edge.1])];
                key.sort_unstable();
                let next = *on[&key].iter().find(|&&i| i != from)?;
                if !is_a_sliver(&all[next]) {
                    return Some(next);
                }
                // Out by the sliver's longest side but the one it was come in by.
                let length = |&(a, b): &(usize, usize)| (all[next][b] - all[next][a]).length();
                edge = [(0, 1), (1, 2), (2, 0)]
                    .into_iter()
                    .filter(|&(a, b)| {
                        let mut out = [bits(all[next][a]), bits(all[next][b])];
                        out.sort_unstable();
                        out != key
                    })
                    .max_by(|a, b| length(a).total_cmp(&length(b)))?;
                from = next;
            }
            None
        };
        let (mut turn, mut fold) = (none, none);
        for i in (0..all.len()).filter(|&i| coves[i] && !is_a_sliver(&all[i])) {
            for edge in [(0, 1), (1, 2), (2, 0)] {
                let Some(next) = across(i, edge).filter(|&next| !under_the_edge(next)) else {
                    continue;
                };
                let turns = angle(normal_of(&all[i]), normal_of(&all[next]));
                let owed = angle(self.faces(&all[i]), self.faces(&all[next]));
                turn = farthest(turn, (turns, middle_of(&all[i])));
                fold = farthest(fold, (turns - owed, middle_of(&all[i])));
            }
        }

        let above_the_top = all
            .iter()
            .enumerate()
            .filter(|&(i, facet)| in_a_side(i) && facet.iter().any(|p| p.z > self.top + 1e-5))
            .count();
        let edge_lost = edge
            .iter()
            .map(|&(a, b)| lost_of_the_line(&all, a, b))
            .sum();
        Measured {
            corners: own.len() * 3,
            off,
            faces_off,
            turn,
            fold,
            above_the_top,
            edge_lost,
        }
    }

    /// The most the shape turns along the slab's edge, in degrees, from one side of a hub of
    /// `sides` sides to the next: a facet of the cove spans one side, so it cannot turn less.
    pub fn turn_a_side(&self, sides: usize) -> f64 {
        let facing = |k: usize| {
            let (sine, cosine) = (std::f64::consts::TAU * k as f64 / sides as f64).sin_cos();
            let out = Vector3::new(sine, cosine, 0.0);
            self.normal(out * self.outline(out) + Vector3::new(0.0, 0.0, self.top))
        };
        (1..sides / 4)
            .map(|k| angle(facing(k), facing(k + 1)))
            .fold(0.0, f64::max)
    }

    /// How far the cove's -y half stands off the +y half's mirror image, and the most a facet of
    /// it faces off the mirrored facet it lies on, up to `length` from the cusps, in degrees.
    pub fn mirror_images(&self, mesh: &Mesh, length: f64) -> (f64, f64) {
        let facets = self.facets(mesh);
        let near = |f: &&Facet| middle_of(f).x < length;
        let there: Vec<Facet> = facets
            .iter()
            .filter(|f| middle_of(f).y > 0.0 && !is_a_sliver(f))
            .map(|f| f.map(|p| Vector3::new(p.x, -p.y, p.z)))
            // A mirrored facet runs the other way round.
            .map(|[a, b, c]| [a, c, b])
            .collect();
        let (mut off, mut faces_off): (f64, f64) = (0.0, 0.0);
        for facet in facets
            .iter()
            .filter(|f| middle_of(f).y < 0.0 && !is_a_sliver(f))
            .filter(near)
        {
            let at = middle_of(facet);
            let (distance, on) = there
                .iter()
                .map(|other| ((closest_on(other, at) - at).length(), other))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .expect("a cove on the far side too");
            off = off.max(distance);
            faces_off = faces_off.max(angle(normal_of(facet), normal_of(on)));
        }
        (off, faces_off)
    }
}

/// How much of the line from `a` to `b` no facet's edge runs along.
fn lost_of_the_line(all: &[Facet], a: Vector3, b: Vector3) -> f64 {
    let length = (b - a).length();
    let along = (b - a).get_normal();
    let on_it = |p: Vector3| (p - a).cross(along).length() < 1e-4;
    let mut runs: Vec<(f64, f64)> = all
        .iter()
        .flat_map(|f| [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])])
        .filter(|&(from, to)| on_it(from) && on_it(to))
        .map(|(from, to)| ((from - a).dot(along), (to - a).dot(along)))
        .map(|(from, to)| (from.min(to), from.max(to)))
        .collect();
    runs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut to, mut lost) = (0.0, 0.0);
    for (from, end) in runs {
        lost += (from.min(length) - to).max(0.0);
        to = f64::max(to, end);
    }
    lost + (length - to).max(0.0)
}

fn facets_of(mesh: &Mesh) -> Vec<Facet> {
    mesh.faces
        .iter()
        .map(|f| [f.v0, f.v1, f.v2].map(|v| Vector3::from_vector3_float(mesh.vertices[v as usize])))
        .collect()
}

/// Whether a facet is thinner than the corners' own single precision lets it face any way in
/// particular: a thousandth across.
fn is_a_sliver(facet: &Facet) -> bool {
    let longest = [(0, 1), (1, 2), (2, 0)]
        .into_iter()
        .map(|(a, b)| (facet[b] - facet[a]).length())
        .fold(0.0, f64::max);
    let doubled = (facet[1] - facet[0]).cross(facet[2] - facet[0]).length();
    doubled <= 1e-3 * longest
}

fn middle_of(facet: &Facet) -> Vector3 {
    (facet[0] + facet[1] + facet[2]) * (1.0 / 3.0)
}

fn normal_of(facet: &Facet) -> Vector3 {
    (facet[1] - facet[0])
        .cross(facet[2] - facet[0])
        .get_normal()
}

fn angle(a: Vector3, b: Vector3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

/// The point of a facet nearest `p`.
fn closest_on(facet: &Facet, p: Vector3) -> Vector3 {
    let normal = normal_of(facet);
    let on_the_plane = p - (normal * normal.dot(p - facet[0]));
    let edges = [(0, 1), (1, 2), (2, 0)].map(|(i, j)| (facet[i], facet[j]));
    if edges
        .iter()
        .all(|&(a, b)| (b - a).cross(on_the_plane - a).dot(normal) >= 0.0)
    {
        return on_the_plane;
    }

    edges
        .into_iter()
        .map(|(a, b)| {
            let along = b - a;
            let t = ((p - a).dot(along) / along.length_squared()).clamp(0.0, 1.0);
            a + (along * t)
        })
        .min_by(|a, b| (*a - p).length().total_cmp(&(*b - p).length()))
        .expect("three edges")
}
