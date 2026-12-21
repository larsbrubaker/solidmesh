//! Tangent fillets at the sharp end of a circular cut. Work on the
//! recovered support circle so the fit is independent of chord length.
use super::{
    rail_profile::{project, Loft, Profile},
    BevelSurfacePartBuilder, RimLoop,
};
use solidmesh_math::{Vector2 as V, Vector3};
use solidmesh_mesh::Mesh;
use std::rc::Rc;

#[derive(Clone, Copy)]
pub(super) struct Circle {
    pub center: V,
    pub radius: f64,
}

impl Circle {
    // Centered least squares, then require every point to agree.
    pub fn fit(pts: &[V]) -> Option<Self> {
        if pts.len() < 5 {
            return None;
        }
        let n = pts.len() as f64;
        let mid = pts.iter().fold(V::ZERO, |p, &q| p + q) / n;
        let (mut xx, mut xy, mut yy) = (0., 0., 0.);
        let mut rhs = V::ZERO;
        for &p in pts {
            let d = p - mid;
            xx += d.x * d.x;
            xy += d.x * d.y;
            yy += d.y * d.y;
            rhs += d * d.length_squared();
        }
        let det = xx * yy - xy * xy;
        if det <= 1e-10 * (xx + yy) * (xx + yy) {
            return None;
        }
        let center = mid + V::new(rhs.x * yy - rhs.y * xy, rhs.y * xx - rhs.x * xy) / (2. * det);
        let radius = pts.iter().map(|p| p.distance(center)).sum::<f64>() / n;
        let tol = 8. * f32::EPSILON as f64 * (radius + center.length());
        if !(radius > tol
            && pts
                .iter()
                .all(|p| (p.distance(center) - radius).abs() <= tol))
        {
            return None;
        }
        Some(Self { center, radius })
    }
}

// Start included, end supplied by the next arc.
fn arc(out: &mut Vec<V>, c: V, a: V, b: V, positive: bool, n: usize) {
    let p = a - c;
    let q = b - c;
    let mut sweep = libm::atan2(p.cross(q), p.dot(q));
    if positive && sweep < 0. {
        sweep += std::f64::consts::TAU;
    }
    if !positive && sweep > 0. {
        sweep -= std::f64::consts::TAU;
    }
    for i in 0..n {
        out.push(c + p.get_rotated(sweep * i as f64 / n as f64));
    }
}

fn knife(pts: &[V], r: f64, n: usize) -> Option<Vec<V>> {
    // The pick is at index zero, followed by the straight tangent.
    let l = pts.len();
    let mut i = l - 1;
    while i > 1 && (pts[i] - pts[i - 1]).cross(pts[(i + 1) % l] - pts[i]) < 0. {
        i -= 1;
    }
    let wall = Circle::fit(&pts[i..])?;
    let along = V::normalized(pts[1] - pts[0]);
    let normal = along.get_perpendicular_left();
    let v = wall.center - pts[0];
    let scale = wall.radius;
    if v.dot(along).abs() > scale * 1e-4 || (v.dot(normal) - scale).abs() > scale * 1e-4 {
        return None;
    }
    let d = v.dot(along) + ((scale + r).powi(2) - (v.dot(normal) - r).powi(2)).sqrt();
    let wall_center = wall.center;
    if !(d > 0. && d < pts[1].distance(pts[0])) {
        return None;
    }
    let flat = pts[0] + along * d;
    let center = flat + normal * r;
    let contact = wall_center + (center - wall_center) * (scale / (scale + r));
    let mut ring = pts[1..i].to_vec();
    // Fit the whole wall instead of propagating one rounded endpoint's
    // radius along the arc. Keep the actual vertex at the distant seam.
    let start = wall_center + V::normalized(pts[i] - wall_center) * scale;
    arc(&mut ring, wall_center, start, contact, false, n * 2);
    ring[i - 1] = pts[i];
    arc(&mut ring, center, contact, flat, true, n * 2);
    ring.push(flat);
    Some(ring)
}

impl BevelSurfacePartBuilder {
    pub(super) fn arc_contact(&self, loops: &[Rc<RimLoop>]) -> Option<(Mesh, f64, Vector3)> {
        if !self.round_profile || !(1..=4096).contains(&self.segments) {
            return None;
        }
        let edges: Vec<_> = loops.iter().flat_map(|l| &l.edges).collect();
        if !(1..=2).contains(&edges.len()) {
            return None;
        }
        let e = edges[0];
        if edges.len() == 1 && e.turn_angle_degrees < 150. {
            return None;
        }
        let axis = (0..3).find(|&i| e.direction[i].abs() == 1.)?;
        let profile = Profile::read(&self.working_mesh, axis)?;
        let mut pts = profile.ring;
        let i = pts.iter().position(|p| *p == project(e.start, axis))?;
        pts.rotate_left(i);
        let r = self.size;
        let n = self.segments as usize;
        let ring = if edges.len() == 2 {
            let other = edges[1];
            if other.direction[axis].abs() != 1.
                || e.turn_angle_degrees <= 0.
                || other.turn_angle_degrees <= 0.
            {
                return None;
            }
            let j = pts.iter().position(|p| *p == project(other.start, axis))?;
            if j < 6 || j + 6 > pts.len() {
                return None;
            }
            notch(&pts, j, r, n)?
        } else {
            knife(&pts, r, n).or_else(|| {
                // Reflect and reverse so the circular wall precedes the tip.
                pts[1..].reverse();
                for p in &mut pts {
                    p.x = -p.x;
                }
                let mut ring = knife(&pts, r, n)?;
                ring.reverse();
                for p in &mut ring {
                    p.x = -p.x;
                }
                Some(ring)
            })?
        };
        let mut loft = Loft::new(axis);
        loft.ring(&ring, profile.lo)?;
        loft.ring(&ring, profile.hi)?;
        Some((loft.finish()?, r, e.start))
    }
}

// The centres of the two fillets are the intersections of the outer
// circle inset by r and the cutting circle expanded by r. Exclude the
// boolean intersection vertices from the fit: they lie on chords.
fn notch(pts: &[V], split: usize, r: f64, n: usize) -> Option<Vec<V>> {
    let a = &pts[1..split];
    let b = &pts[split + 1..];
    let orientation = |p: &[V]| (p[1] - p[0]).cross(p[2] - p[1]);
    let (outer, hole) = if orientation(a) > 0. { (a, b) } else { (b, a) };
    if orientation(outer) <= 0. || orientation(hole) >= 0. {
        return None;
    }
    let main = Circle::fit(outer)?;
    let tool = Circle::fit(hole)?;
    let delta = tool.center - main.center;
    let d = delta.length();
    let u = main.radius - r;
    let v = tool.radius + r;
    if u <= 0. || d >= u + v || d <= (u - v).abs() {
        return None;
    }
    let dir = delta / d;
    let x = (u * u - v * v + d * d) / (2. * d);
    let y = (u * u - x * x).sqrt();
    let p = main.center + dir * x;
    let q = dir.get_perpendicular_left() * y;
    let centers = [p + q, p - q];
    let [a, b] = centers.map(|c| main.center + (c - main.center) * (main.radius / u));
    let [e, f] = centers.map(|c| tool.center + (c - tool.center) * (tool.radius / v));
    let mut ring = Vec::new();
    arc(&mut ring, main.center, a, b, true, 8 * n);
    arc(&mut ring, centers[1], b, f, true, 2 * n);
    arc(&mut ring, tool.center, f, e, false, 4 * n);
    arc(&mut ring, centers[0], e, a, true, 2 * n);
    Some(ring)
}
