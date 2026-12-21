//! Parallel offsets of a smooth extruded rim. Preserve the radial
//! normals of circular quadrants, including when a chamfer consumes
//! one completely, and clip tall rounds to the opposite end plane.
use super::{
    rail_profile::{Loft, Profile},
    BevelSurfacePartBuilder, RimLoop,
};
use solidmesh_math::{Vector2 as V, Vector3};
use solidmesh_mesh::Mesh;
use std::rc::Rc;

impl Profile {
    // For a rounded rectangle project onto its inset core. The
    // residual is radial on each arc and normal along the flats.
    fn rounded_rectangle(&self) -> Option<(f64, Vec<V>)> {
        let pts = &self.ring;
        let lo = pts.iter().copied().fold(pts[0], V::min);
        let hi = pts.iter().copied().fold(pts[0], V::max);
        let radius = pts
            .iter()
            .filter(|p| p.x == lo.x)
            .map(|p| p.y - lo.y)
            .fold(f64::INFINITY, f64::min);
        let half = (hi - lo) * 0.5;
        let tol = 2e-6 * (hi - lo).length();
        if radius <= tol || radius > half.x.min(half.y) + tol {
            return None;
        }
        let radius = radius.min(half.x).min(half.y);
        let r = V::new(radius, radius);
        let centers = pts
            .iter()
            .map(|&p| {
                let c = V::clamp(p, lo + r, hi - r);
                (((p - c).length() - radius).abs() <= tol).then_some(c)
            })
            .collect::<Option<Vec<_>>>()?;
        Some((radius, centers))
    }
}

impl BevelSurfacePartBuilder {
    pub(super) fn rim_profile(&self, loops: &[Rc<RimLoop>]) -> Option<(Mesh, f64, Vector3)> {
        let edges: Vec<_> = loops.iter().flat_map(|l| &l.edges).collect();
        if edges.len() < 8 {
            return None;
        }
        let edge = edges[0];
        let k = (0..3).find(|&k| {
            edges
                .iter()
                .all(|e| e.start[k] == edge.start[k] && e.end[k] == edge.start[k])
        })?;
        let profile = Profile::read(&self.working_mesh, k)?;
        if edges.len() != profile.ring.len() || !edges.iter().all(|e| e.turn_angle_degrees > 0.) {
            return None;
        }
        let starts: std::collections::HashSet<_> =
            edges.iter().map(|e| e.mesh_edge_index).collect();
        if starts.len() != edges.len() {
            return None;
        }
        let top = edge.start[k] == profile.hi;
        let height = profile.hi - profile.lo;
        let pts = &profile.ring;
        let Some((radius, centers)) = profile.rounded_rectangle() else {
            if self.round_profile || self.size >= height {
                return None;
            }
            // A varying-curvature rim carries a normal at each station.
            // Only smooth turns with a forward, simple offset qualify.
            let n = pts.len();
            let mut inner = Vec::with_capacity(n);
            for i in 0..n {
                let a = V::normalized(pts[i] - pts[(i + n - 1) % n]);
                let b = V::normalized(pts[(i + 1) % n] - pts[i]);
                if a.dot(b) < 0.95 {
                    return None;
                }
                inner.push(pts[i] + V::normalized(a + b).get_perpendicular_left() * self.size);
            }
            for i in 0..n {
                let j = (i + 1) % n;
                if (inner[j] - inner[i]).dot(pts[j] - pts[i]) <= 0. {
                    return None;
                }
            }
            let mut loft = Loft::new(k);
            if top {
                loft.ring(pts, profile.lo)?;
                loft.ring(pts, profile.hi - self.size)?;
                loft.ring(&inner, profile.hi)?;
            } else {
                loft.ring(&inner, profile.lo)?;
                loft.ring(pts, profile.lo + self.size)?;
                loft.ring(pts, profile.hi)?;
            }
            return Some((loft.finish()?, self.size, edge.start));
        };
        let mut r = self.size;
        if self.round_profile && r >= radius || !self.round_profile && (r > radius || r > height) {
            return None;
        }
        // Opposite ends of a quarter arc must be distinguishable at
        // twice the approximation tolerance. Exact collapse is valid.
        if !self.round_profile && r < radius {
            let fit = radius - std::f64::consts::SQRT_2 * 0.00016;
            if r > fit {
                r = fit;
            }
        }
        if r <= 0. {
            return None;
        }
        let n = if self.round_profile { self.segments } else { 1 };
        if !(1..=4096).contains(&n) || pts.len().checked_mul(n as usize)? > 4_000_000 {
            return None;
        }
        let mut loft = Loft::new(k);
        let z = |depth: f64| {
            if top {
                profile.hi - depth
            } else {
                profile.lo + depth
            }
        };
        if top && height > r {
            loft.ring(pts, profile.lo)?;
        }
        let end = if height >= r {
            std::f64::consts::FRAC_PI_2
        } else {
            libm::acos(1. - height / r)
        };
        for i in 0..=n {
            let j = if top { n - i } else { i };
            let (depth, inset) = if j == 0 {
                (0., r)
            } else if j == n && height >= r {
                (r, 0.)
            } else {
                let (s, c) = libm::sincos(end * f64::from(j) / f64::from(n));
                (if j == n { height } else { r * (1. - c) }, r * (1. - s))
            };
            let ring: Vec<_> = pts
                .iter()
                .zip(&centers)
                .map(|(&p, &c)| c + (p - c) * ((radius - inset) / radius))
                .collect();
            loft.ring(&ring, z(depth))?;
        }
        if !top && height > r {
            loft.ring(pts, profile.hi)?;
        }
        Some((loft.finish()?, r, edge.start))
    }
}
