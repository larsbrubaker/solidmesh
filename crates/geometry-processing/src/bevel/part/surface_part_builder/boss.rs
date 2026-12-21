//! Constant-radius rounds where a circular boss meets a rectangular
//! ledge. Intersect the offset cylinder with the offset plane to
//! locate each ball centre, even when the boss is inclined.
use super::{
    arc_contact::Circle,
    prism_strip::band,
    rail_profile::{lift, project, Loft},
    BevelSurfacePartBuilder, RimLoop,
};
use solidmesh_math::{Vector2 as V, Vector3 as P, Vector3Float};
use solidmesh_mesh::{data_converters_2d::CachedTesselator, Mesh};
use std::rc::Rc;

struct Boss {
    center: P,
    axis: P,
    radius: f64,
    normals: Vec<P>,
    inner_edges: usize,
    outer_edges: usize,
}

impl Boss {
    fn read(mesh: &Mesh, k: usize, h: f64, lo: V, hi: V, z: f64) -> Option<Self> {
        let pos = |i: i32| mesh.vertices[i as usize].as_vector3();
        let mut area = P::ZERO;
        let mut cap = Vec::new();
        for f in mesh.faces.iter() {
            let [a, b, c] = [f.v0, f.v1, f.v2].map(pos);
            if [a, b, c].iter().all(|p| p[k] > h) {
                area += (b - a).cross(c - a);
            }
        }
        let axis = P::normalized(area);
        if !axis[k].is_finite() || axis[k] <= 0.9 {
            return None;
        }
        let u = P::normalized(lift(V::new(0., 1.), k, 0.).cross(axis));
        let v = axis.cross(u);
        for p in mesh.vertices.iter() {
            let p = p.as_vector3();
            if p[k] > h {
                cap.push(p);
            } else if p[k] != h && p[k] != z {
                let q = project(p, k);
                if q.x != lo.x && q.x != hi.x && q.y != lo.y && q.y != hi.y {
                    return None;
                }
            }
        }
        let origin = *cap.first()?;
        let tol = (hi - lo).length() * 2e-6;
        let mut flat = Vec::new();
        for p in cap {
            let d = p - origin;
            if d.dot(axis).abs() > tol {
                return None;
            }
            flat.push(V::new(d.dot(u), d.dot(v)));
        }
        let circle = Circle::fit(&flat)?;
        let center = origin + u * circle.center.x + v * circle.center.y;
        let radius = circle.radius;
        let mut normals: Vec<_> = flat
            .into_iter()
            .map(|p| {
                let d = V::normalized(p - circle.center);
                (libm::atan2(d.y, d.x), u * d.x + v * d.y)
            })
            .collect();
        normals.sort_by(|a, b| a.0.total_cmp(&b.0));
        let angles: Vec<_> = normals.iter().map(|p| p.0).collect();
        let normals: Vec<_> = normals.into_iter().map(|p| p.1).collect();
        let mut polygon = 0.;
        for (i, &a) in normals.iter().enumerate() {
            let b = normals[(i + 1) % normals.len()];
            let s = a.cross(b).dot(axis);
            if s <= 0. || a.dot(b) < 0.95 {
                return None;
            }
            polygon += s * radius * radius * 0.5;
        }
        // A volume match alone could hide a small slot or extra feature.
        // Require every wall triangle to lie on a slab side or one of the
        // sampled cylinder facets. A Boolean may split its bottom chord.
        let mut inner_edges = 0;
        let mut outer_edges = 0;
        for f in mesh.faces.iter() {
            let pts = [f.v0, f.v1, f.v2].map(pos);
            let at = pts.iter().filter(|p| p[k] == h).count();
            if at == 3 || pts.iter().all(|p| p[k] == z) || pts.iter().all(|p| p[k] > h) {
                continue;
            }
            if pts.iter().any(|p| p[k] < h) {
                if pts.iter().any(|p| p[k] > h) {
                    return None;
                }
                let q = pts.map(|p| project(p, k));
                if !(q.iter().all(|p| p.x == lo.x)
                    || q.iter().all(|p| p.x == hi.x)
                    || q.iter().all(|p| p.y == lo.y)
                    || q.iter().all(|p| p.y == hi.y))
                {
                    return None;
                }
                outer_edges += usize::from(at == 2);
            } else {
                let d = pts.map(|p| p - center);
                let mid = d[0] + d[1] + d[2];
                let angle = libm::atan2(mid.dot(v), mid.dot(u));
                let i = angles.partition_point(|a| *a < angle) % normals.len();
                let a = normals[(i + normals.len() - 1) % normals.len()] * radius;
                let b = normals[i] * radius;
                let normal = P::normalized((b - a).cross(axis));
                if d.iter().any(|p| (*p - a).dot(normal).abs() > tol) {
                    return None;
                }
                inner_edges += usize::from(at == 2);
            }
        }
        let size = hi - lo;
        let expected = size.x * size.y * (h - z) + polygon * (center[k] - h) / axis[k];
        if (polygon - area.length() * 0.5).abs() > polygon * 2e-6
            || (mesh.get_volume() - expected).abs() > expected * 2e-6
        {
            return None;
        }
        Some(Self {
            center,
            axis,
            radius,
            normals,
            inner_edges,
            outer_edges,
        })
    }
}

fn ledge(mesh: &mut Mesh, mut ids: Vec<i32>, k: usize, foot: &[P]) -> Option<()> {
    let outer = ids
        .iter()
        .map(|&i| project(mesh.vertices[i as usize].as_vector3(), k))
        .collect();
    let start = mesh.vertices.len();
    for &p in foot {
        mesh.vertices.push(Vector3Float::from_vector3(p));
    }
    let hole = (start..mesh.vertices.len())
        .rev()
        .map(|i| {
            ids.push(i as i32);
            project(mesh.vertices[i].as_vector3(), k)
        })
        .collect();
    let mut tess = CachedTesselator::new();
    tess.send_contours(&[outer, hole]);
    if tess.vertices_cache.len() != ids.len() || tess.indices_cache.len() != 3 * ids.len() {
        return None;
    }
    for t in tess.indices_cache.as_chunks::<3>().0 {
        let [a, b, c] = [0, 1, 2].map(|i| ids[t[i].index as usize]);
        mesh.faces.add(a, b, c, &mesh.vertices);
    }
    Some(())
}

impl BevelSurfacePartBuilder {
    pub(super) fn boss_round(&self, loops: &[Rc<RimLoop>]) -> Option<(Mesh, f64, P)> {
        if !self.round_profile || !(1..=4096).contains(&self.segments) {
            return None;
        }
        let edges: Vec<_> = loops.iter().flat_map(|l| &l.edges).collect();
        let e = *edges.first()?;
        let mesh = &self.working_mesh;
        let bounds = mesh.get_axis_aligned_bounding_box();
        let k = (0..3).find(|&k| {
            let h = e.start[k];
            bounds.min_xyz[k] < h
                && h < bounds.max_xyz[k]
                && edges.iter().all(|a| a.start[k] == h && a.end[k] == h)
        })?;
        let h = e.start[k];
        let z = bounds.min_xyz[k];
        let lo = project(bounds.min_xyz, k);
        let hi = project(bounds.max_xyz, k);
        let mut outside = 0.;
        let mut inside = 0.;
        for a in &edges {
            if a.turn_angle_degrees > 0. {
                outside += (a.start - a.end).length();
            } else {
                inside += (a.start - a.end).length();
            }
        }
        let width = hi - lo;
        if outside > 0. && (outside - 2. * (width.x + width.y)).abs() > 1e-5 * width.length() {
            return None;
        }
        let boss = Boss::read(mesh, k, h, lo, hi, z)?;
        let outer_count = edges.iter().filter(|e| e.turn_angle_degrees > 0.).count();
        let inner_count = edges.len() - outer_count;
        if (outside > 0. && outer_count != boss.outer_edges)
            || (inside > 0. && inner_count != boss.inner_edges)
            || edges
                .iter()
                .map(|e| e.mesh_edge_index)
                .collect::<std::collections::HashSet<_>>()
                .len()
                != edges.len()
        {
            return None;
        }
        let n = self.segments as usize;
        let m = boss.normals.len();
        if m.checked_mul(n + 2)? > 4_000_000 {
            return None;
        }
        let r = if inside > 0. { self.size } else { 0. };
        let s = if outside > 0. { self.size } else { 0. };
        if s >= h - z || 2. * s >= width.x.min(width.y) {
            return None;
        }
        let rect = |d: f64| {
            [
                V::new(lo.x + d, lo.y + d),
                V::new(hi.x - d, lo.y + d),
                V::new(hi.x - d, hi.y - d),
                V::new(lo.x + d, hi.y - d),
            ]
        };
        let mut loft = Loft::new(k);
        loft.ring(&rect(0.), z)?;
        loft.ring(&rect(0.), h - s)?;
        if s > 0. {
            for j in 1..=n {
                let (a, b) = libm::sincos(std::f64::consts::FRAC_PI_2 * j as f64 / n as f64);
                loft.ring(&rect(s * (1. - b)), h - s + s * a)?;
            }
        }
        let (mut mesh, ids) = loft.open_top();
        let up = lift(V::ZERO, k, 1.);
        let mut foot = Vec::new();
        let mut arcs = Vec::new();
        let mut perimeter = 0.;
        let seam = |q: P| {
            let a = boss.center + q * boss.radius;
            a + boss.axis * ((h - a[k]) / boss.axis[k])
        };
        let mut prev = seam(*boss.normals.last()?);
        for &q in &boss.normals {
            let p = seam(q);
            perimeter += (prev - p).length();
            prev = p;
            let a = boss.center + q * (boss.radius + r);
            let t = (h + r - a[k]) / boss.axis[k];
            if t >= 0. {
                return None;
            }
            let b = a + boss.axis * t;
            let pt = project(b, k);
            if pt.x <= lo.x + s || pt.x >= hi.x - s || pt.y <= lo.y + s || pt.y >= hi.y - s {
                return None;
            }
            foot.push(lift(pt, k, h));
            arcs.push((b, P::normalized(q - up * q[k]), libm::acos(q[k])));
        }
        if inside > 0. && (inside - perimeter).abs() > 1e-5 * perimeter {
            return None;
        }
        ledge(&mut mesh, ids, k, &foot)?;
        let count = if r > 0. { n } else { 0 };
        for j in 1..=count + 1 {
            let base = (mesh.vertices.len() - m) as i32;
            for (i, &(b, d, angle)) in arcs.iter().enumerate() {
                let p = if j > count {
                    boss.center + boss.normals[i] * boss.radius
                } else {
                    let (sin, cos) = libm::sincos(angle * j as f64 / n as f64);
                    b - (up * cos + d * sin) * r
                };
                mesh.vertices.push(Vector3Float::from_vector3(p));
            }
            for i in 0..m as i32 {
                for [a, b, c] in band(base, m as i32, i) {
                    mesh.faces.add(a, b, c, &mesh.vertices);
                }
            }
        }
        let center = mesh.vertices.len() as i32;
        mesh.vertices.push(Vector3Float::from_vector3(boss.center));
        let start = center - m as i32;
        for i in 0..m as i32 {
            mesh.faces.add(
                start + i,
                start + (i + 1) % m as i32,
                center,
                &mesh.vertices,
            );
        }
        Some((mesh, self.size, e.start))
    }
}
