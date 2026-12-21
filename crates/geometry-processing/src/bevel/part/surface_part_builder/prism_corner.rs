//! Three equal fillets meeting at one rectangular corner share an
//! octant. Each of its three boundaries is the first arc of a cylinder.
use super::prism::Prism;
use solidmesh_math::{Vector3, Vector3Float};
use solidmesh_mesh::Mesh;
use std::collections::HashMap;

impl Prism {
    pub(super) fn corner_round(&self, size: f64, n: i32) -> Option<(Mesh, f64, Vector3)> {
        if !(1..=512).contains(&n) {
            return None;
        }
        let id = (0..8).find(|&i| (0..3).all(|k| self.picked[k][i & !(1 << k)]))?;
        let span = self.hi - self.lo;
        let shortest = span.x.min(span.y).min(span.z);
        // Keep a real face beyond every cylinder, including after storage.
        let limit = if size >= shortest {
            shortest - 0.01
        } else {
            size
        };
        if limit <= 0. {
            return None;
        }
        // Refine both directions together where the sphere replaces most
        // of the solid. All three cylindrical seams use the same stations.
        let n = if limit > shortest * 0.9 {
            (n * 4).min(512)
        } else {
            n
        };
        let mut mesh = Mesh::new();
        let mid = (self.lo + self.hi) * 0.5;
        // The map only interns points. Traversal order comes from the grid.
        let mut vertices = HashMap::new();
        let mut point = |offset: Vector3| {
            let p = self.corner(id, offset);
            let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
            *vertices.entry(key).or_insert_with(|| {
                mesh.vertices.push(Vector3Float::from_vector3(p));
                mesh.vertices.len() as i32 - 1
            })
        };
        let mut tris = Vec::new();
        let sine: Vec<_> = (0..=n)
            .map(|i| libm::sin(std::f64::consts::FRAC_PI_2 * f64::from(i) / f64::from(n)))
            .collect();
        let patch = |w: [i32; 3]| {
            let [x, y, z] = w.map(|i| sine[i as usize]);
            let mut v = (Vector3::ONE - Vector3::normalized(Vector3::new(x, y, z))) * limit;
            for k in 0..3 {
                if w[k] == n {
                    v[k] = 0.;
                }
            }
            v
        };
        for i in 0..n {
            for j in 0..n - i {
                let (triangle, extra) = super::prism_strip::cell(n, i, j);
                let [a, b, c] = triangle.map(|w| point(patch(w)));
                tris.push([a, b, c]);
                if let Some(w) = extra {
                    tris.push([b, c, point(patch(w))]);
                }
            }
        }
        let far = point(span);
        for axis in 0..3 {
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            let mut prev = None;
            for j in 0..=n {
                let mut w = [0; 3];
                w[u] = j;
                w[v] = n - j;
                let mut offset = patch(w);
                let a = point(offset);
                offset[axis] = span[axis];
                let b = point(offset);
                if let Some((c, d)) = prev {
                    tris.extend([[a, b, c], [b, c, d], [far, b, d]]);
                } else {
                    let mut corner = span;
                    corner[v] = 0.;
                    tris.push([far, b, point(corner)]);
                }
                if j == n {
                    let mut corner = span;
                    corner[u] = 0.;
                    tris.push([far, b, point(corner)]);
                }
                prev = Some((a, b));
            }
            let mut p = span;
            p[axis] = 0.;
            let a = point(p);
            p[u] = limit;
            let b = point(p);
            p[v] = limit;
            let c = point(p);
            p[u] = span[u];
            let d = point(p);
            tris.extend([[a, b, c], [a, c, d]]);
        }
        for [a, mut b, mut c] in tris {
            if super::prism::outward(&mesh, mid, [a, b, c]) < 0. {
                std::mem::swap(&mut b, &mut c);
            }
            mesh.faces.add(a, b, c, &mesh.vertices);
        }
        Some((mesh, limit, self.corner(id, Vector3::ZERO)))
    }
}
