//! Read a single straight extrusion by walking its cap seam. The shared
//! ring builder joins corresponding stations and caps only the two ends.
use solidmesh_math::{Vector2 as V, Vector3, Vector3Float};
use solidmesh_mesh::{data_converters_2d::CachedTesselator, Mesh};
use std::collections::HashMap;

pub(super) struct Profile {
    pub lo: f64,
    pub hi: f64,
    pub ring: Vec<V>,
}

pub(super) fn project(p: Vector3, k: usize) -> V {
    V::new(p[(k + 1) % 3], p[(k + 2) % 3])
}
pub(super) fn lift(p: V, k: usize, z: f64) -> Vector3 {
    let mut v = Vector3::ZERO;
    v[k] = z;
    v[(k + 1) % 3] = p.x;
    v[(k + 2) % 3] = p.y;
    v
}

impl Profile {
    pub fn read(mesh: &Mesh, k: usize) -> Option<Self> {
        let bounds = mesh.get_axis_aligned_bounding_box();
        let (lo, hi) = (bounds.min_xyz[k], bounds.max_xyz[k]);
        if lo >= hi {
            return None;
        }
        let pos = |i: i32| mesh.vertices[i as usize].as_vector3();
        let mut next = HashMap::new();
        let mut start = None;
        // Each side triangle must have a vertical edge and one edge
        // at a cap. Read the upper edges in cap order.
        for f in mesh.faces.iter() {
            let ids = [f.v0, f.v1, f.v2];
            let z = ids.map(|i| pos(i)[k]);
            if z.iter().any(|&v| v != lo && v != hi) {
                return None;
            }
            if z[0] == z[1] && z[1] == z[2] {
                continue;
            }
            let i = (0..3).find(|&i| z[i] == z[(i + 1) % 3])?;
            let [a, b, c] = [ids[i], ids[(i + 1) % 3], ids[(i + 2) % 3]];
            let q = project(pos(c), k);
            // A Boolean can interpolate a nominally vertical seam twice,
            // leaving roundoff near zero on one cap.
            let tol = (hi - lo) * (64. * f64::EPSILON);
            if q.distance(project(pos(a), k)) > tol && q.distance(project(pos(b), k)) > tol {
                return None;
            }
            if z[i] == hi {
                start.get_or_insert(b);
                if next.insert(b, a).is_some() {
                    return None;
                }
            }
        }
        let first = start?;
        let mut cur = first;
        let mut ring = Vec::with_capacity(next.len());
        loop {
            ring.push(project(pos(cur), k));
            cur = next.remove(&cur)?;
            if cur == first {
                break;
            }
        }
        if !next.is_empty() || ring.len() < 3 {
            return None;
        }
        Some(Self { lo, hi, ring })
    }
}

// A final inset can shrink a circular sector to one point. Share that
// index across its whole run and emit one triangle per surviving side.
pub(crate) struct Loft {
    mesh: Mesh,
    axis: usize,
    prev: Vec<i32>,
    z: f64,
}
impl Loft {
    pub fn new(axis: usize) -> Self {
        Self {
            mesh: Mesh::new(),
            axis,
            prev: Vec::new(),
            z: f64::NEG_INFINITY,
        }
    }
    fn cap(&mut self, top: bool) -> Option<()> {
        let mut ids = self.prev.clone();
        ids.dedup();
        if ids.first() == ids.last() {
            ids.pop();
        }
        if ids.len() < 3 {
            return None;
        }
        let pts: Vec<_> = ids
            .iter()
            .map(|&i| project(self.mesh.vertices[i as usize].as_vector3(), self.axis))
            .collect();
        let mut tess = CachedTesselator::new();
        tess.send_contours(&[pts]);
        if tess.vertices_cache.len() != ids.len() || tess.indices_cache.len() != 3 * (ids.len() - 2)
        {
            return None;
        }
        for tri in tess.indices_cache.as_chunks::<3>().0 {
            let a = ids[tri[0].index as usize];
            let mut b = ids[tri[1].index as usize];
            let mut c = ids[tri[2].index as usize];
            if !top {
                std::mem::swap(&mut b, &mut c);
            }
            self.mesh.faces.add(a, b, c, &self.mesh.vertices);
        }
        Some(())
    }
    pub fn ring(&mut self, points: &[V], z: f64) -> Option<()> {
        let n = points.len();
        if n < 3
            || z <= self.z
            || !z.is_finite()
            || self.mesh.vertices.len().checked_add(n)? > i32::MAX as usize
        {
            return None;
        }
        self.z = z;
        let mut current = Vec::with_capacity(n);
        let base = self.mesh.vertices.len();
        for p in points {
            let v = Vector3Float::from_vector3(lift(*p, self.axis, z));
            let len = self.mesh.vertices.len();
            if len > base && self.mesh.vertices[base] == v {
                current.push(base as i32);
            } else if len > base && self.mesh.vertices[len - 1] == v {
                current.push(len as i32 - 1);
            } else {
                current.push(len as i32);
                self.mesh.vertices.push(v);
            }
        }
        let prev = std::mem::replace(&mut self.prev, current);
        if prev.is_empty() {
            return self.cap(false);
        }
        if n != prev.len() {
            return None;
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b, c, d) = (prev[i], prev[j], self.prev[j], self.prev[i]);
            if a != b {
                self.mesh.faces.add(a, b, c, &self.mesh.vertices);
            }
            if c != d {
                self.mesh.faces.add(a, c, d, &self.mesh.vertices);
            }
        }
        Some(())
    }
    pub fn open_top(self) -> (Mesh, Vec<i32>) {
        (self.mesh, self.prev)
    }
    pub fn finish(mut self) -> Option<Mesh> {
        self.cap(true)?;
        Some(self.mesh)
    }
}
