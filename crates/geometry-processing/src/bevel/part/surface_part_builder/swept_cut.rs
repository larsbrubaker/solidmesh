//! A stopped straight convex rail can cross a pocket, a hole, or the
//! edge of a thin fin. Subtract the swept section from the actual part.
//! The two support planes bound the cutter, so a boss beyond either
//! support plane is retained.
use super::{BevelSurfacePartBuilder, RimLoop};
use crate::topology::{EdgeConvexity, FeatureEdge};
use solidmesh_math::{Vector3, Vector3Float};
use solidmesh_mesh::{csg::csg_operations, CancelToken, Mesh};
use std::rc::Rc;

fn cutter(edge: &FeatureEdge, r: f64, n: i32, lo: f64, hi: f64) -> Mesh {
    let mut tool = Mesh::new();
    let a = edge.start - edge.direction * lo;
    let b = edge.end + edge.direction * hi;
    for p in [a, b] {
        tool.vertices.push(Vector3Float::from_vector3(p));
    }
    for j in 0..=n {
        let (x, y) = if j == 0 {
            (0., r)
        } else if j == n {
            (r, 0.)
        } else {
            let (s, c) = libm::sincos(std::f64::consts::FRAC_PI_2 * f64::from(j) / f64::from(n));
            (r * (1. - c), r * (1. - s))
        };
        let offset = edge.normal0 * x + edge.normal1 * y;
        for p in [a, b] {
            tool.vertices.push(Vector3Float::from_vector3(p - offset));
        }
    }
    let count = n + 2;
    for i in 0..count {
        let (p, q, cap) = super::prism_strip::cutter_wall(count, i);
        for [a, b, c] in [[p, q + 1, q], [p, p + 1, q + 1]] {
            tool.faces.add(a, b, c, &tool.vertices);
        }
        if cap {
            tool.faces.add(0, p, q, &tool.vertices);
            tool.faces.add(1, q + 1, p + 1, &tool.vertices);
        }
    }
    tool
}

impl BevelSurfacePartBuilder {
    // A parallel re-entrant corner behind both faces may be the other
    // side of a hollow wall. Solve (r-a)^2+(r-b)^2=r^2 for first contact
    // in the active quadrant and keep the fit margin before breakthrough.
    fn wall_limit(&self, edge: &FeatureEdge) -> (f64, Vector3) {
        let mut result = (self.size, edge.start);
        let g = &self.working_mesh_graph;
        for i in 0..g.edge_count() {
            let Some(inner) = FeatureEdge::try_classify(&self.working_mesh, g, i, 1.) else {
                continue;
            };
            if inner.convexity != EdgeConvexity::Concave
                || inner.direction.dot(edge.direction).abs() < 1. - 1e-10
            {
                continue;
            }
            let p = inner.start - edge.start;
            let t = p.dot(edge.direction);
            let u = (inner.end - edge.start).dot(edge.direction);
            if t.max(u) <= 0. || t.min(u) >= (edge.end - edge.start).length() {
                continue;
            }
            if ![edge.normal0, edge.normal1]
                .iter()
                .all(|n| n.dot(inner.normal0).min(n.dot(inner.normal1)) < -0.999999)
            {
                continue;
            }
            let a = -p.dot(edge.normal0);
            let b = -p.dot(edge.normal1);
            if a <= 0. || b <= 0. {
                continue;
            }
            let contact = a + b + (2. * a * b).sqrt();
            if contact <= self.size && contact - 0.01 < result.0 {
                result = (contact - 0.01, inner.start);
            }
        }
        result
    }

    pub(super) fn swept_cut(
        &self,
        loops: &[Rc<RimLoop>],
        cancel: &CancelToken,
    ) -> Option<(Mesh, f64, Vector3)> {
        let [rim] = loops else {
            return None;
        };
        let [edge] = rim.edges.as_slice() else {
            return None;
        };
        if edge.convexity != EdgeConvexity::Convex || edge.normal0.dot(edge.normal1).abs() > 1e-9 {
            return None;
        }
        // Never cut an unrelated shell in the same part. Count vertex
        // components in the edge table without copying the mesh.
        let mut parent: Vec<_> = (0..self.working_mesh.vertices.len()).collect();
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        let g = &self.working_mesh_graph;
        for i in 0..g.edge_count() {
            let a = root(&mut parent, g.get_vertex0(i) as usize);
            let b = root(&mut parent, g.get_vertex1(i) as usize);
            parent[a] = b;
        }
        let start = root(&mut parent, edge.start_vertex as usize);
        if (0..parent.len()).any(|i| root(&mut parent, i) != start) {
            return None;
        }
        let (r, at) = if self.round_profile {
            self.wall_limit(edge)
        } else {
            (self.size, edge.start)
        };
        let n = if self.round_profile { self.segments } else { 1 };
        if !(1..=4096).contains(&n) || r <= 0. {
            return None;
        }
        // At a sloping end plane extend only to where it meets the
        // section. Interior stopped ends stay on their own end planes.
        let extension = |id: i32, dir: Vector3| {
            // A plane through the endpoint bounds axial travel by
            // r times the greater of the two support-plane slopes.
            self.working_mesh
                .faces
                .iter()
                .filter(|f| [f.v0, f.v1, f.v2].contains(&id))
                .filter_map(|f| {
                    let normal = f.normal.as_vector3();
                    let along = normal.dot(dir);
                    (along > 1e-6).then(|| {
                        r * normal
                            .dot(edge.normal0)
                            .max(normal.dot(edge.normal1))
                            .max(0.)
                            / along
                    })
                })
                .fold(f64::INFINITY, f64::min)
        };
        let mut lo = 0f64;
        let mut hi = 0f64;
        let mut depths = [0f64; 2];
        for v in &self.working_mesh.vertices {
            let p = v.as_vector3() - edge.start;
            let t = p.dot(edge.direction);
            lo = lo.max(-t);
            hi = hi.max((v.as_vector3() - edge.end).dot(edge.direction));
            depths[0] = depths[0].max(-p.dot(edge.normal0));
            depths[1] = depths[1].max(-p.dot(edge.normal1));
        }
        if r >= depths[0].min(depths[1]) {
            return None;
        }
        let before = extension(edge.start_vertex, -edge.direction);
        lo = if before.is_finite() {
            lo.min(before)
        } else {
            0.
        };
        let after = extension(edge.end_vertex, edge.direction);
        hi = if after.is_finite() { hi.min(after) } else { 0. };
        let tool = cutter(edge, r, n, lo, hi);
        if !crate::bevel::surface::surface_mesh_closure::is_closed(&tool).0 {
            return None;
        }
        let mesh = csg_operations::subtract(&self.working_mesh, &tool, cancel).ok()?;
        Some((mesh, r, at))
    }
}
