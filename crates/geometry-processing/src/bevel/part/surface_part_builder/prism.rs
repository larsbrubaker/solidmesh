//! Simultaneous plane intersections for all-edge chamfers and tangent
//! quarter circles for full rounds on a rectangular prism. Recognize the
//! entire source before using its bounds. Other solids take the usual route.
use super::{
    prism_strip::{setback, strip},
    BevelRouting, BevelSurfacePartBuilder, RimLoop,
};
use crate::bevel::{BevelAdvisory, BevelAdvisoryCode, BevelGroupResult, BevelResultGroup};
use solidmesh_math::{Vector3, Vector3Float};
use solidmesh_mesh::Mesh;
use std::rc::Rc;

pub(super) struct Prism {
    pub(super) lo: Vector3,
    pub(super) hi: Vector3,
    // Index by the edge direction, then the low endpoint's corner bits.
    pub(super) picked: [[bool; 8]; 3],
}

pub(super) fn outward(mesh: &Mesh, mid: Vector3, [a, b, c]: [i32; 3]) -> f64 {
    let p = |i: i32| mesh.vertices[i as usize].as_vector3();
    (p(b) - p(a)).cross(p(c) - p(a)).dot(p(a) - mid)
}

impl Prism {
    fn read(builder: &BevelSurfacePartBuilder, loops: &[Rc<RimLoop>]) -> Option<Self> {
        let m = &builder.working_mesh;
        if m.vertices.len() != 8 || m.faces.len() != 12 || !m.is_2_manifold() {
            return None;
        }
        let bounds = m.get_axis_aligned_bounding_box();
        let (lo, hi) = (bounds.min_xyz, bounds.max_xyz);
        let mut ids = [0usize; 8];
        let mut seen = [false; 8];
        for (i, vertex) in m.vertices.iter().enumerate() {
            let v = vertex.as_vector3();
            for k in 0..3 {
                if !v[k].is_finite() {
                    return None;
                }
                if v[k] == hi[k] {
                    ids[i] |= 1 << k;
                } else if v[k] != lo[k] {
                    return None;
                }
            }
            if seen[ids[i]] {
                return None;
            }
            seen[ids[i]] = true;
        }
        for f in m.faces.iter() {
            let [a, b, c] = [f.v0, f.v1, f.v2].map(|i| ids[i as usize]);
            if ((a ^ b) | (a ^ c)).count_ones() != 2
                || outward(m, (lo + hi) * 0.5, [f.v0, f.v1, f.v2]) <= 0.
            {
                return None;
            }
        }
        let mut picked = [[false; 8]; 3];
        let graph = &builder.working_mesh_graph;
        for edge in loops.iter().flat_map(|l| &l.edges) {
            let id = edge.mesh_edge_index;
            if !(0..graph.edge_count()).contains(&id) {
                return None;
            }
            let a = ids[graph.get_vertex0(id) as usize];
            let b = ids[graph.get_vertex1(id) as usize];
            if !(a ^ b).is_power_of_two() {
                return None;
            }
            picked[(a ^ b).trailing_zeros() as usize][a & b] = true;
        }
        Some(Self { lo, hi, picked })
    }

    pub(super) fn corner(&self, id: usize, offset: Vector3) -> Vector3 {
        let mut point = self.lo;
        for k in 0..3 {
            point[k] = if id & (1 << k) == 0 {
                self.lo[k] + offset[k]
            } else {
                self.hi[k] - offset[k]
            };
        }
        point
    }

    fn chamfer(&self, r: f64) -> Option<Mesh> {
        if (0..3).any(|k| self.hi[k] - self.lo[k] <= 2. * r) {
            return None;
        }
        let mut mesh = Mesh::new();
        // Each corner contributes three face points and the common
        // intersection of the three cuts, at half setback on every axis.
        for i in 0..8 {
            for k in 0..4 {
                let [x, y, z] = setback(k).map(|units| f64::from(units) * 0.5 * r);
                mesh.vertices.push(Vector3Float::from_vector3(
                    self.corner(i, Vector3::new(x, y, z)),
                ));
            }
        }
        let mid = (self.lo + self.hi) * 0.5;
        let mut triangle = |mut t: [i32; 3]| {
            if outward(&mesh, mid, t) < 0. {
                t.swap(0, 1);
            }
            mesh.faces.add(t[0], t[1], t[2], &mesh.vertices);
        };
        for k in 0..3 {
            let u = (k + 1) % 3;
            let v = (k + 2) % 3;
            for side in [0, 1 << k] {
                let a = 4 * side + k;
                let b = a + (4 << u);
                let c = a + (4 << v);
                let d = b + (4 << v);
                triangle([a, b, d]);
                triangle([a, d, c]);
            }
            for i in 0..8 {
                let a = 4 * i + u;
                let b = 4 * i + v;
                triangle([a, b, 4 * i + 3]);
                if i & (1 << k) == 0 {
                    let step = 4 << k;
                    triangle([a, b, b + step]);
                    triangle([a, b + step, a + step]);
                }
            }
        }
        Some(mesh)
    }

    fn meeting_profiles(
        &self,
        size: f64,
        segments: i32,
        options: super::super::BevelOptions,
    ) -> Option<(Mesh, f64, Vector3)> {
        let axis = self.picked.iter().position(|row| row.contains(&true))?;
        if self
            .picked
            .iter()
            .enumerate()
            .any(|(k, row)| k != axis && row.contains(&true))
            || !(1..=4096).contains(&segments)
        {
            return None;
        }
        let u = (axis + 1) % 3;
        let v = (axis + 2) % 3;
        let ids = [0, 1 << u, (1 << u) | (1 << v), 1 << v];
        let selected = ids.map(|i| self.picked[axis][i]);
        let mut limit = f64::INFINITY;
        let mut at = Vector3::ZERO;
        let mut paired = [false; 4];
        for i in 0..4 {
            let j = (i + 1) % 4;
            let k = if i % 2 == 0 { u } else { v };
            let span = self.hi[k] - self.lo[k];
            if selected[i] && selected[j] && span * 0.5 < limit {
                limit = span * 0.5;
                at = self.corner(ids[i], Vector3::ZERO);
                at[k] = (self.lo[k] + self.hi[k]) * 0.5;
                at[axis] = (self.lo[axis] + self.hi[axis]) * 0.5;
            }
        }
        // Only handle profiles meeting across a complete face. Allow partial builds
        // and unrelated picks to keep their normal per-group decisions.
        if options.enhanced() && selected == [true; 4] && size < limit {
            limit = size;
            paired = selected;
        }
        if size < limit || !limit.is_finite() || (size > limit && !options.stops_at_tangency()) {
            return None;
        }
        for i in 0..4 {
            let j = (i + 1) % 4;
            let k = if i % 2 == 0 { u } else { v };
            let span = self.hi[k] - self.lo[k];
            if selected[i] && selected[j] && span == limit * 2. {
                paired[i] = true;
                paired[j] = true;
            }
            if span < 2. * limit {
                return None;
            }
        }
        if paired != selected {
            return None;
        }
        // Reuse the same samples at every corner. Exact axis endpoints
        // make the two sides of a consumed face share one station.
        let mut offsets = Vec::with_capacity(segments as usize + 1);
        offsets.push((0., limit));
        for j in 1..segments {
            let angle = std::f64::consts::FRAC_PI_2 * f64::from(j) / f64::from(segments);
            let (sin, cos) = libm::sincos(angle);
            offsets.push((limit * (1. - cos), limit * (1. - sin)));
        }
        offsets.push((limit, 0.));
        let mut ring = Vec::with_capacity(4 * offsets.len());
        for (i, id) in ids.into_iter().enumerate() {
            if !selected[i] {
                ring.push(self.corner(id, Vector3::ZERO));
                continue;
            }
            let (first, last) = if i % 2 == 0 { (u, v) } else { (v, u) };
            for (j, &(along, across)) in offsets.iter().enumerate() {
                let mut offset = Vector3::ZERO;
                offset[first] = along;
                offset[last] = across;
                let p = self.corner(id, offset);
                if j != 0 || ring.last() != Some(&p) {
                    ring.push(p);
                }
            }
        }
        if ring.first() == ring.last() {
            ring.pop();
        }
        let n = ring.len() as i32;
        if n < 3 {
            return None;
        }
        let mut mesh = Mesh::new();
        for mut p in ring.into_iter().chain([(self.lo + self.hi) * 0.5]) {
            for z in [self.lo[axis], self.hi[axis]] {
                p[axis] = z;
                mesh.vertices.push(Vector3Float::from_vector3(p));
            }
        }
        for i in 0..n {
            for [a, b, c] in strip(n, i) {
                mesh.faces.add(a, b, c, &mesh.vertices);
            }
        }
        Some((mesh, limit, at))
    }
}

impl BevelSurfacePartBuilder {
    /// None delegates to the general construction. Some(None) is a
    /// measured refusal with the successfully constructed limit as its fit.
    pub(super) fn rectangular_prism(
        &mut self,
        loops: &[Rc<RimLoop>],
        rows: &mut [Option<BevelGroupResult>],
    ) -> Option<Option<Mesh>> {
        if self.routing != BevelRouting::MATTERCAD
            || !self.size.is_finite()
            || self.size <= 0.
            || loops.is_empty()
        {
            return None;
        }
        let prism = Prism::read(self, loops)?;
        let count = prism.picked.iter().flatten().filter(|&&v| v).count();
        let (mesh, limit, at) = if !self.round_profile && count == 12 {
            (prism.chamfer(self.size)?, self.size, Vector3::ZERO)
        } else if self.options.enhanced() && count == 3 && self.round_profile {
            prism.corner_round(self.size, self.segments)?
        } else {
            // Keep MatterCAD's two-edge crests, partial builds and
            // budgeted size searches. Four full rounds meeting at
            // exact tangency need no search and have no crest.
            if !(self.options.stops_at_tangency()
                || count == 4 && (self.round_profile || self.options.enhanced()))
            {
                return None;
            }
            prism.meeting_profiles(
                self.size,
                if self.round_profile { self.segments } else { 1 },
                self.options,
            )?
        };
        let mid = (prism.lo + prism.hi) * 0.5;
        if mesh.faces.iter().any(|f| {
            outward(&mesh, mid, [f.v0, f.v1, f.v2]) <= 0.
                || !f.normal.length_squared().is_finite()
                || f.normal.length_squared() == 0.
        }) {
            return None;
        }
        self.finish_profile(mesh, limit, at, loops, rows)
    }

    pub(super) fn finish_profile(
        &mut self,
        mut mesh: Mesh,
        limit: f64,
        at: Vector3,
        loops: &[Rc<RimLoop>],
        rows: &mut [Option<BevelGroupResult>],
    ) -> Option<Option<Mesh>> {
        if !crate::bevel::surface::surface_mesh_closure::finish(&mut mesh, &mut Vec::new()).0 {
            return None;
        }
        if self.size > limit {
            for rim in loops {
                let i = rim.group_index as usize;
                let failure = BevelAdvisory::new(
                    BevelAdvisoryCode::SizeCollidesAcrossFace,
                    vec![self.size.into(), at.into(), limit.into()],
                );
                let mut row = BevelGroupResult::new(
                    rim.group_index,
                    BevelResultGroup::Edge(self.groups[i].clone()),
                    self.resolutions[i].edges.len() as i32,
                    Some(failure),
                    Vec::new(),
                );
                row.largest_size_that_fits = Some(limit);
                rows[i] = Some(row);
            }
            return Some(None);
        }
        self.carry_the_colours_over(&mut mesh, loops);
        self.write_the_rows_that_built(loops, rows);
        Some(Some(mesh))
    }
}
