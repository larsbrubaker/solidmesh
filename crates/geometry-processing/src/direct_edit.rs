//! Solid construction from corresponding sections and selected mesh faces.
//! These operations create geometry without texture or paint transfer.
use crate::bevel::part::surface_part_builder::rail_profile::Loft;
use solidmesh_math::{Vector2, Vector3 as P, Vector3Float};
use solidmesh_mesh::{mesh_distance::point_triangle_distance_sqr, CancelToken, Mesh, MeshFeatures};
use std::collections::{BTreeMap, BTreeSet};

fn checked(mesh: Mesh) -> Option<Mesh> {
    let volume = mesh.get_volume();
    (volume.is_finite()
        && volume > 0.
        && mesh.is_2_manifold()
        && mesh.is_closed_consistently_wound())
    .then_some(mesh)
}

/// Join simple XY polygons in increasing Z order. The caller supplies
/// corresponding vertices (same start and winding) and nonintersecting
/// side strips. Collinear stations are significant at a flattened end.
/// Returns None on mismatched, reversed or untriangulable sections.
pub fn loft_sections(sections: &[(f64, Vec<Vector2>)]) -> Option<Mesh> {
    let (_, first) = sections.first()?;
    if sections.len() < 2 || first.len() < 3 {
        return None;
    }
    let mut loft = Loft::new(2);
    let mut winding = None;
    for (z, points) in sections {
        if points.len() != first.len() {
            return None;
        }
        let mut area = 0.;
        for (i, &p) in points.iter().enumerate() {
            let q = points[(i + 1) % points.len()];
            if p == q || !p.x.is_finite() || !p.y.is_finite() {
                return None;
            }
            area += (p - points[0]).cross(q - points[0]);
        }
        if !area.is_finite() || area == 0. || *winding.get_or_insert(area > 0.) != (area > 0.) {
            return None;
        }
        if area < 0. {
            let reversed: Vec<_> = points.iter().copied().rev().collect();
            loft.ring(&reversed, *z)?;
        } else {
            loft.ring(points, *z)?;
        }
    }
    checked(loft.finish()?)
}

fn vertices(mesh: &Mesh, i: usize) -> [i32; 3] {
    let f = &mesh.faces[i];
    [f.v0, f.v1, f.v2]
}

fn seed(mesh: &Mesh, point: P) -> Option<usize> {
    let xyz = |p: P| [p.x, p.y, p.z];
    let mut best = f64::INFINITY;
    let mut seed = None;
    for i in 0..mesh.faces.len() {
        let tri = vertices(mesh, i).map(|j| xyz(mesh.vertices[j as usize].as_vector3()));
        let d = point_triangle_distance_sqr(&tri, xyz(point));
        if d < best {
            best = d;
            seed = Some(i);
        }
    }
    seed
}

/// Sweep the connected flat region nearest the pick by a translation.
/// Copy its actual triangulation at both ends and close only the exposed
/// edges, including hole boundaries. Tangential sweeps are rejected.
pub fn sweep_face(mesh: &Mesh, pick: P, delta: P, cancel: &CancelToken) -> Option<Mesh> {
    if ![pick.x, pick.y, pick.z].iter().all(|p| p.is_finite()) || cancel.is_cancelled() {
        return None;
    }
    let features = MeshFeatures::new(mesh, cancel).ok()?;
    let face = features.flat_face(seed(mesh, pick)?, cancel).ok()?;
    let rise = delta.dot(face.normal);
    if !rise.is_finite() || rise.abs() <= delta.length() * 1e-10 {
        return None;
    }
    let mut out = Mesh::new();
    let mut indices = BTreeMap::new();
    let mut boundary = BTreeSet::new();
    for i in face.faces {
        if cancel.is_cancelled() {
            return None;
        }
        let mut tri = vertices(mesh, i);
        if rise < 0. {
            tri.swap(1, 2);
        }
        for j in &mut tri {
            let weld = features.weld(*j as usize)?;
            if out.vertices.len() > i32::MAX as usize - 2 {
                return None;
            }
            *j = *indices.entry(weld).or_insert_with(|| {
                let id = out.vertices.len() as i32;
                let p = mesh.vertices[*j as usize];
                out.vertices.push(p);
                out.vertices
                    .push(Vector3Float::from_vector3(p.as_vector3() + delta));
                id
            });
        }
        let [a, b, c] = tri;
        if a == b || b == c || c == a {
            return None;
        }
        for [x, y, z] in crate::sweep_indices::caps(a, b, c) {
            out.faces.add(x, y, z, &out.vertices);
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if !boundary.remove(&(v, u)) && !boundary.insert((u, v)) {
                return None;
            }
        }
    }
    for (a, b) in boundary {
        for [x, y, z] in crate::sweep_indices::wall(a, b) {
            out.faces.add(x, y, z, &out.vertices);
        }
    }
    checked(out)
}

// The shoulder of a plane moves by translation. On a circular boss each
// meridian moves radially, preserving its section and both tangencies.
enum Support {
    Plane(P),
    Boss { center: P, axis: P },
}
impl Support {
    fn direction(&self, p: P) -> P {
        match *self {
            Self::Plane(n) => n,
            Self::Boss { center, axis } => {
                let d = p - center;
                P::normalized(d - axis * d.dot(axis))
            }
        }
    }
}

/// Move one planar face or closed cylindrical boss and its tangent rounds.
/// Stops at sharp seams and perpendicular supports. Requires an indexed
/// solid with clearance for the move. Returns None for an unsupported
/// pick, collapsed radius or flipped triangle.
pub fn offset_face(mesh: &Mesh, pick: P, distance: f64, cancel: &CancelToken) -> Option<Mesh> {
    if !distance.is_finite() || !mesh.is_2_manifold() {
        return None;
    }
    if ![pick.x, pick.y, pick.z].iter().all(|p| p.is_finite()) || cancel.is_cancelled() {
        return None;
    }
    let features = MeshFeatures::new(mesh, cancel).ok()?;
    let start = seed(mesh, pick)?;
    // Walk the connected smooth component, never another wall with the
    // same normal. Direct each edge so a neighbour is a reverse lookup.
    let mut edges = BTreeMap::new();
    let sides = |i| {
        let [a, b, c] = vertices(mesh, i);
        [(a, b), (b, c), (c, a)]
    };
    for i in 0..mesh.faces.len() {
        for pair in sides(i) {
            edges.insert(pair, i);
        }
    }
    let flat = features.flat_face(start, cancel).ok()?;
    let mut support = Support::Plane(flat.normal);
    // A cylinder ending in a cove may have no sharp bottom seam.
    // Recover the axis from its flat end if every boundary station
    // lies on the same circle and the picked facet runs along it.
    for i in flat.faces {
        for (a, b) in sides(i) {
            if !features.is_sharp(a as usize, b as usize) {
                continue;
            }
            let other = *edges.get(&(b, a))?;
            let Ok(cap) = features.flat_face(other, cancel) else {
                continue;
            };
            let pts = &cap.outer.points;
            if pts.len() < 12 || !cap.holes.is_empty() || cap.normal.dot(flat.normal).abs() > 1e-5 {
                continue;
            }
            let center = pts.iter().fold(P::ZERO, |sum, &p| sum + p) / pts.len() as f64;
            let radius = (pts[0] - center).length();
            let tol = 2e-6 * (center.length() + radius);
            if !pts
                .iter()
                .all(|&p| ((p - center).length() - radius).abs() < tol)
            {
                continue;
            }
            let axis = cap.normal;
            if !vertices(mesh, start).iter().all(|&j| {
                let d = mesh.vertices[j as usize].as_vector3() - center;
                let radial = d - axis * d.dot(axis);
                (radial.length() - radius).abs() < tol && radial.dot(flat.normal) > 0.95 * radius
            }) {
                continue;
            }
            if radius + distance <= 0. {
                return None;
            }
            support = Support::Boss { center, axis };
        }
    }
    let mut seen = vec![false; mesh.faces.len()];
    let mut moving = vec![false; mesh.vertices.len()];
    let mut stack = vec![start];
    while let Some(i) = stack.pop() {
        if cancel.is_cancelled() {
            return None;
        }
        if std::mem::replace(&mut seen[i], true) {
            continue;
        }
        let n = mesh.faces[i].normal.as_vector3();
        let p = mesh.vertices[mesh.faces[i].v0 as usize].as_vector3();
        if n.dot(support.direction(p)) <= 1e-5 {
            continue;
        }
        for (a, b) in sides(i) {
            moving[a as usize] = true;
            if !features.is_sharp(a as usize, b as usize) {
                stack.push(*edges.get(&(b, a))?);
            }
        }
    }
    if !moving.iter().any(|m| *m) {
        return None;
    }
    let mut out = mesh.clone();
    for (i, &moves) in moving.iter().enumerate() {
        if moves {
            let p = out.vertices[i].as_vector3();
            let dir = support.direction(p);
            let moved = p + dir * distance;
            if dir.dot(support.direction(moved)) < 0.99 {
                return None;
            }
            out.vertices[i] = Vector3Float::from_vector3(moved);
        }
    }
    out.mark_as_changed();
    out.calculate_normals();
    // As the boss widens, a diagonal from a distant slab corner can
    // cross the new circular seam even though the boss still fits.
    let changed = |i: usize, m: &Mesh| {
        mesh.faces[i]
            .normal
            .as_vector3()
            .dot(m.faces[i].normal.as_vector3())
            < 0.9999
    };
    if let Some(i) = (0..mesh.faces.len()).find(|&i| changed(i, &out)) {
        let Support::Boss { axis, .. } = support else {
            return None;
        };
        if mesh.face_colors.is_some() || !mesh.face_textures.is_empty() {
            return None;
        }
        let ledge = features.flat_face(i, cancel).ok()?;
        if ledge.normal.dot(axis) < 0.99999
            || ledge.holes.len() != 1
            || ledge.outer.vertices.iter().any(|&j| moving[j])
            || !ledge.holes[0].vertices.iter().all(|&j| moving[j])
        {
            return None;
        }
        let u = P::normalized(ledge.outer.points[1] - ledge.outer.points[0]);
        let v = ledge.normal.cross(u);
        let mut ids = Vec::new();
        let contours = [&ledge.outer, &ledge.holes[0]].map(|ring| {
            ring.vertices
                .iter()
                .map(|&j| {
                    let p = out.vertices[j].as_vector3() - ledge.outer.points[0];
                    ids.push(j as i32);
                    Vector2::new(p.dot(u), p.dot(v))
                })
                .collect()
        });
        let mut tess = solidmesh_mesh::data_converters_2d::CachedTesselator::new();
        tess.send_contours(&contours);
        if tess.vertices_cache.len() != ids.len()
            || tess.indices_cache.len() != 3 * ledge.faces.len()
        {
            return None;
        }
        for (index, tri) in ledge
            .faces
            .into_iter()
            .zip(tess.indices_cache.as_chunks::<3>().0)
        {
            let [a, b, c] = [0, 1, 2].map(|k| ids[tri[k].index as usize]);
            out.faces[index] = solidmesh_mesh::Face::new(a, b, c, &out.vertices);
        }
        if (0..mesh.faces.len()).any(|j| changed(j, &out)) {
            return None;
        }
    }
    checked(out)
}
