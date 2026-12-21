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
        out.faces.add(a, c, b, &out.vertices);
        out.faces.add(a + 1, b + 1, c + 1, &out.vertices);
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if !boundary.remove(&(v, u)) && !boundary.insert((u, v)) {
                return None;
            }
        }
    }
    for (a, b) in boundary {
        out.faces.add(a, b, b + 1, &out.vertices);
        out.faces.add(a, b + 1, a + 1, &out.vertices);
    }
    checked(out)
}
