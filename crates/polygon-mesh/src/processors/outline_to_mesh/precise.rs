//! Keep the sub-micron positions of sampled curves when extrusion
//! preserves the contour vertices and all triangle orientations.
use super::{extrude_contours, ClipperError, Mesh, Vector2, DEFAULT_SCALING};
use std::collections::HashMap;

/// Extrude strictly convex rings directly. Otherwise use the usual grid topology but restore unambiguous contour
/// samples before returning the mesh. If cleanup changes the outline or
/// any cap triangle would flip, retain the grid result as a whole.
pub fn extrude_sampled_contours(
    contours: &[Vec<Vector2>],
    height: f64,
) -> Result<Mesh, ClipperError> {
    if let [points] = contours {
        if let Some(mesh) = convex(points, height) {
            return Ok(mesh);
        }
    }
    let mut mesh = extrude_contours(contours, height)?;
    let key = |x: f64, y: f64| {
        (
            (x * DEFAULT_SCALING).round_ties_even() as i64,
            (y * DEFAULT_SCALING).round_ties_even() as i64,
        )
    };
    let mut points = HashMap::new();
    for p in contours.iter().flatten() {
        if !p.x.is_finite() || !p.y.is_finite() || points.insert(key(p.x, p.y), p).is_some() {
            return Ok(mesh);
        }
    }
    if points.len() * 2 != mesh.vertices.len() {
        return Ok(mesh);
    }
    let mut vertices = mesh.vertices.clone();
    let mut used = std::collections::HashSet::new();
    for v in &mut vertices {
        let k = key(v.x as f64, v.y as f64);
        let Some(p) = points.get(&k) else {
            return Ok(mesh);
        };
        used.insert(k);
        v.x = p.x as f32;
        v.y = p.y as f32;
        if key(v.x as f64, v.y as f64) != k {
            return Ok(mesh);
        }
    }
    if used.len() != points.len() {
        return Ok(mesh);
    }
    for f in mesh.faces.iter() {
        let [a, b, c] = [f.v0, f.v1, f.v2].map(|i| vertices[i as usize].as_vector3());
        let dot = (b - a).cross(c - a).dot(f.normal.as_vector3());
        if !dot.is_finite() || dot <= 0. {
            return Ok(mesh);
        }
    }
    mesh.vertices = vertices;
    mesh.calculate_normals();
    Ok(mesh)
}

// Strictly convex, simple profiles need no integer cleanup. Check
// monotone edge direction through exactly one turn so a star polygon
// with locally consistent turns cannot pass.
fn convex(points: &[Vector2], height: f64) -> Option<Mesh> {
    use solidmesh_math::Vector3Float;
    let n = i32::try_from(points.len()).ok()?;
    let h = height as f32;
    if !(3..=i32::MAX / 2).contains(&n) || !h.is_finite() || h == 0. {
        return None;
    }
    let mut mesh = Mesh::new();
    for p in points {
        for z in [h.min(0.), h.max(0.)] {
            mesh.vertices
                .push(Vector3Float::new_f32(p.x as f32, p.y as f32, z));
        }
    }
    let p = |i: i32| mesh.vertices[(i % n) as usize * 2].as_vector3();
    let mut turns = 0;
    let mut positive = None;
    for i in 0..n {
        let a = p(i + 1) - p(i);
        let b = p(i + 2) - p(i + 1);
        let cross = a.cross(b).z;
        if !cross.is_finite() || cross == 0. || *positive.get_or_insert(cross > 0.) != (cross > 0.)
        {
            return None;
        }
        if a.y <= 0. && b.y > 0. {
            turns += 1;
        }
    }
    if turns != 1 {
        return None;
    }
    if !positive? {
        for i in 0..n as usize / 2 {
            let j = n as usize - 1 - i;
            mesh.vertices.swap(i * 2, j * 2);
            mesh.vertices.swap(i * 2 + 1, j * 2 + 1);
        }
    }
    for i in 0..n {
        let a = 2 * i;
        let b = 2 * ((i + 1) % n);
        mesh.faces.add(a, b, b + 1, &mesh.vertices);
        mesh.faces.add(a, b + 1, a + 1, &mesh.vertices);
        if i > 0 && b != 0 {
            mesh.faces.add(0, b, a, &mesh.vertices);
            mesh.faces.add(1, a + 1, b + 1, &mesh.vertices);
        }
    }
    Some(mesh)
}
