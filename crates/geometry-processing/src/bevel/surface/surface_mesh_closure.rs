//! Whether a rewritten surface still closes: every edge of it used by exactly two triangles, one
//! running each way along it.
//!
//! It is the one thing the surface construction promises that cannot be read off any single step
//! of it, so it is read off the answer, in production, before anything is published.
//!
//! By vertex INDEX rather than by position, which is the whole point of a construction that shares
//! its seam vertices as it makes them ([`super::SurfaceVertexPool`]): two faces that meet along a
//! seam use the same two indices there, and an edge used once is a crack no matter how near the
//! two rims happen to lie. An edge used three times or more is a fold, which is the other way a
//! stitch goes wrong, and both read as "not closed" here.
//!
//! And by DIRECTION, because the boolean kernel the result is handed to next reads it that way and
//! nothing else we take would notice. A triangle wound the other way round leaves each of its three
//! edges used twice - so a count alone calls it closed, as do `Mesh.IsManifold` and the shell
//! count. manifold pairs halfedges `v0 -> v1` with `v1 -> v0`; three edges with no partner running
//! the other way drop it onto the triangle-soup path, where the import fails with `NotClosed`. A
//! Fillet is normally followed by a Combine, so a surface published with a face facing the wrong way
//! is a boolean that refuses the part later rather than a bevel that refuses itself now.
//!
//! The bevel tests took this reading of the built mesh long before the builder did. It lives here
//! so that the check the tests make and the check the application makes are the same code, and so
//! that a group the construction cannot close is refused in words
//! ([`crate::bevel::BevelAdvisoryCode::SurfaceResultNotClosed`]) rather than published with a hole.
//!
//! The FIRST offending edge in the order edges were first used is reported, so the uses are counted
//! in an [`IndexMap`] and the report is the same on every run.

use indexmap::IndexMap;
use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

/// How many times an undirected edge is used, and the balance of its directed uses: +1 for each
/// use running low to high, -1 for each running high to low.
type EdgeUses = IndexMap<(i32, i32), (i32, i32)>;

fn count_uses<I: IntoIterator<Item = (i32, i32, i32)>>(faces: I, capacity: usize) -> EdgeUses {
    let mut uses: EdgeUses = IndexMap::with_capacity(capacity);

    for (v0, v1, v2) in faces {
        for (first, second) in [(v0, v1), (v1, v2), (v2, v0)] {
            let edge = (first.min(second), first.max(second));
            // One lookup per directed use. IndexMap retains first-use
            // order for reporting even if the final use creates the fold.
            let entry = uses.entry(edge).or_insert((0, 0));
            entry.0 += 1;
            entry.1 += if first < second { 1 } else { -1 };
        }
    }

    uses
}

/// Require one oriented fan per used vertex and a nonzero finite
/// triangle area after storage in the public mesh. Only failures need
/// the edge table that locates a crack or fold in first-use order.
pub fn is_closed(mesh: &Mesh) -> (bool, Vector3) {
    if mesh.faces.is_empty() {
        return (false, Vector3::ZERO);
    }
    match mesh.check_2_manifold() {
        Err(None) => return (false, Vector3::ZERO),
        Err(Some(vertex)) => {
            let (count, at) = open_edge_count(mesh);
            if count != 0 {
                return (false, at);
            }
            return (false, mesh.vertices[vertex as usize].as_vector3());
        }
        Ok(()) => {}
    }
    // Inspect positions directly. Stored normals may predate a weld or
    // rounding to f32. An absolute epsilon would discard valid tiny parts.
    for f in mesh.faces.iter() {
        let [a, b, c] = [f.v0, f.v1, f.v2].map(|i| mesh.vertices[i as usize].as_vector3());
        let area = (b - a).cross(c - a).length_squared();
        if area == 0. || !area.is_finite() {
            return (false, if area == 0. { a } else { Vector3::ZERO });
        }
    }
    (true, Vector3::ZERO)
}

/// How many edges of a face LIST are FOLDED - used by two faces walking them the same way, or by
/// three faces or more - and the first of them, as the two vertices it runs between (low, high),
/// or `(0, 0)` when there is none.
///
/// The half of [`open_edge_count`] that can be asked of a surface still being built. An edge with
/// ONE face on it is ordinary part way through: the gap the walkback opens has a rim of them until
/// the strips are sewn into it, so a stage that checked for closure would refuse every part there
/// is. A fold is not ordinary anywhere - nothing downstream takes a face away - so the stage that
/// MADE one can be named by asking this of its own output before the next stage builds on it.
///
/// The same directed arithmetic [`open_edge_count`] counts by, on purpose: the gate a stage passes
/// and the reading the published mesh is refused by have to be one reading, or a stage can be held
/// innocent of the very fold that comes back at the end.
pub fn folded_edge_count(faces: &[(i32, i32, i32)]) -> (i32, (i32, i32)) {
    let uses = count_uses(faces.iter().copied(), faces.len() * 3);

    let mut folds = 0;
    let mut folded = (0, 0);

    for (&edge, &(count, balance)) in &uses {
        if count < 2 || (count == 2 && balance == 0) {
            continue;
        }

        if folds == 0 {
            folded = edge;
        }

        folds += 1;
    }

    (folds, folded)
}

/// How many edges of `mesh` are used by some number of faces other than two, or by two faces
/// running the same way along them, and where the first of them stands (its middle), or zero when
/// there is none.
pub fn open_edge_count(mesh: &Mesh) -> (i32, Vector3) {
    let uses = count_uses(
        mesh.faces.iter().map(|face| (face.v0, face.v1, face.v2)),
        mesh.faces.len() * 3,
    );

    let mut open = 0;
    let mut open_at = Vector3::ZERO;

    for (&(low, high), &(count, balance)) in &uses {
        if count == 2 && balance == 0 {
            continue;
        }

        if open == 0 {
            open_at = (Vector3::from_vector3_float(mesh.vertices[low as usize])
                + Vector3::from_vector3_float(mesh.vertices[high as usize]))
                / 2.0;
        }

        open += 1;
    }

    (open, open_at)
}

// Called only on freshly constructed, uncoloured geometry. Avoid changing
// the original or its face references if the repair fails any check.
pub(crate) fn finish(mesh: &mut Mesh, blend: &mut Vec<i32>) -> (bool, Vector3) {
    let result = is_closed(mesh);
    if result.0
        || mesh.faces.is_empty()
        || mesh.face_colors.is_some()
        || !mesh.face_textures.is_empty()
        || mesh.check_2_manifold().is_err()
    {
        return result;
    }
    let Some((fixed, indices)) = repair(mesh, blend) else {
        return result;
    };
    if !is_closed(&fixed).0 {
        return result;
    }
    *blend = indices;
    *mesh = fixed;
    (true, Vector3::ZERO)
}

// Rounding to f32 can collapse an edge or flatten an ear. Contract
// only edges with exactly equal endpoints. Never join unrelated sheets.
fn repair(mesh: &Mesh, blend: &[i32]) -> Option<(Mesh, Vec<i32>)> {
    use solidmesh_mesh::Face;
    let mut parent: Vec<_> = (0..mesh.vertices.len()).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut contractions = 0;
    for f in mesh.faces.iter() {
        for (a, b) in [(f.v0, f.v1), (f.v1, f.v2), (f.v2, f.v0)] {
            let (a, b) = (a as usize, b as usize);
            if mesh.vertices[a] == mesh.vertices[b] {
                let a = root(&mut parent, a);
                let b = root(&mut parent, b);
                if a != b {
                    contractions += 1;
                    parent[b] = a;
                }
            }
        }
    }
    let mut fixed = Mesh::new();
    let mut moved = vec![-1; parent.len()];
    let mut map = vec![-1; mesh.faces.len()];
    for (index, f) in mesh.faces.iter().enumerate() {
        let [a, b, c] = [f.v0, f.v1, f.v2].map(|v| root(&mut parent, v as usize));
        if a == b || b == c || c == a {
            continue;
        }
        let [a, b, c] = [a, b, c].map(|i| {
            if moved[i] < 0 {
                moved[i] = fixed.vertices.len() as i32;
                fixed.vertices.push(mesh.vertices[i]);
            }
            moved[i]
        });
        map[index] = fixed.faces.len() as i32;
        fixed.faces.add(a, b, c, &fixed.vertices);
    }
    // Each contraction of a closed edge must retire exactly two faces.
    if mesh.faces.len() - fixed.faces.len() != 2 * contractions {
        return None;
    }
    let mut on_blend = vec![false; fixed.faces.len()];
    for &i in blend {
        let k = *map.get(i as usize)?;
        if k >= 0 {
            on_blend[k as usize] = true;
        }
    }
    // An ear A-B-C with B strictly inside AC contributes no area.
    // Split the neighbour A-C-D at B, preserving winding and both
    // slots. The final strict check rejects a pre-existing B-D link.
    let pos = |i: i32| fixed.vertices[i as usize].as_vector3();
    let mut edges = std::collections::HashMap::new();
    for (i, f) in fixed.faces.iter().enumerate() {
        for (a, b, c) in [(f.v0, f.v1, f.v2), (f.v1, f.v2, f.v0), (f.v2, f.v0, f.v1)] {
            if edges.insert((a, b), (i, c)).is_some() {
                return None;
            }
        }
    }
    for i in 0..fixed.faces.len() {
        let f = fixed.faces[i];
        if (pos(f.v1) - pos(f.v0))
            .cross(pos(f.v2) - pos(f.v0))
            .length_squared()
            != 0.
        {
            continue;
        }
        let (a, b, c) = [(f.v0, f.v1, f.v2), (f.v1, f.v2, f.v0), (f.v2, f.v0, f.v1)]
            .into_iter()
            .find(|&(a, b, c)| (pos(a) - pos(b)).dot(pos(c) - pos(b)) < 0.)?;
        let (j, d) = edges.remove(&(a, c))?;
        edges.remove(&(c, a));
        if edges.contains_key(&(b, d))
            || (pos(c) - pos(a)).cross(pos(d) - pos(a)).length_squared() == 0.
        {
            return None;
        }
        on_blend[i] = on_blend[j];
        for (k, x, y, z) in [(i, a, b, d), (j, b, c, d)] {
            fixed.faces[k] = Face::new(x, y, z, &fixed.vertices);
            for (u, v, w) in [(x, y, z), (y, z, x), (z, x, y)] {
                edges.insert((u, v), (k, w));
            }
        }
    }
    let indices = on_blend
        .into_iter()
        .enumerate()
        .filter_map(|(i, b)| b.then_some(i as i32))
        .collect();
    Some((fixed, indices))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stored_edge_repairs_keep_the_surface_and_its_blend_owner() {
        // Split one side of a tetrahedron at B. A-B-C is flat.
        // B at A instead tests exact edge contraction.
        for mid in [0., 0.5] {
            let mut mesh = Mesh::from_arrays(
                &[0., 0., 0., mid, 0., 0., 1., 0., 0., 0., 1., 0., 0., 0., 1.],
                &[0, 1, 2, 0, 2, 3, 1, 0, 4, 2, 1, 4, 3, 2, 4, 0, 3, 4],
            );
            assert!(!is_closed(&mesh).0);
            let mut blend = vec![1];
            assert!(finish(&mut mesh, &mut blend).0);
            assert!(is_closed(&mesh).0);
            assert_eq!(blend, if mid == 0. { vec![0] } else { vec![0, 1] });
            assert_eq!(mesh.faces.len(), if mid == 0. { 4 } else { 6 });
            for index in blend {
                let f = mesh.faces[index as usize];
                assert!([f.v0, f.v1, f.v2]
                    .iter()
                    .all(|&i| mesh.vertices[i as usize].z == 0.));
            }
        }
    }
}
