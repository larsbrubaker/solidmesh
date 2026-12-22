//! How much work the searches of `face_color_surfaces.rs` do, counted rather than timed. The
//! surface search is counted in source triangles read: a flat cap is often a fan, thousands of
//! triangles round one hub, and a corner search that reads them all for every face at the hub costs
//! the square of the fan. The spread of color over a gap is counted in faces looked at: in a long
//! narrow gap it goes one face a round, so a round that looks at every waiting face costs the
//! square of the gap.

use std::cell::Cell;

use solidmesh_math::{Color, Vector3Float};

use super::{centroid, corners, nearest_within, spread, unit_normal, Beside, PaintedSurfaces};
use crate::g3::dmesh_aabb_tree3::DMeshAABBTree3;
use crate::g3::triangle_table::{TreeMesh, TriangleTable};
use crate::mesh::Mesh;

/// A triangle table that counts the triangles read from it.
struct Counted {
    table: TriangleTable,
    read: Cell<usize>,
}

impl TreeMesh for Counted {
    fn triangle_count(&self) -> usize {
        self.table.triangle_count()
    }

    fn triangle_indices(&self) -> impl Iterator<Item = i32> + '_ {
        self.table.triangle_indices()
    }

    fn get_tri_vertices(&self, tid: usize) -> [[f64; 3]; 3] {
        self.read.set(self.read.get() + 1);
        self.table.get_tri_vertices(tid)
    }
}

/// A closed cylinder whose two caps are fans round a hub, every face its own color.
fn fan_capped_cylinder(sides: i32) -> Mesh {
    let mut mesh = Mesh::new();
    for z in [-10.0, 10.0] {
        mesh.vertices.push(Vector3Float::new(0.0, 0.0, z));
        for side in 0..sides {
            let (sin, cos) =
                libm::sincos(std::f64::consts::TAU * f64::from(side) / f64::from(sides));
            mesh.vertices
                .push(Vector3Float::new(20.0 * cos, 20.0 * sin, z));
        }
    }
    let far = sides + 1;
    for side in 0..sides {
        let (a, b) = (1 + side, 1 + (side + 1) % sides);
        for [p, q, r] in [
            [0, b, a],
            [far, far + a, far + b],
            [a, b, far + b],
            [a, far + b, far + a],
        ] {
            mesh.faces.add(p, q, r, &mesh.vertices);
        }
    }
    mesh.face_colors = Some(
        (0..mesh.faces.len() as u32)
            .map(|face| {
                let [_, r, g, b] = face.to_be_bytes();
                Color::rgba(r, g, b, 255)
            })
            .collect(),
    );
    mesh
}

/// The triangles read, per face of `mesh`, to find every face on itself, which the search must do
/// exactly: by the search for the triangle nearest its middle, and by everything else (whether its
/// corners are on the surface).
fn read_per_face(mesh: &Mesh) -> (f64, f64) {
    let colors = mesh.face_colors.as_deref().expect("painted");
    let surfaces = PaintedSurfaces::of(mesh, colors);
    let counted = Counted {
        table: TriangleTable::of_faces(mesh),
        read: Cell::new(0),
    };
    let tree = DMeshAABBTree3::new(&counted);
    let faces = mesh.faces.len();

    counted.read.set(0);
    let found = surfaces.colors_lain_on(mesh, &tree);
    assert!(found.iter().zip(colors).all(|(f, c)| *f == Some(*c)));
    let all = counted.read.replace(0);

    // Every face is exactly in place, so its first fit is its only one.
    let fit = surfaces.fits[0];
    for face in 0..faces {
        let at = corners(mesh, face);
        let normal = unit_normal(&at);
        nearest_within(&tree, centroid(&at), fit.distance, |tid| {
            normal.dot(surfaces.normals[tid as usize]) >= fit.facing
        });
    }
    let middles = counted.read.get();
    let per_face = |read: usize| read as f64 / faces as f64;
    (per_face(middles), per_face(all - middles))
}

#[test]
fn a_corner_at_the_hub_of_a_fan_does_not_read_the_fan() {
    for sides in [500, 2_000, 8_000] {
        let (middle, corners) = read_per_face(&fan_capped_cylinder(sides));
        println!("{sides} sides: per face, {middle} for its middle and {corners} for its corners");
        assert!(corners < 30.0, "{sides} sides: {corners} triangles read");
        // The fan's boxes overlap, so its middle reads some of it, but only a small part.
        assert!(
            middle < 10.0 + f64::from(sides) / 12.0,
            "{sides} sides: {middle} triangles read"
        );
    }
}

/// A row of `count` faces, each beside the next, of which only the first is colored. `facing` is
/// the cosine between each face and the next one. Returns how often a face was looked at.
fn looks_along_a_row(count: usize, facing: impl Fn(usize) -> f64) -> usize {
    let beside: Vec<Vec<Beside>> = (0..count)
        .map(|face| {
            let before = face.checked_sub(1).map(|other| (other, facing(other)));
            let after = (face + 1 < count).then(|| (face + 1, facing(face)));
            before
                .into_iter()
                .chain(after)
                .map(|(other, facing)| Beside {
                    face: other as i32,
                    facing,
                })
                .collect()
        })
        .collect();
    let red = Color::rgba(255, 0, 0, 255);
    let mut colors = vec![None; count];
    colors[0] = Some(red);
    let looks = Cell::new(0);
    spread(&mut colors, |face| {
        looks.set(looks.get() + 1);
        &beside[face as usize]
    });
    assert!(colors.iter().all(|color| *color == Some(red)));
    looks.get()
}

#[test]
fn a_color_spreads_down_a_long_gap_without_looking_at_the_rest_of_it() {
    for count in [1_000, 100_000] {
        for (what, looks) in [
            ("level", looks_along_a_row(count, |_| 1.0)),
            ("bent", looks_along_a_row(count, |_| 0.99)),
            ("stepped", looks_along_a_row(count, |_| 0.0)),
            (
                "mixed",
                looks_along_a_row(count, |k| [1.0, 0.0, 0.99][k % 3]),
            ),
        ] {
            assert!(looks <= 3 * count, "{what}: {looks} for {count} faces");
        }
    }
}
