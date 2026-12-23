//! A mesh's long hash reads the whole mesh, whatever its size: stored assets are named by it, so
//! two meshes that differ anywhere must never share one. A mesh small enough to have been read
//! whole always (under 2000 vertices, colors and textured faces, 20,000 faces and 8 KB of picture)
//! keeps the hash it has had, since saved designs name their meshes by it.

use std::sync::Arc;

use solidmesh_math::{Color, Vector2Float, Vector3Float};
use solidmesh_mesh::{FaceTextureData, Mesh};

use crate::test_picture::TestPicture;

/// How many of each thing a test mesh has.
struct Counts {
    vertices: usize,
    faces: usize,
    colors: usize,
    textures: usize,
    /// The side of its picture in pixels, four bytes each.
    picture: i32,
}

/// The most of each that the pinned hashes cover.
const SMALL: Counts = Counts {
    vertices: 1999,
    faces: 19_999,
    colors: 1999,
    textures: 1999,
    picture: 45,
};

const LARGE: Counts = Counts {
    vertices: 9_902,
    faces: 41_003,
    colors: 41_003,
    textures: 41_003,
    picture: 130,
};

fn picture(side: i32) -> TestPicture {
    let mut picture = TestPicture::new(side, side);
    for (index, byte) in picture.bytes_mut().iter_mut().enumerate() {
        // Wrapping on purpose: only a repeatable pattern is wanted.
        *byte = (index as u8).wrapping_mul(31).wrapping_add(7);
    }
    picture
}

/// A mesh of `counts`, every value in it decided by its index. It is no solid: only its hash is
/// asked for.
fn mesh_of(counts: &Counts) -> Mesh {
    let mut mesh = Mesh::new();
    mesh.vertices = (0..counts.vertices)
        .map(|i| Vector3Float::new(i as f64 * 0.25, (i % 97) as f64, (i % 13) as f64 * -1.5))
        .collect();
    // The counts are small, so the indices fit.
    let vertex = |i: usize| (i % counts.vertices) as i32;
    for i in 0..counts.faces {
        let vertices = std::mem::take(&mut mesh.vertices);
        mesh.faces
            .add(vertex(i), vertex(i + 1), vertex(i * 7 + 2), &vertices);
        mesh.vertices = vertices;
    }
    if counts.colors > 0 {
        let color = |i: usize| Color::new((i % 251) as i32, (i % 241) as i32, 9, 255);
        mesh.face_colors = Some((0..counts.colors).map(color).collect());
    }
    let picture = Arc::new(picture(counts.picture));
    for i in 0..counts.textures {
        let at = i as f64 * 0.125;
        mesh.face_textures.insert(i as i32, texture(&picture, at));
    }
    mesh
}

fn texture(picture: &Arc<TestPicture>, at: f64) -> FaceTextureData {
    FaceTextureData::new(
        Some(Arc::clone(picture) as _),
        Vector2Float::new(at, 0.0),
        Vector2Float::new(1.0, at),
        Vector2Float::new(0.5, 1.0 - at),
    )
}

#[test]
fn a_small_meshs_hash_is_the_name_saved_designs_know_it_by() {
    let plain = Counts {
        colors: 0,
        textures: 0,
        ..SMALL
    };
    let colored = Counts {
        textures: 0,
        ..SMALL
    };
    let hashes = [&plain, &colored, &SMALL].map(|c| mesh_of(c).get_long_hash_code());
    let known = [
        17_526_433_272_144_309_367,
        11_772_695_250_844_203_822,
        9_173_830_136_427_094_214,
    ];
    assert_eq!(hashes, known);
}

/// Some indices of a list of `count`: its ends and its middle.
fn places(count: usize) -> Vec<usize> {
    let mut places: Vec<usize> = (0..12).chain(count / 2..count / 2 + 12).collect();
    places.extend(count - 12..count);
    places
}

#[test]
fn one_changed_vertex_face_color_or_texture_changes_a_large_meshs_hash() {
    let mesh = mesh_of(&LARGE);
    let hash = mesh.get_long_hash_code();
    assert_eq!(mesh.clone().get_long_hash_code(), hash);
    let mut missed = Vec::new();
    let mut check = |what: &str, at: usize, change: &dyn Fn(&mut Mesh)| {
        let mut changed = mesh.clone();
        change(&mut changed);
        if changed.get_long_hash_code() == hash {
            missed.push(format!("{what} {at}"));
        }
    };
    for at in places(LARGE.vertices) {
        check("vertex x", at, &|m| m.vertices[at].x += 0.5);
        check("vertex y", at, &|m| m.vertices[at].y += 0.5);
        check("vertex z", at, &|m| m.vertices[at].z += 0.5);
    }
    for at in places(LARGE.faces) {
        check("face v0", at, &|m| m.faces[at].v0 += 1);
        check("face v1", at, &|m| m.faces[at].v1 += 1);
        check("face v2", at, &|m| m.faces[at].v2 += 1);
        check("color", at, &|m| {
            let color = &mut m.face_colors.as_mut().unwrap()[at];
            color.alpha -= 1;
        });
        let face = at as i32;
        let other = 2.0 + at as f64;
        check("uv0", at, &|m| {
            m.face_textures.get_mut(&face).unwrap().uv0 = Vector2Float::new(other, 0.0);
        });
        check("uv2", at, &|m| {
            m.face_textures.get_mut(&face).unwrap().uv2 = Vector2Float::new(0.5, other);
        });
    }
    assert!(missed.is_empty(), "the hash missed: {missed:?}");
}

#[test]
fn one_changed_byte_of_a_large_picture_changes_the_hash() {
    let counts = Counts {
        textures: 3,
        ..SMALL
    };
    let hash_with = |picture: TestPicture| {
        let mut mesh = mesh_of(&counts);
        let picture = Arc::new(picture);
        for face in 0..3 {
            mesh.face_textures.insert(face, texture(&picture, 0.5));
        }
        mesh.get_long_hash_code()
    };
    let hash = hash_with(picture(LARGE.picture));
    let bytes = picture(LARGE.picture).bytes_mut().len();
    let missed: Vec<usize> = places(bytes)
        .into_iter()
        .filter(|&at| {
            let mut changed = picture(LARGE.picture);
            changed.bytes_mut()[at] ^= 0x80;
            hash_with(changed) == hash
        })
        .collect();
    assert!(missed.is_empty(), "the hash missed bytes {missed:?}");
}

/// A picture is read once while it lives: another at the same place afterwards is read anew, and an
/// equal copy hashes the same.
#[test]
fn a_picture_that_takes_anothers_place_has_its_own_hash() {
    let counts = Counts {
        textures: 0,
        ..SMALL
    };
    let mut mesh = mesh_of(&counts);
    let mut hash_with = |seed: u8| {
        let mut picture = picture(LARGE.picture);
        picture.bytes_mut()[5_000] = seed;
        // The one before is dropped here, so its memory is free to be taken.
        mesh.face_textures.clear();
        mesh.face_textures
            .insert(0, texture(&Arc::new(picture), 0.5));
        mesh.get_long_hash_code()
    };
    let first: Vec<u64> = (0..50).map(&mut hash_with).collect();
    let again: Vec<u64> = (0..50).map(&mut hash_with).collect();
    assert_eq!(first, again);
    let mut different = first.clone();
    different.sort_unstable();
    different.dedup();
    assert_eq!(different.len(), first.len());
}

/// Two high bits flipped a few places apart must not cancel: a color's alpha and a coordinate's sign sit
/// in the top bits of what is hashed.
#[test]
fn two_changes_in_the_same_bits_do_not_cancel() {
    let mesh = mesh_of(&LARGE);
    let hash = mesh.get_long_hash_code();
    for apart in 1..40 {
        let mut changed = mesh.clone();
        for at in [500, 500 + apart] {
            changed.vertices[at].y = -changed.vertices[at].y - 1.0;
            changed.face_colors.as_mut().unwrap()[at].alpha ^= 0x80;
        }
        assert_ne!(changed.get_long_hash_code(), hash, "{apart} apart");
        let mut colors = mesh.clone();
        for at in [500, 500 + apart] {
            colors.face_colors.as_mut().unwrap()[at].alpha ^= 0x80;
        }
        assert_ne!(colors.get_long_hash_code(), hash, "colors {apart} apart");
    }
}
