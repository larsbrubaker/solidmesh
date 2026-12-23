//! The long hash of a mesh ([`Mesh::get_long_hash_code_with`]): one number for its counts, every
//! vertex and face, every face color, and every face texture with every byte of its picture.
//! Callers name stored meshes by it, so a mesh with one wrong triangle must not share a hash with
//! the right one.
//!
//! A list is hashed in one of two ways by its length. A short one is folded value by value with
//! FNV-1a (`solidmesh_math::long_hash`); those hashes are pinned by a test, since saved designs
//! name their meshes by them. FNV-1a takes one byte at a time, which costs a frame or more on a
//! large mesh or a photo, so a longer list is folded eight bytes at a time in four lanes
//! ([`LongRun`]) and only the result goes through FNV-1a.

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::{Arc, Weak};

use solidmesh_math::long_hash;
use solidmesh_math::texture::TexturePixels;
use solidmesh_math::{Color, Vector3Float, LONG_HASH_SEED};

use crate::face::Face;
use crate::face_data::FaceTextures;
use crate::mesh::Mesh;

/// A list this long or longer goes through [`LongRun`]: vertices, face colors and face textures.
const LONG_LIST: usize = 2_000;
/// The same for faces.
const LONG_FACES: usize = 20_000;
/// The same for the bytes of a picture.
const LONG_PICTURE: usize = 8_192;

/// FNV-1a over the int's 4 little-endian bytes.
fn int_long_hash(value: i32, hash: u64) -> u64 {
    long_hash::compute_hash(&value.to_le_bytes(), hash)
}

/// Hashes a long run of words, each word in the next of four lanes, so the processor works on
/// four at once. Every step is one-to-one in the word and in the lane, so one changed word always
/// changes the result; the turn in each step spreads a word's high bits, without which two changes
/// of the same high bit would cancel.
struct LongRun {
    lanes: [u64; 4],
    words: u64,
}

impl LongRun {
    const SPREAD: u64 = 0x9E37_79B1_85EB_CA87;
    const MIX: u64 = 0xC2B2_AE3D_27D4_EB4F;

    fn new() -> Self {
        // Lanes that start apart, so words swapped between two of them count.
        let lanes = [1, 2, 3, 4].map(|lane: u64| lane.wrapping_mul(Self::SPREAD));
        Self { lanes, words: 0 }
    }

    fn step(lane: u64, word: u64) -> u64 {
        lane.wrapping_add(word.wrapping_mul(Self::MIX))
            .rotate_left(31)
            .wrapping_mul(Self::SPREAD)
    }

    #[inline(always)]
    fn push(&mut self, word: u64) {
        // The remainder is under four.
        let lane = &mut self.lanes[(self.words % 4) as usize];
        *lane = Self::step(*lane, word);
        self.words += 1;
    }

    fn push_bytes(&mut self, bytes: &[u8]) {
        let (blocks, rest) = bytes.as_chunks::<32>();
        let mut lanes = self.lanes;
        for block in blocks {
            let (words, _) = block.as_chunks::<8>();
            for (lane, word) in lanes.iter_mut().zip(words) {
                *lane = Self::step(*lane, u64::from_le_bytes(*word));
            }
        }
        self.lanes = lanes;
        for part in rest.chunks(8) {
            let mut word = [0; 8];
            word[..part.len()].copy_from_slice(part);
            self.push(u64::from_le_bytes(word));
        }
    }

    /// The run's own hash.
    fn finish(self) -> u64 {
        let mut hash = self.lanes.into_iter().fold(self.words, Self::step);
        // The last steps' high bits, down into the low ones.
        hash ^= hash >> 33;
        hash = hash.wrapping_mul(Self::MIX);
        hash ^ (hash >> 29)
    }

    /// `hash` with the run folded in.
    fn into_hash(self, hash: u64) -> u64 {
        long_hash::compute_hash(&self.finish().to_le_bytes(), hash)
    }
}

/// Two 32-bit values as one word.
fn pair(low: u32, high: u32) -> u64 {
    u64::from(low) | u64::from(high) << 32
}

fn vertices_long_hash(vertices: &[Vector3Float], hash: u64) -> u64 {
    if vertices.len() < LONG_LIST {
        return vertices
            .iter()
            .fold(hash, |hash, vertex| vertex.get_long_hash_code_with(hash));
    }
    let mut run = LongRun::new();
    for vertex in vertices {
        run.push(pair(vertex.x.to_bits(), vertex.y.to_bits()));
        run.push(u64::from(vertex.z.to_bits()));
    }
    run.into_hash(hash)
}

fn faces_long_hash(faces: &[Face], hash: u64) -> u64 {
    if faces.len() < LONG_FACES {
        return faces.iter().fold(hash, |hash, face| {
            let hash = int_long_hash(face.v0, hash);
            let hash = int_long_hash(face.v1, hash);
            int_long_hash(face.v2, hash)
        });
    }
    let mut run = LongRun::new();
    for face in faces {
        // The indices' own bits, whatever their sign.
        run.push(pair(face.v0 as u32, face.v1 as u32));
        run.push(u64::from(face.v2 as u32));
    }
    run.into_hash(hash)
}

fn colors_long_hash(colors: &[Color], hash: u64) -> u64 {
    if colors.len() < LONG_LIST {
        return colors
            .iter()
            .fold(hash, |hash, color| color.get_long_hash_code(hash));
    }
    let mut run = LongRun::new();
    for color in colors {
        let bytes = [color.red, color.green, color.blue, color.alpha];
        run.push(u64::from(u32::from_le_bytes(bytes)));
    }
    run.into_hash(hash)
}

/// Pictures by address, each with its hash.
type ReadPictures = HashMap<usize, (Weak<dyn TexturePixels>, u64)>;

thread_local! {
    /// The hash of each large picture read on this thread, by its address. The weak reference says
    /// whether the address still holds that picture, and no shared picture is changed in place
    /// while one is held. Parts cut from one photo all wear it, and each part's hash asks for it.
    static PICTURES: RefCell<ReadPictures> = RefCell::new(HashMap::new());
}

/// The hash of a large picture's bytes, read once while the picture lives.
fn large_picture_hash(image: &Arc<dyn TexturePixels>) -> u64 {
    let address = Arc::as_ptr(image).cast::<()>() as usize;
    let known = PICTURES.with_borrow(|pictures| {
        let (held, read) = pictures.get(&address)?;
        (held.strong_count() > 0).then_some(*read)
    });
    known.unwrap_or_else(|| {
        let mut run = LongRun::new();
        run.push_bytes(image.pixel_bytes());
        let read = run.finish();
        PICTURES.with_borrow_mut(|pictures| {
            pictures.retain(|_, (held, _)| held.strong_count() > 0);
            pictures.insert(address, (Arc::downgrade(image), read));
        });
        read
    })
}

/// `hash` with a face's picture folded in: its size and its bytes.
fn picture_long_hash(image: Option<&Arc<dyn TexturePixels>>, hash: u64) -> u64 {
    let Some(image) = image else {
        return int_long_hash(-1, hash);
    };
    let hash = int_long_hash(image.width(), hash);
    let hash = int_long_hash(image.height(), hash);
    let bytes = image.pixel_bytes();
    if bytes.len() < LONG_PICTURE {
        return long_hash::compute_hash(bytes, hash);
    }
    long_hash::compute_hash(&large_picture_hash(image).to_le_bytes(), hash)
}

/// Which faces wear a texture, their UVs and their pictures. A picture is folded in only where it
/// is another than the face's before.
fn textures_long_hash(textures: &FaceTextures, hash: u64) -> u64 {
    let mut last: Option<&Arc<dyn TexturePixels>> = None;
    let entries = textures.iter().map(move |(&face, texture)| {
        let image = texture.image.as_ref();
        let same = matches!((last, image), (Some(a), Some(b)) if Arc::ptr_eq(a, b));
        if !same {
            last = image;
        }
        (face, [texture.uv0, texture.uv1, texture.uv2], same, image)
    });
    if textures.len() < LONG_LIST {
        return entries.fold(hash, |hash, (face, uvs, same, image)| {
            let hash = uvs.iter().fold(int_long_hash(face, hash), |hash, uv| {
                // The floats' own bits.
                let hash = int_long_hash(uv.x.to_bits() as i32, hash);
                int_long_hash(uv.y.to_bits() as i32, hash)
            });
            if same {
                hash
            } else {
                picture_long_hash(image, hash)
            }
        });
    }
    let mut run = LongRun::new();
    for (face, uvs, same, image) in entries {
        // Whether a picture's word follows is part of the first, so no word is taken for another.
        run.push(pair(face as u32, u32::from(!same)));
        for uv in uvs {
            run.push(pair(uv.x.to_bits(), uv.y.to_bits()));
        }
        if !same {
            run.push(picture_long_hash(image, LONG_HASH_SEED));
        }
    }
    run.into_hash(hash)
}

impl Mesh {
    /// The hash of everything in the mesh, starting from `hash`: the vertex and face counts, every
    /// vertex and face, the face colors and the face textures (see the file header).
    pub fn get_long_hash_code_with(&self, hash: u64) -> u64 {
        // The counts wrap past `i32::MAX`, which no index reaches.
        let hash = int_long_hash(self.vertices.len() as i32, hash);
        let hash = int_long_hash(self.faces.len() as i32, hash);
        let hash = vertices_long_hash(&self.vertices, hash);
        let mut hash = faces_long_hash(&self.faces, hash);
        // A mesh without colors or textures adds nothing for them.
        if let Some(colors) = &self.face_colors {
            hash = colors_long_hash(colors, int_long_hash(colors.len() as i32, hash));
        }
        if !self.face_textures.is_empty() {
            let count = int_long_hash(self.face_textures.len() as i32, hash);
            hash = textures_long_hash(&self.face_textures, count);
        }
        hash
    }

    /// [`Mesh::get_long_hash_code_with`] from the default FNV seed.
    pub fn get_long_hash_code(&self) -> u64 {
        self.get_long_hash_code_with(LONG_HASH_SEED)
    }
}
