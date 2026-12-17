//! Reduce's exact output pinned by hash on both entries, the synchronous
//! (`Mesh::reduced_to_triangle_count`) and the yielding (`Mesh::reduced_to_triangle_count_async`):
//! a closed bare part (the distance guard) and an open bare part, each free and kept on its
//! surface, and a textured part with UV seams and two face colours, free and kept on its surface
//! (the seam rules). The hash covers every vertex coordinate, face index, face normal, face UV
//! and face colour to the bit, so a change to how the reducer holds or frees its working memory
//! that moved any output would fail here. The bare parts' geometry alone is also pinned by
//! `reduce_face_data_tests` and `reduce_seam_tests`; this file adds the textured part, the
//! normals, UVs and colours, and the yielding entry.

use crate::reduce_async_tests::{block_on, wavy_grid};
use crate::reduce_face_data_tests::atlas_sphere;
use crate::reduce_test_support::banded_picture;
use solidmesh_math::progress::ProgressReporter;
use solidmesh_mesh::{CancelToken, Mesh};

/// FNV-1a over everything a reduced mesh carries except the pictures' identity: vertex bits,
/// face indices and normal bits, each textured face's index, picture presence and UV bits, and
/// the face colours.
fn output_hash(mesh: &Mesh) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut mix = |bits: u32| {
        for byte in bits.to_le_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for v in &mesh.vertices {
        mix(v.x.to_bits());
        mix(v.y.to_bits());
        mix(v.z.to_bits());
    }
    for f in mesh.faces.iter() {
        mix(f.v0 as u32);
        mix(f.v1 as u32);
        mix(f.v2 as u32);
        mix(f.normal.x.to_bits());
        mix(f.normal.y.to_bits());
        mix(f.normal.z.to_bits());
    }
    for (face, t) in mesh.face_textures.iter() {
        mix(*face as u32);
        mix(u32::from(t.image.is_some()));
        for c in [t.uv0.x, t.uv0.y, t.uv1.x, t.uv1.y, t.uv2.x, t.uv2.y] {
            mix(c.to_bits());
        }
    }
    if let Some(colors) = &mesh.face_colors {
        for c in colors {
            for byte in format!("{c:?}").bytes() {
                mix(u32::from(byte));
            }
        }
    }
    hash
}

/// The parts, each reduced to a tenth with Maintain Surface off and on.
fn cases() -> Vec<(&'static str, Mesh, bool)> {
    let picture = banded_picture();
    let mut cases = Vec::new();
    for maintain in [false, true] {
        cases.push((
            "closed bare sphere",
            atlas_sphere(40, 64, None, false),
            maintain,
        ));
        cases.push(("open bare grid", wavy_grid(40), maintain));
        cases.push((
            "textured coloured sphere",
            atlas_sphere(24, 32, Some(&picture), true),
            maintain,
        ));
    }
    cases
}

#[test]
fn reduce_output_is_pinned_on_the_synchronous_and_the_yielding_entry() {
    let mut hashes = Vec::new();
    for (what, part, maintain) in cases() {
        let target = part.faces.len() as i32 / 10;
        let sync = output_hash(&part.reduced_to_triangle_count(target, maintain));
        let yielding = block_on(part.reduced_to_triangle_count_async(
            target,
            maintain,
            &ProgressReporter::null(),
            None::<&fn() -> std::future::Ready<()>>,
            &CancelToken::new(),
        ))
        .expect("not cancelled");
        assert_eq!(
            output_hash(&yielding),
            sync,
            "{what}, maintain {maintain}: the yielding entry differs from the synchronous one"
        );
        hashes.push(sync);
    }
    let printed: Vec<String> = hashes.iter().map(|h| format!("{h:#018x}")).collect();
    assert_eq!(hashes, PINNED.to_vec(), "got {printed:?}");
}

/// The hashes, in `cases()` order: closed sphere, open grid, textured sphere free, then the
/// same three kept on their surface.
const PINNED: [u64; 6] = [
    0xc729_8dca_2bd5_9ecf,
    0x664e_7d1a_d938_7530,
    0xaa60_55cd_70a9_a661,
    0xa333_c26b_f938_67aa,
    0x2b92_cbe6_534b_687c,
    0x6254_c69b_b9ce_d081,
];
