//! Kernel boundary regressions using actual MeshGL64 buffers.
use super::{build_mesh, extract_face_colors_from_runs, MeshGL64};
use crate::csg::manifold_uv_channel::build_textured_mesh;
use std::collections::HashMap;

fn triangle(stride: u64) -> MeshGL64 {
    MeshGL64 {
        num_prop: stride,
        vert_properties: vec![0.0; 3 * stride as usize],
        tri_verts: vec![0, 1, 2],
        ..Default::default()
    }
}

#[test]
fn oversized_corner_cannot_alias_a_low_vertex() {
    let mut gl = triangle(3);
    gl.tri_verts[1] += 1u64 << 32;
    assert!(build_mesh(&gl, "test").is_err());
}

#[test]
fn malformed_rows_are_rejected_before_reading_positions() {
    let mut gl = triangle(3);
    gl.vert_properties.pop();
    assert!(build_mesh(&gl, "test").is_err());
    gl = triangle(3);
    gl.tri_verts.push(0);
    assert!(build_mesh(&gl, "test").is_err());
}

#[test]
fn textured_rows_and_welds_must_be_complete() {
    let mut gl = triangle(5);
    gl.merge_from_vert.push(1);
    assert!(build_textured_mesh(&gl, &HashMap::new(), "test").is_err());
    gl.merge_to_vert.push(u64::MAX);
    assert!(build_textured_mesh(&gl, &HashMap::new(), "test").is_err());
    gl = triangle(5);
    gl.tri_verts.push(0);
    assert!(build_textured_mesh(&gl, &HashMap::new(), "test").is_err());
}

#[test]
fn incomplete_run_table_cannot_index_past_the_sentinel() {
    let mut gl = triangle(3);
    gl.run_index = vec![0, 3];
    gl.run_original_id = vec![1, 2, 3];
    let mesh = build_mesh(&gl, "test").unwrap();
    assert!(extract_face_colors_from_runs(&gl, &mesh, &HashMap::new(), &[]).is_none());
}

#[test]
fn run_ranges_allow_missing_sentinel_but_never_wrap_or_truncate() {
    use crate::kernel_indices::span;
    assert_eq!(span(&[0, 3, 9], 1, 3), Some((1, 3)));
    assert_eq!(span(&[0, 3], 1, 3), Some((1, 3)));
    assert_eq!(span(&[0, 3, 3], 1, 3), Some((1, 1)));
    for invalid in [[2, 3], [3, 2], [6, 3], [0, 12], [0, u64::MAX]] {
        assert_eq!(span(&invalid, 0, 3), None);
    }
}

#[test]
fn property_merges_redirect_only_named_positions() {
    let mut gl = triangle(5);
    gl.vert_properties.extend([0.0; 5]);
    gl.merge_from_vert = vec![3, 3];
    gl.merge_to_vert = vec![1, 2];
    gl.tri_verts[2] = 3;
    let mesh = build_textured_mesh(&gl, &HashMap::new(), "test").unwrap();
    assert_eq!(mesh.vertices.len(), 3);
    assert_eq!(mesh.faces.to_int_array(), [0, 1, 2]);
}
