//! Reading a closed STL that holds sliver triangles (zero or near-zero area) gives a closed mesh.
//!
//! Booleans and exporters write such slivers where an edge carries an extra vertex; each one
//! holds real edges that pair with its neighbours, so a reader that dropped it would open a hole
//! of three edges in a file that is closed.

use solidmesh_mesh::processors::stl_processing;
use solidmesh_mesh::CancelToken;

/// A unit right tetrahedron, outward wound, whose face over the edge A-B is split at `m` with a
/// sliver triangle A, B, M closing the split: six triangles, every edge walked once each way.
fn tetrahedron_with_sliver(m: &str) -> String {
    let a = "0 0 0";
    let b = "1 0 0";
    let c = "0 1 0";
    let d = "0 0 1";
    let triangles = [
        [a, c, b],
        [a, d, c],
        [b, c, d],
        [a, m, d],
        [m, b, d],
        [a, b, m],
    ];
    ascii_stl(&triangles)
}

/// The same tetrahedron as a binary STL, its M exactly on A-B: the corners come in as f32.
fn binary_tetrahedron_with_zero_area_sliver() -> Vec<u8> {
    let (a, b, c, d, m) = (
        [0.0f32, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.0, 0.0],
    );
    let triangles = [
        [a, c, b],
        [a, d, c],
        [b, c, d],
        [a, m, d],
        [m, b, d],
        [a, b, m],
    ];
    let mut bytes = vec![0u8; 80];
    bytes.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
    for corners in triangles {
        // the normal, which the reader recomputes
        bytes.extend_from_slice(&[0u8; 12]);
        for corner in corners {
            for value in corner {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        // the attribute byte count
        bytes.extend_from_slice(&[0u8; 2]);
    }
    bytes
}

fn ascii_stl(triangles: &[[&str; 3]]) -> String {
    let mut text = String::from("solid sliver\n");
    for corners in triangles {
        text.push_str("  facet normal 0 0 0\n    outer loop\n");
        for corner in corners {
            text.push_str(&format!("      vertex {corner}\n"));
        }
        text.push_str("    endloop\n  endfacet\n");
    }
    text.push_str("endsolid sliver\n");
    text
}

fn read(text: &str) -> solidmesh_mesh::Mesh {
    stl_processing::parse_file_contents(text.as_bytes(), &CancelToken::new(), None).unwrap()
}

#[test]
fn a_closed_stl_with_a_zero_area_sliver_reads_closed() {
    // M lies exactly on A-B, so the sliver has no area at all.
    let mesh = read(&tetrahedron_with_sliver("0.5 0 0"));
    assert_eq!(mesh.faces.len(), 6);
    assert_eq!(mesh.vertices.len(), 5);
    assert!(mesh.is_manifold());
    assert!(mesh.is_closed_consistently_wound());
    assert!((mesh.get_volume() - 1.0 / 6.0).abs() < 1e-7);
}

#[test]
fn a_closed_stl_with_a_near_zero_area_sliver_reads_closed() {
    // M sits a hair off A-B: the sliver's area is far under any tolerance, but it is a triangle.
    let mesh = read(&tetrahedron_with_sliver("0.5 0.00000001 0"));
    assert_eq!(mesh.faces.len(), 6);
    assert!(mesh.is_manifold());
    assert!(mesh.is_closed_consistently_wound());
    assert!((mesh.get_volume() - 1.0 / 6.0).abs() < 1e-7);
}

#[test]
fn a_triangle_with_a_repeated_corner_is_left_out_and_the_mesh_stays_closed() {
    // Two corners at one point make no triangle; leaving it out removes its edges in pairs.
    let (a, b, c, d) = ("0 0 0", "1 0 0", "0 1 0", "0 0 1");
    let text = ascii_stl(&[[a, c, b], [a, b, d], [a, d, c], [b, c, d], [a, a, b]]);
    let mesh = read(&text);
    assert_eq!(mesh.faces.len(), 4);
    assert!(mesh.is_manifold());
    assert!(mesh.is_closed_consistently_wound());
}

#[test]
fn a_left_out_triangle_adds_no_vertex() {
    // E is a point no kept triangle uses: the left-out triangle must not leave it behind as a
    // vertex of no face.
    let (a, b, c, d, e) = ("0 0 0", "1 0 0", "0 1 0", "0 0 1", "5 5 5");
    let text = ascii_stl(&[[a, c, b], [a, b, d], [a, d, c], [b, c, d], [e, e, b]]);
    let mesh = read(&text);
    assert_eq!(mesh.faces.len(), 4);
    assert_eq!(mesh.vertices.len(), 4);
    assert!(mesh.is_manifold());
    assert!(mesh.is_closed_consistently_wound());
}

#[test]
fn a_binary_closed_stl_with_a_zero_area_sliver_reads_closed() {
    let bytes = binary_tetrahedron_with_zero_area_sliver();
    let mesh = stl_processing::parse_file_contents(&bytes, &CancelToken::new(), None).unwrap();
    assert_eq!(mesh.faces.len(), 6);
    assert_eq!(mesh.vertices.len(), 5);
    assert!(mesh.is_manifold());
    assert!(mesh.is_closed_consistently_wound());
    assert!((mesh.get_volume() - 1.0 / 6.0).abs() < 1e-7);
}
