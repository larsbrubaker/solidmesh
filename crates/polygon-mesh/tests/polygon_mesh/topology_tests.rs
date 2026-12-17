//! The strict vertex-link classifier alongside the older edge-count and
//! winding checks. Only index topology matters, so every position can coincide.
use solidmesh_math::Vector3Float;
use solidmesh_mesh::{Mesh, MeshEdgeGraphSteps};
use std::collections::BTreeMap;

fn mesh(n: usize, faces: &[[i32; 3]]) -> Mesh {
    let mut m = Mesh::new();
    m.vertices.resize(n, Vector3Float::ZERO);
    for &[a, b, c] in faces {
        m.faces.add_with_normal(a, b, c, Vector3Float::ZERO);
    }
    m
}

fn shell(o: i32, a: i32, b: i32, c: i32) -> [[i32; 3]; 4] {
    [[o, a, b], [o, c, a], [o, b, c], [a, c, b]]
}

#[test]
fn a_shared_vertex_is_not_a_shared_edge() {
    let first = shell(0, 1, 2, 3);
    let mut faces = first.to_vec();
    faces.extend(shell(0, 4, 5, 6));
    let pinched = mesh(8, &faces);
    assert!(pinched.is_manifold());
    assert!(pinched.is_closed_consistently_wound());
    assert!(!pinched.is_2_manifold());

    let mut apart = first.to_vec();
    apart.extend(shell(7, 4, 5, 6));
    apart.reverse();
    assert!(mesh(9, &apart).is_2_manifold());
}

#[test]
fn winding_open_edges_repeated_corners_and_out_of_range_indices() {
    assert!(Mesh::new().is_2_manifold());
    let mut faces = shell(0, 1, 2, 3);
    assert!(mesh(4, &faces).is_2_manifold());
    assert!(!mesh(4, &faces[..3]).is_2_manifold());
    faces[0].swap(0, 1);
    let flipped = mesh(4, &faces);
    assert!(flipped.is_manifold());
    assert!(!flipped.is_closed_consistently_wound());
    assert!(!flipped.is_2_manifold());

    for bad in [0, 1, 4, -1, i32::MIN, i32::MAX] {
        assert!(
            !mesh(4, &shell(0, 1, 2, bad)).is_2_manifold(),
            "index {bad}"
        );
    }
}

#[test]
fn four_triangles_on_four_vertices_exhaustive() {
    // A valid set needs all twelve directed edges exactly once. The only
    // solutions are the two orientations of a tetrahedron in all 4! orders.
    let choices = shell(0, 1, 2, 3);
    let mut accepted = 0;
    for code in 0usize..4096 {
        let mut faces = [[0; 3]; 4];
        let mut used = 0;
        let mut same = true;
        for (i, f) in faces.iter_mut().enumerate() {
            let choice = (code >> (3 * i)) & 7;
            used |= 1 << (choice & 3);
            same &= choice & 4 == code & 4;
            *f = choices[choice & 3];
            if choice & 4 != 0 {
                f.swap(0, 1);
            }
        }
        let ok = mesh(4, &faces).is_2_manifold();
        assert_eq!(ok, used == 15 && same, "input {code:o}");
        accepted += usize::from(ok);
    }
    assert_eq!(accepted, 48);
}

#[test]
fn high_valence_cycle_must_visit_every_neighbor() {
    let n = 1021;
    let mut faces = Vec::new();
    for i in 0..n {
        let a = 2 + (i * 37) % n;
        let b = 2 + ((i + 1) * 37) % n;
        faces.extend([[0, a, b], [1, b, a]]);
    }
    let m = mesh((n + 2) as usize, &faces);
    assert!(m.is_2_manifold());
    faces.push(faces[0]);
    assert!(!mesh((n + 2) as usize, &faces).is_2_manifold());
}

#[test]
fn both_builders_preserve_signed_endpoints_and_face_multiplicity() {
    let faces = [
        [i32::MIN, -1, i32::MAX],
        [3, 3, 3],
        [3, -1, 3],
        [i32::MAX, -1, 3],
    ];
    let mut expected = BTreeMap::<_, Vec<i32>>::new();
    for (i, &[a, b, c]) in faces.iter().enumerate() {
        for (x, y) in [(a, b), (b, c), (c, a)] {
            expected
                .entry((x.min(y), x.max(y)))
                .or_default()
                .push(i as i32);
        }
    }
    let m = mesh(0, &faces);
    let graph = m.get_mesh_edge_graph();
    assert_eq!(graph.edge_count() as usize, expected.len());
    for e in 0..graph.edge_count() {
        let pair = (graph.get_vertex0(e), graph.get_vertex1(e));
        assert_eq!(graph.get_faces(e), expected.remove(&pair).unwrap());
    }
    assert!(expected.is_empty());
    let mut steps = MeshEdgeGraphSteps::new(&m);
    let stepped = (0..40).find_map(|_| steps.step(1)).unwrap();
    assert_eq!(stepped, graph);
}

#[test]
fn compaction_and_reversal_preserve_vertex_fans_even_at_coincident_positions() {
    for apex in [1, 11] {
        let mut f = shell(1, 3, 5, 7).to_vec();
        f.extend(shell(apex, 9, 13, 15));
        let mut m = mesh(18, &f);
        let closed = apex != 1;
        assert_eq!(m.is_2_manifold(), closed);
        m.remove_unused_vertices();
        assert_eq!(m.vertices.len(), if closed { 8 } else { 7 });
        assert_eq!(m.is_2_manifold(), closed);
        let original = m.faces.clone();
        let graph = m.get_mesh_edge_graph();
        m.reverse_faces();
        assert_eq!(m.get_mesh_edge_graph(), graph);
        assert_eq!(m.is_2_manifold(), closed);
        m.reverse_faces();
        assert_eq!(m.faces, original);
        m.remove_unused_vertices();
        assert_eq!(m.faces, original);
    }
}

#[test]
fn every_subset_keeps_winding_source_order_and_positions() {
    let corners = shell(7, 1, 5, 3);
    for mask in 0..16 {
        let mut input = corners;
        let mut expected = Vec::new();
        for (i, triangle) in input.iter_mut().enumerate() {
            if mask & (1 << i) == 0 {
                triangle[1] = triangle[0];
            } else {
                expected.push(*triangle);
            }
        }
        let mut m = mesh(9, &input);
        for (i, v) in m.vertices.iter_mut().enumerate() {
            *v = Vector3Float::new(i as f64, 0.0, 0.0);
        }
        m.remove_degenerate_faces(0.0);
        assert_eq!(m.faces.to_int_array(), expected.as_flattened());
        m.remove_unused_vertices();
        assert_eq!(m.is_2_manifold(), mask == 0 || mask == 15);
        let positions: Vec<_> = m
            .faces
            .to_int_array()
            .into_iter()
            .map(|i| m.vertices[i as usize].x as i32)
            .collect();
        assert_eq!(positions, expected.as_flattened());
        assert!(m.vertices.windows(2).all(|pair| pair[0].x < pair[1].x));
    }
}

#[test]
fn winding_checks_direction_and_multiplicity_independently_of_bounds() {
    let faces = shell(i32::MIN, -1, 0, i32::MAX);
    let mut m = mesh(0, &faces);
    assert!(m.is_closed_consistently_wound());
    assert!(!m.is_2_manifold());
    m.reverse_faces();
    assert!(m.is_closed_consistently_wound());
    m.flip_face(1);
    assert!(!m.is_closed_consistently_wound());
    m.flip_face(1);
    m.faces.extend_from_within(..);
    assert!(!m.is_closed_consistently_wound());
    assert!(!Mesh::new().is_closed_consistently_wound());
    assert!(!mesh(1, &[[0, 0, 0]]).is_closed_consistently_wound());
}

#[test]
fn winding_agrees_with_counted_walks_after_edits() {
    let mut choices = shell(0, 2, 4, 6).to_vec();
    choices.extend(shell(0, 1, 3, 5));
    for mask in 0..256 {
        let mut walks = BTreeMap::new();
        let mut faces = Vec::new();
        for (i, &[a, b, c]) in choices.iter().enumerate() {
            if mask & (1 << i) != 0 {
                faces.push([a, b, c]);
                for edge in [(a, b), (b, c), (c, a)] {
                    *walks.entry(edge).or_insert(0) += 1;
                }
            }
        }
        let expected = mask != 0
            && walks
                .iter()
                .all(|(&(a, b), &n)| n == 1 && walks.get(&(b, a)) == Some(&1));
        let mut m = mesh(9, &faces);
        assert_eq!(m.is_closed_consistently_wound(), expected);
        m.remove_unused_vertices();
        assert_eq!(m.is_closed_consistently_wound(), expected);
        m.reverse_faces();
        assert_eq!(m.is_closed_consistently_wound(), expected);
    }
}

#[test]
fn welding_preserves_first_occurrences_and_the_surviving_colors() {
    use solidmesh_math::Color;
    let mut m = mesh(9, &[[0, 1, 2], [2, 3, 4], [5, 6, 7], [4, 1, 8]]);
    let p = |x: f32| Vector3Float::new_f32(x, 0.0, 0.0);
    m.vertices = vec![
        p(-0.0),
        p(0.0),
        p(1.0),
        p(f32::from_bits(0x7fc0_0001)),
        p(f32::INFINITY),
        p(f32::from_bits(0xffc0_0003)),
        p(f32::NAN),
        p(f32::NEG_INFINITY),
        p(f32::from_bits(1)),
    ];
    let red = Color::rgba(255, 0, 0, 255);
    let blue = Color::rgba(0, 0, 255, 255);
    m.face_colors = Some(vec![blue, red, red, blue]);
    m.clean_and_merge();
    let bits: Vec<_> = m.vertices.iter().map(|v| v.x.to_bits()).collect();
    assert_eq!(
        bits,
        [
            0x8000_0000,
            1.0f32.to_bits(),
            0x7fc0_0001,
            f32::INFINITY.to_bits(),
            f32::NEG_INFINITY.to_bits(),
            1
        ]
    );
    assert_eq!(m.faces.to_int_array(), [1, 2, 3, 3, 0, 5]);
    assert_eq!(m.face_colors, Some(vec![red, blue]));
}

#[test]
fn missing_source_colors_stay_uncolored_after_removal() {
    let mut m = mesh(4, &[[0, 0, 1], [0, 1, 2], [2, 3, 1]]);
    let color = solidmesh_math::Color::rgba(10, 12, 14, 255);
    m.face_colors = Some(vec![color, color]);
    m.remove_degenerate_faces(0.0);
    assert_eq!(m.face_colors, Some(vec![color, Mesh::UNCOLORED_FACE]));
}

#[test]
fn vertex_groups_match_component_relabeling_after_every_join() {
    use solidmesh_mesh::UnionFind;
    for n in 1..=32 {
        let mut groups = UnionFind::new(n);
        let mut expected: Vec<_> = (0..n).collect();
        let mut state = n as u32;
        for _ in 0..4 * n {
            let mut pick = || {
                state = state.wrapping_mul(1664525).wrapping_add(1013904223);
                (state >> 8) as usize % n
            };
            let (a, b) = (pick(), pick());
            let (x, y) = (expected[a], expected[b]);
            let size = |r| expected.iter().filter(|&&id| id == r).count();
            let winner = if size(x) < size(y) { y } else { x };
            groups.union(a, b);
            for (i, label) in expected.iter_mut().enumerate() {
                if *label == x || *label == y {
                    *label = winner;
                }
                assert_eq!(groups.find(i), *label);
            }
        }
    }
}

#[test]
fn balanced_vertex_groups_compress_deep_chains_without_changing_roots() {
    use solidmesh_mesh::UnionFind;
    let mut groups = UnionFind::new(4096);
    for power in 0..12 {
        let stride = 1 << power;
        for i in (0..4096).step_by(2 * stride) {
            groups.union(i + stride, i);
        }
    }
    for _ in 0..2 {
        for i in 0..4096 {
            assert_eq!(groups.find(i), 4095);
        }
    }
}

#[test]
fn distinct_polygon_corners_follow_first_occurrence_for_every_short_input() {
    for n in 0..=6 {
        for mut code in 0..4usize.pow(n) {
            let mut corners = Vec::new();
            let mut first = Vec::new();
            let mut seen = [false; 4];
            for _ in 0..n {
                let i = code % 4;
                code /= 4;
                corners.push(i as i32);
                if !seen[i] {
                    first.push(i as i32);
                }
                seen[i] = true;
            }
            let mut m = mesh(4, &[[0, 1, 2]]);
            m.add_polygon(&corners);
            let mut expected = vec![0, 1, 2];
            for w in first.windows(2).skip(1) {
                expected.extend([first[0], w[0], w[1]]);
            }
            assert_eq!(m.faces.to_int_array(), expected);
        }
    }
}

#[test]
fn new_fans_append_after_existing_vertices_and_flat_faces_ignore_partial_triples() {
    let mut m = mesh(2, &[]);
    let p = |x, y| Vector3Float::new(x, y, 0.0);
    m.create_face_f32(&[p(0., 0.), p(1., 0.), p(1., 1.), p(0., 0.), p(0., 1.)]);
    assert_eq!(m.faces.to_int_array(), [2, 3, 4, 2, 4, 5]);
    let original = m.faces.clone();
    for tail in [vec![], vec![-1], vec![-1, i32::MAX]] {
        let mut indices = original.to_int_array();
        indices.extend(tail);
        m.faces.add_from_int_array(&indices, &m.vertices);
        assert_eq!(m.faces, original);
    }
    m.faces.add_from_int_array(&[1, 2], &m.vertices);
    assert!(m.faces.is_empty());
}
