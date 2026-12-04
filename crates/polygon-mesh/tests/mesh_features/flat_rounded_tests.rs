//! A rounded box's flat faces read exactly their flat part: the nearly flat first facets of a
//! finely divided rounding never join them, at every segment count; and a circle read from a
//! chain either way round has one axis.

use solidmesh_math::Vector3;
use solidmesh_mesh::mesh_features::fit_circle;
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::{CancelToken, MeshFeatures};

#[test]
fn every_flat_face_of_a_rounded_box_is_80_square() {
    for segments in [1, 2, 3, 4, 8, 32, 64] {
        let mesh = RoundedCornerBox::create(segments, Vector3::new(100.0, 100.0, 100.0), 10.0);
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let mut seeds = 0;
        for face in 0..mesh.faces.len() {
            let (a, b) = features.face_edge(face, 0).expect("a face");
            let (_, c) = features.face_edge(face, 1).expect("a face");
            let p = |v| features.position(v).expect("a vertex");
            let normal = (p(b) - p(a)).cross(p(c) - p(a)).get_normal();
            let on_a_side = [0, 1, 2].iter().any(|&axis| {
                let pick = |q: Vector3| [q.x, q.y, q.z][axis];
                pick(normal).abs() > 1.0 - 1e-12
                    && [a, b, c].iter().all(|&v| pick(p(v)).abs() == 50.0)
            });
            if !on_a_side {
                continue;
            }
            seeds += 1;
            let flat = features
                .flat_face(face, &CancelToken::new())
                .expect("a side is flat");
            assert!(
                (flat.area - 6400.0).abs() < 1e-3,
                "{segments} segments, face {face}: area {}",
                flat.area
            );
            assert_eq!(flat.rectangle, Some([80.0, 80.0]), "{segments} segments");
            assert!((flat.offset.abs() - 50.0).abs() < 1e-9);
        }
        assert!(seeds >= 12, "{segments} segments: {seeds} seeds");
    }
}

#[test]
fn a_circle_read_either_way_has_one_axis() {
    let chain: Vec<Vector3> = (0..12)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / 12.0;
            Vector3::new(1.0 + 3.0 * angle.cos(), -2.0, 4.0 + 3.0 * angle.sin())
        })
        .collect();
    let forward = fit_circle(&chain).expect("a circle");
    let reversed: Vec<Vector3> = chain.iter().rev().copied().collect();
    let backward = fit_circle(&reversed).expect("a circle");
    assert_eq!(forward.axis, backward.axis);
    assert!((forward.axis.y - 1.0).abs() < 1e-12, "{:?}", forward.axis);
    assert!((forward.radius - 3.0).abs() < 1e-9);
}
