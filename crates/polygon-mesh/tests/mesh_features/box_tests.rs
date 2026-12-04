//! A 40 x 30 x 25 box measured as a person picks it: the top face's area and rectangle, a
//! vertical edge's length, and a top rim edge that stops at the box's corners.

use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, FeatureError, MeshFeatures};

use super::support::stl_style;

const CLOSE: f64 = 1e-9;

fn box_features(stl: bool) -> MeshFeatures {
    let solid = create_cube(40.0, 30.0, 25.0);
    let mesh = if stl { stl_style(&solid) } else { solid };
    MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled")
}

/// The vertex of the box at a corner, by the signs of its coordinates, in any copy.
fn corner(features: &MeshFeatures, signs: (f64, f64, f64)) -> usize {
    (0..)
        .map_while(|v| features.position(v).map(|p| (v, p)))
        .find(|(_, p)| p.x * signs.0 > 0.0 && p.y * signs.1 > 0.0 && p.z * signs.2 > 0.0)
        .map(|(v, _)| v)
        .expect("the box has every corner")
}

fn top_face(features: &MeshFeatures) -> usize {
    (0..12)
        .find(|&face| {
            let (a, b) = features.face_edge(face, 0).expect("a face");
            let (_, c) = features.face_edge(face, 1).expect("a face");
            [a, b, c]
                .iter()
                .all(|&v| features.position(v).is_some_and(|p| p.z > 0.0))
        })
        .expect("the box has a top")
}

#[test]
fn top_face_reads_as_a_40_by_30_rectangle() {
    for stl in [false, true] {
        let features = box_features(stl);
        let flat = features
            .flat_face(top_face(&features), &CancelToken::new())
            .expect("the top is flat");
        assert_eq!(flat.faces.len(), 2, "stl {stl}");
        assert!((flat.area - 1200.0).abs() < CLOSE, "area {}", flat.area);
        assert_eq!(flat.rectangle, Some([40.0, 30.0]), "stl {stl}");
        assert!((flat.normal.z - 1.0).abs() < CLOSE);
        assert!((flat.offset - 12.5).abs() < CLOSE);
        assert_eq!(flat.outer.vertices.len(), 4);
        assert!((flat.outer.length - 140.0).abs() < CLOSE);
        assert!(flat.holes.is_empty());
    }
}

#[test]
fn a_box_has_twelve_sharp_edges_and_eight_corners() {
    for stl in [false, true] {
        let features = box_features(stl);
        assert_eq!(features.sharp_edges().len(), 12, "stl {stl}");
        assert_eq!(features.corners().len(), 8, "stl {stl}");
    }
}

#[test]
fn a_vertical_edge_reads_25_long_and_open() {
    for stl in [false, true] {
        let features = box_features(stl);
        let top = corner(&features, (-1.0, -1.0, 1.0));
        let bottom = corner(&features, (-1.0, -1.0, -1.0));
        let chain = features
            .edge_chain(top, bottom, &CancelToken::new())
            .expect("a sharp edge");
        assert!(!chain.closed);
        assert!(
            (chain.length - 25.0).abs() < CLOSE,
            "length {}",
            chain.length
        );
        assert_eq!(chain.points.len(), 2);
        assert_eq!(chain.vertices[0], features.weld(top).expect("a vertex"));
    }
}

#[test]
fn a_top_rim_edge_stops_at_the_corners() {
    for stl in [false, true] {
        let features = box_features(stl);
        let along_x = features
            .edge_chain(
                corner(&features, (-1.0, -1.0, 1.0)),
                corner(&features, (1.0, -1.0, 1.0)),
                &CancelToken::new(),
            )
            .expect("a sharp edge");
        assert!(!along_x.closed);
        assert!((along_x.length - 40.0).abs() < CLOSE);
        let along_y = features
            .edge_chain(
                corner(&features, (1.0, 1.0, 1.0)),
                corner(&features, (1.0, -1.0, 1.0)),
                &CancelToken::new(),
            )
            .expect("a sharp edge");
        assert!((along_y.length - 30.0).abs() < CLOSE);
    }
}

#[test]
fn a_face_diagonal_is_not_a_chain() {
    let features = box_features(false);
    let (a, c) = (
        corner(&features, (-1.0, -1.0, 1.0)),
        corner(&features, (1.0, 1.0, 1.0)),
    );
    assert!(!features.is_sharp(a, c));
    assert!(matches!(
        features.edge_chain(a, c, &CancelToken::new()),
        Err(FeatureError::NotSharp(..))
    ));
}

#[test]
fn a_cancelled_token_stops_the_search() {
    let cancel = CancelToken::new();
    cancel.cancel();
    assert!(MeshFeatures::new(&create_cube(1.0, 1.0, 1.0), &cancel).is_err());
    let features = box_features(false);
    assert_eq!(features.flat_face(0, &cancel), Err(FeatureError::Cancelled));
}
