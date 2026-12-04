//! Flat faces' outlines where they are easy to get wrong: holes ordered largest first, a
//! rectangle far from the origin at an odd angle (where `f32` rounding moves its corners), and a
//! flat face on an open mesh; and the sharp-edge rules at a crease's end and for too few points.

use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::csg_operations::subtract;
use solidmesh_mesh::mesh_features::fit_circle;
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::support::{creased_sheet, CREASE_RISE};

/// The first face of `mesh` facing up at height `z`.
fn top_face(features: &MeshFeatures, mesh: &Mesh, z: f64) -> usize {
    (0..mesh.faces.len())
        .find(|&face| {
            let (a, b) = features.face_edge(face, 0).expect("a face");
            let (_, c) = features.face_edge(face, 1).expect("a face");
            let p = |v| features.position(v).expect("a vertex");
            let n = (p(b) - p(a)).cross(p(c) - p(a)).get_normal();
            n.z > 0.999 && [a, b, c].iter().all(|&v| (p(v).z - z).abs() < 1e-6)
        })
        .expect("a face on the top")
}

#[test]
fn holes_come_largest_first() {
    let cancel = CancelToken::new();
    let mut small = create_cube(4.0, 4.0, 20.0);
    small.translate_xyz(-30.0, 0.0, 0.0);
    let mut large = create_cube(20.0, 20.0, 20.0);
    large.translate_xyz(20.0, 0.0, 0.0);
    let plate = subtract(&create_cube(100.0, 50.0, 10.0), &small, &cancel).expect("a cut");
    let plate = subtract(&plate, &large, &cancel).expect("a cut");
    let features = MeshFeatures::new(&plate, &cancel).expect("not cancelled");
    let flat = features
        .flat_face(top_face(&features, &plate, 5.0), &cancel)
        .expect("the top is flat");
    let lengths: Vec<f64> = flat.holes.iter().map(|hole| hole.length).collect();
    assert_eq!(lengths.len(), 2);
    assert!((lengths[0] - 80.0).abs() < 1e-9, "{lengths:?}");
    assert!((lengths[1] - 16.0).abs() < 1e-9, "{lengths:?}");
    assert_eq!(flat.rectangle, Some([100.0, 50.0]));
    assert!((flat.area - (5000.0 - 400.0 - 16.0)).abs() < 1e-6);
}

#[test]
fn a_turned_box_far_from_the_origin_keeps_its_rectangle() {
    let cancel = CancelToken::new();
    for step in 0..90 {
        let degrees = step as f64 + 0.37;
        let mut part = create_cube(4.0, 3.0, 25.0);
        part.transform(
            Matrix4X4::create_rotation_z(degrees.to_radians())
                * Matrix4X4::create_translation(400.123456, 300.654321, 0.0),
        );
        let features = MeshFeatures::new(&part, &cancel).expect("not cancelled");
        let flat = features
            .flat_face(top_face(&features, &part, 12.5), &cancel)
            .expect("the top is flat");
        let [long, short] = flat
            .rectangle
            .unwrap_or_else(|| panic!("no rectangle at {degrees} degrees"));
        assert!((long - 4.0).abs() < 1e-4, "{long} at {degrees} degrees");
        assert!((short - 3.0).abs() < 1e-4, "{short} at {degrees} degrees");
    }
}

#[test]
fn a_flat_face_on_an_open_sheet() {
    let corners =
        [(0.0, 0.0), (6.0, 0.0), (6.0, 2.0), (0.0, 2.0)].map(|(x, y)| Vector3::new(x, y, 1.0));
    let sheet = Mesh::from_vector3_list_and_indices(&corners, &[0, 1, 2, 0, 2, 3]);
    let features = MeshFeatures::new(&sheet, &CancelToken::new()).expect("not cancelled");
    let flat = features
        .flat_face(1, &CancelToken::new())
        .expect("the sheet is flat");
    assert_eq!(flat.faces, vec![0, 1]);
    assert!((flat.area - 12.0).abs() < 1e-9);
    assert_eq!(flat.rectangle, Some([6.0, 2.0]));
    assert_eq!(flat.outer.vertices, vec![0, 1, 2, 3]);
    assert!(flat.holes.is_empty());
}

#[test]
fn a_crease_ending_in_a_smooth_surface_is_not_a_corner() {
    let (sheet, centre, raised) = creased_sheet();
    let features = MeshFeatures::new(&sheet, &CancelToken::new()).expect("not cancelled");
    assert!(features.is_sharp(centre, raised));
    assert_eq!(features.sharp_edges_at(centre).len(), 1);
    assert!(features.corners().binary_search(&centre).is_err());
    let chain = features
        .edge_chain(centre, raised, &CancelToken::new())
        .expect("the crease is sharp");
    assert!(!chain.closed);
    assert_eq!(chain.vertices, vec![centre, raised]);
    let expected = (1.0 + CREASE_RISE * CREASE_RISE).sqrt();
    assert!((chain.length - expected).abs() < 1e-6);
}

#[test]
fn a_circle_needs_three_points_off_one_line() {
    let two = [Vector3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)];
    assert_eq!(fit_circle(&two), Err(FeatureError::TooFewPoints));
    let in_line = [
        Vector3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 1.0, 1.0),
        Vector3::new(2.0, 2.0, 2.0),
    ];
    assert_eq!(fit_circle(&in_line), Err(FeatureError::TooFewPoints));
}

#[test]
fn a_thin_parallelogram_is_not_a_rectangle() {
    // A 10 long, 0.001 tall sliver leaning about 0.3 degrees: its short sides are so short that
    // the f32 rounding allowance alone would let the lean pass as square.
    let lean = 0.001 * 0.3f64.to_radians().tan();
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0 + lean, 0.001), (lean, 0.001)]
        .map(|(x, y)| Vector3::new(x, y, 0.0));
    let sheet = Mesh::from_vector3_list_and_indices(&corners, &[0, 1, 2, 0, 2, 3]);
    let features = MeshFeatures::new(&sheet, &CancelToken::new()).expect("not cancelled");
    let flat = features
        .flat_face(0, &CancelToken::new())
        .expect("the sheet is flat");
    assert_eq!(flat.faces.len(), 2);
    assert_eq!(flat.rectangle, None);
}
