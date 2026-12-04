//! Rounded edges read as cylinders even where flat faces run on tangent to them: a box with one
//! filleted edge, a slot's round end and the edges of a rounded box (whose corners are spheres)
//! each read their radius exactly, the flats left out; the rounded box's flat top is refused.

use solidmesh_math::Vector3;
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::support::{
    filleted_box, slot, stl_style, FILLET_BOX, FILLET_HEIGHT, FILLET_RADIUS, FILLET_SIDES,
    SLOT_LENGTH, SLOT_RADIUS, SLOT_SIDES,
};

const CLOSE: f64 = 1e-5;

/// The first face whose normal `wanted` accepts.
fn face_facing(
    features: &MeshFeatures,
    mesh: &Mesh,
    wanted: impl Fn(f64, f64, f64) -> bool,
) -> usize {
    (0..mesh.faces.len())
        .find(|&face| {
            let (a, b) = features.face_edge(face, 0).expect("a face");
            let (_, c) = features.face_edge(face, 1).expect("a face");
            let p = |v| features.position(v).expect("a vertex");
            let n = (p(b) - p(a)).cross(p(c) - p(a)).get_normal();
            wanted(n.x, n.y, n.z)
        })
        .expect("a face facing that way")
}

#[test]
fn a_filleted_edge_reads_its_radius() {
    for mesh in [filleted_box(), stl_style(&filleted_box())] {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let seed = face_facing(&features, &mesh, |x, y, z| {
            x > 0.3 && y > 0.3 && z.abs() < 1e-9
        });
        let cylinder = features
            .cylinder(seed, &CancelToken::new())
            .expect("the fillet is a cylinder");
        assert_eq!(cylinder.faces.len(), 2 * FILLET_SIDES);
        assert!(
            (cylinder.radius - FILLET_RADIUS).abs() < CLOSE,
            "{}",
            cylinder.radius
        );
        assert!(cylinder.deviation < CLOSE, "{}", cylinder.deviation);
        assert!((cylinder.axis.z - 1.0).abs() < CLOSE);
        assert!((cylinder.centre.x - (FILLET_BOX.0 - FILLET_RADIUS)).abs() < CLOSE);
        assert!((cylinder.centre.y - (FILLET_BOX.1 - FILLET_RADIUS)).abs() < CLOSE);
        assert!((cylinder.length - FILLET_HEIGHT).abs() < CLOSE);
    }
}

#[test]
fn a_slots_round_end_reads_its_radius() {
    for mesh in [slot(), stl_style(&slot())] {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let seed = face_facing(&features, &mesh, |x, y, z| {
            x > 0.5 && y > 0.1 && z.abs() < 1e-9
        });
        let cylinder = features
            .cylinder(seed, &CancelToken::new())
            .expect("the round end is a cylinder");
        assert_eq!(cylinder.faces.len(), 2 * SLOT_SIDES);
        assert!(
            (cylinder.radius - SLOT_RADIUS).abs() < CLOSE,
            "{}",
            cylinder.radius
        );
        assert!(cylinder.deviation < CLOSE);
        assert!((cylinder.centre.x - SLOT_LENGTH / 2.0).abs() < CLOSE);
        assert!(cylinder.centre.y.abs() < CLOSE);
    }
}

#[test]
fn a_rounded_box_edge_reads_its_radius() {
    for (segments, size, radius) in [
        (8, (20.0, 20.0, 60.0), 5.0),
        (32, (100.0, 100.0, 100.0), 10.0),
    ] {
        let solid =
            RoundedCornerBox::create(segments, Vector3::new(size.0, size.1, size.2), radius);
        for mesh in [stl_style(&solid), solid] {
            let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
            let seed = face_facing(&features, &mesh, |x, y, z| {
                x > 0.3 && y > 0.3 && z.abs() < 1e-6
            });
            let cylinder = features
                .cylinder(seed, &CancelToken::new())
                .unwrap_or_else(|error| panic!("{segments} segments: {error}"));
            assert!(
                (cylinder.radius - radius).abs() < 1e-4,
                "{}",
                cylinder.radius
            );
            assert!(cylinder.deviation < 1e-4, "{}", cylinder.deviation);
            assert!((cylinder.axis.z - 1.0).abs() < 1e-6, "{:?}", cylinder.axis);
            assert!((cylinder.centre.x - (size.0 / 2.0 - radius)).abs() < 1e-4);
            assert!((cylinder.centre.y - (size.1 / 2.0 - radius)).abs() < 1e-4);
        }
    }
}

#[test]
fn a_rounded_boxs_flat_top_is_not_a_cylinder() {
    // The app asks `flat_face` first for a flat face; the cylinder only has to refuse it.
    let mesh = RoundedCornerBox::create(8, Vector3::new(20.0, 20.0, 60.0), 5.0);
    let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
    let seed = face_facing(&features, &mesh, |_, _, z| z > 0.99999);
    let refused = features.cylinder(seed, &CancelToken::new());
    assert!(refused.is_err(), "{refused:?}");
}

/// A rounded edge beside flats narrower than three of its facets is refused for that reason,
/// which the app shows as why nothing was measured, not as some other axis's failure.
#[test]
fn an_edge_beside_flats_too_narrow_to_prove_tangent_says_so() {
    for segments in [3, 4] {
        let solid = RoundedCornerBox::create(segments, Vector3::new(10.0, 10.0, 8.0), 3.0);
        for mesh in [stl_style(&solid), solid] {
            let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
            let seed = face_facing(&features, &mesh, |x, y, z| {
                x.abs() < 1e-6 && y > 0.3 && z > 0.3
            });
            assert_eq!(
                features.cylinder(seed, &CancelToken::new()).err(),
                Some(FeatureError::EndNotTangent),
                "{segments} segments"
            );
        }
    }
}
