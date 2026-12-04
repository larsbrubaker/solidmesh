//! A plate with a 5 mm, 32-sided round through-hole, built so the hole's corners lie on the true
//! circle: its rim reads as a closed loop whose circle is exact, its wall as a cylinder on the
//! same axis, and its top as a flat face with the hole in it, the same on the STL-style copy.

use solidmesh_math::Vector3;
use solidmesh_mesh::{CancelToken, Mesh, MeshFeatures};

use super::support::{
    hole_point, hole_wall_face, plate_with_hole, stl_style, HOLE_CENTRE, HOLE_RADIUS, HOLE_SIDES,
    PLATE_HALF, PLATE_THICKNESS,
};

/// Far below a facet's size and far above `f32` rounding of the vertices.
const CLOSE: f64 = 1e-5;

fn both_plates() -> Vec<(&'static str, Mesh)> {
    let (plate, _) = plate_with_hole();
    let stl = stl_style(&plate);
    vec![("indexed", plate), ("stl", stl)]
}

/// The vertex at `p`, in any copy.
fn vertex_at(features: &MeshFeatures, p: Vector3) -> usize {
    (0..)
        .map_while(|v| features.position(v).map(|q| (v, q)))
        .find(|(_, q)| (*q - p).length() < CLOSE)
        .map(|(v, _)| v)
        .expect("a vertex there")
}

#[test]
fn the_rim_is_a_closed_loop_on_the_holes_circle() {
    for (name, mesh) in both_plates() {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let a = vertex_at(&features, hole_point(5, PLATE_THICKNESS));
        let b = vertex_at(&features, hole_point(6, PLATE_THICKNESS));
        let chain = features
            .edge_chain(a, b, &CancelToken::new())
            .expect("the rim is sharp");
        assert!(chain.closed, "{name}");
        assert_eq!(chain.points.len(), HOLE_SIDES, "{name}");
        let side = 2.0 * HOLE_RADIUS * (std::f64::consts::PI / HOLE_SIDES as f64).sin();
        assert!(
            (chain.length - side * HOLE_SIDES as f64).abs() < CLOSE,
            "{name}"
        );

        let circle = solidmesh_mesh::mesh_features::fit_circle(&chain.points).expect("a circle");
        assert!(
            (circle.radius - HOLE_RADIUS).abs() < CLOSE,
            "{name} {}",
            circle.radius
        );
        assert!((circle.centre.x - HOLE_CENTRE.0).abs() < CLOSE, "{name}");
        assert!((circle.centre.y - HOLE_CENTRE.1).abs() < CLOSE, "{name}");
        assert!((circle.centre.z - PLATE_THICKNESS).abs() < CLOSE, "{name}");
        assert!((circle.axis.z.abs() - 1.0).abs() < CLOSE, "{name}");
        assert!(
            circle.deviation < CLOSE,
            "{name} deviation {}",
            circle.deviation
        );
    }
}

#[test]
fn the_hole_wall_is_a_cylinder_on_the_same_axis() {
    for (name, mesh) in both_plates() {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let cylinder = features
            .cylinder(hole_wall_face(&mesh), &CancelToken::new())
            .expect("the wall is a cylinder");
        assert_eq!(cylinder.faces.len(), 2 * HOLE_SIDES, "{name}");
        assert!((cylinder.radius - HOLE_RADIUS).abs() < CLOSE, "{name}");
        assert!(
            (cylinder.axis.z - 1.0).abs() < CLOSE,
            "{name} axis {:?}",
            cylinder.axis
        );
        assert!((cylinder.centre.x - HOLE_CENTRE.0).abs() < CLOSE, "{name}");
        assert!((cylinder.centre.y - HOLE_CENTRE.1).abs() < CLOSE, "{name}");
        assert!(
            (cylinder.centre.z - PLATE_THICKNESS / 2.0).abs() < CLOSE,
            "{name}"
        );
        assert!((cylinder.length - PLATE_THICKNESS).abs() < CLOSE, "{name}");
        assert!(
            cylinder.deviation < CLOSE,
            "{name} deviation {}",
            cylinder.deviation
        );
    }
}

#[test]
fn the_top_is_a_square_with_a_hole() {
    for (name, mesh) in both_plates() {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        let flat = features
            .flat_face(0, &CancelToken::new())
            .expect("the top is flat");
        let side = 2.0 * PLATE_HALF;
        let polygon = HOLE_SIDES as f64
            * HOLE_RADIUS
            * HOLE_RADIUS
            * (std::f64::consts::TAU / HOLE_SIDES as f64).sin()
            / 2.0;
        assert!(
            (flat.area - (side * side - polygon)).abs() < 1e-4,
            "{name} {}",
            flat.area
        );
        assert_eq!(flat.rectangle, Some([side, side]), "{name}");
        assert_eq!(flat.holes.len(), 1, "{name}");
        assert_eq!(flat.holes[0].vertices.len(), HOLE_SIDES, "{name}");
        assert!((flat.normal.z - 1.0).abs() < CLOSE, "{name}");
        assert!((flat.offset - PLATE_THICKNESS).abs() < CLOSE, "{name}");
        let hole =
            solidmesh_mesh::mesh_features::fit_circle(&flat.holes[0].points).expect("a circle");
        assert!((hole.radius - HOLE_RADIUS).abs() < CLOSE, "{name}");
    }
}
