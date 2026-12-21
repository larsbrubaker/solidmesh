//! Direct edits must reject collapsed or ambiguous geometry and retain
//! cap holes in either sweep direction.
use solidmesh::direct_edit::{loft_sections, offset_face, sweep_face};
use solidmesh::math::{Vector2 as V, Vector3 as P};
use solidmesh::mesh::{
    processors::outline_to_mesh::extrude_contours, solids::platonic_solids::create_cube,
    CancelToken,
};

fn square(r: f64) -> Vec<V> {
    vec![V::new(-r, -r), V::new(r, -r), V::new(r, r), V::new(-r, r)]
}

#[test]
fn sweep_retains_a_hole_and_handles_negative_travel() {
    let mut inner = square(1.);
    inner.reverse();
    let mesh = extrude_contours(&[square(3.), inner], 2.).unwrap();
    let pick = P::new(2., 0., 2.);
    let cancel = CancelToken::new();
    for z in [-4., 4.] {
        let swept = sweep_face(&mesh, pick, P::new(1., 0., z), &cancel).unwrap();
        assert!(swept.is_2_manifold() && swept.is_closed_consistently_wound());
        assert!((swept.get_volume() - 128.).abs() < 1e-6);
    }
    assert!(sweep_face(&mesh, pick, P::UNIT_X, &cancel).is_none());
    cancel.cancel();
    assert!(sweep_face(&mesh, pick, P::UNIT_Z, &cancel).is_none());
}

#[test]
fn loft_requires_correspondence_and_consistent_winding() {
    let a = square(2.);
    let mut b = square(1.);
    let loft = loft_sections(&[(0., a.clone()), (3., b.clone())]).unwrap();
    assert!((loft.get_volume() - 28.).abs() < 1e-6);
    assert!(loft_sections(&[(0., a.clone()), (0., b.clone())]).is_none());
    b.reverse();
    assert!(loft_sections(&[(0., a.clone()), (3., b.clone())]).is_none());
    b.pop();
    assert!(loft_sections(&[(0., a), (3., b)]).is_none());
}

#[test]
fn an_offset_cannot_pass_the_opposite_wall() {
    let cube = create_cube(4., 6., 8.);
    let pick = P::new(2., 0., 0.);
    let cancel = CancelToken::new();
    let narrower = offset_face(&cube, pick, -1., &cancel).unwrap();
    assert!((narrower.get_volume() - 144.).abs() < 1e-6);
    assert!(offset_face(&cube, pick, -4., &cancel).is_none());
    assert!(offset_face(&cube, pick, -5., &cancel).is_none());
    assert!(offset_face(&cube, pick, f64::NAN, &cancel).is_none());
}
