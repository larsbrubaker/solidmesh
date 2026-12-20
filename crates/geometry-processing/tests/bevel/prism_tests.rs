//! Closed-form regression checks for SolidCraft #3655 and #199.
use crate::mesh_measurements::signed_volume;
use solidmesh::{
    bevel_part, bevel_part_with_tangent_limit, pick, BevelPartRequest, BevelSelectionKind,
    FaceGroup, FeatureEdgeSet,
};
use solidmesh_mesh::{solids::platonic_solids::create_cube, CancelToken, Mesh};
use std::sync::Arc;

fn build(size: [f64; 3], r: f64, round: bool, reversed: bool) -> Mesh {
    let m = Arc::new(create_cube(size[0], size[1], size[2]));
    let features = FeatureEdgeSet::create_with_angle(&m, 20.);
    let mut groups: Vec<_> = features
        .edges()
        .iter()
        .enumerate()
        .filter(|(_, e)| !round || e.start.z != e.end.z)
        .map(|(i, _)| {
            pick::group_from_edge(
                &features,
                i as i32,
                BevelSelectionKind::TangentChain,
                FaceGroup::DEFAULT_CURVE_TOLERANCE_DEGREES,
            )
            .unwrap()
        })
        .collect();
    if reversed {
        groups.reverse();
    }
    let request = BevelPartRequest::new(Some(m), groups, r, 32, round, 20.);
    let out = bevel_part(request, &CancelToken::new(), None).unwrap();
    assert!(out
        .group_results
        .iter()
        .flatten()
        .all(|row| row.failure.is_none() && !row.partly_refused()));
    let mesh = out.mesh.unwrap();
    assert!(mesh.is_2_manifold());
    mesh
}

#[test]
fn all_chamfers_meet_in_one_corner_independent_of_pick_order() {
    for (s, r) in [([40., 30., 12.5], 2.5), ([7., 10., 15.], 1.)] {
        let want = s[0] * s[1] * s[2] - 2. * r * r * (s[0] + s[1] + s[2]) + 6. * r * r * r;
        for reverse in [false, true] {
            let m = build(s, r, false, reverse);
            let actual = signed_volume(&m);
            assert!((actual - want).abs() < 1e-6, "{actual} vs {want}");
        }
    }
}

#[test]
fn full_rounds_share_tangent_vertices_and_keep_the_requested_radius() {
    for width in [14., 6.] {
        for reverse in [false, true] {
            let m = build([width, 6., 10.], 3., true, reverse);
            let expected =
                10. * ((width - 6.) * 6. + 64. * 9. * libm::sin(std::f64::consts::PI / 64.));
            assert!((signed_volume(&m) - expected).abs() < 0.0002);
        }
    }
}

#[test]
fn oversized_rib_cuts_offer_an_exact_buildable_fit_on_each_axis() {
    for axis in 0..3 {
        let u = (axis + 1) % 3;
        let v = (axis + 2) % 3;
        let mut dims = [0.; 3];
        dims[axis] = 40.;
        dims[u] = 4.;
        dims[v] = 20.;
        let m = Arc::new(create_cube(dims[0], dims[1], dims[2]));
        let features = FeatureEdgeSet::create_with_angle(&m, 20.);
        let groups: Vec<_> = features
            .edges()
            .iter()
            .enumerate()
            .filter(|(_, e)| e.start[axis] != e.end[axis] && e.start[v] > 0.)
            .map(|(i, _)| {
                pick::group_from_edge(
                    &features,
                    i as i32,
                    BevelSelectionKind::Edge,
                    FaceGroup::DEFAULT_CURVE_TOLERANCE_DEGREES,
                )
                .unwrap()
            })
            .collect();
        assert_eq!(groups.len(), 2);
        for round in [false, true] {
            let mut request =
                BevelPartRequest::new(Some(m.clone()), groups.clone(), 3., 16, round, 20.);
            if round {
                let crest = bevel_part(request.clone(), &CancelToken::new(), None).unwrap();
                assert!(crest.mesh.unwrap().is_2_manifold());
            }
            let out =
                bevel_part_with_tangent_limit(request.clone(), &CancelToken::new(), None).unwrap();
            assert!(out.mesh.is_none());
            for row in out.group_results {
                let row = row.unwrap();
                assert!(row.failed());
                assert_eq!(row.largest_size_that_fits, Some(2.));
            }
            request.size = 2.;
            let out = bevel_part_with_tangent_limit(request, &CancelToken::new(), None).unwrap();
            let mesh = out.mesh.unwrap();
            assert!(mesh.is_2_manifold());
            let area = if round {
                72. + 64. * libm::sin(std::f64::consts::PI / 32.)
            } else {
                76.
            };
            assert!((signed_volume(&mesh) - 40. * area).abs() < 0.001);
        }
    }
}
