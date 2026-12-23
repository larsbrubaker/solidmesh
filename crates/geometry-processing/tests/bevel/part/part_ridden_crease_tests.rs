//! A cove run into a cusp, on parts made for it (`hub_on_a_slab.rs`), each asked as MatterCAD asks it
//! and measured against the shape owed (`ridden_cove_shape.rs`): the sizes, places and shapes a hub
//! on a slab comes in. Where the round cannot be right the answer owed is the refusal a pick had
//! before, never a part that is wrong.

use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

use solidmesh::bevel::level_line::band_gap_entry_points::BandGapBuildOptions;
use solidmesh::bevel::level_line::{level_line_routing as routing, ridden_edge_fill, BandProfile};
use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartOutcome,
    BevelPartRequest,
};
use solidmesh::bevel::BevelAdvisoryCode;
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

use super::ridden_cove_shape::RiddenCove;
use crate::hub_on_a_slab::{BuiltHub, HubOnASlab};

/// The sides of every hub here.
const SIDES: usize = 128;

fn round_it(mesh: Mesh, picks: Vec<BevelEdgeGroup>, size: f64) -> BevelPartOutcome {
    let mut request = BevelPartRequest::new(Some(Arc::new(mesh)), picks, size, 8, true, 20.0);
    // The search for a size that fits runs to its end, however slow the machine.
    request.size_search_budget_ms = 600_000;
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    bevel_part_with_options(request, options, &CancelToken::new(), None)
        .unwrap_or_else(|error| panic!("the build ran: {error}"))
}

fn as_it_stands(p: Vector3) -> Vector3 {
    p
}

/// The whole root rounded at `size` where the part stands.
fn whole_root(part: &HubOnASlab, size: f64) -> BevelPartOutcome {
    let built = part.build();
    let pick = built.pick(
        built.root.len() / 2,
        BevelSelectionKind::TangentChain,
        as_it_stands,
    );
    round_it(built.mesh(as_it_stands, false), vec![pick], size)
}

/// The part of an answer refused nowhere: closed, and not crossing itself.
fn sound(outcome: BevelPartOutcome) -> Mesh {
    for row in outcome.group_results.iter().flatten() {
        assert!(
            row.failure.is_none() && row.loop_failures.is_none(),
            "refused: {:?} {:?}",
            row.failure,
            row.loop_failures
        );
    }
    let mesh = outcome.mesh.expect("an answer refused nowhere has a mesh");
    assert!(mesh.is_2_manifold() && mesh.is_closed_consistently_wound());
    assert_eq!(
        classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
        BooleanOperandVerdict::Clean
    );
    mesh
}

/// Refused, for one of the reasons the pick had before.
fn assert_refused(outcome: &BevelPartOutcome) {
    let row = outcome.group_results[0].as_ref().expect("a row");
    let code = row.failure.as_ref().map(|advisory| advisory.code());
    assert!(
        matches!(
            code,
            Some(
                BevelAdvisoryCode::SizeReachesPastCrease
                    | BevelAdvisoryCode::SurfaceStripRunsOffACurvedFace
            )
        ),
        "{row:?}"
    );
}

fn owed(part: &HubOnASlab, size: f64) -> RiddenCove {
    RiddenCove {
        hub: part.radius,
        nose: None,
        top: part.slab,
        lean: part.lean,
        radius: size,
        loose: 0.0,
    }
}

/// What the shape turns over the one segment of the round and the one side of the hub a facet spans.
fn spans(owed: &RiddenCove) -> f64 {
    (90.0 / 8.0) + owed.turn_a_side(SIDES)
}

/// The shape owed, within what the hub's sides and the round's segments leave of it. A corner is off
/// by less than a hundredth of the size and the hub's side it is on. A facet spans one segment of the
/// round and one side of the hub, so it faces off the shape by at most half of what the shape turns
/// over the two, and turns from its neighbour by at most the whole of it past the shape; the
/// closer bounds below are what sound rounds measure, so a fold is over them. Nothing is raised, and the edge is kept.
fn assert_shape(owed: &RiddenCove, mesh: &Mesh, built: &BuiltHub) {
    let measured = owed.measure(mesh, &built.edge_segments());
    let spans = spans(owed);
    println!("size {}, spans {spans}: {measured:?}", owed.radius);
    assert!(measured.corners > 300, "{measured:#?}");
    assert!(
        measured.off.0 < (owed.radius / 100.0) + 0.02,
        "{measured:#?}"
    );
    assert!(measured.faces_off.0 < spans / 2.0, "{measured:#?}");
    // How far the facets of a sound round face off it, turn from their neighbours past it, and turn
    // from them at all, by the most measured here: the hub's sides are the larger part of a facet of
    // a round under 1.
    let (off, fold, turn) = if owed.radius < 1.0 {
        (12.0, 23.0, 37.0)
    } else {
        (8.5, 15.5, 25.5)
    };
    assert!(measured.faces_off.0 < off, "{measured:#?}");
    assert!(measured.fold.0 < fold, "a fold: {measured:#?}");
    assert!(measured.turn.0 < turn, "a crease: {measured:#?}");
    assert_eq!(measured.above_the_top, 0, "{measured:#?}");
    assert!(measured.edge_lost < 1e-3, "{measured:#?}");
}

#[test]
fn a_cove_runs_into_both_cusps_at_every_size() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    for size in [0.5, 1.0, 3.0, 5.0] {
        let mesh = sound(whole_root(&part, size));
        assert!(
            routing::last_route().is_some_and(|route| route.contains("rides an unpicked crease")),
            "{:?}",
            routing::last_route()
        );
        let owed = owed(&part, size);
        assert_shape(&owed, &mesh, &built);
        // The two are cut into facets from opposite ends of the root, so their diagonals differ.
        let (off, faces_off) = owed.mirror_images(&mesh, 25.0);
        assert!(
            off < (size / 100.0) + 0.02 && faces_off < spans(&owed),
            "size {size}: the two cusps are {off} and {faces_off} degrees apart"
        );
    }
}

/// The same part turned over, moved and mirrored rounds to the same shape.
#[test]
fn the_ride_does_not_depend_on_where_the_part_stands() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    let (sine, cosine) = 0.6_f64.sin_cos();
    let (tilt_sine, tilt_cosine) = 2.2_f64.sin_cos();
    let axes = [
        Vector3::new(cosine, sine * tilt_cosine, sine * tilt_sine),
        Vector3::new(-sine, cosine * tilt_cosine, cosine * tilt_sine),
        Vector3::new(0.0, -tilt_sine, tilt_cosine),
    ];
    let to = Vector3::new(17.0, -9.0, 4.0);
    for mirrors in [false, true] {
        let hand = if mirrors { -1.0 } else { 1.0 };
        let place = |p: Vector3| (axes[0] * (p.x * hand)) + (axes[1] * p.y) + (axes[2] * p.z) + to;
        let pick = built.pick(20, BevelSelectionKind::TangentChain, place);
        let mesh = sound(round_it(built.mesh(place, mirrors), vec![pick], 3.0));
        let vertices: Vec<f64> = mesh
            .vertices
            .iter()
            .flat_map(|&v| {
                let p = Vector3::from_vector3_float(v) - to;
                [p.dot(axes[0]) * hand, p.dot(axes[1]), p.dot(axes[2])]
            })
            .collect();
        let faces: Vec<i32> = mesh
            .faces
            .iter()
            .flat_map(|f| {
                if mirrors {
                    [f.v0, f.v2, f.v1]
                } else {
                    [f.v0, f.v1, f.v2]
                }
            })
            .collect();
        let back = Mesh::from_arrays(&vertices, &faces);
        assert_shape(&owed(&part, 3.0), &back, &built);
    }
}

/// Part of the root picked, from one cusp to partway round: the round runs into the cusp and stops
/// flat at the other end.
#[test]
fn a_cove_with_a_cusp_at_one_end_stops_flat_at_the_other() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    for from_the_first in [true, false] {
        let count = built.root.len() - 1;
        let picks = (0..count / 2)
            .map(|k| if from_the_first { k } else { count - 1 - k })
            .map(|k| built.pick(k, BevelSelectionKind::Edge, as_it_stands))
            .collect();
        let mesh = sound(round_it(built.mesh(as_it_stands, false), picks, 2.0));
        let owed = owed(&part, 2.0);
        // The stop is a flat face square to the root, and what it is square to is not the shape's.
        let round = owed.facets(&mesh);
        let hand = if from_the_first { -1.0 } else { 1.0 };
        assert!(round.iter().flatten().all(|p| p.y * hand > -1.0));
        let short_of_the_stop = |facet: &&[Vector3; 3]| facet.iter().all(|p| p.y * hand > 3.0);
        let worst = round
            .iter()
            .filter(short_of_the_stop)
            .flatten()
            .map(|&p| owed.off(p).abs())
            .fold(0.0, f64::max);
        assert!(worst < 0.04, "{worst} off");
        let measured = owed.measure(&mesh, &built.edge_segments());
        assert_eq!(measured.above_the_top, 0, "{measured:#?}");
        assert!(measured.edge_lost < 1e-3, "{measured:#?}");
    }
}

/// The root running into a cusp at one end and square onto a face of the slab at the other: the ride
/// closes only against a cusp or a flat stop, so the pick keeps its refusal.
#[test]
fn a_root_ending_on_a_face_keeps_its_refusal() {
    let mut part = HubOnASlab::tangent();
    part.outline = vec![(120.0, -40.0), (120.0, 50.0), (0.0, 50.0)];
    let outcome = whole_root(&part, 2.0);
    let row = outcome.group_results[0].as_ref().expect("a row");
    assert!(row.failure.is_some(), "{row:?}");
}

/// A hub that leans in or out as it rises: the wall is not square to the top, and the round is the
/// circle tangent to the wall it has.
#[test]
fn a_leaning_hub_rounds_to_its_own_angle() {
    for lean in [0.15, -0.15] {
        let part = HubOnASlab {
            lean,
            ..HubOnASlab::tangent()
        };
        let mesh = sound(whole_root(&part, 2.0));
        assert_shape(&owed(&part, 2.0), &mesh, &part.build());
    }
}

/// A slab whose top is nowhere as wide as the round: the round rides its edge the whole way, from
/// one cusp to the other. Asked of the kernel, as the app never gets here: the level line builds this
/// part without the ride, its face taken away whole.
#[test]
fn a_strip_narrower_than_the_round_is_ridden_whole() {
    let mut part = HubOnASlab::tangent();
    part.outline = (1..64)
        .map(|k| {
            let (sine, cosine) = (std::f64::consts::PI * k as f64 / 64.0).sin_cos();
            (41.5 * sine, -40.0 * cosine)
        })
        .collect();
    let built = part.build();
    let mesh = ridden_by_the_kernel(&built, 3.0).expect("the ride builds");
    let owed = RiddenCove {
        nose: Some(41.5),
        ..owed(&part, 3.0)
    };
    assert_shape(&owed, &mesh, &built);
}

/// The whole root rounded by the ride alone, whatever else would build it.
fn ridden_by_the_kernel(built: &BuiltHub, size: f64) -> Option<Mesh> {
    let mut normals: HashMap<(i32, i32), Vec<Vector3>> = HashMap::new();
    for &(a, b, c) in &built.indices {
        let [p, q, r] = [a, b, c].map(|v| built.positions[v as usize]);
        for (from, to) in [(a, b), (b, c), (c, a)] {
            normals
                .entry((from.min(to), from.max(to)))
                .or_default()
                .push((q - p).cross(r - p).get_normal());
        }
    }
    let filled = ridden_edge_fill::build_and_fill(
        &built.positions,
        &built.indices,
        &built.root,
        Some(Rc::new(move |a: i32, b: i32| {
            let on = &normals[&(a.min(b), a.max(b))];
            on[0].dot(on[1]) < 20.0_f64.to_radians().cos()
        })),
        size,
        BandProfile::Fillet,
        &BandGapBuildOptions {
            fillet_segments: 8,
            ..BandGapBuildOptions::default()
        },
    )
    .expect("the build ran")?;
    let mesh = filled.mesh.as_ref()?.borrow();
    let vertices: Vec<f64> = (0..mesh.vertex_count())
        .flat_map(|v| {
            let p = mesh.position(v);
            [p.x, p.y, p.z]
        })
        .collect();
    let faces: Vec<i32> = (0..mesh.triangle_count())
        .filter(|&t| !mesh.is_removed(t))
        .flat_map(|t| {
            let t = mesh.triangles()[t as usize];
            [t.a, t.b, t.c]
        })
        .collect();
    Some(Mesh::from_arrays(&vertices, &faces))
}

/// A notch in the slab's side interrupts the edge the round would ride: the round cannot cross it,
/// so the pick keeps its refusal. Where the top is wide enough past the notch, the round does not
/// reach it and builds; a notch reaching into the round's own room there refuses it again.
#[test]
fn a_notch_in_the_ridden_edge_still_limits_the_round() {
    let notched = |from: f64, depth: f64| HubOnASlab {
        outline: vec![
            (from, -40.0),
            (from, -40.0 + depth),
            (from + 1.0, -40.0 + depth),
            (from + 1.0, -40.0),
            (120.0, -40.0),
            (120.0, 40.0),
        ],
        ..HubOnASlab::tangent()
    };
    assert_refused(&whole_root(&notched(8.0, 0.2), 2.0));
    assert_refused(&whole_root(&notched(20.0, 4.0), 2.0));

    let clear = notched(30.0, 1.0);
    let built = clear.build();
    let mesh = sound(whole_root(&clear, 2.0));
    assert_shape(&owed(&clear, 2.0), &mesh, &built);
}

/// A slab whose sides leave the hub at an angle comes to a point, not a cusp: the rail would leave it
/// straight up. And a round so large its rail climbs steeper than the build reads. Both refuse.
#[test]
fn a_rail_too_steep_to_build_keeps_its_refusal() {
    let mut wedge = HubOnASlab::tangent();
    wedge.outline = vec![(120.0, -75.0), (120.0, 75.0)];
    assert_refused(&whole_root(&wedge, 2.0));
    assert_refused(&whole_root(&HubOnASlab::tangent(), 14.0));
}

/// The tangent hub's root and the root of a post `gap` from the hub, each picked where asked, at
/// `size` on a slab ending at x = `end`.
fn root_and_post(gap: f64, end: f64, size: f64, root: bool, post: bool) -> BevelPartOutcome {
    let part = HubOnASlab {
        outline: vec![(end, -40.0), (end, 40.0)],
        post: Some((46.0 + gap, 6.0)),
        ..HubOnASlab::tangent()
    };
    let built = part.build();
    let mut picks = Vec::new();
    if root {
        let k = built.root.len() / 2;
        picks.push(built.pick(k, BevelSelectionKind::TangentChain, as_it_stands));
    }
    if post {
        let ends = (built.post[0], built.post[1]);
        picks.push(built.pick_of(ends, BevelSelectionKind::TangentChain, as_it_stands));
    }
    round_it(built.mesh(as_it_stands, false), picks, size)
}

/// Two meshes the same to the last bit.
fn assert_same(one: &Mesh, other: &Mesh) {
    let bits = |mesh: &Mesh| -> Vec<[u32; 3]> {
        let of = |v: &solidmesh_math::Vector3Float| [v.x, v.y, v.z].map(f32::to_bits);
        mesh.vertices.iter().map(of).collect()
    };
    let faces =
        |mesh: &Mesh| -> Vec<[i32; 3]> { mesh.faces.iter().map(|f| [f.v0, f.v1, f.v2]).collect() };
    assert!(bits(one) == bits(other) && faces(one) == faces(other));
}

/// The root and a post's root too close for both, each of which rounds alone: neither builds beside
/// the other and nobody is named, so one is refused and the other rounded just as it is alone. The
/// root rounds alone only by its ride, which must not clear it of the refusal: both would then be
/// refused and nothing built.
#[test]
fn a_root_that_collides_with_a_post_leaves_the_post_its_round() {
    for gap in [3.0, 3.5] {
        sound(root_and_post(gap, 120.0, 2.0, true, false));
        let post_alone = sound(root_and_post(gap, 120.0, 2.0, false, true));

        let both = root_and_post(gap, 120.0, 2.0, true, true);
        let refused = |k: usize| {
            both.group_results[k]
                .as_ref()
                .expect("a row")
                .failure
                .is_some()
        };
        assert!(refused(0) && !refused(1), "{:?}", both.group_results);
        assert_same(both.mesh.as_ref().expect("the post's round"), &post_alone);
    }
}

/// A post too near the slab's end for the size is told the size that fits it, picked with a root that
/// rides as it is alone.
#[test]
fn a_post_picked_with_a_root_that_rides_is_told_its_size() {
    let both = root_and_post(16.0, 70.0, 3.0, true, true);
    let rows: Vec<_> = both.group_results.iter().flatten().collect();
    assert!(rows[0].failure.is_none() && rows[1].failure.is_some());
    let fits = rows[1].largest_size_that_fits.expect("a size that fits");
    assert!(fits > 1.8 && fits < 2.0, "{fits}");
}

/// The root picked with an edge far from it keeps the refusal it had before anything was ridden, and
/// the edge is rounded as it is alone. Rounding them together, as each rounds alone, is not built yet.
#[test]
fn a_root_picked_with_a_far_edge_is_refused_and_the_edge_rounded() {
    let part = HubOnASlab::tangent();
    let built = part.build();
    let root = built.pick(32, BevelSelectionKind::TangentChain, as_it_stands);
    let far = built.pick_of(
        (built.edge[1], built.edge[2]),
        BevelSelectionKind::Edge,
        as_it_stands,
    );
    let edge_alone = sound(round_it(
        built.mesh(as_it_stands, false),
        vec![far.clone()],
        2.0,
    ));
    let both = round_it(built.mesh(as_it_stands, false), vec![root, far], 2.0);
    assert_refused(&both);
    assert!(both.group_results[1]
        .as_ref()
        .expect("a row")
        .failure
        .is_none());
    assert_same(both.mesh.as_ref().expect("the edge's round"), &edge_alone);
}

/// A fault inside the ride is no ride: the pick is refused as it was, and the build does not fail.
#[test]
fn a_ride_that_fails_leaves_the_refusal() {
    routing::fail_the_ride(true);
    let outcome = whole_root(&HubOnASlab::tangent(), 2.0);
    routing::fail_the_ride(false);
    assert_refused(&outcome);
    assert!(outcome.mesh.is_none());
}
