//! A cove beside a strip narrower than the round only toward its ends, where what the strip does past the
//! place the round stops riding its far edge decides the pick (`part_ridden_crease_tests.rs` has the
//! strips that open evenly): it carries on round a corner tighter than the round, its side leans out, or it
//! narrows again. The round rides, or the part is the one the pick has without a ride, to the last bit.

use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh::bevel::part::BevelPartOutcome;
use solidmesh::topology::BevelSelectionKind;
use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

use super::part_ridden_crease_tests::{
    as_it_stands, assert_same, assert_shape_within, assert_the_edge_is_where_it_was, it_rode,
    owed_beside_a_strip, round_it, sound,
};
use crate::hub_on_a_slab::{BuiltHub, HubOnASlab};
use crate::ledge_in_a_corner::ledge_in_a_corner;

/// The whole root rounded at `size` and whether it rode, and the same pick with no ride on offer.
fn with_and_without_a_ride(
    built: &BuiltHub,
    place: impl Fn(Vector3) -> Vector3 + Copy,
    size: f64,
) -> (BevelPartOutcome, bool, BevelPartOutcome) {
    let k = built.root.len() / 2;
    let pick = built.pick(k, BevelSelectionKind::TangentChain, place);
    routing::fail_the_ride(true);
    let plain = round_it(built.mesh(place, false), vec![pick.clone()], size);
    routing::fail_the_ride(false);
    let outcome = round_it(built.mesh(place, false), vec![pick], size);
    (outcome, it_rode(), plain)
}

/// How far the round's corners beside the first of a ledge's two walls stand off the circle owed there,
/// at most, and how many were read: tangent to the wall and to the ledge where it is as wide as the
/// round, and through the ledge's edge where it is not.
fn off_along_the_walls(built: &BuiltHub, mesh: &Mesh, size: f64) -> (f64, usize) {
    let edge: Vec<Vector3> = built
        .edge
        .iter()
        .map(|&v| built.positions[v as usize])
        .collect();
    let mut worst = (0.0, 0);
    for p in mesh
        .vertices
        .iter()
        .map(|&v| Vector3::from_vector3_float(v))
    {
        if p.x < 1e-4 || p.z < 22.0 + 1e-4 || p.z > 51.0 || p.y > -7.0 {
            continue;
        }
        let Some(on) = edge.windows(2).find(|e| e[0].y <= p.y && p.y <= e[1].y) else {
            continue;
        };
        let wide = on[0].x + ((on[1].x - on[0].x) * (p.y - on[0].y) / (on[1].y - on[0].y));
        let wide = wide.min(size);
        let up = (wide * ((2.0 * size) - wide)).sqrt();
        let (x, z) = (p.x - size, p.z - 22.0 - up);
        let off = (((x * x) + (z * z)).sqrt() - size).abs();
        worst = (off.max(worst.0), worst.1 + 1);
    }
    worst
}

/// Round a wall's corner tighter than the round, the planes square to the wall meet short of the ledge's
/// far edge. Read there, the ride from each cusp stops on the far edge past where the other's does, and
/// neither says where the round leaves the edge: there is no ride, and the part is the plain one.
#[test]
fn a_ledge_round_a_corner_tighter_than_the_round_builds_as_before() {
    for (widest, corner, size) in [(2.9, 1.0, 3.0), (3.2, 1.0, 4.0), (3.2, 2.0, 4.0)] {
        let built = ledge_in_a_corner(widest, corner, corner);
        let (outcome, rode, plain) = with_and_without_a_ride(&built, as_it_stands, size);
        assert!(!rode, "{widest}, {corner}, {size}");
        assert_same(&sound(outcome), &sound(plain));
    }
}

/// Where the ledge is as wide as the round before its far edge turns, or the edge turns sharply enough to
/// end there, the two rides stay apart round the same corner and the round rides.
#[test]
fn a_ledge_wide_enough_at_its_corner_keeps_its_far_edge() {
    for (bend, size) in [(1.0, 2.0), (1.0, 3.0), (5.0, 4.0), (0.0, 3.0)] {
        let built = ledge_in_a_corner(3.2, 1.0, bend);
        let (outcome, rode, _) = with_and_without_a_ride(&built, as_it_stands, size);
        let mesh = sound(outcome);
        assert!(rode, "{bend}, {size}: {:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
        // Up to 0.0063 is measured, at 4; the plain part's is 0.44 to 0.89.
        let (off, corners) = off_along_the_walls(&built, &mesh, size);
        assert!(
            off < 0.01 && corners > 150,
            "{bend}, {size}: {off} of {corners}"
        );
    }
}

/// The slab's side leaning out under its wide middle, by up to `by` of its reach at the ground.
fn leaning_mid_way(by: f64) -> impl Fn(Vector3) -> Vector3 + Copy {
    move |p: Vector3| {
        let off = p.y / 13.0;
        let share = (1.0 - (off * off)).max(0.0);
        match p.z < 1.0 && p.x > 0.0 {
            true => Vector3::new(p.x * (1.0 + (by * share * share)), p.y, p.z),
            false => p,
        }
    }
}

/// The strip's side stands plumb beside the cusps and leans out under its wide middle, where the round
/// lands on the top and never reaches the edge: the edge is as sharp as ever where the round lands on
/// it, and stays. At a size that lands on it where it leans too, the round flows on over it as before.
#[test]
fn a_side_leaning_out_where_the_round_never_reaches_leaves_the_edge() {
    let part = HubOnASlab::strip(1.5);
    let built = part.build();
    let place = leaning_mid_way(0.06);
    let (outcome, rode, _) = with_and_without_a_ride(&built, place, 1.2);
    let mesh = sound(outcome);
    assert!(rode, "{:?}", routing::last_route());
    assert_the_edge_is_where_it_was(&built, &mesh);
    let owed = owed_beside_a_strip(&part, 1.5, 1.2);
    assert_shape_within(&owed, &mesh, &built, 0.026);

    let (outcome, rode, plain) = with_and_without_a_ride(&built, place, 1.4);
    assert!(!rode, "{:?}", routing::last_route());
    assert_same(&sound(outcome), &sound(plain));
}

/// The hub on a strip `wide` at its widest but for a waist `waist` wide in its middle.
fn waisted(waist: f64, wide: f64) -> HubOnASlab {
    HubOnASlab {
        outline: (1..64)
            .map(|k| {
                let turn = std::f64::consts::PI * f64::from(k) / 64.0;
                let (sine, cosine) = libm::sincos(turn);
                let off = f64::from(k - 32) / 12.0;
                let dip = (1.0 - (off * off)).max(0.0);
                let width = wide - ((wide - waist) * dip * dip);
                ((40.0 + width) * sine, -40.0 * cosine)
            })
            .collect(),
        ..HubOnASlab::tangent()
    }
}

/// A strip wider than the round on either side of a waist narrower than it: the round stops riding where
/// the strip opens and would have to begin again at the waist, which no ride does. The pick comes to what
/// it does without one.
#[test]
fn a_strip_with_a_waist_comes_to_what_it_did() {
    for (waist, wide, size) in [
        (0.8, 4.0, 2.2),
        (2.0, 4.0, 2.6),
        (1.5, 6.0, 3.2),
        (3.0, 6.0, 3.2),
    ] {
        let built = waisted(waist, wide).build();
        let (outcome, _, plain) = with_and_without_a_ride(&built, as_it_stands, size);
        let code = |outcome: &BevelPartOutcome| {
            let row = outcome.group_results[0].as_ref().expect("a row");
            row.failure.as_ref().map(|advisory| advisory.code())
        };
        println!("{waist} of {wide} at {size}: {:?}", code(&plain));
        assert_eq!(code(&outcome), code(&plain), "{waist} of {wide} at {size}");
        assert!(code(&plain).is_some() && outcome.mesh.is_none() && plain.mesh.is_none());
    }
}

/// Narrower than the round at the waist and on either side of it, a strip is ridden from cusp to cusp,
/// waist and all.
#[test]
fn a_strip_narrower_than_the_round_all_along_is_ridden_past_its_waist() {
    for (waist, size) in [(2.0, 3.2), (0.8, 4.0)] {
        let built = waisted(waist, 4.0).build();
        let (outcome, rode, _) = with_and_without_a_ride(&built, as_it_stands, size);
        let mesh = sound(outcome);
        assert!(rode, "{waist}, {size}: {:?}", routing::last_route());
        assert_the_edge_is_where_it_was(&built, &mesh);
    }
}
