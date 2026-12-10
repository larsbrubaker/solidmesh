//! When a refused pick is told it is on a surface curved two ways (`FeatureError::DoublyCurved`)
//! and when it keeps its own reason: a rounded box's edge rounded in two facets is too narrow (in
//! one, a chamfer, it is a flat), not curved two ways, though its strips meet the corner patches
//! at their ends; the corner patches themselves are curved two ways; a cone's side, curved one
//! way, is refused but never as curved two ways; a flat beside rounds (a
//! rounded box's sides, a box's side beside its one rounded edge, a slot's straight sides) is a
//! flat, neither the round nor curved two ways; and a side of thousands of faces at a gentle
//! crease is judged in a time that grows with its size, not with its square.

use std::time::{Duration, Instant};

use solidmesh_math::Vector3;
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::shapes::{cone, rounded_box};
use super::support::{extrude_convex, filleted_box, slot, stl_style};

fn features(mesh: &Mesh) -> MeshFeatures {
    MeshFeatures::new(mesh, &CancelToken::new()).expect("not cancelled")
}

/// Face `face`'s unit normal.
fn normal(mesh: &Mesh, face: usize) -> solidmesh_math::Vector3 {
    let f = &mesh.faces[face];
    let at = |i: i32| mesh.vertices[usize::try_from(i).expect("a vertex")].as_vector3();
    let (a, b, c) = (at(f.v0), at(f.v1), at(f.v2));
    (b - a).cross(c - a).get_normal()
}

/// How many of a normal's components are clear of zero: two on an edge strip, three on a
/// corner patch, one on a flat.
fn leaning(mesh: &Mesh, face: usize) -> usize {
    let n = normal(mesh, face);
    [n.x, n.y, n.z].iter().filter(|c| c.abs() > 1e-9).count()
}

#[test]
fn a_rounded_boxs_edge_in_one_or_two_facets_is_too_narrow_not_curved_two_ways() {
    let mut wrong = Vec::new();
    // in one facet the edge is a chamfer, turned 45 degrees from both flats, past the join
    // limit: a flat face of its own; in two, too few facets to show a circle
    for (segments, said) in [(1, FeatureError::Flat), (2, FeatureError::TooNarrow)] {
        let part = rounded_box((10.0, 8.0, 6.0), 2.0, segments);
        for mesh in [part.clone(), stl_style(&part)] {
            let features = features(&mesh);
            for face in (0..mesh.faces.len()).filter(|&f| leaning(&mesh, f) == 2) {
                let got = features.cylinder(face, &CancelToken::new());
                if got != Err(said.clone()) {
                    wrong.push(format!("{segments} facets, face {face}: {got:?}"));
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(12)]
    );
}

#[test]
fn a_cones_side_is_refused_and_never_curved_two_ways() {
    let mut wrong = Vec::new();
    for part in [cone(32, 5.0, 10.0), cone(64, 10.0, 5.0)] {
        for mesh in [part.clone(), stl_style(&part)] {
            let features = features(&mesh);
            // its side: every face but the base's
            for face in (0..mesh.faces.len()).filter(|&f| normal(&mesh, f).z > -0.999) {
                let got = features.cylinder(face, &CancelToken::new());
                if got.is_ok() || got == Err(FeatureError::DoublyCurved) {
                    wrong.push(format!("face {face}: {got:?}"));
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(12)]
    );
}

#[test]
fn a_rounded_boxs_corner_is_curved_two_ways() {
    let part = rounded_box((10.0, 8.0, 6.0), 2.0, 8);
    let features = features(&part);
    let mut wrong = Vec::new();
    for face in (0..part.faces.len()).filter(|&f| leaning(&part, f) == 3) {
        let got = features.cylinder(face, &CancelToken::new());
        if got != Err(FeatureError::DoublyCurved) {
            wrong.push(format!("face {face}: {got:?}"));
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(12)]
    );
}

#[test]
fn a_flat_beside_rounds_is_flat_not_the_round_nor_curved_two_ways() {
    let rounded = RoundedCornerBox::create(9, Vector3::new(30.0, 20.0, 10.0), 3.0);
    let mut wrong = Vec::new();
    for (name, part) in [
        ("rounded box", rounded),
        ("one rounded edge", filleted_box()),
        ("slot", slot()),
    ] {
        for mesh in [part.clone(), stl_style(&part)] {
            let features = features(&mesh);
            // a flat: a face more than 2 across both ways in its own plane
            for face in (0..mesh.faces.len()).filter(|&f| wide(&mesh, f) > 2.0) {
                let got = features.cylinder(face, &CancelToken::new());
                if got != Err(FeatureError::Flat) {
                    wrong.push(format!("{name} face {face}: {got:?}"));
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} wrong: {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(12)]
    );
}

/// How far face `face` reaches across its own longest side: its area over half that side.
fn wide(mesh: &Mesh, face: usize) -> f64 {
    let f = &mesh.faces[face];
    let at = |i: i32| mesh.vertices[usize::try_from(i).expect("a vertex")].as_vector3();
    let (a, b, c) = (at(f.v0), at(f.v1), at(f.v2));
    let longest = (b - a).length().max((c - b).length()).max((a - c).length());
    (b - a).cross(c - a).length() / longest
}

/// A block 10 tall whose right side, 12 long, bends 30 degrees (within the join limit) into its
/// slanted top right side, as long: two flats at a gentle crease, each cut along its length into
/// `pieces` strips (facets of `2 * pieces` faces), neither wider than the other.
fn gentle_crease(pieces: usize) -> Mesh {
    let (w, side) = (20.0, 12.0);
    let mut profile = vec![(0.0, 0.0)];
    for k in 0..pieces {
        profile.push((w, side * k as f64 / pieces as f64));
    }
    let (dx, dy) = (-(30.0f64.to_radians().sin()), 30.0f64.to_radians().cos());
    for k in 0..=pieces {
        let t = side * k as f64 / pieces as f64;
        profile.push((w + t * dx, side + t * dy));
    }
    let (_, top) = *profile.last().expect("the slant's end");
    profile.push((0.0, top));
    extrude_convex(&profile, 10.0)
}

#[test]
fn a_side_of_thousands_of_faces_at_a_gentle_crease_is_judged_in_linear_time() {
    let mut took = Vec::new();
    for pieces in [2500, 10000] {
        let mesh = gentle_crease(pieces);
        let features = features(&mesh);
        features
            .prepare_cylinders(&CancelToken::new())
            .expect("not cancelled");
        // the side's face nearest the crease, which proposes the crease's axis
        let side = (0..mesh.faces.len())
            .filter(|&f| normal(&mesh, f).x > 0.999)
            .max_by(|&a, &b| {
                let y = |f: usize| {
                    mesh.vertices[usize::try_from(mesh.faces[f].v0).expect("a vertex")].y
                };
                y(a).total_cmp(&y(b)).then(a.cmp(&b))
            })
            .expect("the side");
        // the quickest of three, so another program's work on the machine counts least
        let mut quickest = Duration::MAX;
        let mut got = Err(FeatureError::Cancelled);
        for _ in 0..3 {
            let started = Instant::now();
            got = features.cylinder(side, &CancelToken::new());
            quickest = quickest.min(started.elapsed());
        }
        took.push(quickest);
        assert!(
            got == Err(FeatureError::TooNarrow),
            "two flats are too few facets to show a circle, and bend one way only: {pieces}              pieces, {got:?}"
        );
    }
    eprintln!(
        "a side of 5000 faces: {:?}; of 20000: {:?}",
        took[0], took[1]
    );
    // four times the faces: half the sixteen times the time a square would take
    assert!(
        took[1] < took[0] * 8 + Duration::from_millis(10),
        "{took:?}"
    );
}
