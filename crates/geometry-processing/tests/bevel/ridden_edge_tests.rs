//! Which unpicked creases a cove rides and the setbacks it rides them on
//! (`solidmesh::bevel::level_line::ridden_edge`), on parts made for it (`hub_on_a_slab.rs`) and on
//! the slotted mount's hub (`fixtures/slot-mount.json`).

use std::rc::Rc;

use solidmesh::bevel::bevel_working_mesh::seam_epsilon_for_positions;
use solidmesh::bevel::level_line::band_gap_entry_points::BandGapBuildOptions;
use solidmesh::bevel::level_line::ridden_edge::{
    could_ride, height_on_the_wall, RiddenEdgeInput, RiddenEdges,
};
use solidmesh::bevel::level_line::ridden_edge_band::{rides_a_whole_strip, RideReading};
use solidmesh::bevel::level_line::seam_edges::FeatureEdgeTest;
use solidmesh::bevel::level_line::{
    chain_on_the_mesh, ridden_edge_fill, turn_stopped_ends_on, BandProfile, ChainField,
};
use solidmesh_math::Vector3;

use crate::hub_on_a_slab::{BuiltHub, HubOnASlab};

/// Whether the edge turns more than 20 degrees, on a part whose every edge has two faces.
fn turns(positions: &[Vector3], indices: &[(i32, i32, i32)], a: i32, b: i32) -> bool {
    let normals: Vec<Vector3> = indices
        .iter()
        .filter(|t| {
            let on = [t.0, t.1, t.2];
            on.contains(&a) && on.contains(&b)
        })
        .map(|t| {
            let [a, b, c] = [t.0, t.1, t.2].map(|v| positions[v as usize]);
            (b - a).cross(c - a).get_normal()
        })
        .collect();
    normals.len() == 2 && normals[0].dot(normals[1]) < 20.0_f64.to_radians().cos()
}

fn ridden(
    positions: &[Vector3],
    indices: &[(i32, i32, i32)],
    chain: &[i32],
    size: f64,
    seam_epsilon: f64,
) -> Option<RiddenEdges> {
    let is_feature_edge = |a: i32, b: i32| turns(positions, indices, a, b);
    let edges = chain_on_the_mesh::chain_edges(chain, false);
    let plain_units = chain_on_the_mesh::unit_setbacks(
        positions,
        indices,
        chain,
        false,
        &edges,
        BandProfile::Fillet,
    )
    .expect("the chain is on the mesh");
    RiddenEdges::of(RiddenEdgeInput {
        positions,
        indices,
        chain,
        is_feature_edge: &is_feature_edge,
        plain_units: &plain_units,
        size,
        sharp_turn_degrees: 25.0,
        tolerance: size / 20.0,
        seam_epsilon,
    })
}

fn of_the_root(part: &BuiltHub, size: f64) -> Option<RiddenEdges> {
    ridden(&part.positions, &part.indices, &part.root, size, 0.0)
}

#[test]
fn the_height_is_the_tangent_circles_and_the_plain_setback_at_full_width() {
    // Square: h squared is w (2 r - w).
    for w in [0.0, 0.024, 0.22, 0.617, 1.225, 1.612, 2.0] {
        let h = height_on_the_wall(w, 1.0, 0.0, 2.0);
        assert!((h - (w * (4.0 - w)).sqrt()).abs() < 1e-12, "{w}: {h}");
    }
    // At any angle: the plain setback at its own width, nothing at none, and in between a circle
    // tangent to the wall, whose centre is a radius from the crease.
    for degrees in [60.0_f64, 80.0, 100.0, 130.0] {
        let (sine, cosine) = degrees.to_radians().sin_cos();
        let plain = 2.0 / (degrees.to_radians() / 2.0).tan();
        assert!((height_on_the_wall(plain, sine, cosine, 2.0) - plain).abs() < 1e-12);
        assert!(height_on_the_wall(0.0, sine, cosine, 2.0).abs() < 1e-12);
        for part in [0.1, 0.5, 0.9] {
            let w = part * plain;
            let h = height_on_the_wall(w, sine, cosine, 2.0);
            // The wall along x, the face opening from it by the angle.
            let off = (h - (w * cosine)).hypot(2.0 - (w * sine)) - 2.0;
            assert!(off.abs() < 1e-12, "{degrees} at {w}: {off}");
        }
    }
}

/// The slotted mount's hub, read from its file: both ends ride, on these heights along the chain.
#[test]
fn the_slot_mounts_hub_rides_into_both_cusps() {
    let path = format!(
        "{}/tests/bevel/fixtures/slot-mount.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let part: serde_json::Value = serde_json::from_str(&text).expect("the fixture is JSON");
    let numbers = |name: &str| part[name].as_array().expect("a list").clone();
    let positions: Vec<Vector3> = numbers("vertices")
        .as_chunks::<3>()
        .0
        .iter()
        .map(|v| {
            let [x, y, z] = [0, 1, 2].map(|i| v[i].as_f64().expect("a number") as f32 as f64);
            Vector3::new(x, y, z)
        })
        .collect();
    let indices: Vec<(i32, i32, i32)> = numbers("faces")
        .as_chunks::<3>()
        .0
        .iter()
        .map(|f| {
            let [a, b, c] = [0, 1, 2].map(|i| f[i].as_i64().expect("an index") as i32);
            (a, b, c)
        })
        .collect();

    // The root: the edges of the plate's top the hub's wall stands up from, in order round it.
    let faces = |t: &(i32, i32, i32)| {
        let [a, b, c] = [t.0, t.1, t.2].map(|v| positions[v as usize]);
        (b - a).cross(c - a).get_normal()
    };
    let edges: Vec<(i32, i32)> = indices
        .iter()
        .filter(|t| faces(t).z > 0.99)
        .flat_map(|t| [(t.0, t.1), (t.1, t.2), (t.2, t.0)])
        .filter(|&(a, b)| {
            [a, b].iter().all(|&v| {
                let p = positions[v as usize];
                p.x > 0.0 && (p.z - 22.0).abs() < 1e-5 && (p.x.hypot(p.y) - 40.0).abs() < 2e-3
            })
        })
        .filter(|&(a, b)| {
            indices.iter().any(|t| {
                let on = [t.0, t.1, t.2];
                on.contains(&a)
                    && on.contains(&b)
                    && faces(t).z.abs() < 0.01
                    && on.iter().any(|&v| positions[v as usize].z > 22.1)
            })
        })
        .collect();
    let first = edges
        .iter()
        .map(|edge| edge.0)
        .find(|&v| !edges.iter().any(|edge| edge.1 == v))
        .expect("the root starts in a cusp");
    let mut root = vec![first];
    while let Some(edge) = edges.iter().find(|edge| edge.0 == root[root.len() - 1]) {
        root.push(edge.1);
    }
    let found = ridden(&positions, &indices, &root, 2.0, 0.0).expect("both ends ride");
    assert_eq!(found.ends, [true, true]);
    assert_eq!(found.creases.len(), 2);

    // Off the axis by x, the top is 40 / cos - 40 wide and the setback the distance to the rail over
    // it, a little under the height there.
    // The part's own corners stand up to 0.06 along the plate from where the hub touches its side.
    for (i, &v) in root.iter().enumerate() {
        let p = positions[v as usize];
        let w = (40.0 * p.x.hypot(p.y) / p.y.abs()) - 40.0;
        let height = if w < 2.0 {
            (w * (4.0 - w)).max(0.0).sqrt()
        } else {
            2.0
        };
        let setback = found.units[i] * 2.0;
        assert!(
            setback <= height + 0.02 && setback > (0.96 * height) - 0.02,
            "{p:?}: {setback} for a height of {height}"
        );
    }
    assert_eq!(found.units[0], 0.0);
    assert_eq!(found.units[root.len() - 1], 0.0);
}

#[test]
fn a_ride_stops_where_the_face_is_as_wide_as_the_setback() {
    let part = HubOnASlab::tangent().build();
    let found = of_the_root(&part, 2.0).expect("both ends ride");
    assert_eq!(found.ends, [true, true]);
    for crease in &found.creases {
        let (_, at) = crease.stops_at.expect("the top gets wide");
        // 2 wide at 40 / cos = 42.
        assert!((12.0..15.0).contains(&at.x) && (at.y.abs() - 40.0).abs() < 1e-9);
    }
    let middle = part.root.len() / 2;
    assert!((found.units[middle] - 1.0).abs() < 1e-12);
}

#[test]
fn a_chain_with_no_cusp_rides_nothing() {
    // An L-block: the inner corner's ends stand square to the block's own edges.
    let outline = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 8.0),
        (6.0, 8.0),
        (6.0, 20.0),
        (0.0, 20.0),
    ];
    let mut positions = Vec::new();
    for y in [0.0, 30.0] {
        positions.extend(outline.map(|(x, z)| Vector3::new(x, y, z)));
    }
    let mut indices = vec![(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5)];
    indices.extend([(6, 8, 7), (6, 9, 8), (6, 10, 9), (6, 11, 10)]);
    for i in 0..6 {
        let j = (i + 1) % 6;
        indices.extend([(i, i + 6, j + 6), (i, j + 6, j)]);
    }
    assert_eq!(ridden(&positions, &indices, &[3, 9], 2.0, 0.0), None);
}

#[test]
fn a_face_that_comes_to_a_point_is_too_steep_to_ride() {
    let mut wedge = HubOnASlab::tangent();
    wedge.outline = vec![(120.0, -75.0), (120.0, 75.0)];
    assert_eq!(of_the_root(&wedge.build(), 2.0), None);
}

#[test]
fn a_convex_chain_rides_nothing() {
    // The slab's own top edge runs into the same two cusps.
    let part = HubOnASlab::tangent().build();
    assert_eq!(
        ridden(&part.positions, &part.indices, &part.edge, 2.0, 0.0),
        None
    );
}

/// How far a crease beside the chain is still the chain's own, on a part of this size.
fn allowance_of(part: &BuiltHub) -> f64 {
    seam_epsilon_for_positions(&part.positions)
}

/// A strip's far edge runs into the cusp closer to the root than the part's seam allowance, and is
/// ridden all the same: farther round the strip is wider than that.
#[test]
fn a_far_edge_inside_the_allowance_at_its_cusp_is_still_ridden() {
    let part = HubOnASlab::strip(1.5).build();
    let allowance = allowance_of(&part);
    let at = |v: i32| part.positions[v as usize];
    let off = |k: usize| {
        part.root
            .windows(2)
            .map(|e| {
                let p = at(part.edge[k]);
                (ChainField::closest_on_segment(p, at(e[0]), at(e[1])) - p).length()
            })
            .fold(f64::INFINITY, f64::min)
    };
    assert!(off(1) < allowance && off(32) > allowance, "{allowance}");

    let found = ridden(&part.positions, &part.indices, &part.root, 3.0, allowance)
        .expect("the strip's far edge is ridden");
    assert!(found.whole && found.opens);
    assert_eq!(found.ends, [true, true]);
    assert_eq!(found.creases[0].vertices, part.edge);
}

/// A ribbon 8 microns wide beside the root shares both its ends, as a strip's far edge does, and is
/// the root's own crease doubled: the round is not squeezed onto it.
#[test]
fn a_ribbon_sharing_the_chains_ends_is_not_ridden() {
    let part = HubOnASlab::strip(0.008).build();
    let ride = |seam_epsilon, reading| {
        let (positions, indices) = (part.positions.clone(), part.indices.clone());
        ridden_edge_fill::build_and_fill(
            &part.positions,
            &part.indices,
            &part.root,
            Some(Rc::new(move |a, b| turns(&positions, &indices, a, b))),
            3.0,
            BandProfile::Fillet,
            &BandGapBuildOptions {
                seam_epsilon,
                fillet_segments: 8,
                ..BandGapBuildOptions::default()
            },
            reading,
        )
        .expect("the ride ran")
    };
    for reading in [RideReading::PastTheAllowance, RideReading::AsTheBuildSees] {
        assert!(ride(allowance_of(&part), reading).is_none(), "{reading:?}");
        // Nothing else about it is why.
        assert!(ride(0.0, reading).is_some(), "{reading:?}");
    }
}

/// Half the root, from one cusp to its middle, runs beside a strip narrower than the round all along,
/// and is not a pick of the whole edge: neither the offer made before the plain build nor the reading
/// it is made with takes it.
#[test]
fn half_a_root_beside_a_strip_is_not_ridden_whole() {
    let part = HubOnASlab::strip(1.5).build();
    // As the app's build has it: an end partway along the root can then stop flat, and half a root ride.
    let _stopped_ends = turn_stopped_ends_on();
    let middle = part.root.len() / 2;
    let options = BandGapBuildOptions {
        seam_epsilon: allowance_of(&part),
        fillet_segments: 8,
        ..BandGapBuildOptions::default()
    };
    let asked = |chain: &[i32]| {
        let (positions, indices) = (part.positions.clone(), part.indices.clone());
        let is_feature_edge: FeatureEdgeTest =
            Rc::new(move |a, b| turns(&positions, &indices, a, b));
        let whole = rides_a_whole_strip(
            &part.positions,
            &part.indices,
            chain,
            Some(is_feature_edge.clone()),
            3.0,
            BandProfile::Fillet,
            &options,
        )
        .expect("the question was answered");
        let ridden = ridden_edge_fill::build_and_fill(
            &part.positions,
            &part.indices,
            chain,
            Some(is_feature_edge),
            3.0,
            BandProfile::Fillet,
            &options,
            RideReading::PastTheAllowance,
        )
        .expect("the ride ran");
        (whole, ridden.is_some())
    };
    assert_eq!(asked(&part.root), (true, true));
    assert_eq!(asked(&part.root[..=middle]), (false, false));
    assert_eq!(asked(&part.root[middle..]), (false, false));
}

/// The quick question says yes wherever a ride is read, and no to what is nowhere near a cusp.
#[test]
fn only_a_concave_chain_into_a_cusp_could_ride() {
    let part = HubOnASlab::strip(1.5).build();
    let asked = |chain: &[i32]| {
        could_ride(&part.positions, &part.indices, chain, &|a, b| {
            turns(&part.positions, &part.indices, a, b)
        })
    };
    assert!(asked(&part.root));
    assert!(asked(&part.root[..8]) && asked(&part.root[40..]));
    assert!(!asked(&part.root[16..48]));
    assert!(!asked(&part.edge));
}
