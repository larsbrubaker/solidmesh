//! The four corners of the slot floor's rim on the slotted hub (`part_slot_mount_tests.rs` says what
//! the part is), where a cove against the slot's wall turns into a round over the bore or the hub's
//! outside. Cut there, each run stops flush on one plane through the corner and the two meet in a
//! short sharp seam (`flip_corner_seam`). A fillet of the floor is built that way wherever every
//! corner takes its seam (`cove_round_retry`). The hub has two such floors, one on each side.
//!
//! The ideal corner: the plane holds the corner's upright edge and the point where the two runs'
//! rails on the floor cross; the cove runs on to it above the floor, the round below. So a corner is
//! measured facet by facet against the surface the facet is on, not by how far two neighbours turn
//! from each other: the seam itself turns 85 to 87 degrees and is right.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::rc::Rc;

use solidmesh::bevel::level_line::chain_on_the_mesh::sense_flips_near;
use solidmesh::bevel::level_line::seam_edges::FeatureEdgeTest;
use solidmesh::bevel::level_line::{BandProfile, WorkBudget};
use solidmesh::bevel::part::surface_part_builder::cove_round_retry::{TheBuild, ThePick};
use solidmesh::bevel::part::surface_part_builder::level_line::LevelLineRouteError;
use solidmesh::bevel::part::surface_part_builder::rims_to_seam::{the_rims_seamed, RimToSeam};
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_bevel_platform_bits_tests::digest;
use super::part_slot_mount_tests::{
    fillet_with, slot_mount, sound, sound_fillet, SlotMount, BORE, HUB,
};
use super::part_stair_seam_tests::{off_a_stairs_corners, stairs};

/// The slot's walls, y = -12 and y = 12, and its floor.
const WALL: f64 = 12.0;
const FLOOR: f64 = 50.0;

/// A segment of an arc turns this far, so no facet of a run turns farther from it.
const SEGMENT: f64 = 11.25;

/// The part and its floor's rim, as a pick.
struct FloorRim {
    positions: Vec<Vector3>,
    indices: Vec<(i32, i32, i32)>,
    chain: Vec<i32>,
    is_feature_edge: FeatureEdgeTest,
    bend_threshold_degrees: f64,
    segments: i32,
}

fn floor_rim(part: &SlotMount) -> FloorRim {
    let positions: Vec<Vector3> = part
        .vertices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|v| Vector3::new(v[0], v[1], v[2]))
        .collect();
    let indices: Vec<(i32, i32, i32)> = part
        .faces
        .as_chunks::<3>()
        .0
        .iter()
        .map(|f| (f[0], f[1], f[2]))
        .collect();
    let at = |v: i32| positions[v as usize];
    let edges = |&(a, b, c): &(i32, i32, i32)| [(a, b), (b, c), (c, a)];

    let mut normals: HashMap<(i32, i32), Vec<Vector3>> = HashMap::new();
    for face in &indices {
        let (a, b, c) = (at(face.0), at(face.1), at(face.2));
        let normal = (b - a).cross(c - a).get_normal();
        for (u, w) in edges(face) {
            let on = normals.entry((u.min(w), u.max(w))).or_default();
            on.push(normal);
        }
    }
    let bend = part.bend_threshold_degrees.to_radians().cos();
    let features: HashSet<(i32, i32)> = normals
        .iter()
        .filter(|(_, on)| on.len() != 2 || on[0].dot(on[1]) < bend)
        .map(|(&edge, _)| edge)
        .collect();

    // The floor between the bore and the outside at -x, and the edges only one of its faces is on.
    let on_the_floor = |v: i32| {
        let p = at(v);
        p.x < 0.0 && p.y.abs() < WALL + 1e-3 && (p.z - FLOOR).abs() < 1e-6
    };
    let directed: HashSet<(i32, i32)> = indices
        .iter()
        .filter(|f| [f.0, f.1, f.2].into_iter().all(on_the_floor))
        .flat_map(edges)
        .collect();
    let next: BTreeMap<i32, i32> = directed
        .iter()
        .filter(|&&(a, b)| !directed.contains(&(b, a)))
        .copied()
        .collect();
    let start = *next.keys().next().expect("the floor has a rim");
    let mut chain = vec![start];
    while next[&chain[chain.len() - 1]] != start {
        chain.push(next[&chain[chain.len() - 1]]);
    }
    assert_eq!(chain.len(), next.len(), "the floor has one rim");

    FloorRim {
        positions,
        indices,
        chain,
        is_feature_edge: Rc::new(move |a, b| features.contains(&(a.min(b), a.max(b)))),
        bend_threshold_degrees: part.bend_threshold_degrees,
        segments: part.segments,
    }
}

/// The rim filleted at `size`, cut at all four of its corners with a seam at each, in `limit` units of
/// work.
fn seamed(
    rim: &FloorRim,
    size: f64,
    limit: i64,
    cancel: &CancelToken,
) -> Result<Option<Mesh>, LevelLineRouteError> {
    let (chains, closed) = ([rim.chain.clone()], [true]);
    let pick = ThePick {
        positions: &rim.positions,
        indices: &rim.indices,
        chains: &chains,
        closed: &closed,
        is_feature_edge: rim.is_feature_edge.clone(),
    };
    let flips = sense_flips_near(
        pick.positions,
        pick.indices,
        pick.chains,
        pick.closed,
        Some(&*pick.is_feature_edge),
        Vector3::ZERO,
        f64::INFINITY,
    )
    .expect("the rim stands on two triangles per edge");
    assert_eq!(flips.len(), 4, "a cove turns into a round at each corner");
    the_rims_seamed(
        &pick,
        &[RimToSeam { chain: 0, flips }],
        &TheBuild {
            size,
            profile: BandProfile::Fillet,
            fillet_segments: rim.segments,
            seam_epsilon: 0.0,
            sharp_turn_degrees: rim.bend_threshold_degrees,
            known_room: None,
            cancellation_token: cancel,
        },
        &|_| {
            let budget = WorkBudget::with_cancellation(limit, cancel.clone(), None);
            Rc::new(budget.expect("a positive limit"))
        },
    )
}

/// The rim filleted at `size`, cut at all four of its corners.
fn cut_at_every_flip(rim: &FloorRim, size: f64) -> Mesh {
    let limit = WorkBudget::default_limit(rim.indices.len() as i32);
    seamed(rim, size, limit, &CancelToken::new())
        .expect("not cancelled")
        .unwrap_or_else(|| panic!("the cut rim builds at {size}"))
}

/// One corner of the floor, at y of either sign, on the hub's outside or the bore.
struct FloorCorner {
    name: &'static str,
    outer: bool,
    side: f64,
}

const CORNERS: [FloorCorner; 4] = [
    FloorCorner {
        name: "outer wall at -y",
        outer: true,
        side: -1.0,
    },
    FloorCorner {
        name: "outer wall at +y",
        outer: true,
        side: 1.0,
    },
    FloorCorner {
        name: "bore at -y",
        outer: false,
        side: -1.0,
    },
    FloorCorner {
        name: "bore at +y",
        outer: false,
        side: 1.0,
    },
];

impl FloorCorner {
    fn wall(&self) -> f64 {
        if self.outer {
            HUB
        } else {
            BORE
        }
    }

    /// Where the runs' rails cross on the floor, and the corner, as points over the plane.
    fn crossing_and_corner(&self, size: f64) -> [Vector3; 2] {
        let ball = if self.outer { HUB - size } else { BORE + size };
        [(ball, WALL - size), (self.wall(), WALL)].map(|(out, y)| {
            let x = -(out * out - (y * y)).sqrt();
            Vector3::new(x, y * self.side, 0.0)
        })
    }

    /// The ideal surfaces at `p`: how far `p` stands off each it is over, and the way out there.
    fn surfaces(&self, size: f64, p: Vector3) -> Vec<(f64, Vector3)> {
        let [crossing, corner] = self.crossing_and_corner(size);
        let v = Vector3::new;
        let along = (corner - crossing).get_normal();
        let mut plane = v(along.y, -along.x, 0.0);
        // The part is under the cove, on the wall's side of the plane; the plane faces the other way.
        if plane.y * self.side > 0.0 {
            plane *= -1.0;
        }
        let flat = v(p.x, p.y, 0.0) - crossing;
        let out = p.x.hypot(p.y);
        let away = v(p.x / out, p.y / out, 0.0) * if self.outer { 1.0 } else { -1.0 };
        let past_the_wall = (out - self.wall()) * if self.outer { 1.0 } else { -1.0 };

        let mut on = vec![
            (p.z - FLOOR, v(0.0, 0.0, 1.0)),
            (p.y * self.side - WALL, v(0.0, -self.side, 0.0)),
            (past_the_wall, away),
        ];
        let cove = v(0.0, (p.y * self.side) - (WALL - size), p.z - (FLOOR + size));
        if cove.y > 0.0 && cove.z < 0.0 {
            let facing = v(0.0, -cove.y * self.side, -cove.z).get_normal();
            on.push((size - cove.length(), facing));
        }
        let (across, above) = (past_the_wall + size, p.z - (FLOOR - size));
        if across > 0.0 && above > 0.0 {
            let facing = ((away * across) + v(0.0, 0.0, above)).get_normal();
            on.push((across.hypot(above) - size, facing));
        }
        let reach = (corner - crossing).length();
        if (-1e-3..reach + 1e-3).contains(&flat.dot(along)) && (p.z - FLOOR).abs() < size + 1e-3 {
            on.push((flat.dot(plane), plane));
        }
        on
    }
}

/// How each corner's facets stand against the ideal: the most any turns from the surface it is on,
/// in degrees, and how many are on none within a fortieth of the size. Facets lower than a
/// hundredth of the size are left out: their normals are noise.
fn facets_off_the_ideal(mesh: &Mesh, size: f64) -> Vec<(&'static str, f64, usize)> {
    let at = |v: i32| Vector3::from_vector3_float(mesh.vertices[v as usize]);
    CORNERS
        .iter()
        .map(|corner| {
            let [crossing, edge] = corner.crossing_and_corner(size);
            let (mut worst, mut astray) = (0.0_f64, 0);
            for face in mesh.faces.iter() {
                let [a, b, c] = [face.v0, face.v1, face.v2].map(at);
                let middle = (a + b + c) / 3.0;
                let over = Vector3::new(middle.x, middle.y, 0.0);
                let square = (b - a).cross(c - a);
                let longest = (b - a).length().max((c - b).length()).max((a - c).length());
                if (over - crossing).length().min((over - edge).length()) > size
                    || (middle.z - FLOOR).abs() > size
                    || square.length() < 0.01 * size * longest
                {
                    continue;
                }

                let turn = corner
                    .surfaces(size, middle)
                    .into_iter()
                    .filter(|(off, _)| off.abs() < size / 40.0)
                    .map(|(_, out)| square.get_normal().dot(out).clamp(-1.0, 1.0).acos())
                    .min_by(f64::total_cmp);
                match turn {
                    Some(turn) => worst = worst.max(turn.to_degrees()),
                    None => astray += 1,
                }
            }
            (corner.name, worst, astray)
        })
        .collect()
}

/// Every facet of every corner is on the cove, the round or the plane and faces as it does, and a
/// corner is as clean as its mirror across the slot. The part is the same on both sides of the slot,
/// so a corner that differs from its mirror was made by the order it was built in.
pub(super) fn check_the_corners(mesh: &Mesh, size: f64) {
    let corners = facets_off_the_ideal(mesh, size);
    assert!(
        corners
            .iter()
            .all(|&(_, turn, astray)| turn < SEGMENT && astray == 0),
        "at {size}: {corners:#?}"
    );
    assert!(
        corners
            .chunks(2)
            .all(|mirrors| (mirrors[0].1 - mirrors[1].1).abs() < 2.0),
        "at {size}: {corners:#?}"
    );
}

fn check_the_cut_floor(sizes: &[f64]) {
    let part = slot_mount();
    let rim = floor_rim(&part);
    for &size in sizes {
        let mesh = cut_at_every_flip(&rim, size);
        assert!(
            mesh.is_2_manifold() && mesh.is_closed_consistently_wound(),
            "at {size}"
        );
        assert_eq!(
            classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
            BooleanOperandVerdict::Clean,
            "at {size}"
        );
        check_the_corners(&mesh, size);
    }
}

/// Cut at its corners, the floor's rim takes its round at every size up to the asked one, and each
/// corner is two runs stopped flush with a flat crescent between them.
#[test]
fn the_floor_cut_at_its_corners_has_clean_seams() {
    check_the_cut_floor(&[0.5, 1.0, 1.8]);
}

/// The same from the asked size up, where the corner caps' faired patch leaves the part and the rim cut
/// without seams is refused.
#[test]
fn the_floor_cut_at_its_corners_has_clean_seams_at_two_and_over() {
    check_the_cut_floor(&[2.0, 2.4]);
}

/// Where a corner takes no seam the rim gets none: at 4 the bore's corner at +y has none that fits.
/// A build that runs out of work is no answer either, and only a cancel is passed on.
#[test]
fn a_floor_with_a_corner_that_takes_no_seam_is_not_cut() {
    let rim = floor_rim(&slot_mount());
    let limit = WorkBudget::default_limit(rim.indices.len() as i32);
    let go_on = CancelToken::new();
    assert!(matches!(seamed(&rim, 4.0, limit, &go_on), Ok(None)));
    assert!(matches!(seamed(&rim, 2.0, 1, &go_on), Ok(None)));

    let cancelled = CancelToken::new();
    cancelled.cancel();
    assert!(matches!(
        seamed(&rim, 2.0, limit, &cancelled),
        Err(LevelLineRouteError::Cancelled)
    ));
}

/// The floor on the hub's other side, at +x.
pub(super) const OTHER_FLOOR: &str = "other_slot_floor";

/// The part with a pick of the floor at +x beside its own: the same face, across x = 0.
pub(super) fn with_both_floors() -> SlotMount {
    let mut part = slot_mount();
    let mut pick = serde_json::to_value(&part.picks["slot_floor"]).expect("a pick is plain data");
    for at in ["AnchorMidpoint", "AnchorDirection", "AnchorNormal1"] {
        let x = pick[at]["X"].as_f64().expect("an anchor has an x");
        pick[at]["X"] = serde_json::json!(-x);
    }
    let pick = serde_json::from_value(pick).expect("still a pick");
    part.picks.insert(OTHER_FLOOR.to_string(), pick);
    part
}

/// The part across x = 0, where the corners of the floor at +x are measured.
fn across(mesh: &Mesh) -> Mesh {
    let vertices: Vec<f64> = (mesh.vertices.iter())
        .flat_map(|v| [-f64::from(v.x), f64::from(v.y), f64::from(v.z)])
        .collect();
    let faces: Vec<i32> = (mesh.faces.iter())
        .flat_map(|f| [f.v0, f.v2, f.v1])
        .collect();
    Mesh::from_arrays(&vertices, &faces)
}

/// Both floors as they are asked for: each corner is two runs stopped flush with a flat crescent
/// between them.
#[test]
fn the_slot_floors_corners_are_clean() {
    let part = with_both_floors();
    check_the_corners(&sound_fillet(&part, "slot_floor", part.size), part.size);
    let other = sound_fillet(&part, OTHER_FLOOR, part.size);
    check_the_corners(&across(&other), part.size);
}

/// A rim that takes no seam does not cost another its own: the floor at 4, whose bore corner at +y takes
/// none, picked with the tread of a plain staircase standing beside the hub. The tread is seamed as it is
/// alone, whichever is picked first, and the floor is still filleted.
#[test]
fn a_rim_that_takes_no_seam_costs_another_none() {
    const SIZE: f64 = 4.0;
    let steps = stairs(20.0, 30.0);
    let away = 200.0;
    let mut part = slot_mount();
    let hub = part.vertices.len() as i32 / 3;
    let beside = steps.mesh();
    for v in &beside.vertices {
        part.vertices
            .extend([f64::from(v.x) + away, f64::from(v.y), f64::from(v.z)]);
    }
    for f in beside.faces.iter() {
        part.faces.extend([f.v0, f.v1, f.v2].map(|v| v + hub));
    }
    let mut tread = steps.tread(2);
    tread.anchor_midpoint.x += away;
    tread.anchor_plane_distance1 -= away;
    part.picks.insert("tread".to_string(), tread);

    for picks in [["slot_floor", "tread"], ["tread", "slot_floor"]] {
        let mesh = sound(
            &picks.join(" and "),
            fillet_with(&part, &picks, SIZE, |_| {}),
        );
        let off = off_a_stairs_corners(&steps, &mesh, away, 2, SIZE);
        assert!(off.iter().all(|&turn| turn < SEGMENT), "{picks:?}: {off:?}");
        let floor = Vector3::new(-(HUB - SIZE), 0.0, FLOOR);
        assert!(
            mesh.vertices
                .iter()
                .any(|&v| (Vector3::from_vector3_float(v) - floor).length() < SIZE),
            "{picks:?}: the floor has its round"
        );
    }
}

/// A floor from half a millimetre to four: four clean corners at every size but the last, where the
/// bore's corner at +y takes no seam and the rim keeps the one-chain blend, to the last bit. That blend
/// is folded at the corners and is not the shape owed: it is pinned so that a rim without its seams is
/// left as it was, and a seam there would replace it.
fn check_the_sweep(pick: &str, one_chain_at_four: &str) {
    let part = with_both_floors();
    for size in [0.5, 1.0, 1.3, 1.6, 2.4, 3.0, 3.5] {
        let mesh = sound_fillet(&part, pick, size);
        let mesh = if pick == OTHER_FLOOR {
            across(&mesh)
        } else {
            mesh
        };
        check_the_corners(&mesh, size);
    }
    assert_eq!(
        digest(&sound_fillet(&part, pick, 4.0)),
        one_chain_at_four,
        "{pick}"
    );
}

#[test]
fn the_slot_floor_is_seamed_at_all_four_corners_or_at_none() {
    check_the_sweep("slot_floor", "d957f5b2f583334c");
}

#[test]
fn the_other_slot_floor_is_seamed_at_all_four_corners_or_at_none() {
    check_the_sweep(OTHER_FLOOR, "4069ac9e62ccf828");
}
