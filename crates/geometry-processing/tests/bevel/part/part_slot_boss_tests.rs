//! Two picks with room for only one, each of which builds by itself: the slot floor of the slotted hub
//! (`part_slot_mount_tests.rs` says what the part is) with an edge of a box boss that stands on the hub's
//! top and hangs out over the floor, and a stair's tread with the root of the riser behind it, round a
//! post. A rim may build by itself only with a seam at each cove-to-round corner (`rims_to_seam`), or
//! folded there without; neither may cost the edge picked beside it the round it can have.

use std::collections::HashMap;
use std::sync::Arc;

use solidmesh::bevel::level_line::level_line_routing::{
    stop_the_second_half, take_what_stops_the_second_half, PlantedStop,
};
use solidmesh::bevel::level_line::plain_readings::read_plainly;
use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartError,
    BevelPartOutcome, BevelPartRequest,
};
use solidmesh::topology::BevelSelectionKind::{FaceGroup, TangentChain};
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::csg::csg_operations::union;
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_slot_mount_tests::slot_mount;

/// The hub's top, where the boss stands, and the slot's wall it hangs out from.
const TOP: f64 = 60.0;
const WALL: f64 = 12.0;

/// The hub with a boss from y = `front`, over the slot, to y = 20, and from `under` to z = 68.
pub(super) struct WithABoss {
    pub(super) mesh: Arc<Mesh>,
    pub(super) floor: BevelEdgeGroup,
    front: f64,
    under: f64,
}

impl WithABoss {
    pub(super) fn new(front: f64, under: f64) -> Self {
        let hub = slot_mount();
        let mesh = joined(
            &Mesh::from_arrays(&hub.vertices, &hub.faces),
            &a_box([-34.0, front, under], [-26.0, 20.0, 68.0]),
        );
        WithABoss {
            mesh: Arc::new(mesh),
            floor: hub.picks["slot_floor"].clone(),
            front,
            under,
        }
    }

    fn pick(&self, kind: BevelSelectionKind, at: Vector3, normal: Vector3) -> BevelEdgeGroup {
        pick_on(&self.mesh, kind, at, normal)
    }

    /// The boss's root on the hub's top, by its edge at the back, or by the one at its side.
    pub(super) fn root(&self, at_the_side: bool) -> BevelEdgeGroup {
        let at = if at_the_side {
            Vector3::new(-26.0, 16.0, TOP)
        } else {
            Vector3::new(-30.0, 20.0, TOP)
        };
        self.pick(TangentChain, at, Vector3::new(0.0, 0.0, 1.0))
    }

    /// The edge the boss's underside meets the slot's wall in.
    fn underside_edge(&self) -> BevelEdgeGroup {
        let at = Vector3::new(-30.0, WALL, self.under);
        self.pick(TangentChain, at, Vector3::new(0.0, -1.0, 0.0))
    }

    /// The whole rim of the boss's underside.
    fn underside(&self) -> BevelEdgeGroup {
        let at = Vector3::new(-30.0, self.front, self.under);
        self.pick(FaceGroup, at, Vector3::new(0.0, 0.0, -1.0))
    }

    /// The whole rim of the boss's side at x = -26.
    fn side(&self) -> BevelEdgeGroup {
        let at = Vector3::new(-26.0, self.front, 61.5);
        self.pick(FaceGroup, at, Vector3::new(1.0, 0.0, 0.0))
    }

    /// The floor and `other` filleted at `size` as one pick, in both orders: whether the floor and
    /// whether `other` was built, the same either way.
    fn beside_the_floor(&self, other: &BevelEdgeGroup, size: f64) -> [bool; 2] {
        let floor_first = built(&self.mesh, [&self.floor, other], size);
        let [last, floor] = built(&self.mesh, [other, &self.floor], size);
        assert_eq!(
            floor_first,
            [floor, last],
            "the order of the pick, at {size}"
        );
        floor_first
    }
}

/// `picks` filleted at `size` as one pick of `mesh`.
fn filleted(
    mesh: &Arc<Mesh>,
    picks: &[&BevelEdgeGroup],
    size: f64,
) -> Result<BevelPartOutcome, BevelPartError> {
    let picks = picks.iter().map(|&pick| pick.clone()).collect();
    let mut request = BevelPartRequest::new(Some(mesh.clone()), picks, size, 8, true, 20.0);
    // What is built is asked here, not the size a refused pick is offered, whose search is long.
    request.size_search_budget_ms = 1;
    let options = BevelOptions {
        geometry: BevelGeometry::Fitted,
        intersection: BevelIntersection::AllowCrest,
    };
    bevel_part_with_options(request, options, &CancelToken::new(), None)
}

/// Which of `picks` were built, filleted at `size` as one pick of `mesh`; the part closed and free of
/// itself wherever either was.
fn built(mesh: &Arc<Mesh>, picks: [&BevelEdgeGroup; 2], size: f64) -> [bool; 2] {
    let outcome = filleted(mesh, &picks, size).expect("the build ran");
    which_built(&outcome)
}

fn which_built(outcome: &BevelPartOutcome) -> [bool; 2] {
    let built = [0, 1].map(|pick| {
        let row = outcome.group_results[pick].as_ref();
        row.expect("a row for each pick").failure.is_none()
    });
    assert_eq!(outcome.mesh.is_some(), built[0] || built[1]);
    if let Some(mesh) = &outcome.mesh {
        assert!(mesh.is_2_manifold() && mesh.is_closed_consistently_wound());
        assert_eq!(
            classify_boolean_operand(mesh, Matrix4X4::IDENTITY, false),
            BooleanOperandVerdict::Clean
        );
    }
    built
}

/// A box from `from` to `to`.
pub(super) fn a_box(from: [f64; 3], to: [f64; 3]) -> Mesh {
    let mut corners = Vec::new();
    for z in [from[2], to[2]] {
        for (x, y) in [
            (from[0], from[1]),
            (to[0], from[1]),
            (to[0], to[1]),
            (from[0], to[1]),
        ] {
            corners.extend([x, y, z]);
        }
    }
    #[rustfmt::skip]
    let faces = [
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
        1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7,
    ];
    Mesh::from_arrays(&corners, &faces)
}

fn joined(one: &Mesh, other: &Mesh) -> Mesh {
    union(one, other, &CancelToken::new()).expect("the two join")
}

/// The pick by the edge of `mesh` nearest `at` that a face looking along `normal` ends on.
pub(super) fn pick_on(
    mesh: &Mesh,
    kind: BevelSelectionKind,
    at: Vector3,
    normal: Vector3,
) -> BevelEdgeGroup {
    let place = |v: i32| Vector3::from_vector3_float(mesh.vertices[v as usize]);
    let mut faces_on: HashMap<(i32, i32), Vec<Vector3>> = HashMap::new();
    for face in mesh.faces.iter() {
        let [a, b, c] = [face.v0, face.v1, face.v2].map(place);
        let out = (b - a).cross(c - a).get_normal();
        for (u, w) in [(face.v0, face.v1), (face.v1, face.v2), (face.v2, face.v0)] {
            faces_on.entry((u.min(w), u.max(w))).or_default().push(out);
        }
    }
    let (_, (u, w), one, other) = faces_on
        .into_iter()
        .filter(|(_, out)| out.len() == 2 && out[0].dot(out[1]) < 0.9)
        .filter_map(|(edge, out)| {
            let first = usize::from(out[1].dot(normal) > out[0].dot(normal));
            let middle = (place(edge.0) + place(edge.1)) / 2.0;
            (out[first].dot(normal) > 0.99)
                .then(|| ((middle - at).length(), edge, out[first], out[1 - first]))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
        .expect("an edge there");
    let middle = (place(u) + place(w)) / 2.0;
    BevelEdgeGroup {
        selection_kind: kind,
        anchor_midpoint: middle,
        anchor_direction: (place(w) - place(u)).get_normal(),
        anchor_normal0: one,
        anchor_plane_distance0: one.dot(middle),
        anchor_normal1: other,
        anchor_plane_distance1: other.dot(middle),
        ..BevelEdgeGroup::default()
    }
}

/// The floor builds by itself with its seams, and leaves the boss's root no room it can read; the root
/// first and the floor on what that leaves builds both.
#[test]
fn a_bosss_root_is_rounded_with_the_slot_floor() {
    for (front, at_the_side) in [(8.0, false), (11.0, false), (11.0, true)] {
        let part = WithABoss::new(front, 55.0);
        let built = part.beside_the_floor(&part.root(at_the_side), 1.0);
        assert_eq!(built, [true, true], "a boss from y = {front}");
    }
}

/// The floor is built after the root, on the part that left. Where that stops at a fault, the floor alone
/// is what that pass came to, by its seams; those still count as a refinement, so the pick is built plainly
/// too, which rounds both, and that part is the answer. A cancel stops the pick.
#[test]
fn a_fault_in_the_second_half_costs_no_group_its_plain_round() {
    let part = WithABoss::new(8.0, 55.0);
    let root = part.root(false);
    let both = || filleted(&part.mesh, &[&part.floor, &root], 1.0);
    assert_eq!(which_built(&both().expect("it builds")), [true, true]);
    let plainly = read_plainly();
    let plain = both().expect("it builds");
    drop(plainly);
    assert_eq!(which_built(&plain), [true, true]);

    stop_the_second_half(Some(PlantedStop::Fault));
    let stopped = both().expect("a fault there leaves an answer");
    assert_eq!(take_what_stops_the_second_half(), None, "it was reached");
    assert_eq!(which_built(&stopped), [true, true]);
    let (stopped, plain) = (stopped.mesh.expect("a part"), plain.mesh.expect("a part"));
    assert_eq!(stopped.vertices, plain.vertices);
    assert_eq!(stopped.faces, plain.faces);

    stop_the_second_half(Some(PlantedStop::Cancelled));
    assert!(matches!(both(), Err(BevelPartError::Cancelled)));
}

/// The edge under the boss and the floor's cove below it need more than the wall between them. The edge
/// builds on the plain readings and the floor only with its corners refined, so whatever becomes of the
/// floor the edge is rounded.
fn the_edge_under_the_boss_is_rounded(part: &WithABoss, sizes: &[f64]) {
    for &size in sizes {
        let built = part.beside_the_floor(&part.underside_edge(), size);
        assert!(built[1], "the edge at {size}");
    }
}

#[test]
fn the_edge_under_the_boss_is_rounded_beside_the_floor_at_2_5_mm() {
    the_edge_under_the_boss_is_rounded(&WithABoss::new(6.0, 55.0), &[2.5]);
}

#[test]
fn the_edge_under_the_boss_is_rounded_beside_the_floor_at_3_mm() {
    the_edge_under_the_boss_is_rounded(&WithABoss::new(6.0, 55.0), &[3.0]);
}

#[test]
fn the_edge_under_the_boss_is_rounded_beside_the_floor_at_3_5_mm() {
    the_edge_under_the_boss_is_rounded(&WithABoss::new(6.0, 55.0), &[3.5]);
}

#[test]
fn the_edge_under_the_boss_is_rounded_beside_the_floor_at_4_mm() {
    the_edge_under_the_boss_is_rounded(&WithABoss::new(6.0, 55.0), &[4.0]);
}

#[test]
fn the_edge_under_a_higher_boss_is_rounded_beside_the_floor() {
    the_edge_under_the_boss_is_rounded(&WithABoss::new(8.0, 56.0), &[3.0]);
}

/// The rim of the boss's underside, and the rim of its side, which folds more by itself than the floor.
#[test]
fn the_rims_of_the_boss_are_rounded_beside_the_floor() {
    let part = WithABoss::new(6.0, 55.0);
    for rim in [part.underside(), part.side()] {
        assert!(part.beside_the_floor(&rim, 2.5)[1], "the rim at 2.5");
    }
}

/// A stair with a post on its middle tread, the pick of that tread's rim, which runs round the post too,
/// and the pick of the root of the riser behind it, which is one of the tread's own edges.
pub(super) fn a_stair_with_a_post() -> (Arc<Mesh>, BevelEdgeGroup, BevelEdgeGroup) {
    let stair = [20.0, 40.0]
        .iter()
        .fold(a_box([0.0; 3], [60.0, 30.0, 10.0]), |stair, &x| {
            joined(&stair, &a_box([x, 0.0, 5.0], [60.0, 30.0, x / 2.0 + 10.0]))
        });
    let around: Vec<(f64, f64)> = (0..32)
        .map(|k| f64::from(k) * std::f64::consts::TAU / 32.0)
        .map(|turn| (30.0 + 4.0 * turn.cos(), 15.0 + 4.0 * turn.sin()))
        .collect();
    let mut corners = Vec::new();
    for z in [15.0, 40.0] {
        corners.extend(around.iter().flat_map(|&(x, y)| [x, y, z]));
    }
    let mut faces = Vec::new();
    for k in 0..32 {
        let next = (k + 1) % 32;
        faces.extend([k, next, next + 32, k, next + 32, k + 32]);
        if k > 0 && next > 0 {
            faces.extend([0, next, k, 32, k + 32, next + 32]);
        }
    }
    let part = Arc::new(joined(&stair, &Mesh::from_arrays(&corners, &faces)));
    let up = Vector3::new(0.0, 0.0, 1.0);
    let tread = pick_on(&part, FaceGroup, Vector3::new(20.0, 15.0, 20.0), up);
    let root = pick_on(&part, TangentChain, Vector3::new(40.0, 15.0, 20.0), up);
    (part, tread, root)
}

/// At 4 mm there is no room for both round the post: the one picked last is built, and the other is not.
#[test]
fn a_tread_or_its_risers_root_is_rounded_round_a_post() {
    let (part, tread, root) = a_stair_with_a_post();
    let last = [false, true];
    assert_eq!(built(&part, [&tread, &root], 4.0), last, "the riser's root");
    assert_eq!(built(&part, [&root, &tread], 4.0), last, "the tread");
}
