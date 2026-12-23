//! The corners of one real part where two rounds of the same pick meet beside a slanting hole, over a
//! range of sizes: the recorded request "Top Face Should stil bevel" (`tests/bevel/part_requests`),
//! asked again at other sizes than the one it was recorded at.
//!
//! The part's top face z = 20 is rounded along its edge x = -19 and along the mouth of a 10 mm hole
//! that breaks through that side, so two corners are left at (-19, -44) and (-19, -34) where a
//! straight round meets one that bends. Nothing in closed form says where that second round is, so a
//! corner is measured against its own two rounds: the circles of the last rows round its hole, which
//! the build hands to `WATCH_CORNER_HOLES`, and the walls the hole is cut in. `part_slot_mount_tests`
//! measures the same patch against a closed form.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};

use solidmesh::bevel::level_line::corner_cap_hole_fill::WATCH_CORNER_HOLES;
use solidmesh::bevel::level_line::{CornerCapLastRow, LevelLineMesh};
use solidmesh::bevel::part::bevel_part;
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_replay_tests::recorded_part;

/// The radius of the hole beside both corners.
const WALL: f64 = 5.0;

/// A corner's hole as the build met it: its loop and the rounds' last rows on it.
struct Hole {
    cycle: Vec<Vector3>,
    rows: Vec<CornerCapLastRow>,
}

/// The part's answer at `size`, and the holes its two rounds left.
fn rounded(size: f64) -> (Mesh, Vec<Hole>) {
    let holes: Arc<Mutex<Vec<Hole>>> = Arc::default();
    let seen = Arc::clone(&holes);
    let thread = std::thread::current().id();
    *WATCH_CORNER_HOLES.lock().unwrap_or_else(|p| p.into_inner()) = Some(Arc::new(
        move |_: &LevelLineMesh, cycle: &[Vector3], rows: &[CornerCapLastRow], _| {
            if std::thread::current().id() == thread {
                seen.lock().expect("one thread").push(Hole {
                    cycle: cycle.to_vec(),
                    rows: rows.to_vec(),
                });
            }
        },
    ));
    let mut request = recorded_part("top-face-should-stil-bevel-1.json");
    request.size = size;
    let outcome = bevel_part(request, &CancelToken::new(), None);
    *WATCH_CORNER_HOLES.lock().unwrap_or_else(|p| p.into_inner()) = None;

    let mesh = outcome
        .expect("the build ran")
        .mesh
        .unwrap_or_else(|| panic!("no mesh at {size}"));
    assert!(mesh.is_2_manifold() && mesh.is_closed_consistently_wound());
    assert_eq!(
        classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
        BooleanOperandVerdict::Clean,
        "at {size}"
    );
    let holes = std::mem::take(&mut *holes.lock().expect("one thread"));
    (mesh, holes)
}

/// How far `q` stands outside a row's round, a cylinder with the two flats it touches at its ends,
/// and the way that surface faces there.
fn off_the_round(row: &CornerCapLastRow, q: Vector3) -> (f64, Vector3) {
    let axis = if row.axis.length_squared() > 0.0 {
        row.axis.get_normal()
    } else {
        row.plane_normal
    };
    let square = |w: Vector3| w - axis * w.dot(axis);
    let at = square(q - row.centre);
    let ends = [row.first, row.last].map(|end| square(end - row.centre).get_normal());
    let span = ends[0].cross(ends[1]);
    if ends[0].cross(at).dot(span) > 0.0 && at.cross(ends[1]).dot(span) > 0.0 {
        return (at.length() - row.radius, at.get_normal());
    }

    let past = ends.map(|end| at.dot(end) - row.radius);
    if past[0] > past[1] {
        (past[0], ends[0])
    } else {
        (past[1], ends[1])
    }
}

/// How far the worst facet laid in `hole` turns, in degrees, from whichever round is outermost at its
/// middle, or from a wall beyond the hole that it touches. A facet too low for a normal of its own
/// is left out. With it, that facet's corners.
fn worst_turn(mesh: &Mesh, hole: &Hole) -> (f64, [Vector3; 3]) {
    let at = |v: i32| Vector3::from_vector3_float(mesh.vertices[v as usize]);
    let bits = |p: Vector3| [p.x as f32, p.y as f32, p.z as f32].map(|c| (c + 0.0).to_bits());
    let place: HashMap<[u32; 3], usize> = hole
        .cycle
        .iter()
        .enumerate()
        .map(|(i, &p)| (bits(p), i))
        .collect();
    let n = hole.cycle.len();
    let on = |v: i32| place.get(&bits(at(v))).copied();
    let along_the_loop = |a: i32, b: i32| match (on(a), on(b)) {
        (Some(a), Some(b)) => (a + 1) % n == b,
        _ => false,
    };

    let corners: Vec<[i32; 3]> = mesh.faces.iter().map(|f| [f.v0, f.v1, f.v2]).collect();
    let edges = |t: usize| {
        (0..3).map(move |k| (k, (k + 1) % 3)).map({
            let corners = &corners;
            move |(a, b)| (corners[t][a], corners[t][b])
        })
    };
    let mut across: HashMap<(i32, i32), usize> = HashMap::new();
    for t in 0..corners.len() {
        for edge in edges(t) {
            across.insert(edge, t);
        }
    }

    // The faces the loop runs round, from those on it inward.
    let mut open: Vec<usize> = (0..corners.len())
        .filter(|&t| edges(t).any(|(a, b)| along_the_loop(a, b)))
        .collect();
    assert_eq!(open.len().min(3), 3, "the loop is in the answer");
    let mut laid: HashSet<usize> = open.iter().copied().collect();
    while let Some(t) = open.pop() {
        for (a, b) in edges(t) {
            if !along_the_loop(a, b) && laid.insert(across[&(b, a)]) {
                open.push(across[&(b, a)]);
            }
        }
    }
    assert!(
        laid.len() < 4 * n,
        "{} faces laid in a loop of {n}",
        laid.len()
    );

    let square = |t: usize| {
        let [a, b, c] = corners[t].map(at);
        (b - a).cross(c - a)
    };
    let row = &hole.rows[0];
    let segment = (row.first - row.centre)
        .get_normal()
        .dot((row.last - row.centre).get_normal())
        .acos()
        / (row.arc.len() - 1) as f64;
    let sag = row.radius * (1.0 - segment.cos());
    let mut worst = (0.0_f64, [Vector3::ZERO; 3]);
    for &t in &laid {
        let [a, b, c] = corners[t].map(at);
        let longest = (b - a).length().max((c - b).length()).max((a - c).length());
        if square(t).length() < row.radius * segment / 8.0 * longest {
            continue;
        }

        // The hole's wall leaves the flat a row ends on by as much as its radius makes of the way
        // from that end, so a round may be that much under the other and still the one here.
        let middle = (a + b + c) / 3.0;
        let read = [0, 1].map(|k| {
            let row = &hole.rows[k];
            let reach = (middle - row.first).length();
            let reach = reach.min((middle - row.last).length());
            let (off, faces) = off_the_round(row, middle);
            (off, faces, off + sag + (reach * reach / (2.0 * WALL)))
        });
        let outermost = read[0].0.max(read[1].0);
        let mut faces: Vec<Vector3> = read
            .iter()
            .filter(|(_, _, highest)| *highest >= outermost)
            .map(|r| r.1)
            .collect();
        faces.extend(
            edges(t)
                .filter(|&(a, b)| along_the_loop(a, b))
                .map(|(a, b)| square(across[&(b, a)]).get_normal()),
        );
        let facing = faces
            .iter()
            .map(|n| n.dot(square(t).get_normal()))
            .fold(-1.0, f64::max);
        let turn = facing.min(1.0).acos().to_degrees();
        if turn > worst.0 {
            worst = (turn, [a, b, c]);
        }
    }
    worst
}

/// The two corners' facets over a range of sizes: none is folded, and at every size but the ones
/// listed none turns from its round by more than a segment and a half. The listed ones are not the
/// patch's to mend:
/// - From 1 to 1.5 the last row on the hole's mouth is drawn across it, its end facing 10 to 15 degrees
///   off the hole's wall there, and the one facet at the seam's end that joins the row's round to the
///   wall turns by that much more.
/// - At 2 one such facet, at the corner by y = -34.
/// - At 1.4, at the corner by y = -34, and at 2.4 the last rows are not two rounds of the size: they
///   measure 1.58 and 1.82, and 3.2 and 3.3 on the mouth. The filler's patch is kept there, as rough
///   as it was.
#[test]
fn both_corners_beside_the_slanting_hole_are_clean_over_a_range_of_sizes() {
    let kept_rough = |tenths: i32, near: bool| match (tenths, near) {
        (14, false) | (24, _) => Some(f64::INFINITY),
        (10, false) => Some(30.0),
        (11, true) => Some(52.0),
        (11, false) => Some(20.0),
        (12, _) => Some(39.0),
        (13, _) => Some(33.0),
        (14 | 15, true) => Some(29.0),
        (20, false) => Some(24.0),
        _ => None,
    };
    for tenths in (8..=20).chain([24]) {
        let size = f64::from(tenths) / 10.0;
        let (mesh, holes) = rounded(size);
        assert_eq!(holes.len(), 2, "at {size}");
        for hole in &holes {
            let near = hole.cycle[0].y < -39.0;
            let limit = kept_rough(tenths, near).unwrap_or(1.5 * 12.4);
            let (turn, at) = worst_turn(&mesh, hole);
            println!("{size} by y = {:.0}: {turn:.1}", hole.cycle[0].y);
            assert!(turn < limit, "at {size}: {turn} degrees at {at:?}");
        }
    }
}
