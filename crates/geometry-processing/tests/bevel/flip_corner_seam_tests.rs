//! The patch a corner hole between a cove and a round is filled with
//! (`flip_corner_seam::between_the_runs`), read on hand-made holes with the slot's two corners: a
//! picked floor z = 0 whose rim runs along a wall (a cove) and turns, by 107 or 53 degrees, onto
//! the edge of a drum's side, bulging or hollow, drawn in facets of 3 degrees (a round).
//! `part/part_slot_floor_seam_tests.rs` reads the same patch on a real part.

use std::collections::HashMap;

use solidmesh::bevel::level_line::flip_corner_seam::between_the_runs;
use solidmesh::bevel::level_line::{CornerCapLastRow, HoleFillResult, LevelLineMesh};
use solidmesh_math::Vector3;

const SIZE: f64 = 2.0;
const SEGMENTS: usize = 8;
/// The drum's facets, in degrees.
const FACET: f64 = 3.0;
/// The wall the cove stands against: y = -12, the floor at y > -12.
const WALL: f64 = -12.0;

/// A drum about the Z axis: outside it the floor ends (`side` 1, the part within) or inside it
/// (`side` -1, a bore).
#[derive(Clone, Copy)]
struct Drum {
    radius: f64,
    side: f64,
}

/// The corners' inside angles are 107 and 53 degrees.
const BULGING: Drum = Drum {
    radius: 40.0,
    side: 1.0,
};
const HOLLOW: Drum = Drum {
    radius: 20.0,
    side: -1.0,
};

/// A corner's hole: its loop, which starts at the corner, the rows on it and the two chains.
struct Hole {
    points: Vec<Vector3>,
    rows: Vec<CornerCapLastRow>,
    chains: [Vec<Vector3>; 2],
    /// Where the runs' rails cross on the floor.
    crossing: Vector3,
}

impl Drum {
    /// The point `turn` degrees round from -x toward +y, `out` from the axis, at height z.
    fn at(self, turn: f64, out: f64, z: f64) -> Vector3 {
        let angle = turn.to_radians();
        Vector3::new(-out * angle.cos(), out * angle.sin(), z)
    }

    /// The turn at which a circle `out` from the axis is at `y`.
    fn turn_at(out: f64, y: f64) -> f64 {
        (y / out).asin().to_degrees()
    }

    fn hole(self) -> Hole {
        let first = Self::turn_at(self.radius, WALL);
        let corner = self.at(first, self.radius, 0.0);
        let ball = self.radius - (self.side * SIZE);
        let crossing = self.at(Self::turn_at(ball, WALL + SIZE), ball, 0.0);
        let at_height = |p: Vector3, z: f64| Vector3::new(p.x, p.y, z);

        // The two chains from the corner on: along the wall, and round the drum's edge by facets.
        let away = Vector3::new(self.side, 0.0, 0.0);
        let wall = vec![corner, corner + (away * 3.0), corner + (away * 12.0)];
        let edge: Vec<Vector3> = (0..12)
            .map(|k| self.at(first + (FACET * k as f64), self.radius, 0.0))
            .collect();

        // How far each arc point stands off the end the rows share, across the floor and off it.
        let arc: Vec<(f64, f64)> = (0..=SEGMENTS)
            .map(|s| {
                let angle = std::f64::consts::FRAC_PI_2 * s as f64 / SEGMENTS as f64;
                (SIZE * angle.sin(), SIZE * (1.0 - angle.cos()))
            })
            .collect();

        // Round the loop: up the corner's edge, along the wall to the cove's row and down it to
        // the crossing.
        let mut points = vec![
            corner,
            at_height(corner, 0.5 * SIZE),
            at_height(corner, SIZE),
        ];
        for x in [0.3, 0.31, 1.0] {
            points.push(Vector3::new(
                corner.x + ((crossing.x - corner.x) * x),
                WALL,
                SIZE,
            ));
        }
        for &(across, up) in arc[..SEGMENTS].iter().rev() {
            points.push(Vector3::new(crossing.x, WALL + SIZE - across, up));
        }
        let shared = points.len() - 1;
        let cove: Vec<usize> = (0..=SEGMENTS).map(|s| shared - s).collect();

        // Down the round's row, which stands square to the facet its far end is on, and back along
        // the drum's side, with a stray point just past each joint, as a cut wall carries.
        let (facet, foot) = (0..edge.len() - 1)
            .find_map(|k| {
                let along = edge[k + 1] - edge[k];
                let part = (crossing - edge[k]).dot(along) / along.length_squared();
                (0.0..=1.0)
                    .contains(&part)
                    .then_some((k, edge[k] + (along * part)))
            })
            .expect("a facet beside the crossing");
        for &(across, down) in &arc[1..] {
            let on = crossing + ((foot - crossing) * (across / SIZE));
            points.push(at_height(on, -down));
        }
        let round: Vec<usize> = (0..=SEGMENTS).map(|s| shared + s).collect();
        for k in (1..=facet).rev() {
            points.push(at_height(edge[k], -SIZE));
            points.push(at_height(edge[k] + ((edge[k - 1] - edge[k]) * 0.01), -SIZE));
        }
        points.push(at_height(corner, -SIZE));

        // Wound so the patch faces out of the part: the bore's corner is the bulging one's mirror.
        let n = points.len();
        let turned = |i: usize| if self.side > 0.0 { i } else { (n - i) % n };
        if self.side < 0.0 {
            points[1..].reverse();
        }
        let mesh = LevelLineMesh::from_triangles(&points, &[], None).expect("builds");
        let row = |arc: Vec<usize>, chain_point, concave| {
            let arc = arc.into_iter().map(|i| turned(i) as i32).collect();
            CornerCapLastRow::new(arc, chain_point, &mesh, concave, Vector3::ZERO)
        };
        let rows = vec![
            row(cove, Vector3::new(crossing.x, WALL, 0.0), true),
            row(round, foot, false),
        ];
        Hole {
            points,
            rows,
            chains: [wall, edge],
            crossing,
        }
    }
}

impl Hole {
    fn cycle(&self) -> Vec<i32> {
        (0..self.points.len() as i32).collect()
    }

    fn patch(&self) -> Option<HoleFillResult> {
        between_the_runs(
            &self.cycle(),
            &self.points,
            0,
            &self.rows,
            [&self.chains[0], &self.chains[1]],
        )
    }

    /// The unit normal of the plane both runs stop on.
    fn seam(&self) -> Vector3 {
        Vector3::new(0.0, 0.0, 1.0)
            .cross(self.crossing - self.points[0])
            .get_normal()
    }
}

/// The patch closes the hole: every loop edge has one triangle, run the loop's way, and every edge
/// inside it has two, run opposite ways.
fn check_it_closes(hole: &Hole, patch: &HoleFillResult) {
    let n = hole.points.len() as i32;
    let mut runs: HashMap<(i32, i32), i32> = HashMap::new();
    for t in &patch.triangles {
        for edge in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            *runs.entry(edge).or_default() += 1;
        }
    }
    for i in 0..n {
        assert_eq!(runs.remove(&(i, (i + 1) % n)), Some(1), "loop edge {i}");
    }
    for (&(a, b), &count) in &runs {
        assert_eq!((count, runs.get(&(b, a))), (1, Some(&1)), "edge {a}-{b}");
    }
}

/// Every new vertex is on the plane and on its run, every facet faces as the cove, the round or the
/// plane under it does, and the plane shows the way the part's outside is.
fn check_it_lies_on_the_ideal(drum: Drum, hole: &Hole, patch: &HoleFillResult) {
    let seam = hole.seam();
    let ball = drum.radius - (drum.side * SIZE);
    // How far off the cove and the round, and the way each faces there.
    let cove = |p: Vector3| {
        let w = Vector3::new(0.0, p.y - (WALL + SIZE), p.z - SIZE);
        (SIZE - w.length(), w.get_normal() * -1.0)
    };
    let round = |p: Vector3| {
        let out = p.x.hypot(p.y);
        let w = Vector3::new(p.x / out, p.y / out, 0.0) * (out - ball);
        let w = Vector3::new(w.x, w.y, p.z + SIZE);
        (w.length() - SIZE, w.get_normal())
    };
    // The chord of a 3 degree facet stands this far inside its circle.
    let sag = drum.radius * (1.0 - (FACET / 2.0).to_radians().cos());
    let n = hole.points.len();
    for &q in &patch.vertices[n..] {
        let off = cove(q).0.abs().min(round(q).0.abs());
        assert!(off < 1.2 * sag, "{q:?} is {off} off both runs");
    }

    let mut on_the_seam = 0;
    for t in &patch.triangles {
        let [a, b, c] = [t.a, t.b, t.c].map(|v| patch.vertices[v as usize]);
        let square = (b - a).cross(c - a);
        let middle = (a + b + c) / 3.0;
        let longest = (b - a).length().max((c - b).length()).max((a - c).length());
        if square.length() < 0.01 * SIZE * longest {
            continue;
        }

        let flat = [a, b, c]
            .iter()
            .all(|p| (*p - hole.points[0]).dot(seam).abs() < 1e-9);
        let facing = square.get_normal();
        let ideal = if flat {
            on_the_seam += 1;
            // Out of the part, which is under the cove here: away from the cove's side.
            let to_the_cove = hole.chains[0][1] - hole.points[0];
            seam * (-seam.dot(to_the_cove).signum())
        } else if middle.z > 0.0 {
            cove(middle).1
        } else {
            round(middle).1
        };
        let turn = facing.dot(ideal).clamp(-1.0, 1.0).acos().to_degrees();
        assert!(turn < 11.25, "{turn} off its surface at {middle:?}");
    }
    assert!(on_the_seam >= SEGMENTS, "{on_the_seam} facets on the plane");
}

#[test]
fn a_cove_and_a_round_stop_flush_on_one_plane() {
    for drum in [BULGING, HOLLOW] {
        let hole = drum.hole();
        let patch = hole.patch().expect("a patch");
        check_it_closes(&hole, &patch);
        check_it_lies_on_the_ideal(drum, &hole, &patch);
    }
}

/// The facets do not depend on which row comes first or which way the loop runs.
#[test]
fn the_rows_are_read_in_either_order_and_either_way_round() {
    let facets = |hole: &Hole, flip: bool| {
        let patch = hole.patch().expect("a patch");
        check_it_closes(hole, &patch);
        let bits = |v: i32| {
            let p = patch.vertices[v as usize];
            // Two ways round the same arithmetic may differ in the last bits.
            [p.x, p.y, p.z].map(|c| (c * 1e9).round() as i64)
        };
        let mut facets: Vec<[[i64; 3]; 3]> = patch
            .triangles
            .iter()
            .map(|t| {
                let mut corners = [t.a, t.b, t.c].map(bits);
                if flip {
                    corners.swap(1, 2);
                }
                let first = (0..3).min_by_key(|&i| corners[i]).expect("three");
                corners.rotate_left(first);
                corners
            })
            .collect();
        facets.sort_unstable();
        facets
    };
    for drum in [BULGING, HOLLOW] {
        let as_made = facets(&drum.hole(), false);

        let mut other_first = drum.hole();
        other_first.rows.reverse();
        other_first.chains.reverse();
        assert!(facets(&other_first, false) == as_made, "the rows' order");

        let mut other_way = drum.hole();
        let n = other_way.points.len() as i32;
        other_way.points[1..].reverse();
        for row in &mut other_way.rows {
            row.arc.iter_mut().for_each(|v| *v = (n - *v) % n);
        }
        assert!(facets(&other_way, true) == as_made, "the loop's direction");
    }
}

/// A corner whose edge leans out of the plane through it and the rails' crossing has no one plane
/// to stop on.
#[test]
fn a_corner_that_is_not_on_one_plane_is_left() {
    let mut hole = HOLLOW.hole();
    let off = hole.seam() * 0.01;
    let corner = hole.points[0];
    let above = hole
        .points
        .iter()
        .position(|p| (*p - corner).length() == 0.5 * SIZE)
        .expect("the corner's edge has a middle");
    hole.points[above] += off;
    assert!(hole.patch().is_none());
}

/// Two coves are a blend's corner, and so are two rounds.
#[test]
fn rows_that_are_not_a_cove_and_a_round_are_left() {
    let mut hole = BULGING.hole();
    hole.rows[1].concave = true;
    assert!(hole.patch().is_none());
    hole.rows[0].concave = false;
    hole.rows[1].concave = false;
    assert!(hole.patch().is_none());
}

/// A rim that leaves the wall's rail before the corner's edge is cut by something else.
#[test]
fn a_rim_that_leaves_the_rail_is_left() {
    let mut hole = BULGING.hole();
    hole.points[4].z += 0.05;
    assert!(hole.patch().is_none());
}
