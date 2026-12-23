//! The patch laid between two convex rounds' rows where a side is curved
//! (`corner_strip_patch::between_the_rows`), read on one hand-made corner: a top z = 0, a side x = 0
//! and a wall y = 0, the material at x > 0, y < 0, z < 0, with rounds of 2 on the top's edge along
//! the side and on the side's edge along the wall. The wall's kept face turns away past the corner
//! or lies flat. `part/part_slot_mount_tests.rs` reads the same patch on a real part.

use std::collections::HashMap;

use solidmesh::bevel::level_line::corner_strip_patch::{between_the_rows, in_place_of};
use solidmesh::bevel::level_line::{
    CornerCapLastRow, HoleFillFailure, HoleFillResult, HoleFillTriangle, LevelLineMesh,
};
use solidmesh_math::Vector3;

const RADIUS: f64 = 2.0;
const SEGMENTS: usize = 8;

/// A corner's mesh, its hole's loop and the two rows that end on it.
struct Corner {
    mesh: LevelLineMesh,
    cycle: Vec<i32>,
    rows: Vec<CornerCapLastRow>,
}

/// The corner with its wall's kept face reaching `back` behind the wall at x = 6, and `more` faces
/// of the part besides.
fn corner(back: f64, more: &[[Vector3; 3]]) -> Corner {
    let v = Vector3::new;
    corner_with_rim(&[v(RADIUS, 0.0, 0.0)], v(6.0, -back, -1.0), more)
}

/// The corner whose rim runs from the top's round to the wall's through `rim`: first the sharp corner
/// where the wall meets the top, then down the wall, whose kept faces all reach to `beyond`.
fn corner_with_rim(rim: &[Vector3], beyond: Vector3, more: &[[Vector3; 3]]) -> Corner {
    let v = Vector3::new;
    let on_the_arc = |s: usize| {
        let angle = std::f64::consts::FRAC_PI_2 * s as f64 / SEGMENTS as f64;
        (
            RADIUS - (RADIUS * angle.cos()),
            -RADIUS + (RADIUS * angle.sin()),
        )
    };
    // The loop: up the top's round from the end the rows share, over the sharp corner where the
    // wall meets the top, and back along the wall's round.
    let mut positions = Vec::new();
    for s in 0..=SEGMENTS {
        let (x, z) = on_the_arc(s);
        positions.push(v(x, -RADIUS, z));
    }

    positions.extend(rim);
    for s in (1..=SEGMENTS).rev() {
        let (x, y) = on_the_arc(s);
        positions.push(v(x, y, -RADIUS));
    }

    let count = positions.len() as i32;
    let (top, sharp) = (SEGMENTS as i32, SEGMENTS as i32 + 1);
    let wall = sharp + rim.len() as i32;
    positions.push(v(6.0, -1.0, 0.0));
    positions.push(beyond);
    let mut faces = vec![(sharp, top, count)];
    faces.extend((sharp..wall).map(|i| (i + 1, i, count + 1)));
    for face in more {
        let first = positions.len() as i32;
        positions.extend(face);
        faces.push((first, first + 1, first + 2));
    }

    let mesh = LevelLineMesh::from_triangles(&positions, &faces, None).expect("builds");
    let cycle: Vec<i32> = (0..count).collect();
    let along_the_wall: Vec<i32> = std::iter::once(0).chain((wall..count).rev()).collect();
    let row = |arc: Vec<i32>, chain_point| {
        CornerCapLastRow::new(arc, chain_point, &mesh, false, Vector3::ZERO)
    };
    let rows = vec![
        row((0..=top).collect(), v(0.0, -RADIUS, 0.0)),
        row(along_the_wall, v(0.0, 0.0, -RADIUS)),
    ];
    Corner { mesh, cycle, rows }
}

fn patch(corner: &Corner) -> Option<HoleFillResult> {
    between_the_rows(&corner.mesh, &corner.cycle, &corner.rows)
}

/// How far `p` stands off each round, taken as a whole cylinder.
fn off_the_rounds(p: Vector3) -> (f64, f64) {
    let from = |across: f64| (p.x - RADIUS).hypot(across + RADIUS) - RADIUS;
    (from(p.z), from(p.y))
}

/// The patch closes the hole: every loop edge has one triangle, run the loop's way, and every edge
/// inside it has two, run opposite ways.
fn check_it_closes(corner: &Corner, patch: &HoleFillResult) {
    let n = corner.cycle.len() as i32;
    let mut runs: HashMap<(i32, i32), i32> = HashMap::new();
    for t in &patch.triangles {
        for edge in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            *runs.entry(edge).or_default() += 1;
        }
    }

    for i in 0..n {
        assert_eq!(runs.get(&(i, (i + 1) % n)), Some(&1), "loop edge {i}");
        assert_eq!(runs.get(&((i + 1) % n, i)), None, "loop edge {i} back");
    }

    for (&(a, b), &count) in &runs {
        assert_eq!(count, 1, "edge {a}-{b}");
        let on_the_loop = a < n && b < n && ((a + 1) % n == b || (b + 1) % n == a);
        assert!(on_the_loop || runs.contains_key(&(b, a)), "edge {a}-{b}");
    }
}

/// On a curved wall the hole is closed by the two rounds carried on: every vertex the patch adds is
/// on both, on the seam, and every facet faces outward within a segment of its round.
#[test]
fn two_rounds_on_a_curved_wall_are_carried_on_to_their_seam() {
    let corner = corner(0.3, &[]);
    let patch = patch(&corner).expect("a patch between the rows");
    check_it_closes(&corner, &patch);

    let added = &patch.vertices[corner.cycle.len()..];
    assert!(added.len() >= SEGMENTS - 2, "{} on the seam", added.len());
    for &p in added {
        let (one, other) = off_the_rounds(p);
        assert!(one.abs() < 1e-9 && other.abs() < 1e-9, "{p:?} off the seam");
    }

    let segment = std::f64::consts::FRAC_PI_2 / SEGMENTS as f64;
    for t in &patch.triangles {
        let [a, b, c] = [t.a, t.b, t.c].map(|i| patch.vertices[i as usize]);
        let middle = (a + b + c) / 3.0;
        let of_the_top = Vector3::new(middle.x - RADIUS, 0.0, middle.z + RADIUS).get_normal();
        let of_the_wall = Vector3::new(middle.x - RADIUS, middle.y + RADIUS, 0.0).get_normal();
        let normal = (b - a).cross(c - a).get_normal();
        let facing = normal
            .dot(of_the_top)
            .abs()
            .max(normal.dot(of_the_wall).abs());
        assert!(facing > segment.cos(), "{a:?} {b:?} {c:?} faces {normal:?}");
    }
}

/// The seam ends where the kept part's top and its wall meet, though a rim vertex just down a wall
/// that curves away stands nearer to both rounds: ended there, it would cut the rim's edge up to the
/// top.
#[test]
fn the_seam_ends_where_the_two_sides_meet_between_two_rim_vertices() {
    let v = Vector3::new;
    // The wall is a bore's, of radius 2 about x = 2, y = 2.
    let on_the_bore = |turned: f64, z: f64| {
        let (sine, cosine) = turned.to_radians().sin_cos();
        v(2.0 + (2.0 * sine), 2.0 - (2.0 * cosine), z)
    };
    let sharp = on_the_bore(18.0, 0.0);
    let down = on_the_bore(15.0, -0.05);
    let corner = corner_with_rim(&[sharp, down], on_the_bore(30.0, -1.0), &[]);
    let patch = patch(&corner).expect("a patch between the rows");
    check_it_closes(&corner, &patch);

    let at = |p: Vector3| {
        corner
            .cycle
            .iter()
            .position(|&c| corner.mesh.position(c) == p)
            .expect("on the loop") as i32
    };
    let inner = |a: i32| {
        patch.triangles.iter().any(|t| {
            let own = [t.a, t.b, t.c];
            own.contains(&a) && own.iter().any(|&b| b as usize >= corner.cycle.len())
        })
    };
    assert!(inner(at(sharp)), "the seam does not reach the sharp corner");
}

/// The patch does not hang on which row is named first or which way its arc is listed.
#[test]
fn the_rows_are_read_in_any_order_and_either_way_along() {
    let mut corner = corner(0.3, &[]);
    let first = patch(&corner).expect("a patch");
    corner.rows.swap(0, 1);
    corner.rows[0].arc.reverse();
    let ends = (corner.rows[0].last, corner.rows[0].first);
    (corner.rows[0].first, corner.rows[0].last) = ends;
    let second = patch(&corner).expect("a patch");
    check_it_closes(&corner, &second);
    assert_eq!(second.triangles.len(), first.triangles.len());
    for (one, other) in first.vertices.iter().zip(&second.vertices) {
        assert!((*one - *other).length() < 1e-9, "{one:?} {other:?}");
    }
}

/// On flat sides the corner is the mitre's, and this patch is not offered.
#[test]
fn a_corner_on_flat_sides_is_left_to_the_mitre() {
    assert_eq!(patch(&corner(0.0, &[])), None);
}

/// A mitre whose triangles lie across the rounds is replaced on flat sides too, and one laid well is
/// kept.
#[test]
fn a_mitre_laid_badly_on_flat_sides_is_replaced() {
    let corner = corner(0.0, &[]);
    let points: Vec<Vector3> = corner
        .cycle
        .iter()
        .map(|&v| corner.mesh.position(v))
        .collect();
    let fan = (2..points.len() as i32)
        .map(|i| HoleFillTriangle::new(0, i - 1, i))
        .collect();
    let fan = HoleFillResult::new(HoleFillFailure::None, points, fan);
    let instead_of =
        |laid: &HoleFillResult| in_place_of(laid, &corner.mesh, &corner.cycle, &corner.rows);

    let patch = instead_of(&fan).expect("a patch better than the fan");
    check_it_closes(&corner, &patch);
    for &p in &patch.vertices[corner.cycle.len()..] {
        let (one, other) = off_the_rounds(p);
        assert!(one.abs() < 1e-9 && other.abs() < 1e-9, "{p:?} off the seam");
    }
    assert_eq!(instead_of(&patch), None);
}

/// Where the kept top and wall meet short of the rounds' edges, over the rounds themselves, there is
/// no point on both for the seam to end at.
#[test]
fn a_corner_whose_sides_meet_off_the_rounds_is_left() {
    let on_the_bore = |turned: f64, z: f64| {
        let (sine, cosine) = f64::to_radians(turned).sin_cos();
        Vector3::new(2.0 + (2.0 * sine), 2.0 - (2.0 * cosine), z)
    };
    let short = corner_with_rim(&[on_the_bore(-15.0, 0.0)], on_the_bore(30.0, -1.0), &[]);
    assert_eq!(patch(&short), None);
}

/// Neither is it where a row rolls in the air, or the rows share no end.
#[test]
fn a_corner_that_is_not_two_convex_rounds_meeting_is_left() {
    let mut concave = corner(0.3, &[]);
    concave.rows[1].concave = true;
    assert_eq!(patch(&concave), None);

    let mut apart = corner(0.3, &[]);
    apart.rows[1].arc.remove(0);
    assert_eq!(patch(&apart), None);
}

/// A patch that would pass through another face of the part is not offered.
#[test]
fn a_patch_that_would_cross_the_part_is_left() {
    let v = Vector3::new;
    let through = [v(-1.0, -1.2, -1.0), v(3.0, -1.2, -1.0), v(1.0, -0.2, 1.0)];
    assert_eq!(patch(&corner(0.3, &[through])), None);
    let clear = through.map(|p| p + v(0.0, 0.0, 9.0));
    assert!(patch(&corner(0.3, &[clear])).is_some());
}
