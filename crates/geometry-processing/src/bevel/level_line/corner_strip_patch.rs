//! The patch a corner hole between TWO convex rounds is filled with where a side the rounds run
//! onto is curved ([`between_the_rows`]). `corner_mitre_patch` lays the filler's own patch on the
//! two rounds and holds the corner to one radius on flat sides; it gives up on a curved side, where
//! rows of one size are drawn at slightly different radii and the filler's triangles would fold.
//! Here the filler's patch is not used at all.
//!
//! Each row's arc points are slid along their own round (`corner_strip_round`) to where the other
//! round's surface stands: those meetings trace the SEAM of the two rounds, from the end the two
//! rows share to the loop vertex where the kept part's own two sides meet, at the far side of the
//! hole. The seam cuts the hole in two, and each half lies on one round and the side face it runs
//! onto, a surface that unrolls flat. So each half is triangulated as a polygon in its round's
//! unrolled plane, where a triangle that keeps its turn cannot fold.
//!
//! What is taken for granted. A round past its row keeps the row's circle, the radius of that last
//! row, straight down its axis or along the kept wall (`corner_strip_round`). Where the edge it
//! rounds bends, as a tight hole's mouth does, or its row is drawn oblique to it, the patch is off
//! the round owed by what that comes to over the corner. The rim and the rows are given, so the
//! seam's end is a vertex the kept part has, held to both rounds by [`the_end_is_on_both`].
//!
//! Flat sides come here too. Two rounds whose rim is no mitre for some other cause than a curved side
//! (a row cut short of its side, say) have no mitre and are asked about here; their sides turn by
//! nothing, and [`between_the_rows`] leaves them to the filler.
//!
//! Rows are read from `corner_cap`; `corner_cap_hole_fill` asks for this patch where there is no
//! mitre, and keeps the filler's wherever this one is `None`. Where there is a mitre but its facets
//! are thin or turned, it asks for this patch in its place ([`in_place_of`]), flat sides or not.

// `!(x > y)` refuses a NaN as well, in every test here that gives the corner up.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use solidmesh_math::{ieee_math, Vector3};

use super::corner_cap_hole_fill::CREASE_DEGREES;
use super::corner_strip_round::{kept_face_on, Round};
use super::flat_polygon::least_triangulation;
use super::gap_fill::FILL_TAG;
use super::{CornerCapLastRow, HoleFillFailure, HoleFillResult, HoleFillTriangle, LevelLineMesh};

/// The least two seam points may stand apart, as a fraction of a row's own segment. The two rows'
/// meetings interleave, and one much nearer another than the rows' own spacing would only draw a
/// thin triangle on either side of the seam.
const LEAST_SEAM_STEP: f64 = 0.5;

/// The height a triangle of the patch is wanted to have, as a fraction of a row's segment: a
/// triangle this high costs as much as one turned from its round by all a facet of the row is.
const WANTED_HEIGHT: f64 = 0.125;

/// How far the kept faces round the hole can carry its rim off the flats of the two rounds' sides:
/// for each round, the most a kept face standing on the rim between the rows turns from the round's
/// side, times how far the rim gets from the row's far end, which is on that side. A rim that starts
/// on a flat and runs along faces turned from it by no more than that angle stands no farther off
/// it. 0 where the sides are flat, but for the last bits of the vertices. A face turning by more
/// than [`CREASE_DEGREES`] is not that side but the one past a crease.
fn curve_of_the_sides(mesh: &LevelLineMesh, rim: &[i32], rounds: &[Round; 2]) -> f64 {
    let crease = libm::sin(CREASE_DEGREES * std::f64::consts::PI / 180.0);
    let mut turned = [0.0; 2];
    for (t, face) in mesh.triangles().iter().enumerate() {
        if face.tag == FILL_TAG
            || mesh.is_removed(t as i32)
            || ![face.a, face.b, face.c].iter().any(|v| rim.contains(v))
        {
            continue;
        }

        let a = mesh.position(face.a);
        let normal = (mesh.position(face.b) - a).cross(mesh.position(face.c) - a);
        if normal.length_squared() == 0.0 {
            continue;
        }

        let normal = normal.get_normal();
        for (round, turned) in rounds.iter().zip(&mut turned) {
            let sine = normal.cross(round.to_far).length();
            if normal.dot(round.to_far) > 0.0 && sine <= crease {
                *turned = ieee_math::max_f64(*turned, sine);
            }
        }
    }

    let runs_off = |k: usize| {
        let reach = rim
            .iter()
            .map(|&v| (mesh.position(v) - rounds[k].far).length())
            .fold(0.0, ieee_math::max_f64);
        turned[k] * reach
    };
    ieee_math::max_f64(runs_off(0), runs_off(1))
}

/// How far the points of a round's own row, `arc`, stand off its circle at most: a row whose end the
/// kept surface cuts short has two legs of different lengths, and its circle is the mean of the
/// two. `None` past what tilts a facet of the row by half a segment - that much over half the arc -
/// where the row is no longer the round's.
fn out_of_round(round: &Round, arc: &[Vector3]) -> Option<f64> {
    let off = arc
        .iter()
        .map(|&p| round.off_the_circle(p))
        .fold(0.0, ieee_math::max_f64);
    let half_a_segment = round.whole / (arc.len() - 1) as f64 / 2.0;
    (off <= half_a_segment * round.radius * round.whole / 2.0).then_some(off)
}

/// The rounds of the two rows, carried on straight toward `end`.
fn the_rounds(
    points: &[Vector3],
    halves: &Halves,
    rows: &[CornerCapLastRow],
    end: Vector3,
) -> Option<[Round; 2]> {
    let shared = points[halves.arcs[0][0]];
    let round = |k: usize| Round::new(&rows[k], shared, points[*halves.arcs[k].last()?], end);
    Some([round(0)?, round(1)?])
}

/// True where the seam's `end` is on both rounds as they are carried on, within `drawn`, how far off
/// its circle a row's own points are, and what one of the rows' `segments` comes to.
///
/// Past a round's far edge its side runs through every rim vertex, so nothing is off there. Short of
/// that edge the vertex is over the round itself while its wall runs on as the round's tangent, and
/// the two part by `radius * (1 / cos - 1)` of the angle it falls short. Over one segment a facet on
/// it turns from the round by no more than a facet of the row does from the next; past it the kept
/// part no longer ends where the rounds meet.
fn the_end_is_on_both(rounds: &[Round; 2], end: Vector3, drawn: f64, segments: [f64; 2]) -> bool {
    (0..2).all(|k| {
        let parted = rounds[k].radius * ((1.0 / libm::cos(segments[k])) - 1.0);
        rounds[k].height(end).abs() <= drawn + parted
    })
}

/// Where along `rim`, the hole's rim from the first row's far end to the second's, the kept faces
/// pass from the first round's far side to the second's: the seam ends there. Both sides run through
/// that vertex, however they curve on the way to it, while the flats the rows start them on, and so
/// the rounds' heights on them, cross up to a rim edge or two away.
///
/// The vertex with the fewest edges on the wrong side of it, the nearest to the first row of two
/// alike. `None` where an edge has no kept face, or where that vertex is a row's own end and one
/// round has none of the rim.
fn where_the_sides_meet(mesh: &LevelLineMesh, rim: &[i32], rounds: &[Round; 2]) -> Option<usize> {
    let on_the_second: Vec<bool> = rim
        .windows(2)
        .map(|edge| {
            let normal = kept_face_on(mesh, edge[0], edge[1])?;
            Some(normal.dot(rounds[1].to_far) > normal.dot(rounds[0].to_far))
        })
        .collect::<Option<_>>()?;
    let wrong = |at: usize| {
        on_the_second[..at].iter().filter(|&&second| second).count()
            + on_the_second[at..]
                .iter()
                .filter(|&&second| !second)
                .count()
    };
    (0..rim.len())
        .min_by_key(|&at| (wrong(at), at))
        .filter(|&at| at > 0 && at + 1 < rim.len())
}

/// The hole whose loop is the mesh vertices `cycle`, filled between the two convex `rows` that end
/// on it: the rounds carried on to the seam they meet in, with new vertices on the seam only. `None`
/// where the corner is not that: rows that are not two, convex, of three rail points or more, on
/// axes that are not parallel, sharing an end; sides that are flat (`corner_mitre_patch` answers
/// those); a loop vertex standing farther off both rounds than the sides' own curve and the rows'
/// own legs account for; rounds with no seam that runs on along both; or a patch that would cross
/// the part round it.
pub fn between_the_rows(
    mesh: &LevelLineMesh,
    cycle: &[i32],
    rows: &[CornerCapLastRow],
) -> Option<HoleFillResult> {
    let corner = Corner::of(mesh, cycle, rows)?;
    if !(corner.curve > corner.on_a_round()) {
        return None;
    }

    corner.carried_on(mesh, cycle, rows)
}

/// The hole filled as [`between_the_rows`] fills it, flat sides too, in place of `mitred`, the
/// answer `corner_mitre_patch` laid on the same two rounds. The filler's triangles under that
/// answer can lie across a round where a vertex on it is only moved onto the surface, and come out
/// thin or turned by more than a facet of the row. `None` where `mitred` has no such triangle, or
/// this patch is no better.
pub fn in_place_of(
    mitred: &HoleFillResult,
    mesh: &LevelLineMesh,
    cycle: &[i32],
    rows: &[CornerCapLastRow],
) -> Option<HoleFillResult> {
    let corner = Corner::of(mesh, cycle, rows)?;
    let segment = corner.segment_angle();
    let theirs = corner.facets_of(mitred);
    if theirs.turned <= segment && theirs.slivers == 0 {
        return None;
    }

    let own = corner.carried_on(mesh, cycle, rows)?;
    let ours = corner.facets_of(&own);
    (ours.turned <= segment && ours.slivers <= theirs.slivers).then_some(own)
}

/// How a patch's facets lie on a corner's two rounds.
struct Facets {
    /// The most one turns from the round it is on, in radians; of two rounds within a facet's sag of
    /// each other, the one it is nearer to facing. A facet too low to be wanted is not read.
    turned: f64,
    /// How many are lower than [`WANTED_HEIGHT`] with no edge so short as to force it.
    slivers: usize,
}

/// A hole between two convex rounds, before either is carried on.
struct Corner {
    points: Vec<Vector3>,
    halves: Halves,
    /// The hole's rim between the rows' far ends, as mesh vertices.
    rim: Vec<i32>,
    /// Straight, their sides flat.
    rounds: [Round; 2],
    /// [`curve_of_the_sides`].
    curve: f64,
}

impl Corner {
    fn of(mesh: &LevelLineMesh, cycle: &[i32], rows: &[CornerCapLastRow]) -> Option<Self> {
        if rows.len() != 2 || rows.iter().any(|row| row.concave || row.arc.len() < 3) {
            return None;
        }

        let points: Vec<Vector3> = cycle.iter().map(|&v| mesh.position(v)).collect();
        let halves = Halves::of(cycle, rows)?;
        // Either row's axis runs toward the rim between them, whichever of its vertices is asked.
        let toward = points[halves.between[halves.between.len() / 2]];
        let rounds = the_rounds(&points, &halves, rows, toward)?;
        if rounds[0].axis.cross(rounds[1].axis).length() < 1e-3 {
            return None;
        }

        let rim: Vec<i32> = halves.between.iter().map(|&i| cycle[i]).collect();
        let curve = curve_of_the_sides(mesh, &rim, &rounds);
        Some(Corner {
            points,
            halves,
            rim,
            rounds,
            curve,
        })
    }

    /// How far off a round still counts as on it.
    fn on_a_round(&self) -> f64 {
        1e-3 * ieee_math::max_f64(self.rounds[0].radius, self.rounds[1].radius)
    }

    /// The larger angle a facet of either row turns by.
    fn segment_angle(&self) -> f64 {
        let of = |k: usize| self.rounds[k].whole / (self.halves.arcs[k].len() - 1) as f64;
        ieee_math::max_f64(of(0), of(1))
    }

    fn facets_of(&self, patch: &HoleFillResult) -> Facets {
        let segment = self.segment_angle();
        let radius = ieee_math::max_f64(self.rounds[0].radius, self.rounds[1].radius);
        let sag = radius * (1.0 - libm::cos(segment));
        let low = WANTED_HEIGHT * segment * radius;
        let mut facets = Facets {
            turned: 0.0,
            slivers: 0,
        };
        for t in &patch.triangles {
            let [a, b, c] = [t.a, t.b, t.c].map(|v| patch.vertices[v as usize]);
            let square = (b - a).cross(c - a);
            let edges = [b - a, c - b, a - c].map(|e| e.length());
            let longest = edges.into_iter().fold(0.0, ieee_math::max_f64);
            let shortest = edges.into_iter().fold(f64::INFINITY, ieee_math::min_f64);
            if square.length() < low * longest {
                facets.slivers += usize::from(shortest >= low);
                continue;
            }

            let middle = (a + b + c) / 3.0;
            let heights = [0, 1].map(|k| self.rounds[k].height(middle));
            let outermost = ieee_math::max_f64(heights[0], heights[1]);
            let facing = (0..2)
                .filter(|&k| heights[k] >= outermost - sag)
                .map(|k| {
                    square
                        .get_normal()
                        .dot(self.rounds[k].outward(middle))
                        .abs()
                })
                .fold(0.0, ieee_math::max_f64);
            let turned = libm::acos(facing.clamp(0.0, 1.0));
            facets.turned = ieee_math::max_f64(facets.turned, turned);
        }

        facets
    }

    /// The hole filled between the two rounds carried on, as [`between_the_rows`] says.
    fn carried_on(
        &self,
        mesh: &LevelLineMesh,
        cycle: &[i32],
        rows: &[CornerCapLastRow],
    ) -> Option<HoleFillResult> {
        let Corner {
            halves,
            rounds,
            rim,
            ..
        } = self;
        let points = self.points.clone();
        let arc = |k: usize| {
            halves.arcs[k]
                .iter()
                .map(|&i| points[i])
                .collect::<Vec<_>>()
        };
        let rows_own = ieee_math::max_f64(
            out_of_round(&rounds[0], &arc(0))?,
            out_of_round(&rounds[1], &arc(1))?,
        );
        let outermost = |q: Vector3| ieee_math::max_f64(rounds[0].height(q), rounds[1].height(q));
        let farthest = self.on_a_round() + self.curve + rows_own;
        if points.iter().any(|&q| !(outermost(q).abs() <= farthest)) {
            return None;
        }

        let at = where_the_sides_meet(mesh, rim, rounds)?;
        let end = halves.between[at];
        let back: Vec<i32> = rim[at..].iter().rev().copied().collect();
        let [first, second] = the_rounds(&points, halves, rows, points[end])?;
        let rounds = [
            first.with_its_side(mesh, &rim[..=at]),
            second.with_its_side(mesh, &back),
        ];

        let segments = [0, 1].map(|k| rounds[k].whole / (halves.arcs[k].len() - 1) as f64);
        if !the_end_is_on_both(&rounds, points[end], self.on_a_round() + rows_own, segments) {
            return None;
        }

        let seam = the_seam(&rounds, &halves.arcs, &points, points[end])?;
        let mut vertices = points;
        let mut along_the_seam = vec![halves.arcs[0][0]];
        for q in seam {
            along_the_seam.push(vertices.len());
            vertices.push(q);
        }
        along_the_seam.push(end);

        let mut triangles = Vec::new();
        let mut firsts = 0;
        for (k, round) in rounds.iter().enumerate() {
            // The half's rim, from the shared end along the row and the kept faces to the seam's far
            // end, and back along the seam.
            let mut rim = halves.arcs[k].clone();
            if k == 0 {
                rim.extend(&halves.between[1..at]);
            } else {
                rim.extend(
                    halves.between[at + 1..halves.between.len() - 1]
                        .iter()
                        .rev(),
                );
            }
            rim.extend(along_the_seam[1..].iter().rev());

            let segment_angle = round.whole / (halves.arcs[k].len() - 1) as f64;
            let laid = over_the_round(round, &vertices, &rim, segment_angle)?;
            // The first row's half runs the loop's way where the loop goes from the shared end along
            // that row; the other half always the other way.
            let forward = (k == 0) == halves.first_is_forward;
            triangles.extend(laid.into_iter().map(|[a, b, c]| {
                let (b, c) = if forward { (b, c) } else { (c, b) };
                HoleFillTriangle::new(a as i32, b as i32, c as i32)
            }));
            if k == 0 {
                firsts = triangles.len();
            }
        }

        if the_halves_cross(&vertices, &triangles, firsts)
            || crosses_the_part(mesh, cycle, &vertices, &triangles)
        {
            return None;
        }

        Some(HoleFillResult::new(
            HoleFillFailure::None,
            vertices,
            triangles,
        ))
    }
}

/// The hole's loop split at its rows, in loop positions.
pub(super) struct Halves {
    /// Each row's arc, from the end the two rows share outward.
    pub(super) arcs: [Vec<usize>; 2],
    /// The rest of the loop, from the first arc's far end to the second's, both included.
    pub(super) between: Vec<usize>,
    /// True where the loop runs from the shared end along the first arc.
    pub(super) first_is_forward: bool,
}

impl Halves {
    /// `None` where the rows do not share an end, do not lie along the loop on either side of it, or
    /// leave no loop vertex between their far ends.
    pub(super) fn of(cycle: &[i32], rows: &[CornerCapLastRow]) -> Option<Self> {
        let n = cycle.len();
        let positions = |row: &CornerCapLastRow| -> Option<Vec<usize>> {
            row.arc
                .iter()
                .map(|v| cycle.iter().position(|c| c == v))
                .collect()
        };
        let mut arcs = [positions(&rows[0])?, positions(&rows[1])?];
        let ends = |arc: &[usize]| [arc[0], arc[arc.len() - 1]];
        let shared = *ends(&arcs[0]).iter().find(|i| ends(&arcs[1]).contains(i))?;
        for arc in &mut arcs {
            if arc[0] != shared {
                arc.reverse();
            }
        }

        let runs = |arc: &[usize], step: usize| arc.windows(2).all(|w| (w[0] + step) % n == w[1]);
        let first_is_forward = runs(&arcs[0], 1) && runs(&arcs[1], n - 1);
        if !first_is_forward && !(runs(&arcs[0], n - 1) && runs(&arcs[1], 1)) {
            return None;
        }

        let step = if first_is_forward { 1 } else { n - 1 };
        let count = (n + 2).checked_sub(arcs[0].len() + arcs[1].len() - 1)?;
        let from = arcs[0][arcs[0].len() - 1];
        let between: Vec<usize> = (0..count).map(|i| (from + (i * step)) % n).collect();
        (count >= 3).then_some(Halves {
            arcs,
            between,
            first_is_forward,
        })
    }
}

/// The seam's points between the rows' shared end and `end`, in order: from the places the arc
/// points of both rows meet the other round, the evenest chain that runs on along both rounds, no
/// two nearer than [`LEAST_SEAM_STEP`] allows. `None` where there is no such chain.
///
/// Not every meeting is on it. Beside the shared end the two rounds are tangent to one face and so
/// nearly to each other, and there the last few thousandths by which one stands off the other slide
/// a meeting a long way along the seam, past the next one. And an arc point past the seam's end - a
/// row reaching farther round than the kept surface does - meets the other round beyond the hole.
fn the_seam(
    rounds: &[Round; 2],
    arcs: &[Vec<usize>; 2],
    points: &[Vector3],
    end: Vector3,
) -> Option<Vec<Vector3>> {
    let shared = points[arcs[0][0]];
    let place = |q: Vector3| (rounds[0].unrolled(q).0, rounds[1].unrolled(q).0);
    let mut meetings: Vec<(f64, Vector3)> = Vec::new();
    for k in 0..2 {
        for &i in &arcs[k][1..] {
            let from = points[i];
            let over = |s: f64| rounds[1 - k].height(rounds[k].carried(from, s));
            let reach = rounds[k].unrolled(end).1 - rounds[k].unrolled(from).1;
            let (mut low, mut high) = (0.0, reach + rounds[1 - k].radius);
            if !(over(low) < 0.0 && over(high) > 0.0) {
                continue;
            }

            for _ in 0..60 {
                let middle = (low + high) / 2.0;
                if over(middle) < 0.0 {
                    low = middle;
                } else {
                    high = middle;
                }
            }

            let meeting = rounds[k].carried(from, low);
            let (one, other) = place(meeting);
            meetings.push((one + other, meeting));
        }
    }

    // Two as far along as each other stay in the order found: the first row's, then the second's,
    // each from the shared end out.
    let mut order: Vec<usize> = (0..meetings.len()).collect();
    order.sort_by(|&a, &b| meetings[a].0.total_cmp(&meetings[b].0).then(a.cmp(&b)));
    let mut stops = vec![shared];
    stops.extend(order.iter().map(|&i| meetings[i].1));
    stops.push(end);

    let least = LEAST_SEAM_STEP * the_segment(rounds, arcs);
    let last = stops.len() - 1;
    let mut best: Vec<Option<(f64, usize)>> = vec![None; stops.len()];
    best[0] = Some((0.0, 0));
    for j in 1..=last {
        for i in 0..j {
            let Some((so_far, _)) = best[i] else {
                continue;
            };
            let (from, to) = (place(stops[i]), place(stops[j]));
            let step = (stops[j] - stops[i]).length();
            if !(to.0 > from.0 && to.1 > from.1 && step >= least) {
                continue;
            }

            let cost = so_far + (step * step);
            if best[j].is_none_or(|(least, _)| cost < least) {
                best[j] = Some((cost, i));
            }
        }
    }

    let mut seam = Vec::new();
    let mut at = best[last]?.1;
    while at > 0 {
        seam.push(stops[at]);
        at = best[at]?.1;
    }

    seam.reverse();
    Some(seam)
}

/// The longer of the two rows' segments.
fn the_segment(rounds: &[Round; 2], arcs: &[Vec<usize>; 2]) -> f64 {
    let of = |k: usize| rounds[k].radius * rounds[k].whole / (arcs[k].len() - 1) as f64;
    ieee_math::max_f64(of(0), of(1))
}

/// The triangles over the polygon `rim` of `vertices` (counterclockwise in `round`'s unrolled
/// plane), the ones that face as the round does and are not thin: of every triangulation whose
/// triangles all turn the rim's way, the least sum of how far each turns from the round, in half
/// segments, squared, and how much lower than [`WANTED_HEIGHT`] it is, squared. `None` where there is
/// none, or the rim crosses itself in that plane.
fn over_the_round(
    round: &Round,
    vertices: &[Vector3],
    rim: &[usize],
    segment_angle: f64,
) -> Option<Vec<[usize; 3]>> {
    let flat: Vec<(f64, f64)> = rim.iter().map(|&v| round.unrolled(vertices[v])).collect();
    let segment = round.radius * segment_angle;
    let laid = least_triangulation(&flat, 1e-9 * segment * segment, |i, k, j| {
        let [a, b, c] = [i, k, j].map(|at| vertices[rim[at]]);
        let square = (b - a).cross(c - a);
        let outward = round.outward((a + b + c) / 3.0);
        // Either way round: which way the unrolled plane faces depends on the axis.
        let facing = square.get_normal().dot(outward).abs().clamp(0.0, 1.0);
        let turned = libm::acos(facing) / (segment_angle / 2.0);
        let longest = [b - a, c - b, a - c]
            .iter()
            .map(|e| e.length())
            .fold(0.0, ieee_math::max_f64);
        let thin = WANTED_HEIGHT * segment * longest / square.length();
        (turned * turned) + (thin * thin)
    })?;
    Some(laid.into_iter().map(|t| t.map(|at| rim[at])).collect())
}

/// True where one of the patch's two halves passes through the other: each is laid on its own round
/// and the wall past it, and two walls that curve back toward each other can meet again off the
/// seam. The halves are the first `firsts` of `triangles` and the rest.
fn the_halves_cross(vertices: &[Vector3], triangles: &[HoleFillTriangle], firsts: usize) -> bool {
    let of = |t: &HoleFillTriangle| {
        let names = [t.a, t.b, t.c];
        (names, names.map(|v| vertices[v as usize]))
    };
    let (first, second) = triangles.split_at(firsts);
    first.iter().map(of).any(|(names, at)| {
        second.iter().map(of).any(|(their_names, theirs)| {
            an_edge_passes(&names, &at, &their_names, &theirs)
                || an_edge_passes(&their_names, &theirs, &names, &at)
        })
    })
}

/// True where an edge of the patch passes through a live triangle of the part, or an edge of the
/// part through a triangle of the patch, the two sharing no vertex.
pub(super) fn crosses_the_part(
    mesh: &LevelLineMesh,
    cycle: &[i32],
    vertices: &[Vector3],
    triangles: &[HoleFillTriangle],
) -> bool {
    let bounds = |points: &[Vector3]| {
        let mut low = points[0];
        let mut high = points[0];
        for p in points {
            low = Vector3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z));
            high = Vector3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z));
        }
        (low, high)
    };
    let apart = |a: &(Vector3, Vector3), b: &(Vector3, Vector3)| {
        a.0.x > b.1.x
            || b.0.x > a.1.x
            || a.0.y > b.1.y
            || b.0.y > a.1.y
            || a.0.z > b.1.z
            || b.0.z > a.1.z
    };
    // A loop vertex by its mesh vertex, a vertex of the patch's own as none of the part's.
    let name = |v: i32| cycle.get(v as usize).copied().unwrap_or(-1 - v);
    let laid: Vec<_> = triangles
        .iter()
        .map(|t| {
            let corners = [t.a, t.b, t.c];
            let at = corners.map(|v| vertices[v as usize]);
            (corners.map(name), at, bounds(&at))
        })
        .collect();
    let whole = bounds(vertices);

    mesh.triangles().iter().enumerate().any(|(t, face)| {
        if mesh.is_removed(t as i32) {
            return false;
        }

        let names = [face.a, face.b, face.c];
        let at = names.map(|v| mesh.position(v));
        let box_of = bounds(&at);
        !apart(&box_of, &whole)
            && laid.iter().any(|(their_names, theirs, their_box)| {
                !apart(&box_of, their_box)
                    && (an_edge_passes(&names, &at, their_names, theirs)
                        || an_edge_passes(their_names, theirs, &names, &at))
            })
    })
}

/// True where an edge of the first triangle, neither end a corner of the second, passes through the
/// second's inside. Both are given by their corners' names and positions.
fn an_edge_passes(
    names: &[i32; 3],
    at: &[Vector3; 3],
    through: &[i32; 3],
    corners: &[Vector3; 3],
) -> bool {
    let [p, q, r] = *corners;
    let normal = (q - p).cross(r - p);
    if normal.length_squared() == 0.0 {
        return false;
    }

    let normal = normal.get_normal();
    (0..3).any(|k| {
        let next = (k + 1) % 3;
        if through.contains(&names[k]) || through.contains(&names[next]) {
            return false;
        }

        let (a, b) = (at[k], at[next]);
        let (from, to) = ((a - p).dot(normal), (b - p).dot(normal));
        if !(from * to < 0.0) {
            return false;
        }

        let x = a + ((b - a) * (from / (from - to)));
        [(p, q), (q, r), (r, p)]
            .iter()
            .all(|&(u, v)| (v - u).cross(x - u).dot(normal) > 0.0)
    })
}
