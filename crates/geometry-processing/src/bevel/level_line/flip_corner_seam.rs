//! The patch a corner hole between a COVE and a ROUND is filled with where a rim is cut at its
//! sense flips (`flip_corner_clip` stops each run's band there). One ball cannot roll from a cove
//! into a round, so the two do not blend: each run is carried on, one shape all the way, and stops
//! flush on one plane through the corner, and what of that plane shows between them is a flat
//! crescent. It runs from the corner's own edge, one setback above the picked face to one below,
//! and narrows to nothing where the two runs' rails on that face cross ([`between_the_runs`]).
//!
//! A run is carried on by its last row: each arc point keeps its distance from the chain and from the
//! picked face, and follows the chain to the plane, turning at every joint of it as the kept wall
//! does. Drawn straight from the row to the plane instead, a run round a bore would leave the wall.
//!
//! `corner_fill_fill` closes the holes at the cut flips here ([`close_the_flips`]) before the corner
//! caps take the rest, for a build that asks for it (`WorkBudget::seams_at_the_flips`); a hole that is
//! not this corner is left to them.

// `!(x > y)` refuses a NaN as well, in every test here that gives the corner up.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use std::collections::{BTreeMap, HashSet};
use std::rc::Rc;

use solidmesh_math::{ieee_math, Vector3};

use super::corner_strip_patch::{crosses_the_part, Halves};
use super::flat_polygon::{height_of, least_triangulation};
use super::{
    corner_fill, ChainField, CornerCapLastRow, HoleFillFailure, HoleFillResult, HoleFillTriangle,
    LevelLineMesh, LevelLineMeshError, LevelLineWork,
};

/// How far a loop vertex may stand off the line or the plane it is read on, as a fraction of the
/// round's radius: the last bits of single-precision vertices, and no more.
const ON_IT: f64 = 1e-4;

/// The least a run's points may stand apart along it, as a fraction of its row's segment. A joint
/// nearer than this to the row or to the plane is passed over: a few degrees of turn over so short a
/// way move nothing, and a point there would only draw a thin triangle.
const LEAST_STEP: f64 = 0.25;

/// A run as it leaves the corner: its chain from the corner outward, in the picked face's frame.
struct Run<'a> {
    chain: &'a [Vector3],
    /// The picked face's normal, out of the part.
    up: Vector3,
    /// For each edge of the chain, the unit direction off it into the picked face.
    into: Vec<Vector3>,
    /// The distance along the chain at each of its points.
    along: Vec<f64>,
}

/// A point of a carried-on run: how far along the chain it stands, and where it is among the
/// patch's vertices.
type Stop = (f64, usize);

impl<'a> Run<'a> {
    /// `None` where the chain is no line, or `inside`, a point of the picked face, is on it.
    fn new(chain: &'a [Vector3], up: Vector3, inside: Vector3) -> Option<Self> {
        if chain.len() < 2
            || chain
                .windows(2)
                .any(|e| (e[1] - e[0]).length_squared() == 0.0)
        {
            return None;
        }

        let mut run = Run {
            chain,
            up,
            into: chain
                .windows(2)
                .map(|e| up.cross(e[1] - e[0]).get_normal())
                .collect(),
            along: Vec::with_capacity(chain.len()),
        };
        let mut so_far = 0.0;
        run.along.push(0.0);
        for edge in chain.windows(2) {
            so_far += (edge[1] - edge[0]).length();
            run.along.push(so_far);
        }

        let side = (inside - chain[run.edge_at(inside)]).dot(run.into[run.edge_at(inside)]);
        if !(side != 0.0) {
            return None;
        }

        if side < 0.0 {
            run.into.iter_mut().for_each(|m| *m *= -1.0);
        }
        Some(run)
    }

    fn direction(&self, edge: usize) -> Vector3 {
        (self.chain[edge + 1] - self.chain[edge]).get_normal()
    }

    /// `q` dropped square onto the picked face's plane.
    fn on_the_face(&self, q: Vector3) -> Vector3 {
        q - (self.up * (q - self.chain[0]).dot(self.up))
    }

    /// The edge of the chain nearest `q`; the one nearer the corner on a tie.
    fn edge_at(&self, q: Vector3) -> usize {
        let off = |i: usize| {
            let on = ChainField::closest_on_segment(q, self.chain[i], self.chain[i + 1]);
            (q - on).length_squared()
        };
        (0..self.chain.len() - 1)
            .min_by(|&a, &b| off(a).total_cmp(&off(b)).then(a.cmp(&b)))
            .unwrap_or(0)
    }

    /// How far along the chain `q` stands, read on edge `edge`.
    fn along_edge(&self, edge: usize, q: Vector3) -> f64 {
        self.along[edge] + (q - self.chain[edge]).dot(self.direction(edge))
    }

    /// How far `q` stands off the chain into the picked face, and above that face, read on `edge`.
    fn offsets(&self, edge: usize, q: Vector3) -> (f64, f64) {
        let w = q - self.chain[edge];
        (w.dot(self.into[edge]), w.dot(self.up))
    }

    /// The point `(aside, above)` off the chain's point `joint`, on the mitre of its two edges: that
    /// far off both.
    fn at_joint(&self, joint: usize, (aside, above): (f64, f64)) -> Vector3 {
        let (one, other) = (self.into[joint - 1], self.into[joint]);
        let mitre = (one + other) / (1.0 + one.dot(other));
        self.chain[joint] + (mitre * aside) + (self.up * above)
    }
}

/// The plane both runs stop on.
struct Seam {
    at: Vector3,
    normal: Vector3,
}

impl Seam {
    fn off(&self, q: Vector3) -> f64 {
        (q - self.at).dot(self.normal)
    }
}

/// The hole whose loop is the vertices `cycle` at `points`, at the corner `cycle[corner]`, filled
/// between the cove row and the round row that end on it: each run carried on along its chain
/// (`chains`, in the rows' order, from the corner outward) to the plane that holds the corner's edge
/// and the rows' shared end, and that plane between them. New vertices come after the loop's own.
///
/// `None` where the corner is not that: rows that are not one cove and one round sharing an end on
/// the picked face; a side wall the hole's rim does not follow from the row to the corner's edge at
/// the row's own height; a corner's edge that is not on one plane with that shared end; or a run that
/// does not reach the plane in order.
pub fn between_the_runs(
    cycle: &[i32],
    points: &[Vector3],
    corner: usize,
    rows: &[CornerCapLastRow],
    chains: [&[Vector3]; 2],
) -> Option<HoleFillResult> {
    if rows.len() != 2
        || rows[0].concave == rows[1].concave
        || rows.iter().any(|row| row.arc.len() < 3)
    {
        return None;
    }

    let halves = Halves::of(cycle, rows)?;
    let shared = points[halves.arcs[0][0]];
    let at_corner = halves.between.iter().position(|&i| i == corner)?;
    let radius = ieee_math::max_f64(rows[0].radius, rows[1].radius);
    let on_it = ON_IT * radius;

    // The picked face holds the corner, the chains and the rows' shared end: up is away from the
    // round's far end and toward the cove's.
    let leaving =
        [0, 1].map(|k| (chains[k][1.min(chains[k].len() - 1)] - points[corner]).get_normal());
    let square = leaving[0].cross(leaving[1]);
    let far = [0, 1].map(|k| halves.arcs[k].last().map(|&i| points[i]));
    let (cove, round) = if rows[0].concave {
        (far[0]?, far[1]?)
    } else {
        (far[1]?, far[0]?)
    };
    let up = if square.dot(cove - round) < 0.0 {
        -square
    } else {
        square
    }
    .get_normal();
    if up.length_squared() == 0.0
        || !((shared - points[corner]).dot(up).abs() <= on_it)
        || chains
            .iter()
            .any(|chain| chain.is_empty() || !(chain[0] == points[corner]))
    {
        return None;
    }

    // Each side's rim, from its row's far end to where it leaves the wall's rail for the corner's
    // edge: the last vertex still as far off the chain as the row's far end is.
    let mut runs = Vec::new();
    let mut rails: Vec<Vec<usize>> = Vec::new();
    for (k, chain) in chains.into_iter().enumerate() {
        let run = Run::new(chain, up, shared)?;
        let mut rim: Vec<usize> = if k == 0 {
            halves.between[..=at_corner].to_vec()
        } else {
            halves.between[at_corner..].iter().rev().copied().collect()
        };
        let offsets = |i: usize| run.offsets(run.edge_at(run.on_the_face(points[i])), points[i]);
        let (aside, above) = offsets(rim[0]);
        let on_the_rail = |i: usize| {
            let (a, b) = offsets(i);
            (a - aside).abs() <= on_it && (b - above).abs() <= on_it
        };
        let length = rim.iter().take_while(|&&i| on_the_rail(i)).count();
        if length < 2 || length >= rim.len() {
            return None;
        }

        rim.truncate(length);
        rails.push(rim);
        runs.push(run);
    }

    let ends = [rails[0][rails[0].len() - 1], rails[1][rails[1].len() - 1]];
    let normal = (points[ends[0]] - points[ends[1]]).cross(shared - points[corner]);
    if normal.length_squared() == 0.0 {
        return None;
    }

    let seam = Seam {
        at: shared,
        normal: normal.get_normal(),
    };
    let place = |end: usize| halves.between.iter().position(|&i| i == end);
    let edge = &halves.between[place(ends[0])?..=place(ends[1])?];
    if edge.iter().any(|&i| !(seam.off(points[i]).abs() <= on_it)) {
        return None;
    }

    let mut vertices = points.to_vec();
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    let mut sections = Vec::new();
    for k in 0..2 {
        let (laid, section) =
            carried_on(&runs[k], &seam, &halves.arcs[k], &rails[k], &mut vertices)?;
        // The first row's arc runs the way its half of the loop does; the second's against it.
        triangles.extend(
            laid.into_iter()
                .map(|[a, b, c]| if k == 0 { [a, b, c] } else { [a, c, b] }),
        );
        sections.push(section);
    }

    // The crescent, round from the shared end: out along the first run's end, down the corner's edge
    // and back along the second's.
    let mut rim = sections[0].clone();
    rim.extend(&edge[1..edge.len() - 1]);
    rim.extend(sections[1][1..].iter().rev());
    triangles.extend(on_the_seam(
        &seam,
        &vertices,
        &rim,
        segment_of(&vertices, &halves.arcs[0]),
    )?);

    let triangles = triangles
        .into_iter()
        .map(|[a, b, c]| {
            let (b, c) = if halves.first_is_forward {
                (b, c)
            } else {
                (c, b)
            };
            HoleFillTriangle::new(a as i32, b as i32, c as i32)
        })
        .collect();
    Some(HoleFillResult::new(
        HoleFillFailure::None,
        vertices,
        triangles,
    ))
}

/// The mean length of a row's segments.
fn segment_of(vertices: &[Vector3], arc: &[usize]) -> f64 {
    let whole: f64 = arc
        .windows(2)
        .map(|s| (vertices[s[1]] - vertices[s[0]]).length())
        .sum();
    whole / (arc.len() - 1) as f64
}

/// One run carried on from its row `arc` (from the rows' shared end outward) to the seam, between
/// that end and the wall's `rail`: its triangles, each strip between two arc points' paths, and the
/// path ends on the seam, from the shared end to the rail's. Its new vertices go on `vertices`.
/// `None` where an arc point is not on the run's side of the seam, or its path does not reach it.
fn carried_on(
    run: &Run,
    seam: &Seam,
    arc: &[usize],
    rail: &[usize],
    vertices: &mut Vec<Vector3>,
) -> Option<(Vec<[usize; 3]>, Vec<usize>)> {
    let least = LEAST_STEP * segment_of(vertices, arc);
    let far = vertices[rail[0]];
    let standing = run.edge_at(run.on_the_face(far));
    let side = if seam.off(far) < 0.0 { -1.0 } else { 1.0 };

    let mut paths: Vec<Vec<Stop>> = vec![vec![(0.0, arc[0])]];
    for &i in &arc[1..arc.len() - 1] {
        let start = vertices[i];
        let offsets = run.offsets(standing, start);
        if !(seam.off(start) * side > 0.0) {
            return None;
        }

        let mut path = vec![(run.along_edge(standing, start), i)];
        let mut from = start;
        let mut edge = standing;
        let end = loop {
            // Toward the corner, along this edge: to the seam, or to the next joint if that is first.
            let back = run.direction(edge) * -1.0;
            let closing = back.dot(seam.normal) * side;
            let to_the_seam = if closing < 0.0 {
                seam.off(from) * side / -closing
            } else {
                f64::INFINITY
            };
            if edge > 0 {
                let joint = run.at_joint(edge, offsets);
                let to_the_joint = (joint - from).dot(back);
                if !(to_the_seam <= to_the_joint + least) {
                    if to_the_joint >= least {
                        path.push((run.along[edge], vertices.len()));
                        vertices.push(joint);
                        from = joint;
                    }
                    edge -= 1;
                    continue;
                }
            }

            if !to_the_seam.is_finite() {
                return None;
            }
            break from + (back * to_the_seam);
        };
        path.push((run.along_edge(edge, end), vertices.len()));
        vertices.push(end);
        paths.push(path);
    }

    paths.push(
        rail.iter()
            .map(|&i| {
                (
                    run.along_edge(run.edge_at(run.on_the_face(vertices[i])), vertices[i]),
                    i,
                )
            })
            .collect(),
    );
    let along_shared = run.along_edge(run.edge_at(vertices[arc[0]]), vertices[arc[0]]);
    paths[0][0].0 = along_shared;
    if paths
        .iter()
        .any(|path| path.windows(2).any(|s| !(s[1].0 < s[0].0)))
    {
        return None;
    }

    let mut triangles = Vec::new();
    for strip in paths.windows(2) {
        let (near, off) = (&strip[0], &strip[1]);
        let (mut i, mut j) = (0, 0);
        while i + 1 < near.len() || j + 1 < off.len() {
            // Whichever path's next point comes first along the run, so points at one joint are
            // joined across the strip.
            let step_off =
                j + 1 < off.len() && (i + 1 >= near.len() || off[j + 1].0 >= near[i + 1].0);
            if step_off {
                triangles.push([near[i].1, off[j].1, off[j + 1].1]);
                j += 1;
            } else {
                triangles.push([near[i].1, off[j].1, near[i + 1].1]);
                i += 1;
            }
        }
    }

    let section = paths
        .iter()
        .filter_map(|path| path.last().map(|s| s.1))
        .collect();
    Some((triangles, section))
}

/// The polygon `rim` on the seam's plane, triangulated with its thinnest triangles as high as they
/// can be.
fn on_the_seam(
    seam: &Seam,
    vertices: &[Vector3],
    rim: &[usize],
    segment: f64,
) -> Option<Vec<[usize; 3]>> {
    let first = rim
        .iter()
        .map(|&i| vertices[i] - seam.at)
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?;
    let u = first.get_normal();
    let v = seam.normal.cross(u);
    let mut flat: Vec<(f64, f64)> = rim
        .iter()
        .map(|&i| {
            (
                (vertices[i] - seam.at).dot(u),
                (vertices[i] - seam.at).dot(v),
            )
        })
        .collect();
    let turned: f64 = (0..flat.len())
        .map(|i| {
            let (a, b) = (flat[i], flat[(i + 1) % flat.len()]);
            (a.0 * b.1) - (a.1 * b.0)
        })
        .sum();
    if turned < 0.0 {
        flat.iter_mut().for_each(|p| p.1 = -p.1);
    }

    let laid = least_triangulation(&flat, 1e-9 * segment * segment, |i, k, j| {
        let thin = segment / height_of([i, k, j].map(|at| vertices[rim[at]]));
        thin * thin
    })?;
    Some(laid.into_iter().map(|t| t.map(|at| rim[at])).collect())
}

/// Closes the holes at the flips the build cuts (`WorkBudget::sense_flips_to_cut`), where it asks for
/// seams there (`WorkBudget::seams_at_the_flips`): of the loops the `open` edges run round, those at a
/// flip that [`between_the_runs`] answers with a patch that does not cross the part. Their edges leave
/// `open`, and their flips are noted on the budget. Every other hole is left as it is.
pub fn close_the_flips(
    mesh: &mut LevelLineMesh,
    open: &mut HashSet<(i32, i32)>,
    chains: &[Rc<ChainField>],
    last_rows: &[CornerCapLastRow],
    added: &mut Vec<i32>,
    added_vertices: &mut Vec<i32>,
) -> Result<(), LevelLineMeshError> {
    let Some(budget) =
        LevelLineWork::current().filter(|budget| budget.seams_at_the_flips.borrow().is_some())
    else {
        return Ok(());
    };
    let flips = budget.sense_flips_to_cut.borrow().clone();
    if flips.is_empty() {
        return Ok(());
    }

    let next: BTreeMap<i32, i32> = open.iter().copied().collect();
    if next.len() != open.len() {
        // Two loops share a vertex, so no loop can be told from the edges alone.
        return Ok(());
    }

    for flip in flips {
        let mut cycle = vec![flip];
        let mut at = flip;
        while let Some(&following) = next.get(&at) {
            if following == flip || cycle.len() > next.len() {
                break;
            }
            cycle.push(following);
            at = following;
        }
        if next.get(&at) != Some(&flip) || !open.contains(&(at, flip)) {
            continue;
        }

        let Some(filled) = the_patch(mesh, &cycle, chains, last_rows) else {
            continue;
        };
        let mut index = cycle.clone();
        for &vertex in &filled.vertices[cycle.len()..] {
            index.push(mesh.add_vertex(vertex));
        }
        added_vertices.extend(&index[cycle.len()..]);
        for t in &filled.triangles {
            LevelLineWork::charge(1)?;
            let [a, b, c] = [t.a, t.b, t.c].map(|i| index[i as usize]);
            corner_fill::lay(mesh, a, b, c, added)?;
        }
        for i in 0..cycle.len() {
            open.remove(&(cycle[i], cycle[(i + 1) % cycle.len()]));
        }
        if let Some(seamed) = budget.seams_at_the_flips.borrow_mut().as_mut() {
            seamed.push(flip);
        }
    }

    Ok(())
}

/// The patch of the hole round `cycle`, which starts at its flip.
fn the_patch(
    mesh: &LevelLineMesh,
    cycle: &[i32],
    chains: &[Rc<ChainField>],
    last_rows: &[CornerCapLastRow],
) -> Option<HoleFillResult> {
    let rows: Vec<CornerCapLastRow> = last_rows
        .iter()
        .filter(|row| row.arc.iter().all(|v| cycle.contains(v)))
        .cloned()
        .collect();
    if rows.len() != 2 {
        return None;
    }

    let points: Vec<Vector3> = cycle.iter().map(|&v| mesh.position(v)).collect();
    // The runs that end at the flip, each from there outward, and of them the one each row is drawn
    // about.
    let leaving: Vec<Vec<Vector3>> = chains
        .iter()
        .filter(|chain| !chain.is_closed)
        .flat_map(|chain| {
            let forward = chain.points().to_vec();
            let backward = forward.iter().rev().copied().collect();
            [forward, backward]
        })
        .filter(|chain: &Vec<Vector3>| chain.first() == Some(&points[0]))
        .collect();
    let of = |row: &CornerCapLastRow| {
        let off = |chain: &[Vector3]| {
            chain
                .windows(2)
                .map(|e| {
                    (row.chain_point - ChainField::closest_on_segment(row.chain_point, e[0], e[1]))
                        .length()
                })
                .fold(f64::INFINITY, ieee_math::min_f64)
        };
        (0..leaving.len()).min_by(|&a, &b| {
            off(&leaving[a])
                .total_cmp(&off(&leaving[b]))
                .then(a.cmp(&b))
        })
    };
    let (one, other) = (of(&rows[0])?, of(&rows[1])?);
    if one == other {
        return None;
    }

    let filled = between_the_runs(cycle, &points, 0, &rows, [&leaving[one], &leaving[other]])?;
    (!crosses_the_part(mesh, cycle, &filled.vertices, &filled.triangles)).then_some(filled)
}
