//! The MITRE POINT rule of a pick with corners: on every band triangle where two member chains of
//! the group both reach the line, the point where BOTH read zero (where their two level lines meet)
//! is made a mesh vertex before the refinement runs: the Newton solve for that point inside a
//! triangle ([`try_mitre`],
//! [`try_mitre_from`]) and the insertion over a band's candidates ([`insert`]).

use solidmesh_math::{ieee_math, Vector3};

use super::{ChainField, LevelLineWork, WorkError};

/// The point of the triangle abc where both chains read zero, by
/// Newton from a fixed list of starts (centroid, corners, edge midpoints, and the corners pulled a
/// little inside); `None` where no start converges inside the triangle.
///
/// The corners pulled a little inside are starts too. On a coarse fan (the L block's top face)
/// every one of the seven points above can fail: the centre and the long edges' midpoints read the
/// second chain off a segment PARALLEL to the first chain's (a singular Jacobian), and the corners
/// and the short edge's midpoint lie ON a chain, where the distance kinks and the one-sided
/// difference steers Newton to the mirror root outside the face.
pub fn try_mitre(
    first: &ChainField,
    second: &ChainField,
    a: Vector3,
    b: Vector3,
    c: Vector3,
) -> Result<Option<Vector3>, WorkError> {
    let third = 1.0 / 3.0;
    for (s, t) in [
        (third, third),
        (0.0, 0.0),
        (1.0, 0.0),
        (0.0, 1.0),
        (0.5, 0.0),
        (0.5, 0.5),
        (0.0, 0.5),
        (0.1, 0.1),
        (0.8, 0.1),
        (0.1, 0.8),
    ] {
        if let Some(point) = try_mitre_from(first, second, a, b, c, s, t)? {
            return Ok(Some(point));
        }
    }

    Ok(None)
}

/// Newton on (first, second) = (0, 0) over the triangle's
/// barycentric (s, t) from one start, with a forward-difference Jacobian; at most 40 steps, each
/// charged. `None` where the Jacobian is singular, the iterate runs off, or the root lands outside
/// the triangle (by more than a slack).
#[allow(clippy::too_many_arguments, clippy::neg_cmp_op_on_partial_ord)]
pub fn try_mitre_from(
    first: &ChainField,
    second: &ChainField,
    a: Vector3,
    b: Vector3,
    c: Vector3,
    mut s: f64,
    mut t: f64,
) -> Result<Option<Vector3>, WorkError> {
    let e1 = b - a;
    let e2 = c - a;
    let size = ieee_math::max_f64(
        e1.length(),
        ieee_math::max_f64(e2.length(), (c - b).length()),
    );
    let h = 1e-7;
    let f_at = |u: f64, v: f64| -> Result<(f64, f64), WorkError> {
        let p = a + (e1 * u) + (e2 * v);
        Ok((first.evaluate(p)?.value, second.evaluate(p)?.value))
    };

    for _ in 0..40 {
        LevelLineWork::charge(1)?;
        let (f, g) = f_at(s, t)?;
        if f.abs() <= 1e-13 * size && g.abs() <= 1e-13 * size {
            const SLACK: f64 = 1e-9;
            if s < -SLACK || t < -SLACK || s + t > 1.0 + SLACK {
                return Ok(None);
            }

            return Ok(Some(a + (e1 * s) + (e2 * t)));
        }

        let (fs, gs) = f_at(s + h, t)?;
        let (ft, gt) = f_at(s, t + h)?;
        let j11 = (fs - f) / h;
        let j12 = (ft - f) / h;
        let j21 = (gs - g) / h;
        let j22 = (gt - g) / h;
        let det = (j11 * j22) - (j12 * j21);
        if !(det.abs() > 1e-12 * size * size) {
            return Ok(None);
        }

        s -= ((j22 * f) - (j12 * g)) / det;
        t -= ((j11 * g) - (j21 * f)) / det;
        if !s.is_finite() || !t.is_finite() || s.abs() > 10.0 || t.abs() > 10.0 {
            return Ok(None);
        }
    }

    Ok(None)
}

/// Two members that end at a corner where the build lays a seam (`WorkBudget::seams_at_the_flips`),
/// and about where their level lines cross on the face between them.
struct SeamCrossing {
    members: [i32; 2],
    near: Vector3,
}

/// The crossing at every flip the build lays a seam at, read as if both runs left the corner straight:
/// the point one's setback from the other's line and the other's from its. Without its vertex the cut
/// chords the crossing off, and the corner's hole is no longer one a seam fits. The search over a
/// triangle's samples and starts misses it on a coarse face: where no edge of the face leaves the corner
/// between the runs, one of them owns only a thin wedge of the triangle there, and from everywhere else
/// in it the other's far legs read nearer. Empty for a build that lays no seams.
fn crossings_at_the_seams(
    mesh: &super::LevelLineMesh,
    pick: &super::PickField,
) -> Vec<SeamCrossing> {
    let Some(budget) =
        LevelLineWork::current().filter(|budget| budget.seams_at_the_flips.borrow().is_some())
    else {
        return Vec::new();
    };
    let mut crossings = Vec::new();
    for &flip in budget.sense_flips_to_cut.borrow().iter() {
        let corner = mesh.position(flip);
        // Each member that ends there, with the way it leaves and its setback.
        let leaving: Vec<(i32, Vector3, f64)> = (pick.members().iter())
            .filter_map(|&k| {
                let chain = &pick.chains()[k as usize];
                let points = chain.points();
                let n = points.len();
                let (next, at) = if chain.is_closed || n < 2 {
                    return None;
                } else if points[0] == corner {
                    (points[1], 0)
                } else if points[n - 1] == corner {
                    (points[n - 2], n - 1)
                } else {
                    return None;
                };
                Some((k, (next - corner).get_normal(), chain.setbacks[at]))
            })
            .collect();
        if let [(first, along, setback), (second, other_way, other)] = leaving[..] {
            let sine = along.cross(other_way).length();
            // Runs that carry straight on have no crossing.
            if sine > 1e-6 {
                crossings.push(SeamCrossing {
                    members: [first, second],
                    near: corner + (((along * other) + (other_way * setback)) / sine),
                });
            }
        }
    }
    crossings
}

/// The crossing where it is in the triangle abc, by Newton from where it is about ([`try_mitre_from`]);
/// `None` where that is off the triangle's plane by a hundredth of its size, or no root is in it.
fn the_crossing_in(
    crossing: &SeamCrossing,
    pick: &super::PickField,
    [a, b, c]: [Vector3; 3],
) -> Result<Option<Vector3>, WorkError> {
    let square = (b - a).cross(c - a);
    let twice_the_area = square.length_squared();
    let away = crossing.near - a;
    let size = ieee_math::max_f64((b - a).length(), (c - a).length());
    if twice_the_area == 0.0 || away.dot(square).abs() > 0.01 * size * twice_the_area.sqrt() {
        return Ok(None);
    }

    let s = away.cross(c - a).dot(square) / twice_the_area;
    let t = (b - a).cross(away).dot(square) / twice_the_area;
    let [first, second] = crossing.members.map(|k| &pick.chains()[k as usize]);
    if !(-0.5..=1.5).contains(&s) || !(-0.5..=1.5).contains(&t) {
        return Ok(None);
    }
    try_mitre_from(first, second, a, b, c, s, t)
}

/// Inserts every mitre point the candidate triangles hold - where two
/// chains owning parts of a triangle both read zero and no third member reads lower - and hands
/// back the candidates with every triangle a split made in place of a divided one (first-seen
/// order, removed triangles dropped). A pick of fewer than two members has no mitre.
pub fn insert(
    mesh: &mut super::LevelLineMesh,
    pick: &super::PickField,
    candidates: Vec<i32>,
    snap: f64,
) -> Result<Vec<i32>, super::LevelLineMeshError> {
    use super::ScalarField;

    if pick.members().len() < 2 {
        return Ok(candidates);
    }

    let mut pending: std::collections::VecDeque<i32> = candidates.iter().copied().collect();
    let mut depth = std::collections::HashMap::new();
    let mut seen = candidates;
    let crossings = crossings_at_the_seams(mesh, pick);
    while let Some(triangle) = pending.pop_front() {
        LevelLineWork::charge(1)?;
        if mesh.is_removed(triangle) {
            continue;
        }

        let t = mesh.triangles()[triangle as usize];
        let a = mesh.position(t.a);
        let b = mesh.position(t.b);
        let c = mesh.position(t.c);

        // The chains that own some part of the triangle: its corners', its edges' midpoints' and
        // its centre's minimisers. Two level lines meet only where their two chains take turns.
        let mut owners = Vec::new();
        for p in [
            a,
            b,
            c,
            (a + b) / 2.0,
            (b + c) / 2.0,
            (c + a) / 2.0,
            (a + b + c) / 3.0,
        ] {
            owners.push(pick.evaluate(p)?.chain);
        }
        owners.sort();
        owners.dedup();
        let before = pending.len();
        let mut i = 0;
        while i < owners.len() && pending.len() == before {
            let mut j = i + 1;
            while j < owners.len() && pending.len() == before {
                let first = &pick.chains()[owners[i] as usize];
                let second = &pick.chains()[owners[j] as usize];
                // On the line only if no third member reads lower there.
                if let Some(point) = try_mitre(first, second, a, b, c)? {
                    // Only a reading clearly off the line (`> snap`) is skipped, so a NaN reading
                    // is inserted.
                    #[allow(clippy::neg_cmp_op_on_partial_ord)]
                    if !(pick.value_at(point)?.abs() > snap) {
                        super::refinement_splits_enqueue::insert_on_the_line(
                            mesh,
                            triangle,
                            point,
                            snap,
                            &mut pending,
                            &mut depth,
                        )?;
                    }
                }
                j += 1;
            }
            i += 1;
        }

        for crossing in &crossings {
            if pending.len() != before {
                break;
            }
            if let Some(point) = the_crossing_in(crossing, pick, [a, b, c])? {
                if pick.value_at(point)?.abs() <= snap {
                    super::refinement_splits_enqueue::insert_on_the_line(
                        mesh,
                        triangle,
                        point,
                        snap,
                        &mut pending,
                        &mut depth,
                    )?;
                }
            }
        }

        seen.extend(pending.iter().skip(before).copied());
    }

    let distinct: indexmap::IndexSet<i32> = seen.into_iter().collect();
    Ok(distinct
        .into_iter()
        .filter(|&tri| !mesh.is_removed(tri))
        .collect())
}
