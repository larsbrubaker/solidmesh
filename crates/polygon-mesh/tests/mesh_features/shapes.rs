//! More meshes the cylinder matrix measures: regular prisms (a revolved cylinder's facets), a
//! plate with a hole cut by a boolean, and the surfaces that are not cylinders (spheres, a cone,
//! tori, a sphere's equator band and a grooved sheet).

use solidmesh_math::Vector3;
use solidmesh_mesh::csg::csg_operations::subtract;
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, Mesh};

use super::support::{extrude_convex, Builder};

/// Where the matrix moves a part to stand it on a printer bed.
pub const BED: (f64, f64, f64) = (200.0, 150.0, 10.0);

/// A `sides`-sided prism round the z axis, its corners on a circle of `radius`, `height` tall
/// from z = 0.
pub fn prism(sides: usize, radius: f64, height: f64) -> Mesh {
    let profile: Vec<(f64, f64)> = (0..sides)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / sides as f64;
            (radius * angle.cos(), radius * angle.sin())
        })
        .collect();
    extrude_convex(&profile, height)
}

/// A 20 x 20 plate `thickness` thick from z = 0 with a 32-sided 5 mm hole round the origin,
/// cut by a boolean.
pub fn boolean_plate(thickness: f64) -> Mesh {
    let mut plate = create_cube(20.0, 20.0, thickness);
    plate.translate_xyz(0.0, 0.0, thickness / 2.0);
    let mut cutter = prism(32, 2.5, thickness + 10.0);
    cutter.translate_xyz(0.0, 0.0, -5.0);
    subtract(&plate, &cutter, &CancelToken::new()).expect("the hole cuts")
}

/// A sphere of `radius` round the origin in `around` by `down` quads (triangles at the poles).
pub fn uv_sphere(radius: f64, around: usize, down: usize) -> Mesh {
    sphere_band(radius, around, down, 0, down)
}

/// Rows `from..to` of [`uv_sphere`]'s `down` rows: the whole sphere, or a band of it.
pub fn sphere_band(radius: f64, around: usize, down: usize, from: usize, to: usize) -> Mesh {
    let mut b = Builder::new();
    let point = |i: usize, j: usize| {
        let theta = std::f64::consts::TAU * (i % around) as f64 / around as f64;
        let phi = std::f64::consts::PI * j as f64 / down as f64;
        Vector3::new(
            radius * phi.sin() * theta.cos(),
            radius * phi.sin() * theta.sin(),
            radius * phi.cos(),
        )
    };
    let mut index = vec![vec![0usize; around]; down + 1];
    for (j, row) in index.iter_mut().enumerate().take(to + 1).skip(from) {
        for (i, slot) in row.iter_mut().enumerate() {
            *slot = b.vertex(point(i, j));
        }
    }
    for j in from..to {
        for i in 0..around {
            let next = (i + 1) % around;
            let (a, c) = (index[j][i], index[j + 1][next]);
            let mid = (point(i, j) + point(next, j + 1)) / 2.0;
            if j != 0 {
                b.triangle(a, index[j][next], c, mid);
            }
            if j + 1 != down {
                b.triangle(a, c, index[j + 1][i], mid);
            }
        }
    }
    b.mesh()
}

/// A sphere of `radius` from an icosahedron divided `levels` times, its corners pushed out
/// onto the sphere.
pub fn icosphere(radius: f64, levels: usize) -> Mesh {
    let t = (1.0 + 5.0f64.sqrt()) / 2.0;
    let mut points: Vec<Vector3> = [
        (-1.0, t, 0.0),
        (1.0, t, 0.0),
        (-1.0, -t, 0.0),
        (1.0, -t, 0.0),
        (0.0, -1.0, t),
        (0.0, 1.0, t),
        (0.0, -1.0, -t),
        (0.0, 1.0, -t),
        (t, 0.0, -1.0),
        (t, 0.0, 1.0),
        (-t, 0.0, -1.0),
        (-t, 0.0, 1.0),
    ]
    .iter()
    .map(|&(x, y, z)| Vector3::new(x, y, z).get_normal() * radius)
    .collect();
    let mut faces: Vec<[usize; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 0..levels {
        let mut middles = std::collections::HashMap::new();
        let mut middle = |a: usize, b: usize, points: &mut Vec<Vector3>| {
            *middles.entry((a.min(b), a.max(b))).or_insert_with(|| {
                points.push(((points[a] + points[b]) / 2.0).get_normal() * radius);
                points.len() - 1
            })
        };
        let mut next = Vec::new();
        for [a, b, c] in faces {
            let ab = middle(a, b, &mut points);
            let bc = middle(b, c, &mut points);
            let ca = middle(c, a, &mut points);
            next.extend([[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]);
        }
        faces = next;
    }
    let mut b = Builder::new();
    for p in &points {
        b.vertex(*p);
    }
    for [x, y, z] in faces {
        let facing = (points[x] + points[y] + points[z]) / 3.0;
        b.triangle(x, y, z, facing);
    }
    b.mesh()
}

/// A cone round the z axis: a `sides`-sided base of `radius` at z = 0 and its tip `height` up.
pub fn cone(sides: usize, radius: f64, height: f64) -> Mesh {
    let mut b = Builder::new();
    let tip = b.vertex(Vector3::new(0.0, 0.0, height));
    let centre = b.vertex(Vector3::new(0.0, 0.0, 0.0));
    let ring: Vec<usize> = (0..sides)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / sides as f64;
            b.vertex(Vector3::new(
                radius * angle.cos(),
                radius * angle.sin(),
                0.0,
            ))
        })
        .collect();
    for k in 0..sides {
        let next = (k + 1) % sides;
        let angle = std::f64::consts::TAU * (k as f64 + 0.5) / sides as f64;
        b.triangle(
            ring[k],
            ring[next],
            tip,
            Vector3::new(angle.cos(), angle.sin(), 0.5),
        );
        b.triangle(ring[k], ring[next], centre, Vector3::new(0.0, 0.0, -1.0));
    }
    b.mesh()
}

/// A torus round the z axis: its tube of `tube` radius `ring` from the axis, in `around` by
/// `round` quads.
pub fn torus(ring: f64, tube: f64, around: usize, round: usize) -> Mesh {
    let mut b = Builder::new();
    let point = |i: usize, j: usize| {
        let phi = std::f64::consts::TAU * (i % around) as f64 / around as f64;
        let theta = std::f64::consts::TAU * (j % round) as f64 / round as f64;
        let reach = ring + tube * theta.cos();
        Vector3::new(reach * phi.cos(), reach * phi.sin(), tube * theta.sin())
    };
    let index: Vec<Vec<usize>> = (0..around)
        .map(|i| (0..round).map(|j| b.vertex(point(i, j))).collect())
        .collect();
    for i in 0..around {
        for j in 0..round {
            let (i1, j1) = ((i + 1) % around, (j + 1) % round);
            let phi = std::f64::consts::TAU * (i as f64 + 0.5) / around as f64;
            let theta = std::f64::consts::TAU * (j as f64 + 0.5) / round as f64;
            let outward = Vector3::new(
                theta.cos() * phi.cos(),
                theta.cos() * phi.sin(),
                theta.sin(),
            );
            b.triangle(index[i][j], index[i1][j], index[i1][j1], outward);
            b.triangle(index[i][j], index[i1][j1], index[i][j1], outward);
        }
    }
    b.mesh()
}

/// The cosine and sine of `degrees`, exact at whole quarter turns, so the points a rounded box
/// shares between its patches are the same bits.
fn turn(degrees: f64) -> (f64, f64) {
    let quarter = degrees / 90.0;
    if quarter.fract() == 0.0 {
        // `as` is exact: the quarter turns here are a handful
        match (quarter as i64).rem_euclid(4) {
            0 => (1.0, 0.0),
            1 => (0.0, 1.0),
            2 => (-1.0, 0.0),
            _ => (0.0, -1.0),
        }
    } else {
        let r = degrees.to_radians();
        (r.cos(), r.sin())
    }
}

/// A box `2 * half` across between its flats, every edge and corner rounded by `radius` in
/// `segments` facets a quarter turn: a ball of `radius` cut into eight corner patches and moved
/// out to the corners, the edge strips and flats filling the gaps (`segments` faces of a strip
/// each run its edge's whole length). Each face is turned outward and faces of no area are left
/// out.
pub fn rounded_box(half: (f64, f64, f64), radius: f64, segments: usize) -> Mesh {
    let mut b = Builder::new();
    let quarter = 90.0 / segments as f64;
    let corners = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)];
    // round the box: each quadrant's longitudes, the last of one and first of the next apart by
    // a flat
    let columns: Vec<((f64, f64), (f64, f64))> = (0..4)
        .flat_map(|q| {
            (0..=segments).map(move |j| (turn((q * segments + j) as f64 * quarter), corners[q]))
        })
        .collect();
    // top to bottom: the upper corners' latitudes, then the lower ones'
    let rows: Vec<((f64, f64), f64)> = [(1.0, 0), (-1.0, segments)]
        .iter()
        .flat_map(|&(up, from)| {
            (0..=segments).map(move |i| (turn(90.0 - (from + i) as f64 * quarter), up))
        })
        .collect();
    let point = |row: &((f64, f64), f64), column: &((f64, f64), (f64, f64))| {
        let ((cos_lat, sin_lat), up) = *row;
        let ((cos_lon, sin_lon), (sx, sy)) = *column;
        Vector3::new(
            sx * half.0 + radius * cos_lat * cos_lon,
            sy * half.1 + radius * cos_lat * sin_lon,
            up * half.2 + radius * sin_lat,
        )
    };
    let mut index: Vec<Vec<usize>> = Vec::new();
    let mut at: Vec<(Vector3, usize)> = Vec::new();
    for row in &rows {
        let mut line = Vec::new();
        for column in &columns {
            let p = point(row, column);
            let i = match at.iter().find(|(q, _)| *q == p) {
                Some(&(_, i)) => i,
                None => {
                    let i = b.vertex(p);
                    at.push((p, i));
                    i
                }
            };
            line.push(i);
        }
        index.push(line);
    }
    // the builder numbers its vertices in the order they were added, as `at` holds them
    let spot = |i: usize| at[i].0;
    let count = columns.len();
    for r in 0..rows.len() - 1 {
        for c in 0..count {
            let n = (c + 1) % count;
            let quad = [index[r][c], index[r][n], index[r + 1][n], index[r + 1][c]];
            for [a, bb, cc] in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
                let (pa, pb, pc) = (spot(a), spot(bb), spot(cc));
                if (pb - pa).cross(pc - pa).length() == 0.0 {
                    continue;
                }
                // the box is convex round the origin, so outward is away from it
                b.triangle(a, bb, cc, (pa + pb + pc) * (1.0 / 3.0));
            }
        }
    }
    // the top and bottom flats, between the four corners the poles of the patches came to
    for row in [0, rows.len() - 1] {
        let c: Vec<usize> = (0..4).map(|q| index[row][q * (segments + 1)]).collect();
        let facing = Vector3::new(0.0, 0.0, if row == 0 { 1.0 } else { -1.0 });
        b.triangle(c[0], c[1], c[2], facing);
        b.triangle(c[0], c[2], c[3], facing);
    }
    b.mesh()
}

/// An open sheet: a groove with sloping sides (a trapezoid) pressed into a flat strip, run 20
/// along z.
pub fn grooved_sheet() -> Mesh {
    let profile = [
        (0.0, 0.0),
        (5.0, 0.0),
        (6.0, -2.0),
        (9.0, -2.0),
        (10.0, 0.0),
        (15.0, 0.0),
    ];
    let mut b = Builder::new();
    let low: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, 0.0)))
        .collect();
    let high: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, 20.0)))
        .collect();
    for i in 0..profile.len() - 1 {
        let (x0, y0) = profile[i];
        let (x1, y1) = profile[i + 1];
        let up = Vector3::new(y0 - y1, x1 - x0, 0.0);
        b.triangle(low[i], low[i + 1], high[i + 1], up);
        b.triangle(low[i], high[i + 1], high[i], up);
    }
    b.mesh()
}

/// `mesh` moved by `offset`.
pub fn moved(mesh: &Mesh, offset: (f64, f64, f64)) -> Mesh {
    let mut moved = mesh.clone();
    moved.translate_xyz(offset.0, offset.1, offset.2);
    moved
}

/// A `sides`-sided prism 10 tall whose corners lie on an ellipse: a circle of radius 5 stretched
/// `stretch` times along x.
pub fn elliptic_prism(sides: usize, stretch: f64) -> Mesh {
    let profile: Vec<(f64, f64)> = (0..sides)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / sides as f64;
            (stretch * 5.0 * angle.cos(), 5.0 * angle.sin())
        })
        .collect();
    extrude_convex(&profile, 10.0)
}

/// The centres of [`compound_fillet`]'s two roundings: radius 5, then radius 10.
pub fn compound_centres() -> (Vector3, Vector3) {
    let small = Vector3::new(0.0, 5.0, 0.0);
    let turn = -std::f64::consts::FRAC_PI_4;
    let joint = (turn.cos() * 5.0, 5.0 + turn.sin() * 5.0);
    let large = Vector3::new(
        joint.0 - 10.0 * turn.cos(),
        joint.1 - 10.0 * turn.sin(),
        0.0,
    );
    (small, large)
}

/// An open sheet 20 along z whose section runs along a flat, turns 45 degrees round a radius of
/// 5 and then 45 more round a radius of 10 (tangent to the first), and leaves along a flat:
/// `per_turn` facets to a whole turn on both roundings.
pub fn compound_fillet(per_turn: usize) -> Mesh {
    let (small, large) = compound_centres();
    let eighth = per_turn / 8;
    let mut profile = vec![(-10.0, 0.0)];
    for k in 0..=eighth {
        let angle =
            -std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_4 * k as f64 / eighth as f64;
        profile.push((small.x + 5.0 * angle.cos(), small.y + 5.0 * angle.sin()));
    }
    for k in 1..=eighth {
        let angle =
            -std::f64::consts::FRAC_PI_4 + std::f64::consts::FRAC_PI_4 * k as f64 / eighth as f64;
        profile.push((large.x + 10.0 * angle.cos(), large.y + 10.0 * angle.sin()));
    }
    let (x, y) = profile[profile.len() - 1];
    profile.push((x, y + 10.0));
    let mut b = Builder::new();
    let low: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, 0.0)))
        .collect();
    let high: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, 20.0)))
        .collect();
    for i in 0..profile.len() - 1 {
        let (x0, y0) = profile[i];
        let (x1, y1) = profile[i + 1];
        // Outward, away from the roundings' centres.
        let out = Vector3::new(y1 - y0, x0 - x1, 0.0);
        b.triangle(low[i], low[i + 1], high[i + 1], out);
        b.triangle(low[i], high[i + 1], high[i], out);
    }
    b.mesh()
}
