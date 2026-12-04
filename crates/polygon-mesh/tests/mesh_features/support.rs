//! Meshes the mesh-features tests measure: a plate with a round through-hole built facet by facet
//! (so its hole's corners lie exactly on the circle), a wavy open patch, and the STL-style copy of
//! any mesh, which gives every face its own three vertices.

use solidmesh_math::Vector3;
use solidmesh_mesh::Mesh;

/// The plate's hole: its centre, radius and number of sides.
pub const HOLE_CENTRE: (f64, f64) = (3.0, -2.0);
pub const HOLE_RADIUS: f64 = 2.5;
pub const HOLE_SIDES: usize = 32;
/// The plate's half width (a square round the hole's centre) and thickness.
pub const PLATE_HALF: f64 = 10.0;
pub const PLATE_THICKNESS: f64 = 4.0;

/// A mesh being built from triangles, each turned to face the direction it is given.
pub struct Builder {
    vertices: Vec<Vector3>,
    indices: Vec<i32>,
}

impl Builder {
    pub fn new() -> Self {
        Self {
            vertices: Vec::new(),
            indices: Vec::new(),
        }
    }

    pub fn vertex(&mut self, p: Vector3) -> usize {
        self.vertices.push(p);
        self.vertices.len() - 1
    }

    pub fn triangle(&mut self, a: usize, b: usize, c: usize, facing: Vector3) {
        let v = &self.vertices;
        let across = (v[b] - v[a]).cross(v[c] - v[a]);
        let corners = if across.dot(facing) >= 0.0 {
            [a, b, c]
        } else {
            [a, c, b]
        };
        self.indices
            .extend(corners.map(|i| i32::try_from(i).expect("small mesh")));
    }

    pub fn mesh(self) -> Mesh {
        Mesh::from_vector3_list_and_indices(&self.vertices, &self.indices)
    }
}

/// The hole's corner `k` (any integer, wrapping) at height `z`.
pub fn hole_point(k: usize, z: f64) -> Vector3 {
    let angle = std::f64::consts::TAU * (k % HOLE_SIDES) as f64 / HOLE_SIDES as f64;
    Vector3::new(
        HOLE_CENTRE.0 + HOLE_RADIUS * angle.cos(),
        HOLE_CENTRE.1 + HOLE_RADIUS * angle.sin(),
        z,
    )
}

/// A square plate, `2 * PLATE_HALF` wide and `PLATE_THICKNESS` thick from z = 0, with the round
/// hole through its middle. Returns the mesh and the index of a face of its top.
pub fn plate_with_hole() -> (Mesh, usize) {
    plate_with_hole_of(PLATE_THICKNESS)
}

/// [`plate_with_hole`] `thickness` thick.
pub fn plate_with_hole_of(thickness: f64) -> (Mesh, usize) {
    let mut b = Builder {
        vertices: Vec::new(),
        indices: Vec::new(),
    };
    let (cx, cy) = HOLE_CENTRE;
    let up = Vector3::new(0.0, 0.0, 1.0);
    let mut sides = [[0usize; HOLE_SIDES]; 2];
    // Each level: the hole's corners, the four plate corners (at 45, 135, 225 and 315 degrees
    // from the centre) and the middles of the four sides (at 0, 90, 180 and 270).
    let mut corners = [[0usize; 4]; 2];
    let mut middles = [[0usize; 4]; 2];
    for (level, z) in [thickness, 0.0].into_iter().enumerate() {
        for (k, side) in sides[level].iter_mut().enumerate() {
            *side = b.vertex(hole_point(k, z));
        }
        for (i, (dx, dy)) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
            .into_iter()
            .enumerate()
        {
            corners[level][i] =
                b.vertex(Vector3::new(cx + dx * PLATE_HALF, cy + dy * PLATE_HALF, z));
        }
        for (i, (dx, dy)) in [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
            .into_iter()
            .enumerate()
        {
            middles[level][i] =
                b.vertex(Vector3::new(cx + dx * PLATE_HALF, cy + dy * PLATE_HALF, z));
        }
    }
    let quarter = HOLE_SIDES / 4;
    for level in 0..2 {
        let facing = if level == 0 { up } else { up * -1.0 };
        for side in 0..4 {
            // The hole's corners from -45 to +45 degrees round this side's middle fan to it.
            let first = (side * quarter + HOLE_SIDES - quarter / 2) % HOLE_SIDES;
            for step in 0..quarter {
                let k = (first + step) % HOLE_SIDES;
                let next = (k + 1) % HOLE_SIDES;
                b.triangle(
                    sides[level][k],
                    sides[level][next],
                    middles[level][side],
                    facing,
                );
            }
            // The plate corner after this side's middle closes the gap to the next side's.
            let hole = sides[level][(first + quarter) % HOLE_SIDES];
            let next_middle = middles[level][(side + 1) % 4];
            b.triangle(hole, middles[level][side], corners[level][side], facing);
            b.triangle(hole, corners[level][side], next_middle, facing);
        }
    }
    // The outer walls, each half side from a middle to a corner.
    for side in 0..4 {
        let pieces = [
            (
                middles[0][side],
                corners[0][side],
                middles[1][side],
                corners[1][side],
            ),
            (
                corners[0][side],
                middles[0][(side + 1) % 4],
                corners[1][side],
                middles[1][(side + 1) % 4],
            ),
        ];
        for (top_a, top_b, bottom_a, bottom_b) in pieces {
            let mid = (b.vertices[top_a] + b.vertices[top_b]) / 2.0;
            let outward = Vector3::new(mid.x - cx, mid.y - cy, 0.0);
            b.triangle(top_a, top_b, bottom_b, outward);
            b.triangle(top_a, bottom_b, bottom_a, outward);
        }
    }
    // The hole's wall, facing its axis.
    for k in 0..HOLE_SIDES {
        let next = (k + 1) % HOLE_SIDES;
        let mid = (b.vertices[sides[0][k]] + b.vertices[sides[0][next]]) / 2.0;
        let inward = Vector3::new(cx - mid.x, cy - mid.y, 0.0);
        b.triangle(sides[0][k], sides[0][next], sides[1][next], inward);
        b.triangle(sides[0][k], sides[1][next], sides[1][k], inward);
    }
    (b.mesh(), 0)
}

/// The first face of the plate's hole wall: the walls come last, two faces per hole side.
pub fn hole_wall_face(mesh: &Mesh) -> usize {
    mesh.faces.len() - 2 * HOLE_SIDES
}

/// A square patch, open on all four sides, rippling up and down in both directions, smoothly
/// enough that no edge inside it is sharp.
pub fn wavy_patch() -> Mesh {
    let mut b = Builder {
        vertices: Vec::new(),
        indices: Vec::new(),
    };
    let cells = 24;
    let height = |x: f64, y: f64| 0.6 * (x * 0.8).sin() * (y * 0.8).sin();
    for j in 0..=cells {
        for i in 0..=cells {
            let (x, y) = (i as f64 * 0.25, j as f64 * 0.25);
            b.vertex(Vector3::new(x, y, height(x, y)));
        }
    }
    let at = |i: usize, j: usize| j * (cells + 1) + i;
    let up = Vector3::new(0.0, 0.0, 1.0);
    for j in 0..cells {
        for i in 0..cells {
            b.triangle(at(i, j), at(i + 1, j), at(i + 1, j + 1), up);
            b.triangle(at(i, j), at(i + 1, j + 1), at(i, j + 1), up);
        }
    }
    b.mesh()
}

/// `mesh` with every face given its own three vertices, as an STL file holds it.
pub fn stl_style(mesh: &Mesh) -> Mesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for face in mesh.faces.iter() {
        for v in [face.v0, face.v1, face.v2] {
            let index = usize::try_from(v).expect("a vertex index");
            vertices.push(mesh.vertices[index].as_vector3());
            indices.push(i32::try_from(vertices.len() - 1).expect("small mesh"));
        }
    }
    Mesh::from_vector3_list_and_indices(&vertices, &indices)
}

/// The filleted box: `FILLET_BOX` wide and deep, `FILLET_HEIGHT` tall, with its edge at the
/// largest x and y rounded to `FILLET_RADIUS` in `FILLET_SIDES` facets.
pub const FILLET_BOX: (f64, f64) = (20.0, 15.0);
pub const FILLET_RADIUS: f64 = 3.0;
pub const FILLET_SIDES: usize = 8;
pub const FILLET_HEIGHT: f64 = 10.0;

/// A box with one vertical edge rounded, its fillet's corners on the true circle.
pub fn filleted_box() -> Mesh {
    filleted_box_of(FILLET_SIDES)
}

/// [`filleted_box`] with its fillet in `sides` facets (one is a chamfer).
pub fn filleted_box_of(sides: usize) -> Mesh {
    let (w, d) = FILLET_BOX;
    let (cx, cy) = (w - FILLET_RADIUS, d - FILLET_RADIUS);
    let mut profile = vec![(0.0, 0.0), (w, 0.0)];
    for k in 0..=sides {
        let angle = std::f64::consts::FRAC_PI_2 * k as f64 / sides as f64;
        profile.push((
            cx + FILLET_RADIUS * angle.cos(),
            cy + FILLET_RADIUS * angle.sin(),
        ));
    }
    profile.push((0.0, d));
    extrude_convex(&profile, FILLET_HEIGHT)
}

/// The slot: two round ends of `SLOT_RADIUS` in `SLOT_SIDES` facets each, `SLOT_LENGTH` apart,
/// joined by straight sides.
pub const SLOT_RADIUS: f64 = 4.0;
pub const SLOT_SIDES: usize = 16;
pub const SLOT_LENGTH: f64 = 20.0;

/// A stadium-shaped block 5 tall, its round ends centred at (±`SLOT_LENGTH` / 2, 0).
pub fn slot() -> Mesh {
    let mut profile = Vec::new();
    for (centre, start) in [(SLOT_LENGTH / 2.0, -0.5), (-SLOT_LENGTH / 2.0, 0.5)] {
        for k in 0..=SLOT_SIDES {
            let angle = std::f64::consts::PI * (start + k as f64 / SLOT_SIDES as f64);
            profile.push((
                centre + SLOT_RADIUS * angle.cos(),
                SLOT_RADIUS * angle.sin(),
            ));
        }
    }
    extrude_convex(&profile, 5.0)
}

/// The convex counterclockwise `profile` extruded from z = 0 to `height`: the caps fanned from
/// the first point, the walls two triangles per side, every face turned outward.
pub fn extrude_convex(profile: &[(f64, f64)], height: f64) -> Mesh {
    let mut b = Builder {
        vertices: Vec::new(),
        indices: Vec::new(),
    };
    let count = profile.len();
    let bottom: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, 0.0)))
        .collect();
    let top: Vec<usize> = profile
        .iter()
        .map(|&(x, y)| b.vertex(Vector3::new(x, y, height)))
        .collect();
    let up = Vector3::new(0.0, 0.0, 1.0);
    for i in 1..count - 1 {
        b.triangle(top[0], top[i], top[i + 1], up);
        b.triangle(bottom[0], bottom[i], bottom[i + 1], up * -1.0);
    }
    for i in 0..count {
        let next = (i + 1) % count;
        let (x0, y0) = profile[i];
        let (x1, y1) = profile[next];
        // Counterclockwise, so outward is the side direction turned clockwise.
        let outward = Vector3::new(y1 - y0, x0 - x1, 0.0);
        b.triangle(bottom[i], bottom[next], top[next], outward);
        b.triangle(bottom[i], top[next], top[i], outward);
    }
    b.mesh()
}

/// How high the crease's far end rises in [`creased_sheet`]: enough that the crease turns more
/// than 30 degrees, little enough that its sides turn less.
pub const CREASE_RISE: f64 = 0.35;

/// An open square sheet fanned round its centre (the origin), flat but for the middle of its
/// right side raised to [`CREASE_RISE`]: the edge from the centre to it is a crease that ends at
/// the centre. Returns the mesh, the centre's vertex and the raised vertex.
pub fn creased_sheet() -> (Mesh, usize, usize) {
    let mut b = Builder {
        vertices: Vec::new(),
        indices: Vec::new(),
    };
    let centre = b.vertex(Vector3::new(0.0, 0.0, 0.0));
    let ring: Vec<usize> = [
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
    ]
    .iter()
    .enumerate()
    .map(|(i, &(x, y))| b.vertex(Vector3::new(x, y, if i == 0 { CREASE_RISE } else { 0.0 })))
    .collect();
    let up = Vector3::new(0.0, 0.0, 1.0);
    for i in 0..ring.len() {
        b.triangle(centre, ring[i], ring[(i + 1) % ring.len()], up);
    }
    (b.mesh(), centre, ring[0])
}
