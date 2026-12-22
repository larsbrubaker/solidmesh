//! `Mesh::restore_face_colors_from_surfaces`, alone and through the Repair operation's Advanced
//! path: a rebuilt face wears the color of the source surface it lies on, however far that
//! surface's triangle centroids are and whatever other wall is close by.

use solidmesh_math::{Color, Vector3, Vector3Float};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{AdvancedRepairOptions, CancelToken, Mesh, MeshEdgeGraph};

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);
const BLUE: Color = Color::rgba(0, 0, 255, 255);

fn mesh_of(vertices: &[[f64; 3]], faces: &[[i32; 3]]) -> Mesh {
    let mut mesh = Mesh::new();
    for [x, y, z] in vertices {
        mesh.vertices.push(Vector3Float::new(*x, *y, *z));
    }
    for [a, b, c] in faces {
        mesh.faces.add(*a, *b, *c, &mesh.vertices);
    }
    mesh
}

fn corners(mesh: &Mesh, face: usize) -> [Vector3; 3] {
    let f = mesh.faces[face];
    [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize].as_vector3())
}

fn normal(mesh: &Mesh, face: usize) -> Vector3 {
    let [a, b, c] = corners(mesh, face);
    (b - a).cross(c - a).get_normal()
}

/// Every face painted by the way it faces.
fn paint(mut mesh: Mesh, color: impl Fn(Vector3) -> Color) -> Mesh {
    let colors = (0..mesh.faces.len())
        .map(|f| color(normal(&mesh, f)))
        .collect();
    mesh.face_colors = Some(colors);
    mesh
}

/// Top blue, bottom red, the narrow walls green.
fn sides(n: Vector3) -> Color {
    if n.z > 0.5 {
        BLUE
    } else if n.z < -0.5 {
        RED
    } else {
        GREEN
    }
}

/// `plate` with the faces `gone` picks out left off, keeping the others' colors.
fn without(plate: &Mesh, gone: impl Fn(&Mesh, usize) -> bool) -> Mesh {
    let mut mesh = Mesh::new();
    mesh.vertices = plate.vertices.clone();
    let mut colors = Vec::new();
    for face in (0..plate.faces.len()).filter(|&f| !gone(plate, f)) {
        let f = plate.faces[face];
        mesh.faces.add(f.v0, f.v1, f.v2, &mesh.vertices);
        colors.push(plate.face_colors.as_ref().expect("painted")[face]);
    }
    mesh.face_colors = Some(colors);
    mesh
}

fn repaired(mesh: &Mesh, options: AdvancedRepairOptions) -> Mesh {
    let result = mesh
        .advanced_repaired(&options, &CancelToken::new())
        .expect("the repair runs");
    assert!(result.is_closed_consistently_wound() && result.get_volume() > 0.0);
    result
}

fn assert_painted(mesh: &Mesh, expected: impl Fn(Vector3) -> Color) {
    let colors = mesh.face_colors.as_ref().expect("still painted");
    assert_eq!(colors.len(), mesh.faces.len());
    for (face, color) in colors.iter().enumerate() {
        let n = normal(mesh, face);
        assert_eq!(*color, expected(n), "face {face}, facing {n:?}");
    }
}

/// The cap over a missing half of a thin plate's top lies nearer the bottom and the walls than
/// the middle of the top that is left. It is still part of the top.
#[test]
fn a_repair_caps_a_thin_painted_plate_in_the_color_of_the_side_it_closes() {
    let plate = paint(create_cube(80.0, 60.0, 1.0), sides);
    let top = (0..plate.faces.len())
        .find(|&f| normal(&plate, f).z > 0.5)
        .expect("a top");
    let open = without(&plate, |_, face| face == top);
    assert!(!open.is_closed_consistently_wound());
    let options = AdvancedRepairOptions {
        fill_holes: true,
        ..Default::default()
    };
    let closed = repaired(&open, options);
    assert_eq!(closed.faces.len(), 12);
    assert_painted(&closed, sides);
}

/// A repair that rewinds an inside-out part turns every face over. Each keeps its own color and
/// not that of the side its new normal points like.
#[test]
fn a_repair_that_turns_a_part_right_side_out_keeps_each_side_its_color() {
    let plate = paint(create_cube(80.0, 60.0, 1.0), sides);
    let mut inside_out = Mesh::new();
    inside_out.vertices = plate.vertices.clone();
    for f in plate.faces.iter() {
        inside_out.faces.add(f.v0, f.v2, f.v1, &inside_out.vertices);
    }
    inside_out.face_colors = plate.face_colors.clone();
    let options = AdvancedRepairOptions {
        face_orientation: true,
        ..Default::default()
    };
    assert_painted(&repaired(&inside_out, options), sides);
}

/// The same with a sheet so thin that its two sides are nearly in one place. The side a face was
/// on exactly comes before the side it is only close to, though it now faces that one's way.
#[test]
fn a_very_thin_sheet_turned_right_side_out_does_not_swap_its_colors() {
    let sheet = paint(create_cube(200.0, 200.0, 0.015), sides);
    let mut inside_out = Mesh::new();
    inside_out.vertices = sheet.vertices.clone();
    for f in sheet.faces.iter() {
        inside_out.faces.add(f.v0, f.v2, f.v1, &inside_out.vertices);
    }
    inside_out.face_colors = sheet.face_colors.clone();
    let options = AdvancedRepairOptions {
        face_orientation: true,
        ..Default::default()
    };
    assert_painted(&repaired(&inside_out, options), sides);
}

#[test]
fn an_unpainted_mesh_stays_unpainted() {
    let mut open = create_cube(80.0, 60.0, 1.0);
    let options = AdvancedRepairOptions {
        fill_holes: true,
        face_orientation: true,
        ..Default::default()
    };
    assert!(repaired(&open, options).face_colors.is_none());

    open.restore_face_colors_from_surfaces(&create_cube(1.0, 1.0, 1.0));
    assert!(open.face_colors.is_none());
}

/// A flat 100 x 100 square cut into two long triangles, with a small wall standing on it near
/// its middle. The square cut up differently is still the square's color beside the wall.
#[test]
fn a_flat_side_cut_up_differently_keeps_its_color_beside_a_small_wall() {
    let source = {
        let mut mesh = mesh_of(
            &[
                [0.0, 0.0, 0.0],
                [100.0, 0.0, 0.0],
                [100.0, 100.0, 0.0],
                [0.0, 100.0, 0.0],
                [48.0, 50.0, 0.0],
                [52.0, 50.0, 0.0],
                [50.0, 50.0, 3.0],
            ],
            &[[0, 1, 2], [0, 2, 3], [4, 5, 6]],
        );
        mesh.face_colors = Some(vec![RED, RED, GREEN]);
        mesh
    };
    let mut rebuilt = mesh_of(
        &[
            [48.0, 48.0, 0.0],
            [52.0, 48.0, 0.0],
            [50.0, 51.0, 0.0],
            [48.0, 50.0, 0.0],
            [52.0, 50.0, 0.0],
            [50.0, 50.0, 3.0],
        ],
        &[[0, 1, 2], [3, 4, 5]],
    );
    rebuilt.restore_face_colors_from_surfaces(&source);
    assert_eq!(rebuilt.face_colors, Some(vec![RED, GREEN]));
}

/// Two faces in the same place are equally near everything on them, so the lower index wins,
/// whichever of the two that is.
#[test]
fn equally_near_faces_give_the_color_of_the_lowest_index() {
    let triangle = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
    let mut rebuilt = mesh_of(&triangle, &[[0, 1, 2]]);
    for colors in [[RED, GREEN], [GREEN, RED]] {
        let mut source = mesh_of(&triangle, &[[0, 1, 2], [0, 1, 2]]);
        source.face_colors = Some(colors.to_vec());
        rebuilt.restore_face_colors_from_surfaces(&source);
        assert_eq!(rebuilt.face_colors, Some(vec![colors[0]]));
    }
}

/// A cap made of rings, one inside the next: only the outermost touches the wall, and the green
/// floor is far nearer the middle than any of it. The wall's color fills in ring by ring.
#[test]
fn a_cap_several_rings_deep_takes_the_color_of_its_rim() {
    const SIDES: i32 = 12;
    const RINGS: i32 = 6;
    let ring = |mesh: &mut Mesh, radius: f64, z: f64| {
        for side in 0..SIDES {
            let angle = std::f64::consts::TAU * f64::from(side) / f64::from(SIDES);
            mesh.vertices.push(Vector3Float::new(
                radius * angle.cos(),
                radius * angle.sin(),
                z,
            ));
        }
    };
    // The floor's rim, then the cap's rings from the wall in.
    let mut rebuilt = Mesh::new();
    ring(&mut rebuilt, 60.0, 0.0);
    for k in 0..RINGS {
        ring(&mut rebuilt, 60.0 - 10.0 * f64::from(k), 1.0);
    }
    let band = |mesh: &mut Mesh, outer: i32, inner: i32| {
        for side in 0..SIDES {
            let next = (side + 1) % SIDES;
            let (a, b) = (outer * SIDES + side, outer * SIDES + next);
            let (c, d) = (inner * SIDES + side, inner * SIDES + next);
            mesh.faces.add(a, b, d, &mesh.vertices);
            mesh.faces.add(a, d, c, &mesh.vertices);
        }
    };
    for side in 1..SIDES - 1 {
        rebuilt.faces.add(0, side + 1, side, &rebuilt.vertices);
    }
    let floor = rebuilt.faces.len();
    band(&mut rebuilt, 0, 1);
    let kept = rebuilt.faces.len();
    let mut source = rebuilt.clone();
    source.face_colors = Some(
        (0..kept)
            .map(|face| if face < floor { GREEN } else { RED })
            .collect(),
    );
    for k in 1..RINGS {
        band(&mut rebuilt, k, k + 1);
    }
    let last = RINGS * SIDES;
    for side in 1..SIDES - 1 {
        rebuilt
            .faces
            .add(last, last + side, last + side + 1, &rebuilt.vertices);
    }
    assert!(rebuilt.is_closed_consistently_wound());

    rebuilt.restore_face_colors_from_surfaces(&source);
    let colors = rebuilt.face_colors.expect("painted");
    assert!(colors[..floor].iter().all(|c| *c == GREEN));
    assert!(colors[floor..].iter().all(|c| *c == RED));
}

/// Paints one small triangle just outside each of `edges`, sloped so it lies on no side of
/// `source`, as a face laid along that edge would be painted. Outside, because from there the
/// nearest edge is also at the nearest face of the search tree's boxes.
fn colors_laid_beside(source: &Mesh, graph: &MeshEdgeGraph, edges: &[i32]) -> Vec<Color> {
    let middle = source.get_axis_aligned_bounding_box().center();
    let mut laid = Mesh::new();
    for &edge in edges {
        let [a, b] = [graph.get_vertex0(edge), graph.get_vertex1(edge)]
            .map(|v| source.vertices[v as usize].as_vector3());
        let along = (b - a).get_normal();
        let at = (a + b) / 2.0;
        let outward = (at - middle).get_normal();
        let first = laid.vertices.len() as i32;
        for p in [
            at - along + outward * 0.4,
            at + along + outward * 0.4,
            at + outward + along.cross(outward) * 0.5,
        ] {
            laid.vertices.push(Vector3Float::from_vector3(p));
        }
        laid.faces.add(first, first + 1, first + 2, &laid.vertices);
    }
    laid.restore_face_colors_from_surfaces_and_edges(source, graph, edges);
    laid.face_colors.expect("painted")
}

/// The edges two sides of `mesh` meet at, leaving out those inside a side.
fn edges_between_sides(mesh: &Mesh, graph: &MeshEdgeGraph) -> Vec<i32> {
    (0..graph.edge_count())
        .filter(|&edge| {
            let [a, b] = graph.get_faces(edge) else {
                return false;
            };
            normal(mesh, *a as usize).dot(normal(mesh, *b as usize)) < 0.5
        })
        .collect()
}

/// A few hundred units from the origin a box of the search tree is rounded by more than its
/// padding. Every face still finds its nearest edge, wherever the part stands.
#[test]
fn faces_find_their_edge_however_far_from_the_origin() {
    for step in 0..400 {
        let at = [
            331.7 + 1.7313 * f64::from(step),
            -977.1 + 1.3177 * f64::from(step),
            412.9 + 1.1019 * f64::from(step),
        ];
        let mut source = create_cube(187.3, 143.9, 91.7);
        for v in &mut source.vertices {
            let p = v.as_vector3();
            *v = Vector3Float::new(p.x + at[0], p.y + at[1], p.z + at[2]);
        }
        // Green is every side but the top and covers more than it, so every edge is green.
        let source = paint(source, |n| if n.z > 0.5 { RED } else { GREEN });
        let graph = MeshEdgeGraph::create(&source);
        let edges = edges_between_sides(&source, &graph);
        assert_eq!(edges.len(), 12);
        for color in colors_laid_beside(&source, &graph, &edges) {
            assert_eq!(color, GREEN, "at {at:?}");
        }
    }
}

/// Three red sides and three green ones cover the same area. Which of the two an edge takes is
/// settled by the colors and not by the faces at that edge, so no rim is part one and part other.
#[test]
fn colors_of_equal_area_are_settled_alike_at_every_edge() {
    // In the cube's own order: front, back and left red; right, top and bottom green.
    let source = paint(create_cube(20.0, 20.0, 20.0), |n| {
        if n.z.abs() > 0.5 || n.x < -0.5 {
            RED
        } else {
            GREEN
        }
    });
    let graph = MeshEdgeGraph::create(&source);
    let mixed: Vec<i32> = edges_between_sides(&source, &graph)
        .into_iter()
        .filter(|&edge| {
            let colors = source.face_colors.as_ref().expect("painted");
            let faces = graph.get_faces(edge);
            colors[faces[0] as usize] != colors[faces[1] as usize]
        })
        .collect();
    assert_eq!(mixed.len(), 8);
    for color in colors_laid_beside(&source, &graph, &mixed) {
        assert_eq!(color, RED, "the color the lowest face wears");
    }
}
