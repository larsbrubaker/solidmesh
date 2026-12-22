//! The hard cases of a painted part's bevel colors: a rim far from the origin, two colors that
//! cover the same area, a round so small its first strip nearly lies on the wall it leaves, and a
//! wall whose edge the build re-tiles through a sliver's corner. In each a face the part had keeps
//! its color, and a face the bevel laid wears one of the two its edge joins, the same one all the
//! way along.

use solidmesh::bevel::part::BevelRouting;
use solidmesh::topology::{FeatureEdge, FeatureEdgeSet};
use solidmesh_math::{Color, Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::csg::{boolean_processing::do_boolean, BooleanOptions, CsgModes};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, Mesh};

use super::part_painted_plate_tests::bevel_with;

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);

fn corners(mesh: &Mesh, face: usize) -> [Vector3; 3] {
    let f = mesh.faces[face];
    [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize].as_vector3())
}

fn normal(mesh: &Mesh, face: usize) -> Vector3 {
    let [a, b, c] = corners(mesh, face);
    (b - a).cross(c - a).get_normal()
}

/// `mesh` with each face painted by its normal.
fn paint(mut mesh: Mesh, color: impl Fn(Vector3) -> Color) -> Mesh {
    let colors = (0..mesh.faces.len())
        .map(|f| color(normal(&mesh, f)))
        .collect();
    mesh.face_colors = Some(colors);
    mesh
}

/// The edges whose two ends both pass `at`, as one group.
fn edges_at(features: &FeatureEdgeSet, at: impl Fn(Vector3) -> bool) -> Vec<Vec<FeatureEdge>> {
    let edges: Vec<FeatureEdge> = features
        .edges()
        .iter()
        .filter(|e| at(e.start) && at(e.end))
        .copied()
        .collect();
    assert!(!edges.is_empty(), "the pick finds its edges");
    vec![edges]
}

/// Checks every face against `expected`, `None` being a face the bevel laid, which must wear
/// `laid`. There must be some of those.
fn assert_colors(built: &Mesh, laid: Color, expected: impl Fn(usize) -> Option<Color>) {
    let colors = built.face_colors.as_ref().expect("the part stays painted");
    let wrong: Vec<_> = (0..built.faces.len())
        .filter(|&f| colors[f] != expected(f).unwrap_or(laid))
        .map(|f| (expected(f), colors[f], corners(built, f)))
        .collect();
    assert!((0..built.faces.len()).any(|f| expected(f).is_none()));
    assert!(
        wrong.is_empty(),
        "{} of {} faces wear the wrong color: {:?}",
        wrong.len(),
        built.faces.len(),
        &wrong[..wrong.len().min(4)]
    );
}

/// A plate standing 500 to 1000 mm from the origin, where one `f32` step is ten times what it is
/// near it. The window's rim joins the red plate to green window walls.
#[test]
fn a_rim_far_from_the_origin_is_one_color_all_round() {
    let window = [201.7, 149.3];
    for (x, y) in [(601.3, 702.9), (-851.1, 523.7), (703.3, -811.7)] {
        let place = Matrix4X4::create_translation(x, y, 0.0);
        let plate = do_boolean(
            &create_cube(280.0, 240.0, 3.0),
            place,
            &create_cube(window[0], window[1], 10.0),
            place,
            CsgModes::Subtract,
            &CancelToken::new(),
            &BooleanOptions {
                mesh_colors: Some(vec![RED, GREEN]),
                ..BooleanOptions::default()
            },
        )
        .expect("the window cuts");
        let in_window = |p: Vector3| {
            (p.x - x).abs() < window[0] / 2.0 + 0.01 && (p.y - y).abs() < window[1] / 2.0 + 0.01
        };
        let (built, _) = bevel_with(
            BevelRouting::default(),
            plate,
            |features| edges_at(features, |p| in_window(p) && p.z > 1.0),
            1.0,
            8,
            false,
        );
        assert_colors(&built, RED, |face| {
            let n = normal(&built, face);
            let [a, b, c] = corners(&built, face);
            let sloped = n.z.abs() > 0.1 && n.z.abs() < 0.9;
            if sloped {
                None
            } else if n.z.abs() < 0.1 && [a, b, c].into_iter().all(in_window) {
                Some(GREEN)
            } else {
                Some(RED)
            }
        });
    }
}

/// Three red sides and three green ones of a cube cover exactly the same area. The rim of the
/// bottom meets both colors and is still all one of them: the one on the lowest face.
#[test]
fn a_rim_between_two_colors_of_equal_area_is_one_color_all_round() {
    let side = |n: Vector3| {
        if n.z.abs() > 0.5 || n.x < -0.5 {
            RED
        } else {
            GREEN
        }
    };
    for round in [false, true] {
        for level in [-10.0, 10.0] {
            let cube = paint(create_cube(20.0, 20.0, 20.0), side);
            let lowest = cube.face_colors.as_ref().expect("painted")[0];
            let (built, _) = bevel_with(
                BevelRouting::default(),
                cube,
                |features| edges_at(features, |p| (p.z - level).abs() < 1e-6),
                2.0,
                8,
                round,
            );
            let colors = built.face_colors.as_ref().expect("painted");
            let mut seen = 0;
            for (face, color) in colors.iter().enumerate() {
                let n = normal(&built, face);
                let flat = [n.x, n.y, n.z].iter().any(|k| k.abs() > 0.99999);
                if flat {
                    continue;
                }
                seen += 1;
                assert_eq!(*color, lowest, "face {face}, facing {n:?}");
            }
            assert!(seen > 0);
        }
    }
}

/// At 105 mm from the origin, a small round of many segments leaves its wall so gently that its
/// first strip is nearly on it. The strip is still part of the round.
#[test]
fn the_first_strip_of_a_small_fine_round_is_the_rounds_color() {
    for radius in [0.2, 0.5, 0.9] {
        let block = paint(create_cube(210.0, 210.0, 210.0), |n| {
            if n.z > 0.5 {
                RED
            } else {
                GREEN
            }
        });
        let (built, _) = bevel_with(
            BevelRouting::default(),
            block,
            |features| edges_at(features, |p| p.x > 104.0 && p.z > 104.0),
            radius,
            32,
            true,
        );
        assert_colors(&built, GREEN, |face| {
            let n = normal(&built, face);
            if n.z > 0.99999 {
                Some(RED)
            } else if [n.x, n.y, n.z].iter().any(|k| k.abs() > 0.99999) {
                Some(GREEN)
            } else {
                None
            }
        });
    }
}

/// A 40 mm block with a sliver along the diagonal of its green side: 0.0015 mm wide and leaning
/// 15 degrees into the block, with the half of the side beyond it bent by a degree, so the build
/// takes the sliver out by re-tiling the flat half through its corner. That tips the flat half
/// farther off where it was than rounding explains. It is still the green side.
#[test]
fn a_wall_retiled_through_a_sliver_keeps_its_color() {
    const SIZE: f64 = 36.0;
    const WIDTH: f64 = 1.5e-3;
    let lean = 15f64.to_radians();
    let mut block = create_cube(40.0, 40.0, 40.0);
    let green: Vec<usize> = (0..12).filter(|&f| normal(&block, f).x < -0.5).collect();
    let [flat, bent] = green[..] else {
        panic!("a side is two triangles");
    };
    let corners_of = |mesh: &Mesh, face: usize| {
        let f = mesh.faces[face];
        [f.v0, f.v1, f.v2]
    };
    let flat_corners = corners_of(&block, flat);
    let shared = |v: i32| flat_corners.contains(&v);
    let mut turned = corners_of(&block, bent);
    while shared(turned[2]) {
        turned.rotate_left(1);
    }
    let [p, q, far] = turned;
    let kept = flat_corners
        .into_iter()
        .find(|v| *v != p && *v != q)
        .expect("the flat half's own corner");
    let at = |mesh: &Mesh, v: i32| mesh.vertices[v as usize].as_vector3();
    let middle = (at(&block, p) + at(&block, q)) / 2.0;
    let across = (at(&block, far) - middle).get_normal();
    let apex = block.vertices.len() as i32;
    let apex_at = middle + across * (WIDTH * lean.cos()) + Vector3::UNIT_X * (WIDTH * lean.sin());
    block.vertices.push(Vector3Float::from_vector3(apex_at));
    let moved = at(&block, far) + Vector3::UNIT_X * 0.5;
    block.vertices[far as usize] = Vector3Float::from_vector3(moved);

    let mut split = Mesh::new();
    split.vertices = block.vertices.clone();
    for face in 0..block.faces.len() {
        let [a, b, c] = corners_of(&block, face);
        if face == bent {
            split.faces.add(p, q, apex, &split.vertices);
            split.faces.add(apex, q, far, &split.vertices);
            split.faces.add(p, apex, far, &split.vertices);
        } else {
            split.faces.add(a, b, c, &split.vertices);
        }
    }
    assert!(split.is_closed_consistently_wound());
    let split = paint(split, |n| if n.x < -0.5 { GREEN } else { RED });

    let (built, _) = bevel_with(
        BevelRouting::default(),
        split.clone(),
        |features| edges_at(features, |p| p.x > 19.0 && p.z > 19.0),
        SIZE,
        8,
        false,
    );
    let is_at = |p: Vector3, v: i32| (p - at(&split, v)).length() < 1e-6;
    assert!(
        (0..built.faces.len()).any(|f| {
            let on = corners(&built, f);
            on.iter().any(|p| is_at(*p, apex)) && on.iter().any(|p| is_at(*p, kept))
        }),
        "the build re-tiles the flat half through the sliver"
    );
    assert_colors(&built, RED, |face| {
        let n = normal(&built, face);
        if n.x < -0.9 {
            Some(GREEN)
        } else if n.x > 0.01 && n.z > 0.01 {
            None
        } else {
            Some(RED)
        }
    });
}
