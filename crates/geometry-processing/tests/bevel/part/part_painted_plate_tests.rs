//! The colors of a painted part's bevel, through the real boolean and the real surface part
//! builder: a red plate with a green cylinder cut through it, so the plate is red and the bore
//! green. Rounding or chamfering it leaves every face it kept in its own color, whatever else
//! lies near it in a plate this thin, and paints the new faces as one of the two surfaces the
//! picked edges join.

use std::f64::consts::TAU;
use std::rc::Rc;
use std::sync::Arc;

use solidmesh::bevel::part::surface_part_builder::BevelSurfacePartBuilder;
use solidmesh::bevel::part::BevelRouting;
use solidmesh::bevel::BevelRebuildAdvisories;
use solidmesh::topology::{BevelEdgeGroup, BevelEdgeGroupResolution, FeatureEdge, FeatureEdgeSet};
use solidmesh_math::{Color, Matrix4X4, Vector3, Vector3Float};
use solidmesh_mesh::csg::{boolean_processing::do_boolean, BooleanOptions, CsgModes};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, Mesh};

const RED: Color = Color::rgba(255, 0, 0, 255);
const GREEN: Color = Color::rgba(0, 255, 0, 255);
const BLUE: Color = Color::rgba(0, 0, 255, 255);

/// The plate, along x, y and z.
const PLATE: [f64; 3] = [3.0, 80.0, 60.0];
const BORE_RADIUS: f64 = 18.0;
const BORE_SIDES: i32 = 96;

/// The bend threshold a MatterCAD bevel starts with: a gentler turn is part of a surface.
const BEND_DEGREES: f64 = 20.0;

/// A closed cylinder along x, `sides` flat sides round.
fn cylinder_along_x(radius: f64, length: f64, sides: i32) -> Mesh {
    let mut mesh = Mesh::default();
    for x in [-length / 2.0, length / 2.0] {
        mesh.vertices.push(Vector3Float::new(x, 0.0, 0.0));
        for side in 0..sides {
            let angle = TAU * f64::from(side) / f64::from(sides);
            mesh.vertices.push(Vector3Float::new(
                x,
                radius * angle.cos(),
                radius * angle.sin(),
            ));
        }
    }
    let far = sides + 1;
    for side in 0..sides {
        let (a, b) = (1 + side, 1 + (side + 1) % sides);
        for [p, q, r] in [
            [0, b, a],
            [far, far + a, far + b],
            [a, b, far + b],
            [a, far + b, far + a],
        ] {
            mesh.faces.add(p, q, r, &mesh.vertices);
        }
    }
    assert!(mesh.is_closed_consistently_wound() && mesh.get_volume() > 0.0);
    mesh
}

fn plate_with_bore(colors: Option<[Color; 2]>) -> Mesh {
    do_boolean(
        &create_cube(PLATE[0], PLATE[1], PLATE[2]),
        Matrix4X4::IDENTITY,
        &cylinder_along_x(BORE_RADIUS, 10.0, BORE_SIDES),
        Matrix4X4::IDENTITY,
        CsgModes::Subtract,
        &CancelToken::new(),
        &BooleanOptions {
            mesh_colors: colors.map(|pair| pair.to_vec()),
            ..BooleanOptions::default()
        },
    )
    .expect("the bore cuts")
}

fn corners(mesh: &Mesh, face: usize) -> [Vector3; 3] {
    let f = mesh.faces[face];
    [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize].as_vector3())
}

fn normal(mesh: &Mesh, face: usize) -> Vector3 {
    let [a, b, c] = corners(mesh, face);
    (b - a).cross(c - a).get_normal()
}

/// What part of the bevelled plate a face is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    /// One of the two 80 x 60 sides, by the sign of its x.
    Broad(bool),
    Bore,
    /// The plate's narrow outer walls.
    Wall,
    /// Laid by the bevel.
    Blend,
}

fn part_of(mesh: &Mesh, face: usize) -> Part {
    let n = normal(mesh, face);
    let at = corners(mesh, face);
    let all = |test: &dyn Fn(Vector3) -> bool| at.iter().all(|p| test(*p));
    // The bore's sides are flat, so a point cut partway along one is inside the circle by up to
    // the side's bow.
    let bow = BORE_RADIUS * (1.0 - (TAU / f64::from(BORE_SIDES) / 2.0).cos());
    let on_bore = |p: Vector3| {
        let radius = p.y.hypot(p.z);
        radius > BORE_RADIUS - bow - 1e-3 && radius < BORE_RADIUS + 1e-3
    };
    if n.x.abs() > 0.99999 && all(&|p| (p.x.abs() - PLATE[0] / 2.0).abs() < 1e-4) {
        Part::Broad(n.x > 0.0)
    } else if n.x.abs() < 1e-3 && all(&on_bore) {
        Part::Bore
    } else if n.y.abs() > 0.99999 && all(&|p| (p.y.abs() - PLATE[1] / 2.0).abs() < 1e-4)
        || n.z.abs() > 0.99999 && all(&|p| (p.z.abs() - PLATE[2] / 2.0).abs() < 1e-4)
    {
        Part::Wall
    } else {
        Part::Blend
    }
}

/// The plate's two short top edges, 3 mm long.
fn top_short_edges(features: &FeatureEdgeSet) -> Vec<Vec<FeatureEdge>> {
    let at_corner = |p: Vector3, side: f64| {
        (p.y - side * PLATE[1] / 2.0).abs() < 1e-4 && (p.z - PLATE[2] / 2.0).abs() < 1e-4
    };
    [-1.0, 1.0]
        .map(|side| {
            let edges: Vec<FeatureEdge> = features
                .edges()
                .iter()
                .filter(|e| at_corner(e.start, side) && at_corner(e.end, side))
                .copied()
                .collect();
            assert_eq!(edges.len(), 1);
            edges
        })
        .to_vec()
}

/// The bore's rim on the plate's +x side.
fn bore_rim(features: &FeatureEdgeSet) -> Vec<Vec<FeatureEdge>> {
    let on_rim = |p: Vector3| {
        (p.x - PLATE[0] / 2.0).abs() < 1e-4 && (p.y.hypot(p.z) - BORE_RADIUS).abs() < 1e-3
    };
    let edges: Vec<FeatureEdge> = features
        .edges()
        .iter()
        .filter(|e| on_rim(e.start) && on_rim(e.end))
        .copied()
        .collect();
    assert_eq!(edges.len(), BORE_SIDES as usize);
    vec![edges]
}

fn bevel(
    mesh: Mesh,
    picks: impl Fn(&FeatureEdgeSet) -> Vec<Vec<FeatureEdge>>,
    size: f64,
    round: bool,
) -> (Mesh, Color) {
    bevel_by(BevelRouting::default(), mesh, picks, size, round)
}

/// [`bevel_with`] at 8 segments a quarter turn.
fn bevel_by(
    routing: BevelRouting,
    mesh: Mesh,
    picks: impl Fn(&FeatureEdgeSet) -> Vec<Vec<FeatureEdge>>,
    size: f64,
    round: bool,
) -> (Mesh, Color) {
    bevel_with(routing, mesh, picks, size, 8, round)
}

/// `mesh` with every group of edges `picks` names beveled at `size`, and the part's own color.
pub(super) fn bevel_with(
    routing: BevelRouting,
    mesh: Mesh,
    picks: impl Fn(&FeatureEdgeSet) -> Vec<Vec<FeatureEdge>>,
    size: f64,
    segments: i32,
    round: bool,
) -> (Mesh, Color) {
    let features = Arc::new(FeatureEdgeSet::create_with_angle(&mesh, BEND_DEGREES));
    let resolutions: Vec<_> = picks(&features)
        .into_iter()
        .map(|edges| BevelEdgeGroupResolution {
            group: BevelEdgeGroup::default(),
            features: features.clone(),
            failure_reason: None,
            seed_edge_index: 0,
            edges,
            chain: None,
            face_group: None,
        })
        .collect();
    let count = resolutions.len();
    let graph = mesh.get_mesh_edge_graph();
    let mut builder = BevelSurfacePartBuilder::new(
        vec![BevelEdgeGroup::default(); count],
        resolutions,
        vec![true; count],
        Rc::new(BevelRebuildAdvisories::new(None::<Vec<_>>)),
        Arc::new(mesh),
        graph,
        size,
        segments,
        round,
        Matrix4X4::IDENTITY,
        BLUE,
        None,
        None,
        None,
    );
    builder.set_routing(routing);
    let outcome = builder.build(&CancelToken::new()).expect("the part builds");
    for row in outcome.group_results.iter().flatten() {
        assert!(!row.failed(), "{:?}", row.failure);
    }
    let built = outcome.mesh.expect("the part publishes its bevel");
    assert!(built.is_closed_consistently_wound());
    (built, outcome.color)
}

/// Checks every face's color against `expected`, and that the part shows every kind in `kinds`.
fn assert_colors(built: &Mesh, kinds: &[Part], expected: impl Fn(Part) -> Color) {
    let colors = built.face_colors.as_ref().expect("the part stays painted");
    assert_eq!(colors.len(), built.faces.len());
    let parts: Vec<Part> = (0..built.faces.len()).map(|f| part_of(built, f)).collect();
    for kind in kinds {
        let count = parts.iter().filter(|p| *p == kind).count();
        assert!(count > 0, "no face is {kind:?}");
    }
    let wrong: Vec<_> = (0..parts.len())
        .filter(|&f| colors[f] != expected(parts[f]))
        .map(|f| (f, parts[f], colors[f]))
        .collect();
    assert!(
        wrong.is_empty(),
        "{} of {} faces wear the wrong color: {:?}",
        wrong.len(),
        parts.len(),
        &wrong[..wrong.len().min(6)]
    );
}

fn red_with_green_bore(part: Part) -> Color {
    if part == Part::Bore {
        GREEN
    } else {
        RED
    }
}

const ALL_KINDS: [Part; 5] = [
    Part::Broad(false),
    Part::Broad(true),
    Part::Bore,
    Part::Wall,
    Part::Blend,
];

#[test]
fn a_chamfer_leaves_the_plate_red_and_the_bore_green() {
    let plate = plate_with_bore(Some([RED, GREEN]));
    let (built, _) = bevel(plate, top_short_edges, 20.0, false);
    assert_colors(&built, &ALL_KINDS, red_with_green_bore);
}

#[test]
fn a_fillet_leaves_the_plate_red_and_the_bore_green() {
    let plate = plate_with_bore(Some([RED, GREEN]));
    let (built, _) = bevel(plate, top_short_edges, 20.0, true);
    assert_colors(&built, &ALL_KINDS, red_with_green_bore);
}

/// The edge joins a red face to a green one, so the whole band is painted as the surface that
/// covers more of the part: one color all the way round, never a striped rim. Each of the three
/// constructions cuts the bore's sides its own way.
#[test]
fn a_bevel_between_two_colors_is_one_color_all_round() {
    let level_line = BevelRouting::default();
    let strips = BevelRouting {
        level_line: false,
        ..level_line
    };
    let sections = BevelRouting {
        sections: true,
        ..strips
    };
    for routing in [level_line, strips, sections] {
        for round in [false, true] {
            let plate = plate_with_bore(Some([RED, GREEN]));
            let (built, _) = bevel_by(routing, plate, bore_rim, 1.0, round);
            assert_colors(&built, &ALL_KINDS, red_with_green_bore);
        }
    }
}

#[test]
fn a_thin_plate_keeps_a_different_color_on_each_side() {
    for round in [false, true] {
        let mut plate = plate_with_bore(Some([RED, GREEN]));
        for face in 0..plate.faces.len() {
            if part_of(&plate, face) == Part::Broad(false) {
                plate.face_colors.as_mut().expect("painted")[face] = BLUE;
            }
        }
        let (built, _) = bevel(plate, top_short_edges, 20.0, round);
        assert_colors(&built, &ALL_KINDS, |part| match part {
            Part::Broad(false) => BLUE,
            _ => red_with_green_bore(part),
        });
    }
}

#[test]
fn an_unpainted_plate_stays_unpainted() {
    let (built, color) = bevel(plate_with_bore(None), top_short_edges, 20.0, false);
    assert!(built.face_colors.is_none());
    assert_eq!(color, BLUE, "the part's own color still shows");
}
