//! Touching against overlapping in `mesh_distance::between` where the shared solid's surface
//! lies on both parts' surfaces: identical duplicates, a part flush in another's corner and a
//! part wholly inside another with faces in common overlap, while a plug filling an empty pocket
//! and a box rounded a few f32 steps into an inside corner (floor and wall, or floor and two
//! walls) touch. Lids placed anywhere up to 1000 mm from the origin touch when rounding alone
//! leaves them up to four f32 steps in, and overlap when sunk 0.001 or 0.01 mm. The box and lid
//! helpers are `mesh_distance_contact_tests`'.

use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::minkowski_processing::sphere_mesh;
use solidmesh_mesh::csg::{boolean_processing, BooleanOptions, CsgModes};
use solidmesh_mesh::mesh_distance::between;
use solidmesh_mesh::{CancelToken, Mesh};

use super::mesh_distance_contact_tests::{box_between, overlaps, steps_below, union};

/// `mesh` with every corner moved by `offset`, through the f32 store as a placed part is.
fn moved(mesh: &Mesh, offset: Vector3) -> Mesh {
    let mut placed = Mesh::new();
    placed.copy_all_faces(mesh, Matrix4X4::create_translation_vector(offset));
    placed
}

#[test]
fn identical_duplicates_overlap() {
    let block = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    assert!(overlaps(&block, &block.clone()), "two identical boxes");
    let ball = sphere_mesh(5.0, 48).expect("a sphere");
    assert!(overlaps(&ball, &ball.clone()), "two identical spheres");
    let far = moved(&ball, Vector3::new(700.0, -650.0, 240.0));
    assert!(
        overlaps(&far, &far.clone()),
        "two identical spheres far out"
    );
}

#[test]
fn a_part_flush_in_another_overlaps() {
    let outer = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    // Three faces in common: the inner box fills the outer's corner.
    let corner = box_between([0.0, 0.0, 0.0], [5.0, 5.0, 5.0]);
    assert!(overlaps(&outer, &corner));
    assert!(overlaps(&corner, &outer));
    // Five faces in common: the lower half of the outer box.
    let half = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 5.0]);
    assert!(overlaps(&outer, &half));
    // A thin skin flush with the outer box's top: 0.01 mm of shared solid.
    let skin = box_between([0.0, 0.0, 10.0 - 0.01], [10.0, 10.0, 10.0]);
    assert!(overlaps(&outer, &skin));
}

#[test]
fn a_plug_filling_an_empty_pocket_touches() {
    // The pocket is empty space in the block, so a plug that exactly fills it shares no solid:
    // it touches the pocket's floor and four walls.
    let block = box_between([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
    let pocket = box_between([5.0, 5.0, 4.0], [15.0, 15.0, 11.0]);
    let cup = boolean_processing::do_array(
        &[
            (&block, Matrix4X4::IDENTITY),
            (&pocket, Matrix4X4::IDENTITY),
        ],
        CsgModes::Subtract,
        &CancelToken::new(),
        &BooleanOptions::default(),
    )
    .expect("pocket cut");
    let plug = box_between([5.0, 5.0, 4.0], [15.0, 15.0, 10.0]);
    assert!(!overlaps(&cup, &plug));
    assert!(!overlaps(&plug, &cup));
    // Sunk a hundredth of a millimetre too low it shares solid with the floor.
    let low = box_between([5.0, 5.0, 4.0 - 0.01], [15.0, 15.0, 10.0]);
    assert!(overlaps(&cup, &low));
}

#[test]
fn a_box_rounded_into_an_inside_corner_touches() {
    // A floor with a wall along x = 200 and one along y = 200, and a box set into the corner
    // that rounding left four f32 steps (of 240) into the floor and each wall. The three thin
    // slabs meet at the corner, where the shared solid is a little thicker than any slab.
    let floor_top = 240.0f32;
    let a = union(&[
        box_between([100.0, 100.0, 200.0], [220.0, 220.0, floor_top]),
        box_between([200.0, 100.0, 200.0], [220.0, 220.0, 250.0]),
        box_between([100.0, 200.0, 200.0], [220.0, 220.0, 250.0]),
    ]);
    let into_floor = steps_below(floor_top, 4);
    let wall_x = 200.0f32 + (steps_below(240.0, 4) - 240.0).abs();
    let two_walls = box_between([150.0, 150.0, into_floor], [wall_x, wall_x, 249.0]);
    assert!(!overlaps(&a, &two_walls), "floor and two walls");
    assert!(!overlaps(&two_walls, &a), "box first");
    let one_wall = box_between([150.0, 120.0, into_floor], [wall_x, 180.0, 249.0]);
    assert!(!overlaps(&a, &one_wall), "floor and one wall");
}

/// A small deterministic generator, so the placements are the same on every run.
struct Placements(u64);

impl Placements {
    /// The next value in `low..high`.
    fn next(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let unit = (self.0 >> 11) as f64 / (1u64 << 53) as f64;
        low + (high - low) * unit
    }
}

#[test]
fn lids_placed_anywhere_touch_through_rounding_and_overlap_when_sunk() {
    let mut place = Placements(0x5eed);
    for placement in 0..60 {
        let x = place.next(-1000.0, 960.0) as f32;
        let y = place.next(-1000.0, 960.0) as f32;
        let top = place.next(1.0, 990.0) as f32;
        let plate = box_between([x - 20.0, y - 20.0, top - 3.0], [x + 20.0, y + 20.0, top]);
        let side = [40.0f32, 10.0, 0.25][placement % 3];
        let lid_at = |bottom: f32| {
            let (lx, ly) = (x - side / 2.0, y - side / 2.0);
            box_between([lx, ly, bottom], [lx + side, ly + side, bottom + 10.0])
        };
        for steps in 0..=4 {
            let resting = lid_at(steps_below(top, steps));
            assert!(
                !overlaps(&plate, &resting),
                "a {side} mm lid {steps} steps into a plate at ({x}, {y}, {top}) reads overlapping"
            );
        }
        for sink in [0.001f32, 0.01] {
            let sunk = lid_at(top - sink);
            assert!(
                overlaps(&plate, &sunk),
                "a {side} mm lid sunk {sink} mm at ({x}, {y}, {top}) reads touching"
            );
        }
    }
}

#[test]
fn a_cancelled_check_of_meeting_parts_is_cancelled() {
    let cancel = CancelToken::new();
    cancel.cancel();
    let block = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    assert!(between(&block, &block.clone(), &cancel).is_err());
}

/// `mesh` with its corners shifted so its lowest corner sits at `bottom`, the shift applied to
/// each stored f32 corner (so the lowest lands exactly) and to x and y by `x` and `y`.
fn standing_at(mesh: &Mesh, x: f32, y: f32, bottom: f32) -> Mesh {
    let low = mesh
        .vertices
        .iter()
        .map(|v| v.z)
        .fold(f32::INFINITY, f32::min);
    let mut placed = mesh.clone();
    for v in placed.vertices.iter_mut() {
        v.x += x;
        v.y += y;
        v.z = if v.z == low {
            bottom
        } else {
            v.z - low + bottom
        };
    }
    placed.mark_as_changed();
    placed
}

#[test]
fn a_ball_on_a_plate_touches_at_its_lowest_point_and_overlaps_when_sunk() {
    // A point contact: the shared solid of a sink is a thin lens, a few tenths of a millimetre
    // across, at bed scale.
    let ball = sphere_mesh(5.0, 64).expect("a sphere");
    let top = 240.0f32;
    let plate = box_between([180.0, 180.0, top - 3.0], [220.0, 220.0, top]);
    let resting = standing_at(&ball, 200.0, 200.0, top);
    assert!(!overlaps(&plate, &resting), "resting on its lowest point");
    for steps in 1..=4 {
        let rounded = standing_at(&ball, 200.0, 200.0, steps_below(top, steps));
        assert!(!overlaps(&plate, &rounded), "{steps} steps in");
    }
    for sink in [0.001f32, 0.01] {
        let sunk = standing_at(&ball, 200.0, 200.0, top - sink);
        assert!(overlaps(&plate, &sunk), "sunk {sink} mm reads touching");
        assert!(overlaps(&sunk, &plate), "ball first, sunk {sink} mm");
    }
}

#[test]
fn a_turned_lid_overlaps_when_sunk_and_touches_when_resting() {
    // Turned about z, so its sides cross the plate's edges at an angle and the shared solid's
    // faces are cut by the boolean; z stays exact.
    let lid = box_between([-6.0, -6.0, 0.0], [6.0, 6.0, 10.0]);
    let turn = Matrix4X4::create_rotation_z(37f64.to_radians())
        * Matrix4X4::create_translation(-150.0, 120.0, 0.0);
    let mut turned = Mesh::new();
    turned.copy_all_faces(&lid, turn);
    let plate = box_between([-170.0, 100.0, 0.0], [-130.0, 140.0, 240.0]);
    let at = |bottom: f32| standing_at(&turned, 0.0, 0.0, bottom);
    assert!(!overlaps(&plate, &at(240.0)), "resting");
    assert!(
        !overlaps(&plate, &at(steps_below(240.0, 2))),
        "two steps in"
    );
    assert!(overlaps(&plate, &at(240.0 - 0.001)), "sunk 0.001 mm");
}
