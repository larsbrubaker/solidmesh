//! Touching against overlapping in `mesh_distance::between`: a lid resting on a plate whose
//! stored f32 corners leave it one step inside or above the plate touches, while a sink deeper
//! than coordinate rounding (0.001 mm and 0.01 mm at bed scale, under a broad lid or a 0.25 mm
//! pin whose shared volume is tiny, or beside or joined to a part that only touches) overlaps, as
//! do boxes sharing a millimetre or pushed a thousandth sideways into each other (alone, or a
//! small tab beside a broad touch) and a box inside another. A caller's own tolerance moves the line; a NaN one makes every crossing overlap.

use solidmesh_math::Matrix4X4;
use solidmesh_mesh::csg::{boolean_processing, BooleanOptions, CsgModes};
use solidmesh_mesh::mesh_distance::{between, between_with_contact_tolerance};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, Mesh};

/// An axis-aligned box from `low` to `high`, its corners stored exactly as given (no transform
/// rounds them), so a test controls every f32 bit of the contact.
pub(super) fn box_between(low: [f32; 3], high: [f32; 3]) -> Mesh {
    let mut mesh = create_cube(1.0, 1.0, 1.0);
    for v in mesh.vertices.iter_mut() {
        v.x = if v.x < 0.0 { low[0] } else { high[0] };
        v.y = if v.y < 0.0 { low[1] } else { high[1] };
        v.z = if v.z < 0.0 { low[2] } else { high[2] };
    }
    mesh.mark_as_changed();
    mesh
}

/// A 40 x 40 plate on the bed with its top at `top`.
pub(super) fn plate(top: f32) -> Mesh {
    box_between([-20.0, -20.0, 0.0], [20.0, 20.0, top])
}

/// A 10 mm tall lid, `side` mm square, with its bottom at `bottom`.
pub(super) fn lid(side: f32, bottom: f32) -> Mesh {
    let half = side / 2.0;
    box_between([-half, -half, bottom], [half, half, bottom + 10.0])
}

/// The f32 `steps` steps below `value` (positive values only).
pub(super) fn steps_below(value: f32, steps: u32) -> f32 {
    f32::from_bits(value.to_bits() - steps)
}

/// The f32 `steps` steps above `value` (positive values only).
pub(super) fn steps_above(value: f32, steps: u32) -> f32 {
    f32::from_bits(value.to_bits() + steps)
}

pub(super) fn overlaps(a: &Mesh, b: &Mesh) -> bool {
    between(a, b, &CancelToken::new())
        .expect("not cancelled")
        .expect("both meshes have faces")
        .overlap
}

#[test]
fn a_lid_one_step_inside_a_plate_touches() {
    for (top, side) in [(3.0f32, 40.0f32), (10.0, 40.0), (100.0, 10.0)] {
        let sunk = lid(side, steps_below(top, 1));
        assert!(
            !overlaps(&plate(top), &sunk),
            "a {side} mm lid one f32 step into a plate topped at {top} reads overlapping"
        );
        assert!(
            !overlaps(&sunk, &plate(top)),
            "order matters: the lid first at {top} reads overlapping"
        );
    }
}

#[test]
fn a_lid_a_few_steps_inside_a_large_plate_touches() {
    // Corners reach a bed-scale part through several roundings (a typed position, a transform,
    // the f32 store), each worth up to a step of the largest coordinate.
    let sunk = lid(40.0, steps_below(240.0, 3));
    assert!(!overlaps(&plate(240.0), &sunk));
}

#[test]
fn a_lid_one_step_above_a_plate_does_not_overlap() {
    for (top, side) in [(3.0f32, 40.0f32), (10.0, 40.0), (100.0, 10.0)] {
        let raised = lid(side, steps_above(top, 1));
        let measured = between(&plate(top), &raised, &CancelToken::new())
            .expect("not cancelled")
            .expect("both meshes have faces");
        assert!(!measured.overlap, "raised one step at {top}");
        assert!(!measured.a_partly_inside_b && !measured.b_partly_inside_a);
    }
}

#[test]
fn a_lid_resting_exactly_on_a_plate_does_not_overlap() {
    let measured = between(&plate(3.0), &lid(40.0, 3.0), &CancelToken::new())
        .expect("not cancelled")
        .expect("both meshes have faces");
    assert!(!measured.overlap);
    assert_eq!(measured.surface_distance, 0.0);
}

#[test]
fn a_real_sink_at_bed_scale_overlaps() {
    // A bed-scale part: the plate's top at 240 mm, the lid reaching 250 mm.
    for sink in [0.001f32, 0.01] {
        for side in [40.0f32, 0.25] {
            let sunk = lid(side, 240.0 - sink);
            assert!(
                overlaps(&plate(240.0), &sunk),
                "a {side} mm lid sunk {sink} mm at 240 mm reads touching"
            );
        }
    }
}

#[test]
fn a_real_sink_beside_a_rounding_touch_overlaps() {
    // One mesh, two bodies: a broad block resting on the plate one f32 step in, and a 0.25 mm
    // pin sunk 0.01 mm beside it. The block's thin shared slab must not hide the pin's sink.
    let mut parts = box_between([-20.0, -20.0, steps_below(3.0, 1)], [0.0, 20.0, 13.0]);
    let pin = box_between([10.0, 10.0, 3.0 - 0.01], [10.25, 10.25, 13.0]);
    parts.copy_all_faces(&pin, Matrix4X4::IDENTITY);
    assert!(overlaps(&plate(3.0), &parts));
}

/// The union of `parts`, one closed solid.
pub(super) fn union(parts: &[Mesh]) -> Mesh {
    let operands: Vec<(&Mesh, Matrix4X4)> = parts
        .iter()
        .map(|part| (part, Matrix4X4::IDENTITY))
        .collect();
    boolean_processing::do_array(
        &operands,
        CsgModes::Union,
        &CancelToken::new(),
        &BooleanOptions::default(),
    )
    .expect("boxes union")
}

/// A lid (`lid_side` square, 10 mm tall, bottom at `bottom`) with a `peg_side` square peg
/// under its centre reaching down to `peg_bottom`, one closed solid.
pub(super) fn lid_with_peg(lid_side: f32, bottom: f32, peg_side: f32, peg_bottom: f32) -> Mesh {
    let half = peg_side / 2.0;
    let peg = box_between([-half, -half, peg_bottom], [half, half, bottom + 5.0]);
    union(&[lid(lid_side, bottom), peg])
}

#[test]
fn a_peg_sunk_under_a_lid_resting_one_step_in_overlaps() {
    // The lid's broad slab of rounding and the peg's real sink are one connected shared
    // solid; the sink must not be averaged away over the lid's footprint.
    for (top, lid_side, peg_side, sink) in [
        (3.0f32, 40.0f32, 0.5f32, 0.05f32),
        (3.0, 40.0, 1.0, 0.01),
        (200.0, 200.0, 5.0, 0.05),
    ] {
        let part = lid_with_peg(lid_side, steps_below(top, 1), peg_side, top - sink);
        let base = box_between(
            [-lid_side / 2.0, -lid_side / 2.0, 0.0],
            [lid_side / 2.0, lid_side / 2.0, top],
        );
        assert!(
            overlaps(&base, &part),
            "a {peg_side} mm peg sunk {sink} mm under a {lid_side} mm lid at {top} reads touching"
        );
        assert!(overlaps(&part, &base), "lid first at {top}");
    }
}

#[test]
fn boxes_sharing_a_thousandth_side_by_side_overlap() {
    // Every corner of the shared 0.001 mm sliver lies on both boxes' surfaces; only the inside
    // of its faces shows the depth.
    let a = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = box_between([10.0 - 0.001, 0.0, 0.0], [20.0, 10.0, 10.0]);
    assert!(overlaps(&a, &b));
    assert!(overlaps(&b, &a));
}

#[test]
fn a_tab_pushed_sideways_into_a_post_beside_a_broad_rounding_touch_overlaps() {
    // A: a plate (top at 3) with a tab standing on it near one corner. B: a lid (bottom at 8)
    // with a post hanging to the plate beside the tab, and an L-shaped foot over the rest of
    // the plate resting one f32 step into it. The tab and the post share their y and z faces,
    // so the small box they share has every corner on both surfaces and shows its depth only
    // inside its faces, while the foot's broad slab takes nearly all the shared area.
    for (size, side, push) in [
        (300.0f32, 5.0f32, 0.5f32),
        (300.0, 5.0, 2.0),
        (200.0, 2.0, 0.5),
    ] {
        let half = size / 2.0;
        let at = half - 50.0;
        let a = union(&[
            box_between([-half, -half, 0.0], [half, half, 3.0]),
            box_between([at + push - side, at, 3.0], [at + push, at + side, 8.0]),
        ]);
        let foot_bottom = steps_below(3.0, 1);
        let b = union(&[
            box_between([-half, -half, 8.0], [half, half, 18.0]),
            box_between([at, at, 3.0], [at + side, at + side, 8.0]),
            box_between([-half, -half, foot_bottom], [half, at - 10.0, 8.0]),
            box_between([-half, at - 10.0, foot_bottom], [at - 10.0, half, 8.0]),
        ]);
        assert!(
            overlaps(&a, &b),
            "a {side} mm tab pushed {push} mm into a post beside a {size} mm foot reads touching"
        );
        assert!(overlaps(&b, &a), "B first, {size} mm");
    }
}

#[test]
fn a_real_sink_near_the_origin_overlaps() {
    for sink in [0.001f32, 0.01] {
        assert!(
            overlaps(&plate(3.0), &lid(1.0, 3.0 - sink)),
            "a 1 mm lid sunk {sink} mm at 3 mm reads touching"
        );
    }
}

#[test]
fn boxes_sharing_a_millimetre_overlap() {
    let a = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = box_between([9.0, 0.0, 0.0], [19.0, 10.0, 10.0]);
    let measured = between(&a, &b, &CancelToken::new())
        .expect("not cancelled")
        .expect("both meshes have faces");
    assert!(measured.overlap);
    assert_eq!(measured.surface_distance, 0.0);
    assert!(!measured.a_inside_b && !measured.b_inside_a);
}

#[test]
fn a_box_inside_another_overlaps() {
    let outer = box_between([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let inner = box_between([2.0, 2.0, 2.0], [4.0, 4.0, 4.0]);
    let measured = between(&inner, &outer, &CancelToken::new())
        .expect("not cancelled")
        .expect("both meshes have faces");
    assert!(measured.overlap);
    assert!(measured.a_inside_b && measured.a_partly_inside_b);
    assert!(!measured.b_inside_a);
}
#[test]
fn a_caller_tolerance_decides_how_deep_a_touch_may_be() {
    let sunk = lid(40.0, 3.0 - 0.01);
    let cancel = CancelToken::new();
    let loose = between_with_contact_tolerance(&plate(3.0), &sunk, 0.05, &cancel)
        .expect("not cancelled")
        .expect("both meshes have faces");
    assert!(!loose.overlap, "a 0.01 mm sink within a 0.05 mm tolerance");
    let tight = between_with_contact_tolerance(&plate(3.0), &sunk, 0.001, &cancel)
        .expect("not cancelled")
        .expect("both meshes have faces");
    assert!(tight.overlap, "a 0.01 mm sink beyond a 0.001 mm tolerance");
}

#[test]
fn a_nan_tolerance_reads_every_crossing_as_overlap() {
    let sunk = lid(40.0, steps_below(3.0, 1));
    let measured =
        between_with_contact_tolerance(&plate(3.0), &sunk, f64::NAN, &CancelToken::new())
            .expect("not cancelled")
            .expect("both meshes have faces");
    assert!(measured.overlap);
}
