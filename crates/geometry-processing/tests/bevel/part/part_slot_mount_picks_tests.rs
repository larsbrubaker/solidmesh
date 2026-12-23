//! The slotted hub's three picks (`part_slot_mount_tests.rs` says what the part is) through the call
//! MatterCAD makes, in one place: each by itself is built by a different part of the level line, the
//! seams of a rim whose corners turn from a cove into a round (`flip_corner_seam`), the ride along
//! an unpicked edge (`ridden_edge_fill`) and the strips between two rounds (`corner_strip_patch`),
//! and none takes another's place. And two rims picked at once, whose corners are of two of those
//! kinds, against the shapes each has by itself.

use solidmesh::bevel::level_line::level_line_routing as routing;
use solidmesh_mesh::Mesh;

use super::part_slot_floor_seam_tests::check_the_corners;
use super::part_slot_mount_tests::{
    check_the_hubs_root, check_the_slot_floor, check_the_top_corners, fillet_with, slot_mount,
    sound, sound_fillet, SlotMount,
};

/// The route the last build took, or none.
fn built_by(build: impl FnOnce() -> Mesh) -> (Mesh, Option<String>) {
    routing::set_last_route(None);
    let mesh = build();
    (mesh, routing::last_route())
}

/// Each of the three as its design asks for it, by the way meant for it.
#[test]
fn each_pick_of_the_slot_mount_is_built_its_own_way() {
    type Check = fn(&SlotMount, &Mesh);
    let part = slot_mount();
    let picks: [(&str, &str, Check); 3] = [
        ("y_slot", "level-line", |part, mesh| {
            check_the_top_corners(part, mesh, part.size)
        }),
        (
            "slot_floor",
            "level-line: seamed at its cove-to-round corners",
            |part, mesh| {
                check_the_slot_floor(part, mesh);
                check_the_corners(mesh, part.size);
            },
        ),
        (
            "hub_root",
            "level-line: rides an unpicked crease",
            check_the_hubs_root,
        ),
    ];
    for (pick, way, check) in picks {
        let (mesh, route) = built_by(|| sound_fillet(&part, pick, part.size));
        assert_eq!(route.as_deref(), Some(way), "{pick}");
        check(&part, &mesh);
    }
}

/// The Y slot and the slot's floor picked together, in one part.
fn both_rims(part: &SlotMount) -> (Mesh, Option<String>) {
    built_by(|| {
        let picks = ["y_slot", "slot_floor"];
        sound("both", fillet_with(part, &picks, part.size, |_| {}))
    })
}

/// The Y slot and the slot's floor round together: the Y slot's top corners as clean as by
/// themselves, and the floor on its round or cove everywhere clear of its corners, which are the next
/// test's. As one pick the two are refused; the floor is seamed first and the Y slot rounded on the part
/// that leaves (`rims_to_seam`).
#[test]
fn the_y_slot_and_the_slots_floor_round_together() {
    let part = slot_mount();
    let (mesh, route) = both_rims(&part);
    assert_eq!(
        route.as_deref(),
        Some("level-line: seamed at its cove-to-round corners")
    );
    check_the_slot_floor(&part, &mesh);
    check_the_top_corners(&part, &mesh, part.size);
}

/// Picked beside the Y slot the floor has the corners it has by itself.
#[test]
fn the_floors_corners_are_clean_beside_the_y_slot() {
    let part = slot_mount();
    let (mesh, _) = both_rims(&part);
    check_the_corners(&mesh, part.size);
}
