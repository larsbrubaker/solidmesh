//! The bevel part tests (`part_*`): a whole part's bevel (`solidmesh::bevel::part`) -
//! the pieces it is orchestrated with, one file each beside this one, and its entry point, its
//! prologue and its surface construction, in `part/`. Nothing else uses their helpers, so
//! `bevel.rs` does not re-export this group; the fixtures they read are the shared ones.

#[path = "part/part_bevel_part_tests.rs"]
pub(crate) mod part_bevel_part_tests;
#[path = "part/part_bevel_platform_bits_tests.rs"]
pub(crate) mod part_bevel_platform_bits_tests;
#[path = "part/part_bevel_routing_tests.rs"]
pub(crate) mod part_bevel_routing_tests;
#[path = "part/part_cancel_tests.rs"]
pub(crate) mod part_cancel_tests;
#[path = "part/part_corner_between_rounds_tests.rs"]
pub(crate) mod part_corner_between_rounds_tests;
#[path = "part/part_cove_round_next_flip_tests.rs"]
pub(crate) mod part_cove_round_next_flip_tests;
#[path = "part/part_level_line_known_room_tests.rs"]
pub(crate) mod part_level_line_known_room_tests;
#[path = "part/part_level_line_settle_tests.rs"]
pub(crate) mod part_level_line_settle_tests;
#[path = "part/part_no_group_without_a_row_tests.rs"]
pub(crate) mod part_no_group_without_a_row_tests;
#[path = "part/part_painted_edge_tests.rs"]
mod part_painted_edge_tests;
#[path = "part/part_painted_plate_tests.rs"]
mod part_painted_plate_tests;
#[path = "part/part_partial_round_tests.rs"]
pub(crate) mod part_partial_round_tests;
#[path = "part_pick_memo_crossing_tests.rs"]
pub(crate) mod part_pick_memo_crossing_tests;
#[path = "part_pick_memo_tests.rs"]
pub(crate) mod part_pick_memo_tests;
#[path = "part/part_plain_floor_tests.rs"]
pub(crate) mod part_plain_floor_tests;
#[path = "part_progress_bar_tests.rs"]
pub(crate) mod part_progress_bar_tests;
#[path = "part/part_progress_without_the_clock_tests.rs"]
pub(crate) mod part_progress_without_the_clock_tests;
#[path = "part/part_prologue_tests.rs"]
pub(crate) mod part_prologue_tests;
#[path = "part_refusal_place_tests.rs"]
pub(crate) mod part_refusal_place_tests;
#[path = "part/part_replay_tests.rs"]
pub(crate) mod part_replay_tests;
#[path = "part/part_ridden_crease_tests.rs"]
pub(crate) mod part_ridden_crease_tests;
#[path = "part/part_ridden_strip_shape_tests.rs"]
mod part_ridden_strip_shape_tests;
#[path = "part_self_intersection_check_tests.rs"]
pub(crate) mod part_self_intersection_check_tests;
#[path = "part/part_slot_boss_tests.rs"]
pub(crate) mod part_slot_boss_tests;
#[path = "part/part_slot_floor_seam_tests.rs"]
pub(crate) mod part_slot_floor_seam_tests;
#[path = "part/part_slot_mount_picks_tests.rs"]
pub(crate) mod part_slot_mount_picks_tests;
#[path = "part/part_slot_mount_tests.rs"]
pub(crate) mod part_slot_mount_tests;
#[path = "part/part_slot_paint_tests.rs"]
pub(crate) mod part_slot_paint_tests;
#[path = "part/part_stair_seam_tests.rs"]
pub(crate) mod part_stair_seam_tests;
#[path = "part/part_surface_part_builder_s3_tests.rs"]
pub(crate) mod part_surface_part_builder_s3_tests;
#[path = "part/part_surface_part_builder_tests.rs"]
pub(crate) mod part_surface_part_builder_tests;
#[path = "part/part_tea_scoop_outside_fillet_tests.rs"]
pub(crate) mod part_tea_scoop_outside_fillet_tests;
#[path = "part_touching_loops_tests.rs"]
pub(crate) mod part_touching_loops_tests;
#[path = "prism_tests.rs"]
mod prism_tests;
#[path = "part/ridden_cove_shape.rs"]
pub(crate) mod ridden_cove_shape;
