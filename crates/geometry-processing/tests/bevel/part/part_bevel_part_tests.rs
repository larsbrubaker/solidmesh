//! The one entry point for a part's fillet or chamfer (`bevel::part::bevel_part`), asked as a
//! library user asks it: one cube edge built and carried out to the operation, a point pick
//! judged by the Point groups, the bar told its phases on one forward-only bar, a cancelled
//! build answered as a cancel, a build that could not run answered as an opaque failure with its
//! kind, and the rows it is shown with.

use std::rc::Rc;
use std::sync::{Arc, Mutex};

use solidmesh::bevel::level_line::work_budget::WorkBudget;
use solidmesh::bevel::level_line::WorkError;
use solidmesh::bevel::part::{
    bevel_part, BevelBuildFailure, BevelBuildFailureKind, BevelPartError, BevelPartOutcome,
    BevelPartRequest, BevelProgress, BevelProgressReport,
};
use solidmesh::bevel::BevelAdvisoryCode;
use solidmesh::topology::bevel_edge_group_resolver::create_groups_for_all_edges;
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, Mesh};

/// The cube's first straight crease as one Edge group.
fn one_edge(cube: &Mesh) -> Vec<BevelEdgeGroup> {
    let groups = create_groups_for_all_edges(cube, 20.0, None).expect("a cube has edges");
    vec![groups[0].clone()]
}

/// A 1 mm fillet of `groups` on a 10 mm cube centered on its origin.
fn fillet_on_a_cube(groups: impl FnOnce(&Mesh) -> Vec<BevelEdgeGroup>) -> BevelPartRequest {
    let cube = create_cube(10.0, 10.0, 10.0);
    let groups = groups(&cube);
    BevelPartRequest::new(Some(Arc::new(cube)), groups, 1.0, 4, true, 20.0)
}

/// A pick in Point mode at `at`.
fn point_pick(at: Vector3) -> BevelEdgeGroup {
    BevelEdgeGroup {
        selection_kind: BevelSelectionKind::Point,
        anchor_midpoint: at,
        ..BevelEdgeGroup::default()
    }
}

/// One cube edge builds: a mesh, carried out by the request's translation, and a row that built.
#[test]
fn a_cube_edge_is_filleted_and_carried_out_to_the_operation() {
    let request = BevelPartRequest {
        source_to_operation: Matrix4X4::create_translation(125.0, -40.0, 3.0),
        ..fillet_on_a_cube(one_edge)
    };

    let outcome = bevel_part(request, &CancelToken::new(), None).expect("the build runs");

    let row = outcome.group_results[0]
        .as_ref()
        .expect("the group has its row");
    assert!(!row.failed(), "{:?}", row.failure);
    assert!(row.edge_count > 0);
    let mesh = outcome.mesh.expect("a filleted edge is a mesh");
    let bounds = mesh.get_axis_aligned_bounding_box();
    assert!((bounds.min_xyz.x - 120.0).abs() < 1e-4, "{bounds:?}");
    assert!((bounds.max_xyz.x - 130.0).abs() < 1e-4, "{bounds:?}");
}

/// A pick in Point mode is judged by the Point groups and gets its own row: a cube's corner, whose
/// three edges are sharp, is refused as such, and a point in the middle of a face is no corner at
/// all. Neither builds, so the part answers no mesh.
#[test]
fn a_point_pick_is_judged_by_the_point_groups() {
    let request = fillet_on_a_cube(|_| {
        vec![
            point_pick(Vector3::new(5.0, 5.0, 5.0)),
            point_pick(Vector3::new(0.0, 0.0, 5.0)),
        ]
    });

    let outcome = bevel_part(request, &CancelToken::new(), None).expect("the build runs");

    let codes: Vec<Option<BevelAdvisoryCode>> = outcome
        .group_results
        .iter()
        .map(|row| {
            row.as_ref()
                .and_then(|row| row.failure.as_ref())
                .map(|failure| failure.code())
        })
        .collect();
    assert_eq!(
        vec![
            Some(BevelAdvisoryCode::PointHasSharpEdges),
            Some(BevelAdvisoryCode::PointIsNoLongerACorner)
        ],
        codes
    );
    assert!(outcome.mesh.is_none());
}

/// The bar a build reports on only moves forward, and ends at its end.
#[test]
fn the_progress_only_moves_forward_and_ends_at_the_end() {
    let ratios = Arc::new(Mutex::new(Vec::new()));
    let told = Arc::clone(&ratios);
    let progress: BevelProgressReport = Arc::new(move |ratio: f64, _: &BevelProgress| {
        told.lock().expect("the test's own lock").push(ratio)
    });

    bevel_part(
        fillet_on_a_cube(one_edge),
        &CancelToken::new(),
        Some(progress),
    )
    .expect("the build runs");

    let ratios = ratios.lock().expect("the test's own lock");
    assert!(!ratios.is_empty());
    assert!(
        ratios.windows(2).all(|pair| pair[0] <= pair[1]),
        "{ratios:?}"
    );
    assert_eq!(Some(&1.0), ratios.last());
}

/// A build whose token is cancelled answers the cancel, not an outcome: for an edge, for a point the
/// Point groups refuse, and for a part with no mesh to bevel.
#[test]
fn a_cancelled_build_answers_the_cancel() {
    let cancel = CancelToken::new();
    cancel.cancel();
    let edge = fillet_on_a_cube(one_edge);
    let point = fillet_on_a_cube(|_| vec![point_pick(Vector3::new(0.0, 0.0, 5.0))]);
    let no_mesh = BevelPartRequest {
        mesh: None,
        ..fillet_on_a_cube(one_edge)
    };

    for request in [edge, point, no_mesh] {
        let answer = bevel_part(request, &cancel, None);

        assert!(
            matches!(answer, Err(BevelPartError::Cancelled)),
            "{answer:?}"
        );
    }
}

/// The rows to show for a build that could not run: every group refused, nothing built.
#[test]
fn a_build_that_could_not_run_refuses_every_group() {
    let cube = create_cube(10.0, 10.0, 10.0);
    let groups = create_groups_for_all_edges(&cube, 20.0, None).expect("edges");

    let outcome = BevelPartOutcome::every_group_refused(&groups[..3]);

    assert!(outcome.mesh.is_none());
    assert_eq!(3, outcome.group_results.len());
    for (i, row) in outcome.group_results.iter().enumerate() {
        let row = row.as_ref().expect("every group has its row");
        assert_eq!(i as i32, row.group_index);
        assert_eq!(
            Some(BevelAdvisoryCode::ConstructionCouldNotBuildThisGroup),
            row.failure.as_ref().map(|failure| failure.code())
        );
    }
}

/// A build that could not run reaches the caller as an opaque failure with a kind and the
/// kernel's words, and a cancel deep inside a construction is still the caller's cancel.
#[test]
fn a_budget_that_ran_out_is_a_work_budget_failure_and_a_deep_cancel_stays_a_cancel() {
    let budget = Rc::new(WorkBudget::new(1).expect("a positive limit"));
    let ran_out = budget
        .charge(2)
        .expect_err("two units overrun a budget of one");

    let error = BevelPartError::from(ran_out);

    let BevelPartError::Failed(failure) = &error else {
        panic!("a budget that ran out is a failure, not a cancel: {error:?}");
    };
    assert_eq!(BevelBuildFailureKind::WorkBudget, failure.kind());
    assert!(
        error.to_string().contains("work budget of 1 units ran out"),
        "{error}"
    );
    assert!(std::error::Error::source(&error).is_some());
    assert!(matches!(
        BevelPartError::from(WorkError::Cancelled),
        BevelPartError::Cancelled
    ));
}

/// Compiles only for a type a caller can move across threads and box as
/// `Box<dyn Error + Send + Sync>`.
fn assert_send_sync<T: Send + Sync + 'static>() {}

/// Both error types can leave the thread that built the part, as a library user's worker pool or
/// error wrapper needs.
#[test]
fn the_part_errors_are_send_and_sync() {
    assert_send_sync::<BevelPartError>();
    assert_send_sync::<BevelBuildFailure>();
    let boxed: Box<dyn std::error::Error + Send + Sync> = Box::new(BevelPartError::Cancelled);
    assert_eq!("The operation was canceled.", boxed.to_string());
}
