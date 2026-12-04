//! A smooth surface that is not a cylinder is refused rather than given a made-up axis and
//! radius, a flat face has no axis, and every refusal's reason reads as one clean sentence.

use solidmesh_mesh::solids::platonic_solids::create_cube;
use solidmesh_mesh::{CancelToken, FeatureError, MeshFeatures};

use super::support::{stl_style, wavy_patch};

#[test]
fn a_wavy_patch_is_not_a_cylinder() {
    for mesh in [wavy_patch(), stl_style(&wavy_patch())] {
        let features = MeshFeatures::new(&mesh, &CancelToken::new()).expect("not cancelled");
        // Only the patch's open border is sharp: the whole patch is one smooth region.
        assert_eq!(features.sharp_edges().len(), 4 * 24);
        // No face of it, wherever picked, reads as a cylinder.
        for seed in 0..mesh.faces.len() {
            let refused = features.cylinder(seed, &CancelToken::new());
            assert!(refused.is_err(), "face {seed}: {refused:?}");
        }
    }
}

#[test]
fn a_flat_face_has_no_axis() {
    let features = MeshFeatures::new(&create_cube(10.0, 10.0, 10.0), &CancelToken::new())
        .expect("not cancelled");
    assert_eq!(
        features.cylinder(0, &CancelToken::new()),
        Err(FeatureError::Flat)
    );
}

/// Every reason a feature is refused reads as one line of plain text, since the app shows it
/// to the user as why nothing was measured: no doubled spaces from a broken string literal, no
/// line breaks, no padding at either end.
#[test]
fn every_refusal_reason_is_one_clean_line() {
    let every = [
        FeatureError::Cancelled,
        FeatureError::NoSuchFace(7),
        FeatureError::DegenerateFace(7),
        FeatureError::NoSuchEdge(3, 4),
        FeatureError::NotSharp(3, 4),
        FeatureError::TooFewPoints,
        FeatureError::Flat,
        FeatureError::TooNarrow,
        FeatureError::DoublyCurved,
        FeatureError::Ambiguous,
        FeatureError::EndNotTangent,
        FeatureError::NotCylindrical {
            deviation: 0.5,
            tolerance: 0.001,
        },
    ];
    for error in &every {
        // A new variant fails to compile here until it joins the list above.
        match error {
            FeatureError::Cancelled
            | FeatureError::NoSuchFace(_)
            | FeatureError::DegenerateFace(_)
            | FeatureError::NoSuchEdge(..)
            | FeatureError::NotSharp(..)
            | FeatureError::TooFewPoints
            | FeatureError::Flat
            | FeatureError::TooNarrow
            | FeatureError::DoublyCurved
            | FeatureError::Ambiguous
            | FeatureError::EndNotTangent
            | FeatureError::NotCylindrical { .. } => {}
        }
        let text = error.to_string();
        assert!(!text.is_empty(), "{error:?} has no text");
        assert!(
            !text.contains("  "),
            "{error:?} has a doubled space: {text:?}"
        );
        assert!(
            !text.contains(['\n', '\r']),
            "{error:?} has a line break: {text:?}"
        );
        assert_eq!(text.trim(), text, "{error:?} has padding: {text:?}");
    }
}
