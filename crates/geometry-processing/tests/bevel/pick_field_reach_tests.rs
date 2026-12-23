//! Which triangles a pick's field reaches (`PickField::triangle_reaches`, read by
//! `band_triangles::candidates`) against the exact least it stands for: the same list on every part,
//! before the cut and after it, where the band's front runs along the triangles' own edges and every
//! answer beside it is a tie.

use std::rc::Rc;

use solidmesh::bevel::level_line::band_gap_entry_points::{build_pick, BandGapBuildOptions};
use solidmesh::bevel::level_line::band_triangles::candidates;
use solidmesh::bevel::level_line::chain_on_the_mesh::sense_flips_near;
use solidmesh::bevel::level_line::{
    BandProfile, FieldCounters, LevelLineMesh, PickField, WorkBudget,
};
use solidmesh_math::Vector3;

use crate::end_face_builds::default_budget;
use crate::level_line_fixture::LevelLineFixture;

const SNAP: f64 = 1e-9;

/// The triangles of `side` whose least over the whole triangle, read outright, is at or below the snap.
fn read_in_full(mesh: &LevelLineMesh, field: &PickField, side: i32) -> Vec<i32> {
    (0..mesh.triangle_count())
        .filter(|&i| !mesh.is_removed(i) && mesh.triangles()[i as usize].tag == side)
        .filter(|&i| {
            let t = mesh.triangles()[i as usize];
            let [a, b, c] = [t.a, t.b, t.c].map(|v| mesh.position(v));
            field.min_over_triangle(a, b, c).expect("read").value <= SNAP
        })
        .collect()
}

/// Each part cut at every one of its flips, whose runs end on stopped planes, and uncut; read by the
/// field of all its chains and of each alone. The bounded list costs fewer of the dearest searches.
#[test]
fn the_bounded_list_of_reached_triangles_is_the_full_one() {
    let (mut bounded, mut full) = (0, 0);
    for (name, size) in [
        ("center-flows-through-f3-r005", 0.5),
        ("fifteen-mm-f4-c27-r005-batch", 0.5),
        ("unexpected-refusals-half-cut-floor-rim-r1", 1.0),
        ("bottom-center-edge-f0-r005", 0.5),
        ("top-center-face-nose-r1", 1.0),
    ] {
        let fixture = Rc::new(LevelLineFixture::load(name));
        let feature = Rc::clone(&fixture);
        let is_feature_edge: Rc<dyn Fn(i32, i32) -> bool> =
            Rc::new(move |a, b| feature.is_feature_edge(a, b));
        let (chains, closed) = (&fixture.chains[..1], &fixture.closed[..1]);
        let flips = sense_flips_near(
            &fixture.positions,
            &fixture.indices,
            chains,
            closed,
            Some(&*is_feature_edge),
            Vector3::ZERO,
            f64::INFINITY,
        )
        .expect("the rim stands on two triangles per edge");
        assert_eq!(flips.len(), 2, "{name}");
        for cut in [Vec::new(), flips] {
            let budget: Rc<WorkBudget> = default_budget(&fixture, false);
            *budget.sense_flips_to_cut.borrow_mut() = cut;
            let gap = build_pick(
                &fixture.positions,
                &fixture.indices,
                chains,
                closed,
                Some(is_feature_edge.clone()),
                size,
                BandProfile::Fillet,
                &BandGapBuildOptions {
                    snap: SNAP,
                    budget: Some(budget),
                    seam_epsilon: fixture.seam_epsilon,
                    sharp_turn_degrees: fixture.sharp_turn_degrees,
                    fillet_segments: 8,
                    ..BandGapBuildOptions::default()
                },
            )
            .expect("the band runs");
            assert!(gap.built(), "{name}: {:?}", gap.refusal);

            let every: Vec<i32> = (0..gap.chains.len() as i32).collect();
            let mut groups: Vec<Vec<i32>> = every.iter().map(|&k| vec![k]).collect();
            groups.push(every);
            let mesh = gap.mesh.as_ref().expect("a band").borrow();
            let mut sides: Vec<i32> = mesh.triangles().iter().map(|t| t.tag).collect();
            sides.sort_unstable();
            sides.dedup();
            for group in groups {
                let field = PickField::new(gap.chains.clone(), &group).expect("a group");
                for &side in &sides {
                    let searches = || FieldCounters::with(|tally| tally.clipped_searches);
                    let before = searches();
                    let quick = candidates(&mesh, &field, side, SNAP).expect("read");
                    let between = searches();
                    let exact = read_in_full(&mesh, &field, side);
                    bounded += between - before;
                    full += searches() - between;
                    assert_eq!(quick, exact, "{name}, chains {group:?}, side {side}");
                }
            }
        }
    }
    assert!(bounded * 2 < full, "{bounded} searches for {full}");
}
