//! [`MeshEdgeGraph`] built a budget at a time, for a caller on a thread that must keep drawing
//! frames (the browser's): [`MeshEdgeGraphSteps::step`] does about a budget of faces' worth of
//! the build and answers the graph from the step that finishes it.
//!
//! The build is [`MeshEdgeGraph::create`]'s, cut into pieces: the same (edge key, face index)
//! slots in face order, sorted, then the same walk over equal-key runs. The one sort becomes a
//! merge sort (short runs sorted in place, then merged pairwise a slot at a time), which puts
//! the slots in the same order: they are sorted on the whole (key, face) pair, and two slots that
//! compare equal are equal, so every sort of them gives the same sequence. The graph is therefore
//! the one `create` builds, however the work is cut up.

use crate::adjacency::{self, Face, MeshEdgeGraph, Slot};
use crate::graph_runs::{self, RUN};
use crate::merge_pass::{begin, merge_some, MergePass};
#[cfg(not(verus_keep_ghost))]
use crate::mesh::Mesh;
#[cfg(verus_keep_ghost)]
use crate::{
    adjacency::{graph_of, prefix, sorted, uses, MAX_FACES},
    merge_pass::{runs, state},
};
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

/// Sorting a run costs about log2(RUN) comparisons per slot.
#[cfg_attr(verus_keep_ghost, verus_verify)]
const RUN_SORT_WORK: usize = 10;

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy)]
enum Stage {
    Fill(usize),
    SortRuns(usize),
    Merge(MergePass),
    Walk(usize),
    Done,
}

/// A mesh's edge graph being built a step at a time.
#[cfg_attr(verus_keep_ghost, verus_verify)]
pub struct MeshEdgeGraphSteps<'a> {
    faces: &'a [Face],
    stage: Stage,
    slots: Vec<Slot>,
    scratch: Vec<Slot>,
    graph: MeshEdgeGraph,
}

#[cfg(verus_keep_ghost)]
verus! {
spec fn valid(b:MeshEdgeGraphSteps)->bool {
    let s=b.slots@;
    let n=3*b.faces.len();
    let complete=s.len()==n && s.to_multiset()==uses(b.faces@).to_multiset();
    &&& b.faces.len()<=MAX_FACES
    &&& match b.stage {
        Stage::Fill(i)=>graph_runs::filled(b.faces@,s,i as int) && prefix(b.graph,s,0),
        Stage::SortRuns(i)=>complete && prefix(b.graph,s,0) &&
            i<=n && i%RUN==0 && runs(s,RUN as int,0,i as int),
        Stage::Merge(p)=>complete && prefix(b.graph,s,0) &&
            0<p.width<n && b.scratch.len()<n && state(s,b.scratch@,p),
        Stage::Walk(i)=>complete && sorted(s) && i<=n && prefix(b.graph,s,i as int),
        Stage::Done=>true,
    }
}

// Lexicographic order encoded in mathematical integers. Each possible
// cursor fits below 2^31. Completed passes increase width before resetting
// the scratch cursor, so every piece strictly lowers this rank.
spec fn rank(b:MeshEdgeGraphSteps)->int {
    let u=2147483648int;
    match b.stage {
        Stage::Fill(i)=>4*u*u-i,
        Stage::SortRuns(i)=>3*u*u-i,
        Stage::Merge(p)=>(2*u-p.width)*u-b.scratch.len(),
        Stage::Walk(i)=>u-i,
        Stage::Done=>0,
    }
}

spec fn done(b:MeshEdgeGraphSteps)->bool { b.stage is Done }
}

#[cfg_attr(verus_keep_ghost, verus_verify)]
impl<'a> MeshEdgeGraphSteps<'a> {
    /// # Panics
    /// If three slots per face cannot fit in signed 32-bit offsets.
    #[cfg(not(verus_keep_ghost))]
    pub fn new(mesh: &'a Mesh) -> Self {
        adjacency::check_size(mesh.faces.len());
        Self::start(&mesh.faces)
    }

    #[cfg_attr(verus_keep_ghost,verus_spec(b =>
        requires faces.len()<=MAX_FACES,
        ensures valid(b),!done(b),b.faces@==faces@,
    ))]
    fn start(faces: &'a [Face]) -> Self {
        let count = faces.len() * 3;
        Self {
            faces,
            stage: Stage::Fill(0),
            slots: Vec::with_capacity(count),
            scratch: Vec::new(),
            graph: adjacency::empty_graph(count),
        }
    }

    #[cfg_attr(verus_keep_ghost,verus_spec(
        requires old(self).slots.len()==3*old(self).faces.len()<=i32::MAX,
            old(self).faces.len()<=MAX_FACES,
            old(self).slots@.to_multiset()==uses(old(self).faces@).to_multiset(),
            prefix(old(self).graph,old(self).slots@,0),
            width>0, runs(old(self).slots@,width as int,0,old(self).slots.len() as int),
        ensures valid(*final(self)),final(self).faces@==old(self).faces@,
            !done(*final(self)),
            match final(self).stage {
                Stage::Walk(i)=>i==0, Stage::Merge(p)=>p.width==width, _=>false,
            },
    ))]
    fn after_pass(&mut self, width: usize) {
        if width >= self.slots.len() {
            self.scratch = Vec::new();
            self.stage = Stage::Walk(0);
        } else {
            self.scratch.clear();
            self.scratch.reserve(self.slots.len());
            self.stage = Stage::Merge(begin(width));
        }
    }

    #[cfg_attr(verus_keep_ghost,verus_spec(r =>
        requires valid(*old(self)), !done(*old(self)), work>0,
        ensures valid(*final(self)),final(self).faces@==old(self).faces@,
            0<=rank(*final(self))<rank(*old(self)),
            r.1.is_some()==done(*final(self)),
            r.1 matches Some(g) ==> graph_of(g,old(self).faces@),
    ))]
    fn piece(&mut self, work: usize) -> (usize, Option<MeshEdgeGraph>) {
        let spent = match self.stage {
            Stage::Done => return (0, None),
            Stage::Fill(start) => {
                let count = 1 + (work - 1) / 3;
                let end = adjacency::budget_end(start, count, self.faces.len());
                graph_runs::fill(self.faces, &mut self.slots, start, end);
                self.stage = if end == self.faces.len() {
                    Stage::SortRuns(0)
                } else {
                    Stage::Fill(end)
                };
                (end - start) * 3
            }
            Stage::SortRuns(start) => {
                let end = graph_runs::sort_run(&mut self.slots, start);
                if end == self.slots.len() {
                    self.after_pass(RUN);
                } else {
                    self.stage = Stage::SortRuns(end);
                }
                (end - start) * RUN_SORT_WORK
            }
            Stage::Merge(mut p) => {
                let merged = merge_some(&self.slots, &mut self.scratch, &mut p, work);
                if p.start == self.slots.len() {
                    std::mem::swap(&mut self.slots, &mut self.scratch);
                    self.after_pass(p.width * 2);
                } else {
                    self.stage = Stage::Merge(p);
                }
                merged
            }
            Stage::Walk(start) => {
                let end = adjacency::budget_end(start, work, self.slots.len());
                graph_runs::walk(&mut self.graph, &self.slots, start, end);
                if end == self.slots.len() {
                    adjacency::finish(&mut self.graph, &self.slots);
                    #[cfg(verus_keep_ghost)]
                    proof! {assert(graph_of(self.graph,self.faces@));}
                    self.stage = Stage::Done;
                    let mut g = adjacency::empty_graph(0);
                    std::mem::swap(&mut g, &mut self.graph);
                    return (end - start, Some(g));
                }
                self.stage = Stage::Walk(end);
                end - start
            }
        };
        (spent, None)
    }

    /// Spend approximately the requested number of faces' worth of work.
    /// Zero still advances. The completed graph is returned exactly once.
    #[cfg(not(verus_keep_ghost))]
    pub fn step(&mut self, face_budget: usize) -> Option<MeshEdgeGraph> {
        self.advance(face_budget)
    }

    #[cfg_attr(verus_keep_ghost,verus_spec(r =>
        requires valid(*old(self)),
        ensures valid(*final(self)), final(self).faces@==old(self).faces@,
            done(*old(self)) ==> done(*final(self)) && r.is_none(),
            !done(*old(self)) ==> 0<=rank(*final(self))<rank(*old(self)),
            r.is_some()==(!done(*old(self)) && done(*final(self))),
            r matches Some(g) ==> graph_of(g,old(self).faces@),
    ))]
    fn advance(&mut self, budget: usize) -> Option<MeshEdgeGraph> {
        if let Stage::Done = self.stage {
            return None;
        }
        let mut work = budget.max(1).saturating_mul(3);
        #[cfg_attr(verus_keep_ghost,verus_spec(
            invariant valid(*self), !done(*self), self.faces@==old(self).faces@,
                rank(*self)<=rank(*old(self)),work>0,
            decreases work
        ))]
        loop {
            let (spent, answer) = self.piece(work);
            if answer.is_some() {
                return answer;
            }
            work = work.saturating_sub(spent.max(1));
            if work == 0 {
                return None;
            }
        }
    }
}
