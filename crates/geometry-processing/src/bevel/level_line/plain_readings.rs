//! The PLAIN readings, and the refinements they leave out. A few steps of a build are refined so that a
//! rim comes out cleaner, or comes out at all: a rail's vertices over its chain's start are named as
//! their neighbours call for and a refused rail names the vertex it falls at (`gap_fill::senses`), a
//! corner's patch is built from its two rounds' rows (`corner_strip_patch`), a rim is seamed at its
//! cove-to-round corners (`flip_corner_seam`) and a cove rides the unpicked crease it narrows to
//! (`ridden_edge`). Each can turn a rim that refuses by itself into one that builds, or change where a
//! refusal is said to stand; the ride also changes the part of a pick that builds plainly, beside a strip
//! narrower than the round.
//!
//! That is what the user wants of a rim, and the wrong thing to ask when a pick refuses and one of its
//! rims must go: a rim that builds by itself only refined clears itself of the blame, and takes down the
//! rim it collides with. So who goes is asked with the refinements off ([`read_plainly`]), and a pick
//! that loses a group or a loop refined is held against the same pick read plainly (the part builder's
//! `plain_floor`). Whether a refinement changed anything in a build ([`watch_refinements`]) says when the
//! two could differ at all; what is built only to offer a size is not counted ([`note_nothing`]).
//!
//! The setting is the flow's, captured by each [`WorkBudget`](super::WorkBudget) as it is made, so it
//! travels with the build. The shorter reading of whether a triangle reaches the line
//! (`PickField::triangle_reaches`) is not one of these: it gives the same answer for less work.

use std::cell::Cell;

use super::LevelLineWork;

thread_local! {
    /// The flow's setting, which a budget made on this thread starts with.
    static PLAINLY: Cell<bool> = const { Cell::new(false) };
    /// Whether a refinement has changed anything since the innermost [`watch_refinements`] began.
    static REFINED: Cell<bool> = const { Cell::new(false) };
}

/// Whether the build in force reads plainly; the flow's setting where no budget is.
pub fn reads_plainly() -> bool {
    LevelLineWork::current().map_or_else(flow_reads_plainly, |budget| budget.reads_plainly)
}

/// Whether a build started on this flow now would read plainly.
pub fn flow_reads_plainly() -> bool {
    PLAINLY.with(Cell::get)
}

/// Has every build started on this flow read plainly until the returned scope is dropped.
pub fn read_plainly() -> PlainReadingsScope {
    PlainReadingsScope {
        was: PLAINLY.with(|flow| flow.replace(true)),
    }
}

/// The plain readings, until it is dropped: it puts back what was there before.
#[derive(Debug)]
#[must_use = "the readings stay plain only while the scope is alive"]
pub struct PlainReadingsScope {
    was: bool,
}

impl Drop for PlainReadingsScope {
    fn drop(&mut self) {
        PLAINLY.with(|flow| flow.set(self.was));
    }
}

/// Says a refinement changed what a build came to, or what it says of a refusal.
pub fn note_a_refinement() {
    REFINED.with(|refined| refined.set(true));
}

/// Has what is noted until the returned scope is dropped forgotten: for builds that make no part of the
/// answer, as a search for a size that fits.
pub fn note_nothing() -> NothingNotedScope {
    NothingNotedScope {
        refined: REFINED.with(Cell::get),
    }
}

/// Nothing noted, until it is dropped: it puts back what was noted before.
#[derive(Debug)]
#[must_use = "what is noted is forgotten only while the scope is alive"]
pub struct NothingNotedScope {
    refined: bool,
}

impl Drop for NothingNotedScope {
    fn drop(&mut self) {
        REFINED.with(|refined| refined.set(self.refined));
    }
}

/// Watches this thread for refinements until the returned watch is dropped, starting from none.
pub fn watch_refinements() -> RefinementWatch {
    RefinementWatch {
        before: REFINED.with(|refined| refined.replace(false)),
    }
}

/// What a build notes, whichever way the build ends. A build can be part of another that is watched
/// too, so what this one saw is still noted for that one once it is dropped.
#[derive(Debug)]
#[must_use = "refinements are watched only while the watch is alive"]
pub struct RefinementWatch {
    before: bool,
}

impl RefinementWatch {
    /// Whether [`note_a_refinement`] was called since the watch began.
    pub fn refined(&self) -> bool {
        REFINED.with(Cell::get)
    }
}

impl Drop for RefinementWatch {
    fn drop(&mut self) {
        REFINED.with(|refined| refined.set(self.before || refined.get()));
    }
}
