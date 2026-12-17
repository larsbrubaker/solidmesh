//! The reduce-memory test binary: Reduce's working memory measured by a counting global
//! allocator. It is its own binary because the allocator counts every allocation the process
//! makes, so nothing else may run beside its one test.

#[path = "reduce_memory/counting_allocator.rs"]
mod counting_allocator;
#[path = "reduce_memory/reduce_peak_tests.rs"]
mod reduce_peak_tests;
