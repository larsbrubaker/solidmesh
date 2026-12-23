//! Adapts TinyBVH's double-precision bounds tree to the traceable interface.
//! The public name remains available for callers that select the default builder.
//! Keeping the original leaf objects preserves face indices, materials, transforms
//! and the application-specific ray and region predicates on each shape.

use std::sync::Arc;

use solidmesh_math::bvh::build_bounds;

use super::{BoundingVolumeHierarchy, MinimalTriangle, TraceableRef};

/// Compatibility entry point for the TinyBVH-backed scene builder.
pub struct BvhBuilderLocallyOrderedClustering;

impl BvhBuilderLocallyOrderedClustering {
    /// Build a hierarchy over the shapes, preserving an empty or singleton input.
    pub fn create(source_nodes: &[TraceableRef]) -> Option<TraceableRef> {
        match source_nodes {
            [] => return None,
            [only] => return Some(only.clone()),
            _ => {}
        }
        let tree = build_bounds(
            source_nodes
                .iter()
                .map(|s| s.get_axis_aligned_bounding_box()),
        )?;
        // Inverse transforms of equivalent placements can move a parallel
        // ray a few double steps off a shared face edge. Both triangles
        // accept the edge in single precision. Keep both candidates for
        // the same tie decision, with one padding across all child boxes.
        let root = &tree.nodes()[0];
        let padding = if source_nodes
            .iter()
            .all(|s| s.as_any().is::<MinimalTriangle>())
        {
            let scale = root
                .min
                .into_iter()
                .chain(root.max)
                .map(f64::abs)
                .fold(0.0, f64::max);
            scale * (64.0 * f64::EPSILON)
        } else {
            0.0
        };
        // Explicit postorder keeps the temporary stack proportional to depth.
        // Follow child links since worker allocation need not follow tree order.
        let mut pending = vec![(0, false)];
        let mut ready: Vec<TraceableRef> = Vec::new();
        while let Some((index, visited)) = pending.pop() {
            let node = &tree.nodes()[index];
            let first = node.left_first as usize;
            if node.is_leaf() {
                let id = tree.primitive_indices()[first] as usize;
                ready.push(source_nodes[id].clone());
            } else if visited {
                let right = ready.pop().expect("right child visited");
                let left = ready.pop().expect("left child visited");
                let branch = BoundingVolumeHierarchy::with_padding(left, right, padding);
                ready.push(Arc::new(branch));
            } else {
                pending.extend([(index, true), (first + 1, false), (first, false)]);
            }
        }
        ready.pop()
    }
}
