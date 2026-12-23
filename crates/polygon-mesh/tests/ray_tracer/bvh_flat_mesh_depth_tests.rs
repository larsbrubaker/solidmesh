//! The tree over a flat mesh. A part lying in a plane has an axis of no extent, and the tree must
//! come out as shallow as any other: a deep tree overflows the stack of whatever builds, traces
//! or drops it. These run on the ordinary test-thread stack, on the flat shapes CAD parts have (a
//! welded grid, an integer grid, a finely tessellated plate), so a build that recursed once per
//! face aborts this binary, and a depth that merely grew fails the bound here.

use std::sync::Arc;

use solidmesh_math::{Ray, Vector3, Vector3Float};
use solidmesh_mesh::ray_tracer::{
    BoundingVolumeHierarchy, BvhCreationOptions, MinimalTriangle, Traceable, TraceableRef,
    VertexFunc,
};
use solidmesh_mesh::Mesh;

/// A welded `n` by `n` grid of vertices `step` apart in the plane that `place` maps (u, v) into.
fn welded_grid(n: i32, step: f64, place: fn(f64, f64) -> Vector3) -> Mesh {
    let mut mesh = Mesh::new();
    for j in 0..n {
        for i in 0..n {
            let p = place(f64::from(i) * step, f64::from(j) * step);
            mesh.vertices.push(Vector3Float::new(p.x, p.y, p.z));
        }
    }
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = j * n + i;
            mesh.faces.add(a, a + 1, a + n, &mesh.vertices);
            mesh.faces.add(a + 1, a + n + 1, a + n, &mesh.vertices);
        }
    }
    mesh
}

fn in_xy(u: f64, v: f64) -> Vector3 {
    Vector3::new(u, v, 0.0)
}

fn in_yz(u: f64, v: f64) -> Vector3 {
    Vector3::new(4.25, u, v)
}

fn in_xz(u: f64, v: f64) -> Vector3 {
    Vector3::new(u, -3.5, v)
}

fn tree_of(mesh: &Mesh) -> TraceableRef {
    let corners: Arc<Vec<[Vector3Float; 3]>> = Arc::new(
        mesh.faces
            .iter()
            .map(|face| {
                [
                    mesh.vertices[face.v0 as usize],
                    mesh.vertices[face.v1 as usize],
                    mesh.vertices[face.v2 as usize],
                ]
            })
            .collect(),
    );
    let vertex_func: VertexFunc =
        Arc::new(move |face, corner| corners[face as usize][corner.min(2) as usize]);
    let leaves = (0..mesh.faces.len() as i32)
        .map(|face| Arc::new(MinimalTriangle::new(vertex_func.clone(), face)) as TraceableRef)
        .collect();
    BoundingVolumeHierarchy::create_new_hierarchy(leaves, BvhCreationOptions::default())
        .expect("the mesh has faces")
}

/// The tree's depth and leaf count, walked without recursing, so a bad tree fails a test.
fn depth_and_leaves(root: &dyn Traceable) -> (usize, usize) {
    let (mut deepest, mut leaves) = (0, 0);
    let mut stack: Vec<(&dyn Traceable, usize)> = vec![(root, 1)];
    while let Some((node, depth)) = stack.pop() {
        deepest = deepest.max(depth);
        match node.children() {
            Some(children) if !children.is_empty() => {
                stack.extend(children.into_iter().map(|child| (child, depth + 1)));
            }
            _ => leaves += 1,
        }
    }
    (deepest, leaves)
}

/// Keep the historical stack budget for the public traceable tree.
fn assert_shallow(mesh: &Mesh, what: &str) {
    let tree = tree_of(mesh);
    let (depth, leaves) = depth_and_leaves(tree.as_ref());
    assert_eq!(leaves, mesh.faces.len(), "{what}: every face is a leaf");
    let bound = 64 + 2 * (usize::BITS - leaves.leading_zeros()) as usize;
    assert!(depth <= bound, "{what}: depth {depth} over {leaves} faces");
}

#[test]
fn a_welded_flat_integer_grid_gets_a_shallow_tree_at_every_size() {
    for n in [60, 80, 120, 200] {
        assert_shallow(&welded_grid(n, 1.0, in_xy), &format!("integer grid n={n}"));
    }
}

#[test]
fn a_finely_tessellated_flat_plate_gets_a_shallow_tree() {
    // One big plate of tiny facets, at a step with no round binary form.
    assert_shallow(&welded_grid(150, 0.37, in_xy), "fine plate");
}

#[test]
fn a_flat_mesh_on_any_axis_gets_a_shallow_tree() {
    assert_shallow(&welded_grid(120, 1.0, in_yz), "flat in x");
    assert_shallow(&welded_grid(120, 1.0, in_xz), "flat in y");
}

#[test]
fn faces_with_one_center_get_a_shallow_tree() {
    // Every center identical: no code can separate them, and the tree still may not be a chain.
    let mut mesh = Mesh::new();
    for _ in 0..20_000 {
        mesh.create_face(&[
            Vector3::new(0.0, 0.0, 0.0),
            Vector3::new(9.0, 0.0, 0.0),
            Vector3::new(0.0, 9.0, 0.0),
        ]);
    }
    assert_shallow(&mesh, "one center");
}

#[test]
fn a_ray_finds_the_face_a_flat_grid_really_has_there() {
    // Depth is not enough: the tree must still find the face that lies under the ray.
    let mesh = welded_grid(120, 1.0, in_xy);
    let tree = tree_of(&mesh);
    for &(x, y) in &[(0.3, 0.2), (58.6, 33.1), (118.2, 118.7), (77.5, 0.25)] {
        let mut ray = Ray::new(Vector3::new(x, y, 10.0), Vector3::new(0.0, 0.0, -1.0));
        let info = tree
            .get_closest_intersection(&mut ray)
            .expect("the plate is under the ray");
        assert!(
            info.hit_position.z.abs() < 1e-6,
            "hit {:?}",
            info.hit_position
        );
        let leaf = info
            .closest_hit_as::<MinimalTriangle>()
            .expect("a mesh triangle");
        let face = &mesh.faces[leaf.face_index as usize];
        let corners = [
            mesh.vertices[face.v0 as usize],
            mesh.vertices[face.v1 as usize],
            mesh.vertices[face.v2 as usize],
        ];
        let span = |of: fn(&Vector3Float) -> f64| {
            let (low, high) = corners
                .iter()
                .map(of)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), value| {
                    (low.min(value), high.max(value))
                });
            low..=high
        };
        assert!(
            span(|v| f64::from(v.x)).contains(&x) && span(|v| f64::from(v.y)).contains(&y),
            "the reported face does not lie under ({x}, {y})"
        );
    }
}

#[test]
fn a_flat_grids_tree_splits_by_position_however_its_faces_are_ordered() {
    // The splits must really separate a flat mesh's faces: a tree cut only by count would split a
    // shuffled grid into two halves that each cover the whole plate, and every ray would visit
    // nearly every leaf. Spatial halves barely overlap.
    let mut grid = welded_grid(150, 1.0, in_xy);
    let mut faces: Vec<(i32, i32, i32)> = grid.faces.iter().map(|f| (f.v0, f.v1, f.v2)).collect();
    let mut state: u64 = 0x9e37_79b9_7f4a_7c15;
    for at in (1..faces.len()).rev() {
        state = state.wrapping_mul(0x5851_f42d_4c95_7f2d).wrapping_add(1);
        faces.swap(at, (state >> 33) as usize % (at + 1));
    }
    let vertices = grid.vertices.clone();
    grid.faces.clear();
    for (a, b, c) in faces {
        grid.faces.add(a, b, c, &vertices);
    }

    let tree = tree_of(&grid);
    let root = tree
        .as_any()
        .downcast_ref::<BoundingVolumeHierarchy>()
        .expect("a tree over many faces");
    let (left, right) = (
        root.left().get_axis_aligned_bounding_box(),
        root.right().get_axis_aligned_bounding_box(),
    );
    let overlap = |axis: usize| {
        (left.max_xyz[axis].min(right.max_xyz[axis]) - left.min_xyz[axis].max(right.min_xyz[axis]))
            .max(0.0)
    };
    let plate = 149.0 * 149.0;
    let shared = overlap(0) * overlap(1);
    assert!(
        shared < plate * 0.1,
        "the root halves share {shared} of a plate of {plate}"
    );
}

/// A hash of the tree's shape and leaves, so a change to any tree shows.
fn fingerprint(root: &dyn Traceable) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut stack: Vec<&dyn Traceable> = vec![root];
    while let Some(node) = stack.pop() {
        let token = match node.as_any().downcast_ref::<MinimalTriangle>() {
            Some(leaf) => leaf.face_index as u64,
            None => u64::MAX,
        };
        hash = (hash ^ token).wrapping_mul(0x100_0000_01b3);
        if let Some(children) = node.children() {
            stack.extend(children);
        }
    }
    hash
}

/// A rolling surface of faces, so no axis lacks extent: the ordinary case.
fn bumpy_grid(n: i32) -> Mesh {
    welded_grid(n, 0.75, |u, v| {
        Vector3::new(u, v, (u * 0.7).sin() + (v * 0.3).cos() * 2.5)
    })
}

// Compare every child link and face index with a direct TinyBVH build.
// The fingerprint also makes a future change to the pinned topology visible.
fn check_tinybvh(mesh: &Mesh) -> u64 {
    use tinybvh_rust::{double::Bvh, BuildSettings};

    let boxes: Vec<_> = mesh
        .faces
        .iter()
        .map(|face| {
            let corners = [face.v0, face.v1, face.v2]
                .map(|id| Vector3::from_vector3_float(mesh.vertices[id as usize]));
            let bounds = solidmesh_math::AxisAlignedBoundingBox::from_points(&corners);
            [bounds.min_xyz.to_array(), bounds.max_xyz.to_array()]
        })
        .collect();
    let reference = Bvh::build_aabb_configured(
        &boxes,
        BuildSettings {
            keep_splitting: true,
            ..Default::default()
        },
    );
    let tree = tree_of(mesh);
    let mut stack = vec![(tree.as_ref(), 0usize)];
    while let Some((shape, index)) = stack.pop() {
        let expected = &reference.nodes()[index];
        let first = expected.left_first as usize;
        if expected.is_leaf() {
            assert_eq!(expected.tri_count, 1);
            let face = shape
                .as_any()
                .downcast_ref::<MinimalTriangle>()
                .expect("face");
            assert_eq!(face.face_index as u64, reference.primitive_indices()[first]);
        } else {
            let branch = shape
                .as_any()
                .downcast_ref::<BoundingVolumeHierarchy>()
                .expect("branch");
            stack.push((branch.left().as_ref(), first));
            stack.push((branch.right().as_ref(), first + 1));
        }
    }
    fingerprint(tree.as_ref())
}

#[test]
fn a_mesh_with_extent_on_every_axis_keeps_its_exact_tree() {
    let hashes = [
        check_tinybvh(&bumpy_grid(40)),
        check_tinybvh(&bumpy_grid(90)),
    ];
    assert_eq!(hashes, [PINNED_SMALL, PINNED_LARGE]);
}

const PINNED_SMALL: u64 = 16440026763826345347;
const PINNED_LARGE: u64 = 7469193720303868679;

/// Two equivalent placements of this sphere put the same parallel ray on
/// opposite sides of a seam by a few double-precision steps. Compare with
/// every triangle directly, without allowing a box test to discard either.
#[test]
fn parallel_edge_candidates_agree_with_an_exhaustive_face_scan() {
    use crate::surface_hit_support::sphere;
    use solidmesh_mesh::ray_tracer::RayBundle;

    let mesh = sphere(1.0, Vector3::ZERO, 96, 48);
    let tree = tree_of(&mesh);
    let corners: Vec<_> = mesh
        .faces
        .iter()
        .map(|f| [f.v0, f.v1, f.v2].map(|v| mesh.vertices[v as usize]))
        .collect();
    let vertex: VertexFunc = Arc::new(move |id, corner| corners[id as usize][corner as usize]);
    let faces: Vec<_> = (0..mesh.faces.len() as i32)
        .map(|id| MinimalTriangle::new(vertex.clone(), id))
        .collect();
    let rays = [
        0.0,
        -7.105427357601002e-15,
        7.105427357601002e-15,
        -0.001,
        0.001,
    ]
    .map(|y| {
        Ray::new(
            Vector3::new(2.826658805020486, y, 39.900000000000006),
            Vector3::new(-0.07066647012551215, 0.0, -0.9975000000000002),
        )
    });
    let mut packet = RayBundle::new(rays.to_vec());
    packet.trace(tree.as_ref()).expect("mesh packet");
    let mut seam = None;
    for (ray, packet_hit) in rays.iter().zip(packet.results()) {
        let mut hits: Vec<_> = faces
            .iter()
            .filter_map(|f| {
                let hit = f.get_closest_intersection(&mut ray.clone())?;
                Some((hit.distance_to_hit, f.face_index))
            })
            .collect();
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        let hit = tree
            .get_closest_intersection(&mut ray.clone())
            .expect("sphere");
        let face = hit
            .closest_hit_as::<MinimalTriangle>()
            .expect("face")
            .face_index;
        let pair = (hit.distance_to_hit, face);
        assert_eq!(pair.0, hits[0].0);
        assert!(hits.contains(&pair));
        let bundled = packet_hit.as_ref().expect("packet hit");
        assert_eq!(bundled.distance_to_hit, pair.0);
        assert_eq!(
            bundled
                .closest_hit_as::<MinimalTriangle>()
                .expect("face")
                .face_index,
            face
        );
        if ray.origin.y.abs() < 1e-14 {
            assert_eq!(hits.len(), 2);
            assert_eq!(hits[0].0, hits[1].0);
            assert_eq!(face, *seam.get_or_insert(face));
        } else {
            assert_eq!(hits.len(), 1);
        }
    }
}
