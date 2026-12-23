//! The treads of a plain staircase, filleted: the simplest part whose rims turn from a cove into a
//! round. A tread's back edge is a cove against the next riser and its other three are rounds over the
//! sides and the front, so at each end of the back edge the rim is cut and the two stop flush on one
//! plane, a short sharp seam between them (`flip_corner_seam`), however wide or deep the tread is, and
//! whether one tread is picked or several (`rims_to_seam`).
//!
//! The ideal corner is known in closed form, so a corner is measured facet by facet against the surface
//! the facet is on.

use std::collections::BTreeMap;
use std::sync::Arc;

use solidmesh::bevel::part::{
    bevel_part_with_options, BevelGeometry, BevelIntersection, BevelOptions, BevelPartRequest,
};
use solidmesh::topology::{BevelEdgeGroup, BevelSelectionKind};
use solidmesh_math::{Matrix4X4, Vector3};
use solidmesh_mesh::csg::boolean_processing::{classify_boolean_operand, BooleanOperandVerdict};
use solidmesh_mesh::{CancelToken, Mesh};

/// A segment of an arc turns this far, so no facet of a run turns farther from it.
const SEGMENT: f64 = 11.25;

/// A staircase of `steps` steps climbing along +x, each `depth` deep and `rise` high, `width` wide.
pub(crate) struct Stairs {
    pub(crate) steps: usize,
    pub(crate) depth: f64,
    pub(crate) rise: f64,
    pub(crate) width: f64,
}

impl Stairs {
    /// The part, one square of its sides per step and rise.
    pub(crate) fn mesh(&self) -> Mesh {
        let mut numbers: BTreeMap<[usize; 3], i32> = BTreeMap::new();
        let mut vertices: Vec<f64> = Vec::new();
        let mut faces: Vec<i32> = Vec::new();
        let mut square = |corners: [[usize; 3]; 4]| {
            let v = corners.map(|at| {
                let next = numbers.len() as i32;
                *numbers.entry(at).or_insert_with(|| {
                    let [x, y, z] = at.map(|n| n as f64);
                    vertices.extend([x * self.depth, y * self.width, z * self.rise]);
                    next
                })
            });
            faces.extend([v[0], v[1], v[2], v[0], v[2], v[3]]);
        };
        for i in 0..self.steps {
            for j in 0..=i {
                let (x, z) = (i + 1, j + 1);
                square([[i, 0, j], [x, 0, j], [x, 0, z], [i, 0, z]]);
                square([[i, 1, j], [i, 1, z], [x, 1, z], [x, 1, j]]);
                if i == j {
                    square([[i, 0, j], [i, 0, z], [i, 1, z], [i, 1, j]]);
                    square([[i, 0, z], [x, 0, z], [x, 1, z], [i, 1, z]]);
                }
                if x == self.steps {
                    square([[x, 0, j], [x, 1, j], [x, 1, z], [x, 0, z]]);
                }
                if j == 0 {
                    square([[i, 0, 0], [i, 1, 0], [x, 1, 0], [x, 0, 0]]);
                }
            }
        }
        Mesh::from_arrays(&vertices, &faces)
    }

    /// The pick of tread `k`, counted from 1, by its front edge.
    pub(crate) fn tread(&self, k: usize) -> BevelEdgeGroup {
        let (front, top) = ((k - 1) as f64 * self.depth, k as f64 * self.rise);
        BevelEdgeGroup {
            selection_kind: BevelSelectionKind::FaceGroup,
            anchor_midpoint: Vector3::new(front, self.width / 2.0, top),
            anchor_direction: Vector3::new(0.0, 1.0, 0.0),
            anchor_normal0: Vector3::new(0.0, 0.0, 1.0),
            anchor_plane_distance0: top,
            anchor_normal1: Vector3::new(-1.0, 0.0, 0.0),
            anchor_plane_distance1: -front,
            ..BevelEdgeGroup::default()
        }
    }

    /// The treads `picked`, filleted at `size` by the call MatterCAD makes, as one closed part that
    /// does not cross itself.
    fn filleted(&self, picked: &[usize], size: f64) -> Mesh {
        let request = BevelPartRequest::new(
            Some(Arc::new(self.mesh())),
            picked.iter().map(|&k| self.tread(k)).collect(),
            size,
            8,
            true,
            20.0,
        );
        let options = BevelOptions {
            geometry: BevelGeometry::Fitted,
            intersection: BevelIntersection::AllowCrest,
        };
        let outcome = bevel_part_with_options(request, options, &CancelToken::new(), None)
            .unwrap_or_else(|error| panic!("the build ran: {error}"));
        for row in outcome.group_results.iter().flatten() {
            assert!(row.failure.is_none(), "{picked:?}: {:?}", row.failure);
        }
        let mesh = outcome.mesh.expect("a part");
        assert!(
            mesh.is_2_manifold() && mesh.is_closed_consistently_wound(),
            "{picked:?} at {size}"
        );
        assert_eq!(
            classify_boolean_operand(&mesh, Matrix4X4::IDENTITY, false),
            BooleanOperandVerdict::Clean,
            "{picked:?} at {size}"
        );
        mesh
    }

    /// [`off_a_stairs_corners`] where the stairs stand at the origin.
    fn off_the_ideal(&self, mesh: &Mesh, k: usize, size: f64) -> [f64; 2] {
        off_a_stairs_corners(self, mesh, 0.0, k, size)
    }

    /// Both back corners of every tread `picked` are clean at every one of `sizes`.
    fn check(&self, picked: &[usize], sizes: &[f64]) {
        for &size in sizes {
            let mesh = self.filleted(picked, size);
            for &k in picked {
                let off = self.off_the_ideal(&mesh, k, size);
                assert!(
                    off.iter().all(|&turn| turn < SEGMENT),
                    "tread {k} of {picked:?}, {} by {}, at {size}: {off:?}",
                    self.depth,
                    self.width
                );
            }
        }
    }
}

/// The most any facet at tread `k`'s back corner turns from the surface it is on, in degrees, at
/// y = 0 and at y = `width`: the tread, the riser, the side, the cove, the round or the seam's plane.
/// A facet on none of them reads 180; one lower than a hundredth of the size is left out, its normal
/// being noise, and so is one as high as the next tread's own round, which a large size reaches. The
/// stairs stand `away` along x.
pub(crate) fn off_a_stairs_corners(
    stairs: &Stairs,
    mesh: &Mesh,
    away: f64,
    k: usize,
    size: f64,
) -> [f64; 2] {
    let v = Vector3::new;
    let (back, top) = (away + (k as f64 * stairs.depth), k as f64 * stairs.rise);
    let at = |i: i32| Vector3::from_vector3_float(mesh.vertices[i as usize]);
    [0.0, stairs.width].map(|side| {
        let inward = if side == 0.0 { 1.0 } else { -1.0 };
        let corner = v(back, side, top);
        let mut worst = 0.0_f64;
        for face in mesh.faces.iter() {
            let [a, b, c] = [face.v0, face.v1, face.v2].map(at);
            let middle = (a + b + c) / 3.0;
            let square = (b - a).cross(c - a);
            let longest = (b - a).length().max((c - b).length()).max((a - c).length());
            if (middle - corner).length() > 1.5 * size
                || middle.z > top + stairs.rise - size - 1e-3
                || square.length() < 0.01 * size * longest
            {
                continue;
            }

            // How far in from the riser, in from the side and up from the tread it stands.
            let (off, along, up) = (back - middle.x, (middle.y - side) * inward, middle.z - top);
            let mut on = vec![
                (up, v(0.0, 0.0, 1.0)),
                (off, v(-1.0, 0.0, 0.0)),
                (along, v(0.0, -inward, 0.0)),
                (
                    (off - along) / 2.0_f64.sqrt(),
                    v(-1.0, -inward, 0.0).get_normal(),
                ),
            ];
            let (x, z) = (size - off, size - up);
            if x > 0.0 && z > 0.0 {
                on.push((size - x.hypot(z), v(-x, 0.0, z).get_normal()));
            }
            let (y, z) = (size - along, size + up);
            if y > 0.0 && z > 0.0 {
                on.push((size - y.hypot(z), v(0.0, -y * inward, z).get_normal()));
            }
            let turn = on
                .into_iter()
                .filter(|(off, _)| off.abs() < size / 40.0)
                .map(|(_, out)| square.get_normal().dot(out).clamp(-1.0, 1.0).acos())
                .fold(f64::INFINITY, f64::min);
            worst = worst.max(turn.to_degrees().min(180.0));
        }
        worst
    })
}

/// Four steps ten high.
pub(crate) fn stairs(depth: f64, width: f64) -> Stairs {
    Stairs {
        steps: 4,
        depth,
        rise: 10.0,
        width,
    }
}

/// One tread alone, on steps of several shapes. The face is two triangles, and the corner no diagonal
/// leaves is as clean as the other.
#[test]
fn a_plain_steps_tread_takes_a_seam_at_both_corners() {
    for (depth, width) in [(20.0, 30.0), (25.0, 24.0), (15.0, 45.0), (20.0, 20.0)] {
        stairs(depth, width).check(&[2], &[1.0, 2.0, 3.0]);
    }
}

/// Two treads in one pick, one step apart and two: each rim keeps the seams it takes alone.
#[test]
fn two_treads_picked_together_take_their_seams() {
    for picked in [[1, 2], [1, 3]] {
        stairs(20.0, 30.0).check(&picked, &[0.5, 1.0, 2.0, 3.0, 4.0, 4.9]);
    }
}
