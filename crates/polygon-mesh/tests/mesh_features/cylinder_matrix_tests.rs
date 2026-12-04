//! Every face of every part here is picked as a cylinder's seed, on the indexed mesh and its
//! STL-style copy, at the origin and moved onto a printer bed. A face of a true cylinder wall,
//! fillet or round end must read its radius (within 1e-4 at the origin, 2e-3 on the bed), axis
//! and centre line; every other face must be refused. One wrong number fails the matrix. A part
//! of more than 20000 faces (the rounded boxes of 32 and 64 segments) is picked at every face
//! within two rows of a sphere corner or of a rounding's end (where the surface changes kind) and
//! at every 97th face elsewhere, so the matrix stays inside the test time limit.

use solidmesh_math::Vector3;
use solidmesh_mesh::solids::RoundedCornerBox;
use solidmesh_mesh::{CancelToken, FeatureError, Mesh, MeshFeatures};

use super::shapes::{
    boolean_plate, compound_centres, compound_fillet, cone, elliptic_prism, grooved_sheet,
    icosphere, moved, prism, sphere_band, torus, uv_sphere, BED,
};
use super::support::{
    filleted_box_of, plate_with_hole_of, slot, stl_style, wavy_patch, FILLET_BOX, FILLET_RADIUS,
    HOLE_CENTRE, HOLE_RADIUS, SLOT_LENGTH, SLOT_RADIUS,
};

/// What a seed must give.
#[derive(Clone, Copy, Debug)]
enum Expect {
    /// This cylinder: a point on its axis, the axis, the radius.
    Cylinder(Vector3, Vector3, f64),
    /// This cylinder, or a refusal: a run whose ends may not be decisive.
    CylinderOrRefused(Vector3, Vector3, f64),
    /// A refusal as flat.
    Flat,
    /// Any refusal.
    Refused,
}

/// A face's unit normal and its corners, read from the mesh as built at the origin.
fn face_shape(mesh: &Mesh, face: usize) -> (Vector3, [Vector3; 3]) {
    let f = &mesh.faces[face];
    let corners = [f.v0, f.v1, f.v2]
        .map(|v| mesh.vertices[usize::try_from(v).expect("a vertex")].as_vector3());
    let normal = (corners[1] - corners[0])
        .cross(corners[2] - corners[0])
        .get_normal();
    (normal, corners)
}

/// Picks every face of `mesh` (built at the origin) and of its STL-style copy, at the origin
/// and on the bed, against `expect`; returns every wrong answer.
fn check(name: &str, mesh: &Mesh, expect: impl Fn(Vector3, [Vector3; 3]) -> Expect) -> Vec<String> {
    check_focused(name, mesh, expect, |_, _| true)
}

/// [`check`], picking only the faces `focus` names plus every 97th face when `mesh` has more
/// than 20000 faces.
fn check_focused(
    name: &str,
    mesh: &Mesh,
    expect: impl Fn(Vector3, [Vector3; 3]) -> Expect,
    focus: impl Fn(Vector3, [Vector3; 3]) -> bool,
) -> Vec<String> {
    let large = mesh.faces.len() > 20000;
    let picked: Vec<bool> = (0..mesh.faces.len())
        .map(|face| {
            let (normal, corners) = face_shape(mesh, face);
            !large || face % 97 == 0 || focus(normal, corners)
        })
        .collect();
    let mut wrong = Vec::new();
    let expected: Vec<Expect> = (0..mesh.faces.len())
        .map(|face| {
            let (normal, corners) = face_shape(mesh, face);
            expect(normal, corners)
        })
        .collect();
    for (place, offset, close) in [("origin", (0.0, 0.0, 0.0), 1e-4), ("bed", BED, 2e-3)] {
        let placed = moved(mesh, offset);
        let shift = Vector3::new(offset.0, offset.1, offset.2);
        for (copy, part) in [("indexed", placed.clone()), ("stl", stl_style(&placed))] {
            let features = MeshFeatures::new(&part, &CancelToken::new()).expect("not cancelled");
            for (face, want) in expected.iter().enumerate() {
                if !picked[face] {
                    continue;
                }
                let got = features.cylinder(face, &CancelToken::new());
                let ok = match (*want, &got) {
                    (Expect::Cylinder(point, axis, radius), Ok(fit)) => {
                        let off = fit.centre - (point + shift);
                        let across = off - axis * off.dot(axis);
                        (fit.radius - radius).abs() <= close
                            && fit.axis.dot(axis).abs() >= 1.0 - 1e-6
                            && across.length() <= close
                    }
                    (Expect::Cylinder(..), Err(_)) => false,
                    (Expect::CylinderOrRefused(point, axis, radius), Ok(fit)) => {
                        let off = fit.centre - (point + shift);
                        let across = off - axis * off.dot(axis);
                        (fit.radius - radius).abs() <= close
                            && fit.axis.dot(axis).abs() >= 1.0 - 1e-6
                            && across.length() <= close
                    }
                    (Expect::CylinderOrRefused(..), Err(_)) => true,
                    (Expect::Flat, got) => *got == Err(FeatureError::Flat),
                    (Expect::Refused, got) => got.is_err(),
                };
                if !ok {
                    wrong.push(format!(
                        "{name} {place} {copy} face {face}: wanted {want:?}, got {}",
                        match &got {
                            Ok(fit) => format!(
                                "r {} axis {:?} centre {:?} over {} faces",
                                fit.radius,
                                fit.axis,
                                fit.centre,
                                fit.faces.len()
                            ),
                            Err(error) => format!("{error:?}"),
                        }
                    ));
                }
            }
        }
    }
    wrong
}

fn assert_none_wrong(wrong: Vec<String>) {
    let shown: Vec<&String> = wrong.iter().take(25).collect();
    assert!(
        wrong.is_empty(),
        "{} wrong answers, the first:\n{}",
        wrong.len(),
        shown
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join("\n")
    );
}

const Z: Vector3 = Vector3 {
    x: 0.0,
    y: 0.0,
    z: 1.0,
};

#[test]
fn prisms_of_eleven_sides_or_more_read_as_cylinders() {
    let mut wrong = Vec::new();
    for sides in [11, 12, 13, 16, 24, 64, 128] {
        for radius in [1.5, 5.0, 50.0] {
            let mesh = prism(sides, radius, 10.0);
            wrong.extend(check(&format!("{sides}-gon r {radius}"), &mesh, |n, _| {
                if n.z.abs() < 1e-9 {
                    Expect::Cylinder(Vector3::new(0.0, 0.0, 5.0), Z, radius)
                } else {
                    Expect::Flat
                }
            }));
        }
    }
    assert_none_wrong(wrong);
}

#[test]
fn prisms_of_ten_sides_or_fewer_are_refused() {
    let mut wrong = Vec::new();
    for sides in [6, 8, 10] {
        let mesh = prism(sides, 5.0, 10.0);
        wrong.extend(check(&format!("{sides}-gon"), &mesh, |_, _| {
            Expect::Refused
        }));
    }
    assert_none_wrong(wrong);
}

#[test]
fn a_plates_hole_reads_its_radius_and_nothing_else_does() {
    let mut wrong = Vec::new();
    for thickness in [2.0, 10.0] {
        let (primitive, _) = plate_with_hole_of(thickness);
        let centre = Vector3::new(HOLE_CENTRE.0, HOLE_CENTRE.1, 0.0);
        let wall = |centre: Vector3| {
            move |n: Vector3, corners: [Vector3; 3]| {
                let in_hole = corners.iter().all(|p| {
                    let (dx, dy) = (p.x - centre.x, p.y - centre.y);
                    (dx * dx + dy * dy).sqrt() <= HOLE_RADIUS + 1e-3
                });
                if n.z.abs() < 1e-9 && in_hole {
                    Expect::Cylinder(centre, Z, HOLE_RADIUS)
                } else {
                    Expect::Refused
                }
            }
        };
        wrong.extend(check(
            &format!("{thickness} mm plate"),
            &primitive,
            wall(centre),
        ));
        let cut = boolean_plate(thickness);
        wrong.extend(check(
            &format!("{thickness} mm boolean plate"),
            &cut,
            wall(Vector3::new(0.0, 0.0, 0.0)),
        ));
    }
    assert_none_wrong(wrong);
}

#[test]
fn fillets_of_three_facets_or_more_read_their_radius() {
    let mut wrong = Vec::new();
    let centre = Vector3::new(
        FILLET_BOX.0 - FILLET_RADIUS,
        FILLET_BOX.1 - FILLET_RADIUS,
        0.0,
    );
    for sides in [1, 2, 3, 4, 8, 16] {
        let mesh = filleted_box_of(sides);
        wrong.extend(check(&format!("{sides}-facet fillet"), &mesh, |n, _| {
            if sides >= 3 && n.x > 1e-9 && n.y > 1e-9 && n.z.abs() < 1e-9 {
                Expect::Cylinder(centre, Z, FILLET_RADIUS)
            } else {
                Expect::Refused
            }
        }));
    }
    assert_none_wrong(wrong);
}

#[test]
fn a_slots_round_ends_read_their_radius() {
    let mesh = slot();
    let wrong = check("slot", &mesh, |n, _| {
        if n.x.abs() > 1e-9 && n.z.abs() < 1e-9 {
            let x = SLOT_LENGTH / 2.0 * n.x.signum();
            Expect::Cylinder(Vector3::new(x, 0.0, 0.0), Z, SLOT_RADIUS)
        } else {
            Expect::Refused
        }
    });
    assert_none_wrong(wrong);
}

#[test]
fn a_tall_rounded_boxs_long_edges_read_their_radius() {
    assert_none_wrong(rounded_box_matrix(
        [20.0, 20.0, 60.0],
        5.0,
        &FEW_SEGMENTS,
        &[],
    ));
}

#[test]
fn a_tall_rounded_boxs_long_edges_read_their_radius_at_64_segments() {
    assert_none_wrong(rounded_box_matrix([20.0, 20.0, 60.0], 5.0, &[64], &[]));
}

#[test]
fn a_short_rounded_boxs_edges_shorter_than_their_radius_are_refused() {
    // At 3 and 4 segments this box's flats (4 and 2 wide) are under 3 of its rounding's facets
    // (about 1.4 wide) across, too narrow to prove an edge's ends tangent: a refusal there is
    // acceptable, and a reading not proven tangent is not.
    assert_none_wrong(rounded_box_matrix(
        [10.0, 10.0, 8.0],
        3.0,
        &FEW_SEGMENTS,
        &[3, 4],
    ));
}

#[test]
fn a_short_rounded_boxs_edges_shorter_than_their_radius_are_refused_at_64_segments() {
    assert_none_wrong(rounded_box_matrix([10.0, 10.0, 8.0], 3.0, &[64], &[]));
}

#[test]
fn a_large_rounded_boxs_edges_read_their_radius() {
    assert_none_wrong(rounded_box_matrix(
        [100.0, 100.0, 100.0],
        10.0,
        &FEW_SEGMENTS,
        &[],
    ));
}

#[test]
fn a_large_rounded_boxs_edges_read_their_radius_at_64_segments() {
    assert_none_wrong(rounded_box_matrix([100.0, 100.0, 100.0], 10.0, &[64], &[]));
}

/// The segment counts each rounded box runs at besides 64, which runs as its own test so the
/// largest meshes share the machine's cores.
const FEW_SEGMENTS: [i32; 6] = [1, 2, 3, 4, 8, 32];

/// A rounded box of `size` and `radius` at each of `segment_counts`: a face on an edge's
/// rounding whose straight run is at least the radius long reads it, except at
/// `narrow_flat_segments`, where the flats beside the rounding are under 3 of its facets wide
/// and cannot prove its ends tangent; everything else is refused.
fn rounded_box_matrix(
    size: [f64; 3],
    radius: f64,
    segment_counts: &[i32],
    narrow_flat_segments: &[i32],
) -> Vec<String> {
    let mut wrong = Vec::new();
    {
        for &segments in segment_counts {
            let mesh =
                RoundedCornerBox::create(segments, Vector3::new(size[0], size[1], size[2]), radius);
            let name = format!("{size:?} r {radius}, {segments} segments");
            // A row of the rounding, as an angle and as a length round it.
            let step = std::f64::consts::FRAC_PI_2 / f64::from((segments - 1).max(1));
            let row = radius * step;
            let focus = |n: Vector3, corners: [Vector3; 3]| {
                let n = [n.x.abs(), n.y.abs(), n.z.abs()];
                let largest = n[0].max(n[1]).max(n[2]);
                // Within two rows of a rounding's end, where it meets a flat.
                let near_flat = largest < 1.0 - 1e-12 && largest >= (2.5 * step).cos();
                // Within two rows of a sphere corner along some edge.
                let near_corner = (0..3).any(|k| {
                    let straight = size[k] / 2.0 - radius;
                    corners.iter().any(|p| {
                        let c = [p.x, p.y, p.z][k].abs();
                        (c - straight).abs() <= 2.5 * row
                    })
                });
                near_flat || near_corner
            };
            wrong.extend(check_focused(
                &name,
                &mesh,
                |n, corners| {
                    let n = [n.x, n.y, n.z];
                    for k in 0..3 {
                        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                        let straight = size[k] / 2.0 - radius;
                        let on_strip = n[k].abs() < 1e-9
                            && n[i].abs() > 1e-9
                            && n[j].abs() > 1e-9
                            && corners
                                .iter()
                                .all(|p| [p.x, p.y, p.z][k].abs() <= straight + 1e-6);
                        if on_strip
                            && segments >= 3
                            && !narrow_flat_segments.contains(&segments)
                            && size[k] - 2.0 * radius >= radius
                        {
                            let mut point = [0.0; 3];
                            point[i] = n[i].signum() * (size[i] / 2.0 - radius);
                            point[j] = n[j].signum() * (size[j] / 2.0 - radius);
                            let mut axis = [0.0; 3];
                            axis[k] = 1.0;
                            return Expect::Cylinder(
                                Vector3::new(point[0], point[1], point[2]),
                                Vector3::new(axis[0], axis[1], axis[2]),
                                radius,
                            );
                        }
                    }
                    Expect::Refused
                },
                focus,
            ));
        }
    }
    wrong
}

#[test]
fn surfaces_that_are_not_cylinders_are_refused() {
    let mut wrong = Vec::new();
    let parts = [
        ("uv sphere", uv_sphere(10.0, 24, 12)),
        ("icosphere", icosphere(10.0, 2)),
        ("cone", cone(32, 5.0, 10.0)),
        ("torus 24x12", torus(50.0, 2.0, 24, 12)),
        ("torus 64x32", torus(50.0, 2.0, 64, 32)),
        ("wavy patch", wavy_patch()),
        ("equator band", sphere_band(10.0, 24, 12, 5, 7)),
        ("grooved sheet", grooved_sheet()),
    ];
    for (name, mesh) in &parts {
        wrong.extend(check(name, mesh, |_, _| Expect::Refused));
    }
    assert_none_wrong(wrong);
}

/// How far the elliptic prisms stretch their circle across x.
const STRETCHES: [f64; 4] = [1.001, 1.01, 1.1, 1.3];

#[test]
fn slightly_elliptic_256_gons_are_refused() {
    assert_none_wrong(elliptic_matrix(256, &STRETCHES));
}

#[test]
fn slightly_elliptic_512_gons_are_refused() {
    assert_none_wrong(elliptic_matrix(512, &STRETCHES));
}

/// Side counts where an arc stopping part way round a stretched circle on the bed once passed
/// its ends as tangent (164, 173-175 and 183 among them), sampled through 160-210.
const BAND_SIDES: [usize; 18] = [
    160, 164, 168, 172, 173, 174, 175, 176, 180, 183, 184, 188, 192, 196, 200, 204, 206, 210,
];

#[test]
fn elliptic_prisms_of_160_to_210_sides_are_refused() {
    let mut wrong = Vec::new();
    for sides in BAND_SIDES {
        wrong.extend(elliptic_matrix(sides, &[1.1, 1.3]));
    }
    assert_none_wrong(wrong);
}

// The 2048-gons run one stretch per test, so they share the machine's cores.
#[test]
fn slightly_elliptic_2048_gons_stretched_1_001_are_refused() {
    assert_none_wrong(elliptic_matrix(2048, &[1.001]));
}

#[test]
fn slightly_elliptic_2048_gons_stretched_1_01_are_refused() {
    assert_none_wrong(elliptic_matrix(2048, &[1.01]));
}

#[test]
fn slightly_elliptic_2048_gons_stretched_1_1_are_refused() {
    assert_none_wrong(elliptic_matrix(2048, &[1.1]));
}

#[test]
fn slightly_elliptic_2048_gons_stretched_1_3_are_refused() {
    assert_none_wrong(elliptic_matrix(2048, &[1.3]));
}

/// Every face of a `sides`-sided prism on a slightly stretched circle is refused: no run of its
/// facets ends where a cylinder could.
fn elliptic_matrix(sides: usize, stretches: &[f64]) -> Vec<String> {
    let mut wrong = Vec::new();
    for &stretch in stretches {
        let mesh = elliptic_prism(sides, stretch);
        let name = format!("{sides}-gon stretched {stretch}");
        wrong.extend(check(&name, &mesh, |_, _| Expect::Refused));
    }
    wrong
}

#[test]
fn a_compound_fillet_reads_each_radius_or_nothing() {
    let (small, large) = compound_centres();
    let mut wrong = Vec::new();
    for per_turn in [128, 256, 1024] {
        let mesh = compound_fillet(per_turn);
        wrong.extend(check(
            &format!("compound fillet {per_turn}"),
            &mesh,
            |n, corners| {
                if n.x.abs() < 1e-9 || n.y.abs() < 1e-9 {
                    return Expect::Refused;
                }
                // Which rounding the face lies on, by its distance from each centre.
                let on = |centre: Vector3, radius: f64| {
                    corners.iter().all(|p| {
                        let (dx, dy) = (p.x - centre.x, p.y - centre.y);
                        ((dx * dx + dy * dy).sqrt() - radius).abs() < 1e-4
                    })
                };
                if on(small, 5.0) {
                    Expect::CylinderOrRefused(small, Z, 5.0)
                } else if on(large, 10.0) {
                    Expect::CylinderOrRefused(large, Z, 10.0)
                } else {
                    Expect::Refused
                }
            },
        ));
    }
    assert_none_wrong(wrong);
}
