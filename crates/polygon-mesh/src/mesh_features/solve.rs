//! The small linear algebra the circle and cylinder fits (`fit.rs`) stand on: a 3 by 3 linear
//! solve, the eigenvectors of a 3 by 3 symmetric matrix, and two directions across an axis. Each
//! runs a fixed sequence of `f64` operations, so the same input gives the same bits everywhere.

use solidmesh_math::Vector3;

/// Solves `m x = r` by elimination with partial pivoting (the larger pivot wins, the earlier row
/// on a tie); `None` when `m` is singular.
pub(super) fn solve3(mut m: [[f64; 3]; 3], mut r: [f64; 3]) -> Option<[f64; 3]> {
    let scale = m
        .iter()
        .flatten()
        .fold(0.0f64, |largest, value| largest.max(value.abs()));
    if scale == 0.0 || !scale.is_finite() {
        return None;
    }
    for column in 0..3 {
        let mut pivot = column;
        for row in column + 1..3 {
            if m[row][column].abs() > m[pivot][column].abs() {
                pivot = row;
            }
        }
        if m[pivot][column].abs() <= scale * 1e-14 {
            return None;
        }
        m.swap(column, pivot);
        r.swap(column, pivot);
        let (pivot_row, pivot_r) = (m[column], r[column]);
        for row in column + 1..3 {
            let factor = m[row][column] / pivot_row[column];
            for (value, above) in m[row][column..].iter_mut().zip(&pivot_row[column..]) {
                *value -= factor * above;
            }
            r[row] -= factor * pivot_r;
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        let mut sum = r[row];
        for k in row + 1..3 {
            sum -= m[row][k] * x[k];
        }
        x[row] = sum / m[row][row];
    }
    Some(x)
}

/// The eigenvalues of symmetric `m` in ascending order with their unit eigenvectors, by cyclic
/// Jacobi rotations; equal eigenvalues keep the order of their columns.
pub(super) fn symmetric_eigen(mut m: [[f64; 3]; 3]) -> [(f64, Vector3); 3] {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..64 {
        let off = m[0][1].abs() + m[0][2].abs() + m[1][2].abs();
        let diagonal = m[0][0].abs() + m[1][1].abs() + m[2][2].abs();
        if off <= diagonal * 1e-17 || off == 0.0 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if m[p][q] == 0.0 {
                continue;
            }
            let theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in &mut m {
                let (kp, kq) = (row[p], row[q]);
                row[p] = c * kp - s * kq;
                row[q] = s * kp + c * kq;
            }
            let (row_p, row_q) = (m[p], m[q]);
            m[p] = [0, 1, 2].map(|k| c * row_p[k] - s * row_q[k]);
            m[q] = [0, 1, 2].map(|k| s * row_p[k] + c * row_q[k]);
            for row in &mut v {
                let (rp, rq) = (row[p], row[q]);
                row[p] = c * rp - s * rq;
                row[q] = s * rp + c * rq;
            }
        }
    }
    let mut pairs = [0, 1, 2].map(|i| (m[i][i], Vector3::new(v[0][i], v[1][i], v[2][i])));
    pairs.sort_by(|l, r| l.0.total_cmp(&r.0));
    pairs
}

/// `axis` (unit) turned to point its largest component positive (the earliest on a tie), so the
/// same line always gets the same direction.
pub(super) fn canonical_direction(axis: Vector3) -> Vector3 {
    let components = [axis.x, axis.y, axis.z];
    let mut largest = 0;
    for i in 1..3 {
        if components[i].abs() > components[largest].abs() {
            largest = i;
        }
    }
    if components[largest] < 0.0 {
        axis * -1.0
    } else {
        axis
    }
}

/// Two unit directions across unit `axis`, at right angles to it and to each other.
pub(super) fn across(axis: Vector3) -> (Vector3, Vector3) {
    let helper = if axis.x.abs() <= axis.y.abs() && axis.x.abs() <= axis.z.abs() {
        Vector3::new(1.0, 0.0, 0.0)
    } else if axis.y.abs() <= axis.z.abs() {
        Vector3::new(0.0, 1.0, 0.0)
    } else {
        Vector3::new(0.0, 0.0, 1.0)
    };
    let u = axis.cross(helper).get_normal();
    let v = axis.cross(u);
    (u, v)
}

/// The circle through 2D points `(x, y)` that best fits them in the algebraic least-squares
/// sense, as (centre x, centre y, radius); `None` for fewer than three points or points on one
/// line. Exact for points on a circle.
pub(super) fn fit_circle_2d(points: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    if points.len() < 3 {
        return None;
    }
    // Centre the points first so the sums stay small next to the radius.
    let count = points.len() as f64;
    let (mut mx, mut my) = (0.0, 0.0);
    for &(x, y) in points {
        mx += x;
        my += y;
    }
    mx /= count;
    my /= count;
    // x^2 + y^2 + D x + E y + F = 0, least squares in D, E, F.
    let mut m = [[0.0; 3]; 3];
    let mut r = [0.0; 3];
    for &(x, y) in points {
        let (x, y) = (x - mx, y - my);
        let row = [x, y, 1.0];
        let rhs = -(x * x + y * y);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += row[i] * row[j];
            }
            r[i] += row[i] * rhs;
        }
    }
    let [d, e, f] = solve3(m, r)?;
    let (cx, cy) = (-d / 2.0, -e / 2.0);
    let squared = cx * cx + cy * cy - f;
    if squared <= 0.0 || !squared.is_finite() {
        return None;
    }
    Some((cx + mx, cy + my, squared.sqrt()))
}
