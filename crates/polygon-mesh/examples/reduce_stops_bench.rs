//! Measures how long the yielding reduce (`Mesh::reduced_to_triangle_count_async`) runs between
//! two stops on a closed lat-long sphere: the longest gap between two progress reports (each stop
//! reports once) and the six longest with the ratios either side of them, the stops made before the collapses begin, and
//! the whole run's time beside the synchronous reduce's. It prints a hash of both results' bits,
//! so two builds' outputs (and the two entries') can be compared.
//!
//! Usage: `cargo run --release --example reduce_stops_bench -p solidmesh-mesh -- <rings>
//! <segments> <target triangles> [keep|free]` (`keep` reduces with Maintain Surface; the sphere
//! has `2 * segments * (rings - 1)` triangles: 266 920 makes 487,600, 376 1336 makes 1,002,000).

use std::future::Future;
use std::pin::pin;
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Waker};
use std::time::Instant;

use solidmesh_math::progress::ProgressReporter;
use solidmesh_math::Vector3Float;
use solidmesh_mesh::{CancelToken, Mesh};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        return Err("usage: reduce_stops_bench <rings> <segments> <target> [keep|free]".into());
    }
    let rings: i32 = args[1].parse()?;
    let segments: i32 = args[2].parse()?;
    let target: i32 = args[3].parse()?;
    let keep = args.get(4).map(String::as_str).unwrap_or("free") == "keep";
    let mesh = sphere(rings, segments);
    println!("{} triangles, maintain surface {keep}", mesh.faces.len());

    let start = Instant::now();
    let reduced = mesh.reduced_to_triangle_count(target, keep);
    let sync_seconds = start.elapsed().as_secs_f64();

    let reports: Arc<Mutex<Vec<(Instant, f64)>>> = Arc::new(Mutex::new(Vec::new()));
    let sink = reports.clone();
    let reporter = ProgressReporter::from_fn(move |ratio, _message| {
        if let Ok(mut list) = sink.lock() {
            list.push((Instant::now(), ratio));
        }
    });
    let start = Instant::now();
    let stepped = block_on(mesh.reduced_to_triangle_count_async(
        target,
        keep,
        &reporter,
        None::<&fn() -> std::future::Ready<()>>,
        &CancelToken::new(),
    ))
    .map_err(|_| "cancelled")?;
    let async_seconds = start.elapsed().as_secs_f64();

    let reports = reports.lock().map_err(|_| "poisoned")?.clone();
    let mut previous = (start, 0.0);
    let mut gaps: Vec<(f64, f64, f64)> = Vec::new();
    let mut before_collapses = 0;
    for &(at, ratio) in &reports {
        gaps.push((
            at.duration_since(previous.0).as_secs_f64(),
            previous.1,
            ratio,
        ));
        if ratio <= 0.15 {
            before_collapses += 1;
        }
        previous = (at, ratio);
    }
    gaps.sort_by(|a, b| b.0.total_cmp(&a.0));
    let longest = gaps.first().copied().unwrap_or((0.0, 0.0, 0.0));
    for (gap, from, to) in gaps.iter().take(6) {
        println!(
            "  gap {:.2} ms between ratios {from:.4} and {to:.4}",
            gap * 1e3
        );
    }
    println!(
        "sync {:.1} ms, async {:.1} ms, {} stops ({} up to the queue), longest gap {:.2} ms \
         between ratios {:.4} and {:.4}",
        sync_seconds * 1e3,
        async_seconds * 1e3,
        reports.len(),
        before_collapses,
        longest.0 * 1e3,
        longest.1,
        longest.2,
    );
    println!(
        "{} triangles out; hash sync {:016x} async {:016x}",
        reduced.faces.len(),
        hash(&reduced),
        hash(&stepped)
    );
    Ok(())
}

/// Polls until ready.
fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

/// A closed lat-long sphere of radius 10, every vertex shared.
fn sphere(rings: i32, segments: i32) -> Mesh {
    let mut mesh = Mesh::new();
    let r = 10.0;
    let pi = std::f64::consts::PI;
    mesh.vertices.push(Vector3Float::new(0.0, 0.0, r));
    for i in 1..rings {
        let phi = pi * f64::from(i) / f64::from(rings);
        for j in 0..segments {
            let theta = 2.0 * pi * f64::from(j) / f64::from(segments);
            mesh.vertices.push(Vector3Float::new(
                r * libm::sin(phi) * libm::cos(theta),
                r * libm::sin(phi) * libm::sin(theta),
                r * libm::cos(phi),
            ));
        }
    }
    mesh.vertices.push(Vector3Float::new(0.0, 0.0, -r));
    let bottom = (mesh.vertices.len() - 1) as i32;
    let ring = |i: i32, j: i32| 1 + (i - 1) * segments + (j % segments);
    for j in 0..segments {
        mesh.faces
            .add(0, ring(1, j), ring(1, j + 1), &mesh.vertices);
    }
    for i in 1..rings - 1 {
        for j in 0..segments {
            let (a, b) = (ring(i, j), ring(i, j + 1));
            let (c, d) = (ring(i + 1, j + 1), ring(i + 1, j));
            mesh.faces.add(a, d, c, &mesh.vertices);
            mesh.faces.add(a, c, b, &mesh.vertices);
        }
    }
    for j in 0..segments {
        mesh.faces.add(
            bottom,
            ring(rings - 1, j + 1),
            ring(rings - 1, j),
            &mesh.vertices,
        );
    }
    mesh
}

/// FNV-1a over the result's vertex bits and face indices.
fn hash(mesh: &Mesh) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |word: u64| {
        for byte in word.to_le_bytes() {
            h ^= u64::from(byte);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for v in &mesh.vertices {
        eat(u64::from(v.x.to_bits()));
        eat(u64::from(v.y.to_bits()));
        eat(u64::from(v.z.to_bits()));
    }
    for f in mesh.faces.iter() {
        eat(u64::from(f.v0 as u32));
        eat(u64::from(f.v1 as u32));
        eat(u64::from(f.v2 as u32));
    }
    h
}
