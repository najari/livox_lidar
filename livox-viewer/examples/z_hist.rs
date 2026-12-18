//! Height histogram of the first seconds of an LVX2 file, and the ground fit (diagnostic).
//!   cargo run --example z_hist -- FILE.lvx2 [FRAMES]
use livox_viewer::ground::{fit_ground, GroundParams};
use livox_viewer::lvx2::Lvx2Reader;
use livox_viewer::sim::Rng;

fn main() {
    let mut a = std::env::args().skip(1);
    let path = a.next().expect("file");
    let frames: usize = a.next().and_then(|s| s.parse().ok()).unwrap_or(40);
    let mut r = Lvx2Reader::open(&path).expect("open");
    println!("devices: {:?}", r.devices);
    let mut pts = Vec::new();
    for i in 0..frames.min(r.frame_count()) {
        let f = r.read_frame(i).unwrap();
        pts.extend(r.decode_frame(&f).xyz);
    }
    let mut hist = std::collections::BTreeMap::new();
    for p in &pts {
        *hist.entry((p[2] * 4.0).floor() as i32).or_insert(0usize) += 1;
    }
    for (k, n) in hist {
        println!("z {:+5.2}..{:+5.2} m: {:7} {}", k as f32 / 4.0, (k + 1) as f32 / 4.0, n, "#".repeat(n * 60 / pts.len().max(1)));
    }
    let thin: Vec<_> = pts.iter().step_by(5).copied().collect();
    match fit_ground(&thin, &GroundParams::default(), &mut Rng::new(1)) {
        Some((pl, n)) => println!("ground {pl:?} height {:.3} tilt {:.2} inliers {n}/{}", pl.height(), pl.tilt_deg(), thin.len()),
        None => println!("no ground"),
    }
}
