//! Opens the real window (needs a desktop with OpenGL 3.3) against the fake lidar, records,
//! then plays the recording back. Uses the binary's self-test hooks.

use std::path::PathBuf;
use std::process::Command;

fn run(args: &[&str]) -> serde_json::Value {
    let out = Command::new(env!("CARGO_BIN_EXE_livox-viewer")).args(args).output().expect("run viewer");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let line = stdout.lines().rev().find(|l| l.starts_with('{')).unwrap_or_else(|| {
        panic!("no stats line. stdout: {stdout}\nstderr: {}", String::from_utf8_lossy(&out.stderr))
    });
    serde_json::from_str(line).unwrap()
}

#[test]
fn window_shows_sim_points_records_and_plays_back() {
    let dir = std::env::temp_dir().join(format!("lv-gui-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let cfg = dir.join("config.json");
    std::fs::write(&cfg, format!(r#"{{"record_dir": {:?}}}"#, dir.display().to_string())).unwrap();
    let shot = dir.join("sim.png");
    let s = run(&["--sim", "--config", cfg.to_str().unwrap(), "--window", "2", "--record", "1.2", "--after", "3", "--screenshot", shot.to_str().unwrap()]);
    assert!(s["gl_error"].is_null(), "{s}");
    assert!(s["ring_total"].as_u64().unwrap() > 200_000, "{s}");
    assert!(s["visible_points"].as_u64().unwrap() > 100_000, "{s}");
    assert_eq!(s["status"]["sn"], "SIM360000000001");
    assert!(!s["imu_acc"].is_null());

    // the screenshot of the 3D view is not just background
    let img = image::open(&shot).expect("screenshot written").to_rgba8();
    let bg = [18i32, 19, 22];
    let lit = img.pixels().filter(|px| (0..3).map(|k| (px[k] as i32 - bg[k]).abs()).sum::<i32>() > 60).count();
    let frac = lit as f64 / (img.width() * img.height()) as f64;
    assert!(frac > 0.05, "only {frac:.3} of the view shows points");

    let rec = PathBuf::from(s["recording"].as_str().expect("recording path"));
    assert!(std::fs::metadata(&rec).unwrap().len() > 1_000_000);
    let f = run(&["--file", rec.to_str().unwrap(), "--config", cfg.to_str().unwrap(), "--after", "1.5"]);
    assert_eq!(f["mode"], "File");
    assert!(f["ring_total"].as_u64().unwrap() > 10_000, "{f}");
}
