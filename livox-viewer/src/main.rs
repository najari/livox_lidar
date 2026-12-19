//! livox-viewer [--sim | --live | --file X.lvx2] [--config PATH]
//!
//! Test hooks (used by the automated checks):
//!   --after SEC --screenshot PNG   save the 3D view after SEC seconds, print stats as JSON, exit
//!   --window SEC                   accumulation window at start
//!   --color NAME                   reflectivity | distance | height | single
//!   --record SEC                   record SEC seconds to LVX2 right after connecting
//!   --bench                        vsync off, to measure how fast frames can be drawn
//!   --full-screenshot              --screenshot saves the whole window, not just the 3D view
//!
//! Extension options:
//!   --sim-pattern CSV              simulator fires along a Livox scan pattern table (F2)
//!   --sim-rotate DPS               simulated lidar turns about Z at DPS deg/s (F3 test motion)
//!   --deskew                       IMU rotation compensation on (F3)
//!   --record-format lvx2|mcap      format used by recording (F4)
//!   --convert IN.lvx2 OUT.mcap     convert and exit, no window (F4)
//!   --mcap-points pointcloud2|custom   /livox/lidar as PointCloud2 or Livox CustomMsg (F6)
//!   --ground off|dim|hide          ground points shown normally, grey, or hidden (F5)
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::path::PathBuf;

use eframe::egui;
use livox_viewer::config::{self, Config};
use livox_viewer::gui::app::{Mode, StartOptions, ViewerApp, WINDOW_STEPS};

fn main() -> eframe::Result {
    let mut start = StartOptions::default();
    let mut cfg_path: Option<PathBuf> = None;
    let mut window: Option<f32> = None;
    let mut color: Option<String> = None;
    let mut sim_pattern: Option<String> = None;
    let mut sim_rotate: Option<f32> = None;
    let mut sim_move: Option<String> = None;
    let mut deskew = false;
    let mut record_format: Option<String> = None;
    let mut convert_args: Option<(PathBuf, PathBuf)> = None;
    let mut mcap_points: Option<String> = None;
    let mut ground: Option<String> = None;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| usage(&format!("{a}에 값이 필요합니다")));
        match a.as_str() {
            "--sim" => start.mode = Some(Mode::Sim),
            "--live" => start.mode = Some(Mode::Live),
            "--file" => {
                start.mode = Some(Mode::File);
                start.file = Some(PathBuf::from(val()));
            }
            "--config" => cfg_path = Some(PathBuf::from(val())),
            "--window" => window = val().parse().ok(),
            "--color" => color = Some(val()),
            "--after" => start.after_s = val().parse().ok(),
            "--screenshot" => start.screenshot = Some(PathBuf::from(val())),
            "--record" => start.record_s = val().parse().ok(),
            "--bench" => start.bench = true,
            "--full-screenshot" => start.full_window = true,
            "--sim-pattern" => sim_pattern = Some(val()),
            "--sim-rotate" => sim_rotate = val().parse().ok(),
            "--sim-move" => sim_move = Some(val()),
            "--deskew" => deskew = true,
            "--record-format" => record_format = Some(val()),
            "--convert" => convert_args = Some((PathBuf::from(val()), PathBuf::from(val()))),
            "--mcap-points" => mcap_points = Some(val()),
            "--ground" => ground = Some(val()),
            "-h" | "--help" => usage(""),
            other => usage(&format!("알 수 없는 옵션: {other}")),
        }
    }
    let path = cfg_path.unwrap_or_else(config::default_path);
    let mut cfg = Config::load(&path);
    if let Some(w) = window {
        cfg.window_s = *WINDOW_STEPS.iter().min_by(|a, b| (*a - w).abs().total_cmp(&(*b - w).abs())).unwrap();
    }
    if let Some(c) = color {
        cfg.color_mode = c;
    }
    if let Some(p) = sim_pattern {
        cfg.sim_pattern_csv = p;
    }
    if let Some(r) = sim_rotate {
        cfg.sim_rotate_dps = r;
    }
    if let Some(m) = sim_move {
        if let Err(e) = livox_viewer::sim::MovePath::parse(&m) {
            usage(&e);
        }
        cfg.sim_move = m;
    }
    if deskew {
        cfg.deskew = true;
    }
    if let Some(f) = record_format {
        if f != "lvx2" && f != "mcap" {
            usage("--record-format은 lvx2 또는 mcap입니다");
        }
        cfg.record_format = f;
    }
    if let Some(m) = mcap_points {
        if m != "pointcloud2" && m != "custom" {
            usage("--mcap-points는 pointcloud2 또는 custom입니다");
        }
        cfg.mcap_points = m;
    }
    if let Some(g) = ground {
        if !["off", "dim", "hide"].contains(&g.as_str()) {
            usage("--ground는 off, dim, hide 중 하나입니다");
        }
        cfg.ground_mode = g;
    }
    if let Some((src, dst)) = convert_args {
        convert(&src, &dst, cfg.points_format());
    }
    // Test runs never overwrite the user's settings.
    let save_path = if start.after_s.is_some() { None } else { Some(path) };

    let mut options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1440.0, 900.0]).with_title("Livox Mid-360 뷰어"),
        depth_buffer: 24,
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    options.glow_options.vsync = !start.bench;
    eframe::run_native(
        "livox-viewer",
        options,
        Box::new(move |cc| Ok(Box::new(ViewerApp::new(cc, cfg, save_path, start)))),
    )
}

/// LVX2 -> MCAP without opening a window. Exits the process.
fn convert(src: &std::path::Path, dst: &std::path::Path, format: livox_viewer::rosbag::PointsFormat) -> ! {
    match livox_viewer::rosbag::convert_lvx2(src, dst, format) {
        Ok(st) => {
            println!("{}: {} {}개, 점 {}개, {:.1} MB", dst.display(), format.schema_name(), st.cloud_messages, st.points, st.bytes as f64 / 1e6);
            std::process::exit(0)
        }
        Err(e) => {
            eprintln!("변환 실패: {e}");
            std::process::exit(1)
        }
    }
}

fn usage(err: &str) -> ! {
    if !err.is_empty() {
        eprintln!("{err}");
    }
    eprintln!("사용법: livox-viewer [--sim | --live | --file X.lvx2] [--config PATH] [--window SEC] [--color NAME]");
    eprintln!("        확장: --sim-pattern CSV --sim-rotate DPS --sim-move circle,R,V|line,A,V --deskew --record-format lvx2|mcap");
    eprintln!("        변환: --convert IN.lvx2 OUT.mcap [--mcap-points custom]   바닥: --ground off|dim|hide");
    eprintln!("        시험용: --after SEC --screenshot PNG --record SEC --bench");
    std::process::exit(2)
}
