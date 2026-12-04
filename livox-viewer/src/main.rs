//! livox-viewer [--sim | --live | --file X.lvx2] [--config PATH]
//!
//! Test hooks (used by the automated checks):
//!   --after SEC --screenshot PNG   save the 3D view after SEC seconds, print stats as JSON, exit
//!   --window SEC                   accumulation window at start
//!   --color NAME                   reflectivity | distance | height | single
//!   --record SEC                   record SEC seconds to LVX2 right after connecting
//!   --bench                        vsync off, to measure how fast frames can be drawn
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

fn usage(err: &str) -> ! {
    if !err.is_empty() {
        eprintln!("{err}");
    }
    eprintln!("사용법: livox-viewer [--sim | --live | --file X.lvx2] [--config PATH] [--window SEC] [--color NAME]");
    eprintln!("        시험용: --after SEC --screenshot PNG --record SEC --bench");
    std::process::exit(2)
}
