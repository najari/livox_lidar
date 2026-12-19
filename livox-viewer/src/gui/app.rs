//! The egui application: 3D view in the middle, control panel on the right, status bar below.

use std::collections::VecDeque;
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::str::FromStr;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crossbeam_channel::{unbounded, Receiver, Sender};
use eframe::egui::{self, Align2, Color32, FontId, PointerButton, RichText, Sense, Vec2};
use eframe::egui_glow;

use super::camera::OrbitCamera;
use super::render::{self, DrawParams, GpuCloud, SharedGpu, COLOR_MODES};
use crate::cloud::{PointRing, DEFAULT_CAPACITY};
use crate::config::Config;
use crate::deskew::Deskew;
use crate::device::{detect_mode_text, discover, ControlClient, DeviceStatus, DiscoverOptions, ExtSettings};
use crate::export;
use crate::ground::{GroundTracker, GROUND_BIT};
use crate::lvx2::{Lvx2Device, Lvx2Writer};
use crate::protocol::{self as p, DiscoveryInfo, ImuSample, LidarIpCfg};
use crate::rosbag::{self, BagRecorder};
use crate::sim::{FakeLidar, MovePath, ScanPattern, SimOptions};
use crate::source::Source;

pub const WINDOW_STEPS: [f32; 13] = [0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 7.0, 10.0];
const SPEEDS: [f32; 3] = [0.5, 1.0, 2.0];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Live,
    Sim,
    File,
}

impl Mode {
    fn label(self) -> &'static str {
        match self {
            Mode::Live => "라이다",
            Mode::Sim => "가상 라이다",
            Mode::File => "LVX2 파일",
        }
    }
}

/// What to do right after start-up (command line).
#[derive(Default, Clone, Debug)]
pub struct StartOptions {
    pub mode: Option<Mode>,
    pub file: Option<PathBuf>,
    pub after_s: Option<f32>,
    pub screenshot: Option<PathBuf>,
    pub record_s: Option<f32>,
    pub bench: bool,
    /// Save the whole window instead of the 3D view (checks of the side panel).
    pub full_window: bool,
}

#[derive(Clone)]
struct IpForm {
    ip: String,
    mask: String,
    gateway: String,
    change_host: bool,
    host: String,
    current: Option<LidarIpCfg>,
    current_host: Option<Ipv4Addr>,
}

enum Dialog {
    Error(String, String),
    IpEdit(IpForm),
    IpConfirm(IpForm, LidarIpCfg, Option<Ipv4Addr>),
    RebootConfirm,
    /// Settings to write: (key, value, line for the user).
    ExtConfirm(Vec<(u16, Vec<u8>, String)>),
}

type Job = Box<dyn FnOnce(&mut ViewerApp) + Send>;

enum RecWriter {
    Lvx2(Lvx2Writer),
    Mcap(BagRecorder),
}

struct Recording {
    writer: RecWriter,
    started: Instant,
}

struct SelfTest {
    deadline: Instant,
    requested: bool,
}

pub struct ViewerApp {
    cfg: Config,
    cfg_path: Option<PathBuf>,
    ring: PointRing,
    gpu: SharedGpu,
    staged_generation: u64,
    camera: OrbitCamera,
    source: Option<Source>,
    mode: Mode,
    control: Option<Arc<ControlClient>>,
    sim: Option<FakeLidar>,
    recording: Option<Recording>,
    last_recording: Option<PathBuf>,
    record_note: String,
    status: DeviceStatus,
    last_imu: Option<ImuSample>,
    paused: bool,
    grid_visible: bool,
    lidar_ip_text: String,
    host_ip_text: String,
    devices: Vec<DiscoveryInfo>,
    discovering: bool,
    jobs_tx: Sender<Job>,
    jobs_rx: Receiver<Job>,
    busy: usize,
    last_status_query: Instant,
    message: Option<(String, Instant, Duration)>,
    dialog: Option<Dialog>,
    speed_idx: usize,
    looping: bool,
    seek_drag: Option<f32>,
    frame_times: VecDeque<Instant>,
    fps: f32,
    cpu_ms: VecDeque<f32>,
    visible_points: usize,
    last_panel_calc: Instant,
    view_rect: egui::Rect,
    screenshot: Arc<Mutex<Option<Arc<egui::ColorImage>>>>,
    pending_screenshot: Option<PathBuf>,
    start: StartOptions,
    started_once: bool,
    selftest: Option<SelfTest>,
    record_stop_at: Option<Instant>,
    /// F3: IMU orientation for rotation compensation.
    deskew: Deskew,
    /// F1: last values read from the lidar, and the copy the settings group edits.
    ext: ExtSettings,
    ext_form: ExtSettings,
    /// F5: ground plane estimate.
    ground: GroundTracker,
    last_ground_fit: Instant,
}

/// Keys refreshed with every status poll (diagnostics and time sync).
const DIAG_KEYS: &[u16] = &[p::KEY_DIAG_STATUS, p::KEY_HMS_CODE, p::KEY_TIME_SYNC_TYPE, p::KEY_TIME_OFFSET];

impl ViewerApp {
    pub fn new(cc: &eframe::CreationContext<'_>, cfg: Config, cfg_path: Option<PathBuf>, start: StartOptions) -> Self {
        install_korean_font(&cc.egui_ctx);
        let gpu = GpuCloud::new(DEFAULT_CAPACITY);
        if let Some(gl) = cc.gl.as_ref() {
            gpu.lock().unwrap().init(gl);
        }
        let (jobs_tx, jobs_rx) = unbounded();
        let selftest = start.after_s.map(|s| SelfTest { deadline: Instant::now() + Duration::from_secs_f32(s), requested: false });
        Self {
            lidar_ip_text: cfg.lidar_ip.to_string(),
            host_ip_text: cfg.host_ip.to_string(),
            cfg,
            cfg_path,
            ring: PointRing::new(DEFAULT_CAPACITY),
            gpu,
            staged_generation: u64::MAX,
            camera: OrbitCamera::default(),
            source: None,
            mode: Mode::Live,
            control: None,
            sim: None,
            recording: None,
            last_recording: None,
            record_note: String::new(),
            status: DeviceStatus::default(),
            last_imu: None,
            paused: false,
            grid_visible: true,
            devices: Vec::new(),
            discovering: false,
            jobs_tx,
            jobs_rx,
            busy: 0,
            last_status_query: Instant::now(),
            message: None,
            dialog: None,
            speed_idx: 1,
            looping: true,
            seek_drag: None,
            frame_times: VecDeque::new(),
            fps: 0.0,
            cpu_ms: VecDeque::new(),
            visible_points: 0,
            last_panel_calc: Instant::now(),
            view_rect: egui::Rect::NOTHING,
            screenshot: Arc::new(Mutex::new(None)),
            pending_screenshot: None,
            start,
            started_once: false,
            selftest,
            record_stop_at: None,
            deskew: Deskew::new(),
            ext: ExtSettings::default(),
            ext_form: ExtSettings::default(),
            ground: GroundTracker::new(),
            last_ground_fit: Instant::now(),
        }
    }

    fn ground_index(&self) -> i32 {
        match self.cfg.ground_mode.as_str() {
            "dim" => 1,
            "hide" => 2,
            _ => 0,
        }
    }

    // ============================================================ helpers
    fn say(&mut self, text: impl Into<String>) {
        self.message = Some((text.into(), Instant::now(), Duration::from_secs(8)));
    }

    fn error(&mut self, title: &str, text: impl Into<String>) {
        let text = text.into();
        self.message = Some((text.clone(), Instant::now(), Duration::from_secs(15)));
        if self.selftest.is_some() {
            eprintln!("{title}: {text}");
        } else {
            self.dialog = Some(Dialog::Error(title.into(), text));
        }
    }

    /// Run blocking device I/O off the GUI thread; `done` runs on the GUI thread.
    fn run_bg<T: Send + 'static>(&mut self, work: impl FnOnce() -> T + Send + 'static, done: impl FnOnce(&mut ViewerApp, T) + Send + 'static) {
        self.busy += 1;
        let tx = self.jobs_tx.clone();
        std::thread::spawn(move || {
            let r = work();
            let _ = tx.send(Box::new(move |app: &mut ViewerApp| {
                app.busy -= 1;
                done(app, r)
            }));
        });
    }

    fn save_config(&self) {
        if let Some(p) = &self.cfg_path {
            let _ = self.cfg.save(p);
        }
    }

    fn apply_ip_fields(&mut self) -> bool {
        match (Ipv4Addr::from_str(self.lidar_ip_text.trim()), Ipv4Addr::from_str(self.host_ip_text.trim())) {
            (Ok(l), Ok(h)) => {
                self.cfg.lidar_ip = l;
                self.cfg.host_ip = h;
                true
            }
            _ => {
                self.error("IP 형식 오류", "라이다 IP와 PC IP를 192.168.1.3 같은 형식으로 입력하세요.");
                false
            }
        }
    }

    // ============================================================ connection
    pub fn connect_live(&mut self) {
        if !self.apply_ip_fields() {
            return;
        }
        self.disconnect();
        match Source::live(self.cfg.host_ip, self.cfg.lidar_ip, Ipv4Addr::UNSPECIFIED) {
            Ok(src) => {
                match ControlClient::new(self.cfg.lidar_ip, self.cfg.host_ip) {
                    Ok(c) => self.control = Some(Arc::new(c)),
                    Err(e) => self.say(format!("제어 채널을 열 수 없습니다: {e}")),
                }
                let msg = format!("라이다 {} 수신 대기 중", self.cfg.lidar_ip);
                self.start_source(src, Mode::Live, msg);
                self.query_status();
                self.read_ext(false);
            }
            Err(e) => self.error("연결 실패", e.0),
        }
    }

    /// Simulator options from the settings (F2 pattern, F3 rotation, test path). A bad pattern
    /// file falls back to the built-in pattern with a message, a bad path to standing still.
    fn sim_options(&mut self) -> SimOptions {
        let path = MovePath::parse(&self.cfg.sim_move).unwrap_or_else(|e| {
            self.say(format!("{e} 제자리에 둡니다."));
            None
        });
        let mut opts = SimOptions { pattern: None, rotate_dps: self.cfg.sim_rotate_dps, path };
        let path = self.cfg.sim_pattern_csv.trim().to_string();
        if !path.is_empty() {
            match ScanPattern::load(Path::new(&path)) {
                Ok(pat) => {
                    let (lo, hi) = pat.elevation_range_deg();
                    let note = pat.warning().unwrap_or_default();
                    self.say(format!("스캔 패턴 {}점을 읽었습니다 (고각 {lo:.1}~{hi:.1}도). {note}", pat.len()));
                    opts.pattern = Some(Arc::new(pat));
                }
                Err(e) => self.say(format!("{e} 기본 패턴으로 돌립니다.")),
            }
        }
        opts
    }

    fn start_sim(&mut self) -> bool {
        if self.sim.is_some() {
            return true;
        }
        let opts = self.sim_options();
        match FakeLidar::start_with(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST, opts) {
            Ok(s) => {
                self.sim = Some(s);
                true
            }
            Err(e) => {
                self.error("가상 라이다 시작 실패", e.to_string());
                false
            }
        }
    }

    pub fn connect_sim(&mut self) {
        self.disconnect();
        if !self.start_sim() {
            return;
        }
        match Source::live(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST) {
            Ok(src) => {
                self.control = ControlClient::new(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST).ok().map(Arc::new);
                self.start_source(src, Mode::Sim, "가상 라이다 연결됨 (127.0.0.1)".into());
                self.query_status();
                self.read_ext(false);
            }
            Err(e) => self.error("연결 실패", e.0),
        }
    }

    pub fn open_file(&mut self, path: &Path) {
        self.disconnect();
        match Source::file(path, SPEEDS[self.speed_idx], self.looping) {
            Ok(src) => {
                let fc = src.file_control().unwrap();
                let msg = format!(
                    "{}: {} 프레임, {:.1}초",
                    path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default(),
                    fc.frame_count,
                    fc.frame_count as f32 * fc.frame_ms as f32 / 1000.0
                );
                self.cfg.last_open_dir = path.parent().map(|d| d.display().to_string()).unwrap_or_default();
                self.start_source(src, Mode::File, msg);
            }
            Err(e) => self.error("파일을 열 수 없습니다", e.0),
        }
    }

    fn start_source(&mut self, src: Source, mode: Mode, msg: String) {
        self.ring.clear();
        self.status = src.file_status.clone().unwrap_or_default();
        self.last_imu = None;
        self.deskew.reset();
        self.ground.reset();
        self.ext = ExtSettings::default();
        self.ext_form = ExtSettings::default();
        self.source = Some(src);
        self.mode = mode;
        self.say(msg);
    }

    pub fn disconnect(&mut self) {
        if self.recording.is_some() {
            self.stop_record();
        }
        if let Some(mut s) = self.source.take() {
            s.stop();
        }
        self.control = None;
    }

    fn discover_devices(&mut self) {
        self.discovering = true;
        self.devices.clear();
        let opts = if self.mode == Mode::Sim {
            self.start_sim();
            DiscoverOptions::loopback()
        } else {
            let mut hosts = vec![self.cfg.host_ip];
            if let Ok(h) = Ipv4Addr::from_str(self.host_ip_text.trim()) {
                hosts.push(h);
            }
            DiscoverOptions::network(&hosts)
        };
        self.run_bg(
            move || discover(&opts),
            |app, r| {
                app.discovering = false;
                match r {
                    Ok(list) if list.is_empty() => app.say("찾은 장치가 없습니다. 전원과 케이블, 방화벽을 확인하세요."),
                    Ok(list) => {
                        app.say(format!("장치 {}대를 찾았습니다. 목록에서 고르면 라이다 IP가 채워집니다.", list.len()));
                        app.devices = list;
                    }
                    Err(e) => app.say(format!("장치 찾기 실패: {e}")),
                }
            },
        );
    }

    // ============================================================ device control
    fn query_status(&mut self) {
        let Some(c) = self.control.clone() else { return };
        self.last_status_query = Instant::now();
        self.run_bg(
            move || (c.status(), c.query_raw(DIAG_KEYS).ok()),
            |app, (r, diag)| {
                match r {
                    Ok(st) => app.status = st,
                    Err(e) => app.say(e.0),
                }
                if let Some((_, kv)) = diag {
                    app.ext.update(&kv);
                }
            },
        );
    }

    /// F1: read every extension key into the settings form. `tell`: report the result.
    fn read_ext(&mut self, tell: bool) {
        let Some(c) = self.control.clone() else {
            if tell {
                self.say("라이다(또는 가상 라이다)에 연결된 상태에서만 쓸 수 있습니다.");
            }
            return;
        };
        self.run_bg(move || c.query_extended(), move |app, r| match r {
            Ok(e) => {
                if tell || !e.missing.is_empty() {
                    let miss = if e.missing.is_empty() {
                        String::new()
                    } else {
                        format!(" 답하지 않은 키: {}", e.missing.iter().map(|k| format!("0x{k:04X}")).collect::<Vec<_>>().join(", "))
                    };
                    app.say(format!("장치 설정을 읽었습니다.{miss}"));
                }
                app.ext_form = e.clone();
                app.ext = e;
            }
            Err(e) => {
                if tell {
                    app.say(format!("장치 설정 읽기 실패: {e}"));
                }
            }
        });
    }

    /// F1: show what would change, then write after the user confirms.
    fn review_ext(&mut self) {
        if self.require_control().is_none() {
            return;
        }
        // Only windows being written or switched on must be valid: the factory 0..0 window
        // is empty and fine while it stays off.
        let en = self.ext_form.fov_en.unwrap_or(0);
        for (i, f) in self.ext_form.fov.iter().enumerate() {
            let used = f.is_some() && (*f != self.ext.fov[i] || en & (1 << i) != 0);
            if let (true, Some(Err(e))) = (used, f.map(|f| f.validate())) {
                return self.error("FOV 영역 값 오류", format!("영역 {i}: {e}"));
            }
        }
        let changes = self.ext.changes(&self.ext_form);
        if changes.is_empty() {
            return self.say("바뀐 값이 없습니다.");
        }
        self.dialog = Some(Dialog::ExtConfirm(changes));
    }

    fn apply_ext(&mut self, changes: Vec<(u16, Vec<u8>, String)>) {
        let Some(c) = self.require_control() else { return };
        let items: Vec<(u16, Vec<u8>)> = changes.into_iter().map(|(k, v, _)| (k, v)).collect();
        self.run_bg(
            move || -> Result<ExtSettings, String> {
                c.set_params(&items).map_err(|e| e.0)?;
                c.query_extended().map_err(|e| e.0)
            },
            |app, r| match r {
                Ok(e) => {
                    app.ext_form = e.clone();
                    app.ext = e;
                    app.ring.clear(); // FOV or attitude may have changed what the points mean
                    app.deskew.reset();
                    app.say("장치 설정을 적용했습니다.");
                }
                Err(e) => app.error("장치 설정 실패", e),
            },
        );
    }

    fn require_control(&mut self) -> Option<Arc<ControlClient>> {
        if self.control.is_none() {
            self.say("라이다(또는 가상 라이다)에 연결된 상태에서만 쓸 수 있습니다.");
        }
        self.control.clone()
    }

    fn set_work_mode(&mut self, mode: u8) {
        let Some(c) = self.require_control() else { return };
        let name = if mode == p::WORK_MODE_SAMPLING { "측정 시작" } else { "대기" };
        self.run_bg(move || c.set_work_mode(mode), move |app, r| match r {
            Ok(()) => {
                app.say(format!("{name} 명령을 보냈습니다"));
                app.query_status();
            }
            Err(e) => app.say(format!("{name} 실패: {e}")),
        });
    }

    fn open_ip_dialog(&mut self) {
        if self.require_control().is_none() {
            return;
        }
        let cur = self.status.lidar_ip;
        let host = self.status.point_host.map(|h| h.ip);
        let c = cur.unwrap_or(LidarIpCfg { ip: self.cfg.lidar_ip, mask: Ipv4Addr::new(255, 255, 255, 0), gateway: Ipv4Addr::new(192, 168, 1, 1) });
        self.dialog = Some(Dialog::IpEdit(IpForm {
            ip: c.ip.to_string(),
            mask: c.mask.to_string(),
            gateway: c.gateway.to_string(),
            change_host: false,
            host: host.unwrap_or(self.cfg.host_ip).to_string(),
            current: cur,
            current_host: host,
        }));
    }

    fn apply_ip(&mut self, new: LidarIpCfg, host: Option<Ipv4Addr>) {
        let Some(c) = self.require_control() else { return };
        self.run_bg(
            move || -> Result<(), String> {
                c.set_lidar_ip(&new).map_err(|e| e.0)?;
                if let Some(h) = host {
                    c.set_host_ip(h).map_err(|e| e.0)?;
                }
                c.reboot(100).map_err(|e| e.0)
            },
            move |app, r| match r {
                Ok(()) => {
                    app.lidar_ip_text = new.ip.to_string();
                    if let Some(h) = host {
                        app.host_ip_text = h.to_string();
                    }
                    app.apply_ip_fields();
                    app.save_config();
                    app.message = Some((format!("IP를 {}로 바꾸고 재부팅했습니다. 부팅 후 다시 연결하세요.", new.ip), Instant::now(), Duration::from_secs(15)));
                }
                Err(e) => app.error("IP 변경 실패", e),
            },
        );
    }

    fn reboot(&mut self) {
        let Some(c) = self.require_control() else { return };
        self.run_bg(move || c.reboot(100), |app, r| match r {
            Ok(()) => app.say("재부팅 명령을 보냈습니다"),
            Err(e) => app.say(format!("재부팅 실패: {e}")),
        });
    }

    // ============================================================ recording
    pub fn start_record(&mut self) {
        let Some(src) = self.source.as_ref().filter(|s| s.is_live()) else {
            return self.say("라이다나 가상 라이다에 연결된 상태에서만 녹화할 수 있습니다.");
        };
        let dir = if self.cfg.record_dir.is_empty() {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("recordings")
        } else {
            PathBuf::from(&self.cfg.record_dir)
        };
        let _ = std::fs::create_dir_all(&dir);
        let stamp = chrono::Local::now().format("%Y%m%d_%H%M%S");
        if self.cfg.record_format == "mcap" {
            let path = dir.join(format!("{stamp}.mcap"));
            match BagRecorder::start(&path, self.cfg.points_format()) {
                Ok(r) => self.recording = Some(Recording { writer: RecWriter::Mcap(r), started: Instant::now() }),
                Err(e) => self.error("녹화 실패", e),
            }
            return;
        }
        let path = dir.join(format!("{stamp}.lvx2"));
        let sn = if self.status.sn.is_empty() { "unknown".to_string() } else { self.status.sn.clone() };
        let dev = Lvx2Device::new(&sn, Lvx2Device::id_from_ip(src.lidar_ip));
        match Lvx2Writer::create(&path, &[dev]) {
            Ok(w) => {
                src.set_record_tap(Some(w.sender()));
                self.recording = Some(Recording { writer: RecWriter::Lvx2(w), started: Instant::now() });
            }
            Err(e) => self.error("녹화 실패", e.0),
        }
    }

    pub fn stop_record(&mut self) {
        let Some(rec) = self.recording.take() else { return };
        if let Some(src) = &self.source {
            src.set_record_tap(None);
        }
        let secs = rec.started.elapsed().as_secs_f32();
        let writer = match rec.writer {
            RecWriter::Lvx2(w) => w,
            RecWriter::Mcap(r) => {
                let path = r.path.clone();
                match r.finish() {
                    Ok(st) => {
                        self.record_note = format!(
                            "저장함: {}\n{secs:.1}초, 점군 {}개 · IMU {}개, {:.1} MB",
                            path.display(),
                            st.cloud_messages,
                            st.imu_messages,
                            st.bytes as f64 / 1e6
                        );
                        self.last_recording = Some(path);
                    }
                    Err(e) => self.error("녹화 저장 실패", e),
                }
                return;
            }
        };
        let stats = writer.stats.clone();
        let path = writer.path.clone();
        let sn = self.status.sn.clone();
        let fix: Vec<(usize, &str)> = if sn.is_empty() { vec![] } else { vec![(0, sn.as_str())] };
        match writer.close_with_sn(&fix) {
            Ok(()) => {
                use std::sync::atomic::Ordering::Relaxed;
                self.record_note = format!(
                    "저장함: {}\n{secs:.1}초, {} 프레임, {:.1} MB",
                    path.display(),
                    stats.frames.load(Relaxed),
                    stats.bytes.load(Relaxed) as f64 / 1e6
                );
                self.last_recording = Some(path);
            }
            Err(e) => self.error("녹화 저장 실패", e.0),
        }
    }

    /// F4: pick an LVX2 file and write it as an MCAP bag (points only) next to the chosen name.
    fn convert_dialog(&mut self) {
        let mut d = rfd::FileDialog::new().add_filter("LVX2", &["lvx2"]);
        let dir = if self.cfg.last_open_dir.is_empty() { PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("recordings") } else { PathBuf::from(&self.cfg.last_open_dir) };
        if dir.exists() {
            d = d.set_directory(&dir);
        }
        let Some(src) = d.pick_file() else { return };
        let name = src.with_extension("mcap").file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "out.mcap".into());
        let mut sd = rfd::FileDialog::new().add_filter("MCAP (ROS 2 bag)", &["mcap"]).set_file_name(name);
        if let Some(parent) = src.parent() {
            sd = sd.set_directory(parent);
        }
        let Some(dst) = sd.save_file() else { return };
        self.say(format!("{} 변환 중…", src.display()));
        let format = self.cfg.points_format();
        self.run_bg(move || rosbag::convert_lvx2(&src, &dst, format).map(|st| (dst, st)), |app, r| match r {
            Ok((dst, st)) => app.say(format!("{}에 점군 {}개(점 {}개)를 저장했습니다. {:.1} MB", dst.display(), st.cloud_messages, st.points, st.bytes as f64 / 1e6)),
            Err(e) => app.error("MCAP 변환 실패", e),
        });
    }

    // ============================================================ export / screenshot
    fn export_cloud(&mut self) {
        let mut snap = self.ring.snapshot(self.cfg.window_s, self.cfg.hide_tagged);
        if self.ground_index() == 2 {
            let keep: Vec<usize> = (0..snap.tag.len()).filter(|&i| snap.tag[i] & GROUND_BIT == 0).collect();
            snap.xyz = keep.iter().map(|&i| snap.xyz[i]).collect();
            snap.refl = keep.iter().map(|&i| snap.refl[i]).collect();
        }
        if snap.xyz.is_empty() {
            return self.say("내보낼 점이 없습니다.");
        }
        let name = chrono::Local::now().format("cloud_%Y%m%d_%H%M%S.pcd").to_string();
        let Some(path) = rfd::FileDialog::new().add_filter("PCD", &["pcd"]).add_filter("PLY", &["ply"]).set_file_name(name).save_file() else {
            return;
        };
        match export::export(&path, &snap.xyz, &snap.refl) {
            Ok(n) => self.say(format!("{n}개 점을 {}에 저장했습니다.", path.display())),
            Err(e) => self.error("내보내기 실패", e.to_string()),
        }
    }

    fn request_screenshot(&mut self, ctx: &egui::Context, path: PathBuf) {
        let slot = self.screenshot.clone();
        ctx.request_screenshot(move |img| *slot.lock().unwrap() = Some(img));
        self.pending_screenshot = Some(path);
    }

    /// Save the 3D view part of a finished screenshot. Returns true when one was handled.
    fn finish_screenshot(&mut self, ctx: &egui::Context) -> bool {
        let Some(img) = self.screenshot.lock().unwrap().take() else { return false };
        let Some(path) = self.pending_screenshot.take() else { return true };
        let view = if self.start.full_window { (*img).clone() } else { img.region(&self.view_rect, Some(ctx.pixels_per_point())) };
        let [w, h] = view.resolution();
        let rgba: Vec<u8> = view.pixels().iter().flat_map(|c| c.to_array()).collect();
        match image::RgbaImage::from_raw(w as u32, h as u32, rgba).map(|im| im.save(&path)) {
            Some(Ok(())) => self.say(format!("{}에 저장했습니다.", path.display())),
            _ => self.say(format!("화면 저장 실패: {}", path.display())),
        }
        true
    }

    // ============================================================ per-frame data
    fn pump_data(&mut self) {
        while let Ok(job) = self.jobs_rx.try_recv() {
            job(self);
        }
        let Some(src) = self.source.as_mut() else { return };
        let mut u = src.poll();
        let live = src.is_live();
        // MCAP gets the raw lidar-frame data, paused or not.
        if let Some(Recording { writer: RecWriter::Mcap(r), .. }) = &self.recording {
            r.imu(&u.imu_samples);
            for b in &u.batches {
                r.points(b);
            }
        }
        let use_deskew = self.cfg.deskew && live;
        if use_deskew {
            for s in &u.imu_samples {
                self.deskew.add_imu(s);
            }
        }
        if !self.paused {
            let install = self.ext.install.filter(|a| live && !use_deskew && self.cfg.apply_install && !a.is_identity());
            for b in &mut u.batches {
                if use_deskew {
                    self.deskew.apply(b); // before the first IMU sample: points stay as they are
                }
                if let Some(a) = install {
                    a.transform(&mut b.xyz);
                }
                if self.ground_index() != 0 {
                    self.ground.observe(b);
                    self.ground.mark(b);
                }
                render::append_and_stage(&mut self.ring, &self.gpu, &mut self.staged_generation, b);
            }
            if self.ground_index() != 0 && self.last_ground_fit.elapsed() > Duration::from_millis(500) {
                self.last_ground_fit = Instant::now();
                self.ground.refit();
            }
        }
        if let Some(imu) = u.imu {
            self.last_imu = Some(imu);
        }
        if let Some(kv) = u.status {
            self.status.update(&kv);
        }
        for e in u.errors {
            self.say(format!("수신 오류: {e}"));
        }
        if matches!(self.mode, Mode::Live | Mode::Sim) && self.control.is_some() && self.busy == 0 && self.last_status_query.elapsed() > Duration::from_secs(10) {
            self.query_status(); // the real lidar pushes state only by broadcast; poll now and then too
        }
    }

    fn stats_json(&self) -> serde_json::Value {
        let src = self.source.as_ref();
        let c = src.map(|s| &s.shared.counters);
        use std::sync::atomic::Ordering::Relaxed;
        let mut cpu: Vec<f32> = self.cpu_ms.iter().cloned().collect();
        cpu.sort_by(f32::total_cmp);
        let pct = |q: f32| cpu.get(((cpu.len() as f32 - 1.0) * q) as usize).cloned().unwrap_or(0.0);
        serde_json::json!({
            "mode": format!("{:?}", self.mode),
            "fps": (self.fps * 10.0).round() / 10.0,
            "cpu_frame_ms_median": pct(0.5),
            "cpu_frame_ms_p95": pct(0.95),
            "visible_points": self.visible_points,
            "ring_total": self.ring.total,
            "pkt_rate": src.map(|s| s.rates.pkt_rate.round()).unwrap_or(0.0),
            "pt_rate": src.map(|s| s.rates.pt_rate.round()).unwrap_or(0.0),
            "packets": c.map(|c| c.packets.load(Relaxed)).unwrap_or(0),
            "lost": c.map(|c| c.lost.load(Relaxed)).unwrap_or(0),
            "bad": c.map(|c| c.bad.load(Relaxed)).unwrap_or(0),
            "imu_packets": c.map(|c| c.imu_packets.load(Relaxed)).unwrap_or(0),
            "status": {
                "sn": self.status.sn, "fw": self.status.firmware, "state": self.status.work_state_text(),
                "dest": self.status.point_host.map(|h| h.ip.to_string()), "temp_c": self.status.core_temp_c,
            },
            "imu_acc": self.last_imu.map(|i| i.acc),
            "deskew": self.cfg.deskew,
            "deskew_yaw_deg": self.deskew.current().map(|q| (q.yaw().to_degrees() * 10.0).round() / 10.0),
            "ext_read": self.ext.install.is_some(),
            "diag": self.ext.diag.map(|d| d.0),
            "ground_mode": self.cfg.ground_mode,
            "ground_height_m": self.ground.plane.map(|p| (p.height() * 1000.0).round() / 1000.0),
            "ground_tilt_deg": self.ground.plane.map(|p| (p.tilt_deg() * 10.0).round() / 10.0),
            "gl_upload_mb": (self.gpu.lock().unwrap().uploaded_bytes as f64 / 1e5).round() / 10.0,
            "recording": self.last_recording.as_ref().map(|p| p.display().to_string()),
            "gl_error": self.gpu.lock().unwrap().error.clone(),
        })
    }

    // ============================================================ UI pieces
    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("파일", |ui| {
                if ui.button("LVX2 열기…").clicked() {
                    self.open_file_dialog();
                }
                if ui.button("현재 점군 내보내기 (PCD/PLY)…").clicked() {
                    self.export_cloud();
                }
                if ui.button("LVX2를 MCAP(ROS 2 bag)으로 변환…").clicked() {
                    self.convert_dialog();
                }
                if ui.button("화면 저장 (PNG)…").clicked() {
                    let name = chrono::Local::now().format("view_%Y%m%d_%H%M%S.png").to_string();
                    if let Some(p) = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name(name).save_file() {
                        self.request_screenshot(ui.ctx(), p);
                    }
                }
                ui.separator();
                if ui.button("종료").clicked() {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.menu_button("장치", |ui| {
                if ui.button("측정 시작").clicked() {
                    self.set_work_mode(p::WORK_MODE_SAMPLING);
                }
                if ui.button("대기 (측정 중지)").clicked() {
                    self.set_work_mode(p::WORK_MODE_IDLE);
                }
                ui.separator();
                if ui.button("장치 설정 읽기").clicked() {
                    self.read_ext(true);
                }
                if ui.button("IP 설정…").clicked() {
                    self.open_ip_dialog();
                }
                if ui.button("재부팅…").clicked() && self.require_control().is_some() {
                    self.dialog = Some(Dialog::RebootConfirm);
                }
            });
            ui.menu_button("보기", |ui| {
                if ui.button("시점 초기화 (R)").clicked() {
                    self.camera = OrbitCamera::default();
                }
            });
        });
    }

    fn open_file_dialog(&mut self) {
        let mut d = rfd::FileDialog::new().add_filter("LVX2", &["lvx2"]);
        let dir = if self.cfg.last_open_dir.is_empty() {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("recordings")
        } else {
            PathBuf::from(&self.cfg.last_open_dir)
        };
        if dir.exists() {
            d = d.set_directory(dir);
        }
        if let Some(path) = d.pick_file() {
            self.open_file(&path);
        }
    }

    fn side_panel(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.add_space(4.0);
            self.group_connection(ui);
            self.group_display(ui);
            self.group_status(ui);
            self.group_settings(ui);
            self.group_record(ui);
            self.group_playback(ui);
        });
    }

    fn group_connection(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("연결").strong()).default_open(true).show(ui, |ui| {
            egui::Grid::new("conn").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                ui.label("데이터 출처");
                let mut mode = self.mode;
                egui::ComboBox::from_id_salt("mode").selected_text(mode.label()).show_ui(ui, |ui| {
                    for m in [Mode::Live, Mode::Sim, Mode::File] {
                        ui.selectable_value(&mut mode, m, m.label());
                    }
                });
                if mode != self.mode && self.source.is_none() {
                    self.mode = mode;
                } else if mode != self.mode {
                    self.say("먼저 연결을 끊으세요.");
                }
                ui.end_row();
                ui.label("라이다 IP");
                ui.add_enabled(self.mode == Mode::Live, egui::TextEdit::singleline(&mut self.lidar_ip_text).desired_width(140.0));
                ui.end_row();
                ui.label("PC IP");
                ui.add_enabled(self.mode == Mode::Live, egui::TextEdit::singleline(&mut self.host_ip_text).desired_width(140.0));
                ui.end_row();
            });
            ui.horizontal(|ui| {
                let label = if self.source.is_some() { "끊기" } else { "연결" };
                if ui.button(label).clicked() {
                    if self.source.is_some() {
                        self.disconnect();
                    } else {
                        match self.mode {
                            Mode::Live => self.connect_live(),
                            Mode::Sim => self.connect_sim(),
                            Mode::File => self.open_file_dialog(),
                        }
                    }
                }
                if ui.add_enabled(!self.discovering && self.mode != Mode::File, egui::Button::new("장치 찾기")).clicked() {
                    self.discover_devices();
                }
                if self.discovering {
                    ui.spinner();
                }
            });
            let mut pick = None;
            for d in &self.devices {
                if ui.selectable_label(false, format!("{}  {}  {}", d.model(), d.sn, d.ip)).clicked() {
                    pick = Some(d.ip);
                }
            }
            if let Some(ip) = pick {
                self.lidar_ip_text = ip.to_string();
            }
        });
    }

    fn group_display(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("표시").strong()).default_open(true).show(ui, |ui| {
            egui::Grid::new("disp").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                ui.label("누적 시간");
                let mut idx = WINDOW_STEPS.iter().position(|&w| (w - self.cfg.window_s).abs() < 1e-3).unwrap_or(5);
                ui.horizontal(|ui| {
                    if ui.add(egui::Slider::new(&mut idx, 0..=WINDOW_STEPS.len() - 1).show_value(false)).changed() {
                        self.cfg.window_s = WINDOW_STEPS[idx];
                    }
                    ui.label(format!("{}초", WINDOW_STEPS[idx]));
                });
                ui.end_row();
                ui.label("색상 기준");
                let cur = COLOR_MODES.iter().find(|(k, _)| *k == self.cfg.color_mode).map(|(_, l)| *l).unwrap_or("반사도");
                egui::ComboBox::from_id_salt("color").selected_text(cur).show_ui(ui, |ui| {
                    for (k, l) in COLOR_MODES {
                        if ui.selectable_label(self.cfg.color_mode == k, l).clicked() {
                            self.cfg.color_mode = k.into();
                        }
                    }
                });
                ui.end_row();
                ui.label("점 크기");
                ui.add(egui::Slider::new(&mut self.cfg.point_size, 1.0..=8.0).step_by(0.5));
                ui.end_row();
                ui.label("격자 높이");
                ui.add(egui::DragValue::new(&mut self.cfg.grid_z).speed(0.05).range(-5.0..=5.0).suffix(" m"));
                ui.end_row();
            });
            ui.checkbox(&mut self.cfg.hide_tagged, "잡음 태그 점 숨기기");
            ui.checkbox(&mut self.grid_visible, "격자 표시");
            let file = self.mode == Mode::File;
            let r = ui
                .add_enabled(!file, egui::Checkbox::new(&mut self.cfg.deskew, "IMU 회전 보정"))
                .on_hover_text("자이로로 라이다 자세를 따라가며 점을 고정 좌표에 놓습니다. 회전만 보정하고 위치 이동은 보정하지 않습니다.")
                .on_disabled_hover_text("LVX2 파일에는 IMU 데이터가 없습니다.");
            if r.changed() {
                self.ring.clear();
                self.deskew.reset();
            }
            if self.cfg.deskew && !file {
                ui.horizontal(|ui| {
                    let txt = match (self.deskew.current(), self.deskew.bias()) {
                        (None, _) => "IMU 기다리는 중".to_string(),
                        (Some(q), None) => format!("yaw {:+.1}° · 자이로 바이어스 측정 중", q.yaw().to_degrees()),
                        (Some(q), Some(b)) if b == [0.0; 3] => format!("yaw {:+.1}° · 시작 때 움직여 바이어스 없음", q.yaw().to_degrees()),
                        (Some(q), Some(_)) => format!("yaw {:+.1}° · 바이어스 보정됨", q.yaw().to_degrees()),
                    };
                    ui.label(RichText::new(txt).small());
                    if ui.small_button("자세 초기화").clicked() {
                        self.deskew.reset();
                        self.ring.clear();
                    }
                });
            }
            let has_att = self.ext.install.is_some_and(|a| !a.is_identity());
            if ui
                .add_enabled(!self.cfg.deskew && !file, egui::Checkbox::new(&mut self.cfg.apply_install, "설치 자세 적용"))
                .on_hover_text(if has_att { "라이다에 저장된 설치 자세(0x0012)로 점을 옮깁니다." } else { "라이다에 저장된 설치 자세가 없거나 0입니다." })
                .on_disabled_hover_text("IMU 회전 보정을 켜면 설치 자세는 쓰지 않습니다.")
                .changed()
            {
                self.ring.clear();
            }
            ui.horizontal(|ui| {
                ui.label("바닥");
                let label = |m: &str| match m {
                    "dim" => "회색으로",
                    "hide" => "숨기기",
                    _ => "구분 안 함",
                };
                let before = self.cfg.ground_mode.clone();
                egui::ComboBox::from_id_salt("ground").selected_text(label(&before)).show_ui(ui, |ui| {
                    for m in ["off", "dim", "hide"] {
                        ui.selectable_value(&mut self.cfg.ground_mode, m.to_string(), label(m));
                    }
                });
                if before == "off" && self.cfg.ground_mode != "off" {
                    self.ground.reset();
                }
            });
            if self.ground_index() != 0 {
                ui.horizontal(|ui| {
                    match self.ground.plane {
                        Some(pl) => {
                            ui.label(RichText::new(format!("센서 아래 {:.2} m · 기울기 {:.1}°", pl.height(), pl.tilt_deg())).small());
                            if ui.small_button("격자를 바닥에").clicked() {
                                self.cfg.grid_z = -pl.height();
                            }
                        }
                        None => {
                            ui.label(RichText::new("바닥 찾는 중").small());
                        }
                    }
                });
            }
            ui.horizontal(|ui| {
                let label = if self.paused { "다시 표시" } else { "화면 멈춤" };
                if ui.button(label).clicked() {
                    self.paused = !self.paused;
                }
                if ui.button("지우기").clicked() {
                    self.ring.clear();
                }
                if ui.button("시점 초기화").clicked() {
                    self.camera = OrbitCamera::default();
                }
            });
        });
    }

    fn group_status(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("장치 상태").strong()).default_open(true).show(ui, |ui| {
            let st = &self.status;
            let dash = |s: String| if s.is_empty() { "-".to_string() } else { s };
            let dest = st.point_host;
            let mismatch = self.mode == Mode::Live && dest.is_some_and(|d| d.ip != self.cfg.host_ip);
            let (rates, lost) = match &self.source {
                Some(s) => {
                    use std::sync::atomic::Ordering::Relaxed;
                    let c = &s.shared.counters;
                    let bad = c.bad.load(Relaxed);
                    (
                        format!("{:.0} 패킷/s · {:.0} 점/s", s.rates.pkt_rate, s.rates.pt_rate),
                        format!("{}{}", c.lost.load(Relaxed), if bad > 0 { format!(" (깨진 패킷 {bad})") } else { String::new() }),
                    )
                }
                None => ("-".into(), "-".into()),
            };
            egui::Grid::new("status").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                let mut row = |k: &str, v: String| {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                };
                row("시리얼", dash(st.sn.clone()));
                let model = st.model();
                row("기종·펌웨어", dash(if st.firmware.is_empty() { model } else { format!("{model} · {}", st.firmware) }));
                row("라이다 IP", st.lidar_ip.map(|c| format!("{} / {}", c.ip, c.mask)).unwrap_or("-".into()));
                ui.label("점군 전송 대상");
                let txt = dest.map(|d| format!("{}:{}{}", d.ip, d.host_port, if mismatch { "  (PC IP와 다름!)" } else { "" })).unwrap_or("-".into());
                ui.label(if mismatch { RichText::new(txt).color(Color32::from_rgb(224, 160, 48)) } else { RichText::new(txt) });
                ui.end_row();
                let mut row = |k: &str, v: String| {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                };
                row("동작 상태", st.work_state_text());
                row("내부 온도", st.core_temp_c.map(|t| format!("{t:.1} °C (단위 추정)")).unwrap_or("-".into()));
                row("수신", rates);
                row("손실 패킷", lost);
                let ext = &self.ext;
                let sync = match (ext.time_sync_type, ext.time_offset_ns) {
                    (Some(0), _) => p::time_sync_text(0),
                    (Some(t), Some(o)) => format!("{} · 차이 {:.3} ms", p::time_sync_text(t), o as f64 / 1e6),
                    (Some(t), None) => p::time_sync_text(t),
                    _ => "-".into(),
                };
                ui.label("시간 동기");
                ui.label(sync);
                ui.end_row();
                ui.label("진단");
                match ext.diag {
                    Some(d) => {
                        let w = d.worst();
                        let color = match w {
                            0 => ui.visuals().text_color(),
                            1 => Color32::from_rgb(224, 190, 48),
                            _ => Color32::from_rgb(230, 80, 70),
                        };
                        let detail = if w == 0 {
                            "정상".to_string()
                        } else {
                            d.levels()
                                .iter()
                                .zip(p::DIAG_MODULES)
                                .filter(|(l, _)| **l > 0)
                                .map(|(l, m)| format!("{m} {}", p::diag_level_text(*l)))
                                .collect::<Vec<_>>()
                                .join(", ")
                        };
                        ui.label(RichText::new(detail).color(color));
                    }
                    None => {
                        ui.label("-");
                    }
                }
                ui.end_row();
                if let Some(codes) = ext.hms.as_ref().filter(|c| !c.is_empty()) {
                    ui.label("진단 코드");
                    ui.label(RichText::new(codes.iter().map(|&c| p::hms_text(c)).collect::<Vec<_>>().join("\n")).color(Color32::from_rgb(230, 80, 70)))
                        .on_hover_text("Livox 위키의 Mid-360 HMS 코드 표 기준입니다. 경고(02)는 점검 권고이고, 0x0401처럼 지난 일을 알리는 코드는 전원을 다시 켤 때까지 남아 있을 수 있습니다.");
                    ui.end_row();
                }
                let mut row = |k: &str, v: String| {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                };
                if let Some(i) = self.last_imu {
                    let a = i.acc;
                    let mag = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
                    row("가속도 (g)", format!("{:+.3} {:+.3} {:+.3}  |a|={mag:.3}", a[0], a[1], a[2]));
                    row("각속도 (rad/s)", format!("{:+.4} {:+.4} {:+.4}", i.gyro[0], i.gyro[1], i.gyro[2]));
                } else {
                    row("가속도 (g)", "-".into());
                    row("각속도 (rad/s)", "-".into());
                }
            });
        });
    }

    fn group_settings(&mut self, ui: &mut egui::Ui) {
        // closed by default (the panel is long); open in self-test runs so screenshots show it
        egui::CollapsingHeader::new(RichText::new("장치 설정").strong()).default_open(self.selftest.is_some()).show(ui, |ui| {
            let connected = self.control.is_some();
            ui.horizontal(|ui| {
                if ui.add_enabled(connected, egui::Button::new("읽기")).clicked() {
                    self.read_ext(true);
                }
                if ui.add_enabled(connected && self.ext != ExtSettings::default(), egui::Button::new("적용…")).clicked() {
                    self.review_ext();
                }
                if ui.add_enabled(self.ext_form != self.ext, egui::Button::new("되돌리기")).clicked() {
                    self.ext_form = self.ext.clone();
                }
            });
            if !connected {
                ui.label("라이다나 가상 라이다에 연결하면 쓸 수 있습니다.");
                return;
            }
            let f = &mut self.ext_form;
            let na = |ui: &mut egui::Ui| {
                ui.label(RichText::new("값 없음").weak());
            };
            egui::Grid::new("ext").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                ui.label("설치 자세");
                match &mut f.install {
                    Some(a) => {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut a.roll_deg).speed(0.1).range(-180.0..=180.0).prefix("roll ").suffix("°"));
                                ui.add(egui::DragValue::new(&mut a.pitch_deg).speed(0.1).range(-180.0..=180.0).prefix("pitch ").suffix("°"));
                                ui.add(egui::DragValue::new(&mut a.yaw_deg).speed(0.1).range(-180.0..=180.0).prefix("yaw ").suffix("°"));
                            });
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut a.x_mm).speed(1).prefix("x ").suffix(" mm"));
                                ui.add(egui::DragValue::new(&mut a.y_mm).speed(1).prefix("y ").suffix(" mm"));
                                ui.add(egui::DragValue::new(&mut a.z_mm).speed(1).prefix("z ").suffix(" mm"));
                            });
                        });
                    }
                    None => na(ui),
                }
                ui.end_row();
                for i in 0..2 {
                    ui.label(format!("FOV 영역 {i}"));
                    let bit = 1u8 << i;
                    match (&mut f.fov[i], f.fov_en.as_mut()) {
                        (Some(w), Some(en)) => {
                            ui.vertical(|ui| {
                                let mut on = *en & bit != 0;
                                if ui.checkbox(&mut on, "사용").changed() {
                                    *en = if on { *en | bit } else { *en & !bit };
                                }
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut w.yaw_start).range(0..=359).prefix("yaw ").suffix("°"));
                                    ui.label("~");
                                    ui.add(egui::DragValue::new(&mut w.yaw_stop).range(0..=359).suffix("°"));
                                });
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut w.pitch_start).range(-9..=59).prefix("pitch ").suffix("°"));
                                    ui.label("~");
                                    ui.add(egui::DragValue::new(&mut w.pitch_stop).range(-9..=59).suffix("°"));
                                });
                            });
                        }
                        _ => na(ui),
                    }
                    ui.end_row();
                }
                ui.label("감지 모드");
                match &mut f.detect_mode {
                    Some(m) => {
                        egui::ComboBox::from_id_salt("detect").selected_text(detect_mode_text(*m)).show_ui(ui, |ui| {
                            ui.selectable_value(m, 0, "보통");
                            ui.selectable_value(m, 1, "민감 (어두운 물체에 강함, 잡음 약간 증가)");
                        });
                    }
                    None => na(ui),
                }
                ui.end_row();
                ui.label("GPS 시간 역행");
                match &mut f.time_filter {
                    Some(v) => {
                        let mut on = *v != 0;
                        if ui.checkbox(&mut on, "거르기").changed() {
                            *v = on as u8;
                        }
                    }
                    None => na(ui),
                }
                ui.end_row();
                ui.label("IMU");
                match &mut f.imu_cfg {
                    Some(c) => {
                        ui.horizontal(|ui| {
                            let pick = |ui: &mut egui::Ui, id: &str, v: &mut u8, list: &[&str]| {
                                egui::ComboBox::from_id_salt(id).width(80.0).selected_text(list.get(*v as usize).copied().unwrap_or("?")).show_ui(ui, |ui| {
                                    for (i, l) in list.iter().enumerate() {
                                        ui.selectable_value(v, i as u8, *l);
                                    }
                                });
                            };
                            pick(ui, "imu_rate", &mut c.rate, &p::IMU_RATES);
                            pick(ui, "imu_acc", &mut c.accel_range, &p::IMU_ACCEL_RANGES);
                            pick(ui, "imu_gyro", &mut c.gyro_range, &p::IMU_GYRO_RANGES);
                        });
                    }
                    None => na(ui),
                }
                ui.end_row();
            });
            if !self.ext.missing.is_empty() {
                let keys = self.ext.missing.iter().map(|k| format!("0x{k:04X}")).collect::<Vec<_>>().join(", ");
                ui.label(RichText::new(format!("이 펌웨어가 답하지 않은 키: {keys}")).weak());
            }
        });
    }

    fn group_record(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("녹화").strong()).default_open(true).show(ui, |ui| {
            let live = self.source.as_ref().is_some_and(|s| s.is_live());
            ui.horizontal(|ui| {
                ui.label("형식");
                let cur = if self.cfg.record_format == "mcap" { "MCAP (ROS 2 bag)" } else { "LVX2" };
                ui.add_enabled_ui(self.recording.is_none(), |ui| {
                    egui::ComboBox::from_id_salt("recfmt").selected_text(cur).show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.cfg.record_format, "lvx2".to_string(), "LVX2");
                        ui.selectable_value(&mut self.cfg.record_format, "mcap".to_string(), "MCAP (ROS 2 bag)");
                    });
                });
            });
            ui.horizontal(|ui| {
                ui.label("MCAP 점 형식");
                let cur = if self.cfg.mcap_points == "custom" { "Livox CustomMsg (FAST-LIO)" } else { "PointCloud2" };
                ui.add_enabled_ui(self.recording.is_none(), |ui| {
                    egui::ComboBox::from_id_salt("mcappts").selected_text(cur).show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.cfg.mcap_points, "pointcloud2".to_string(), "PointCloud2");
                        ui.selectable_value(&mut self.cfg.mcap_points, "custom".to_string(), "Livox CustomMsg (FAST-LIO)");
                    });
                })
                .response
                .on_hover_text("MCAP 녹화와 LVX2 변환에 씁니다. FAST-LIO의 Mid-360 설정은 CustomMsg를 받습니다.");
            });
            let label = if self.recording.is_some() { "녹화 중지" } else { "녹화 시작" };
            if ui.add_enabled(live || self.recording.is_some(), egui::Button::new(label)).clicked() {
                if self.recording.is_some() {
                    self.stop_record();
                } else {
                    self.start_record();
                }
            }
            if let Some(r) = &self.recording {
                use std::sync::atomic::Ordering::Relaxed;
                let secs = r.started.elapsed().as_secs_f32();
                ui.label(match &r.writer {
                    RecWriter::Lvx2(w) => format!("녹화 중 {secs:.0}초 · {:.1} MB", w.stats.bytes.load(Relaxed) as f64 / 1e6),
                    RecWriter::Mcap(m) => {
                        let st = m.counters.snapshot();
                        format!("녹화 중 {secs:.0}초 · 점군 {}개 · IMU {}개 · {:.1} MB", st.cloud_messages, st.imu_messages, st.bytes as f64 / 1e6)
                    }
                });
            } else if self.record_note.is_empty() {
                ui.label(if self.cfg.record_format == "mcap" {
                    "/livox/lidar(점)와 /livox/imu(Imu)를 MCAP으로 저장합니다"
                } else {
                    "LVX2 형식으로 저장합니다"
                });
            } else {
                ui.label(&self.record_note);
            }
        });
    }

    fn group_playback(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("재생").strong()).default_open(true).show(ui, |ui| {
            if ui.button("LVX2 파일 열기…").clicked() {
                self.open_file_dialog();
            }
            let Some(fc) = self.source.as_ref().and_then(|s| s.file_control()).cloned() else {
                ui.label("열린 파일이 없습니다");
                return;
            };
            use std::sync::atomic::Ordering::Relaxed;
            ui.horizontal(|ui| {
                let paused = fc.paused.load(Relaxed);
                if ui.button(if paused || fc.finished.load(Relaxed) { "재생" } else { "일시정지" }).clicked() {
                    if fc.finished.load(Relaxed) {
                        *fc.seek_to.lock().unwrap() = Some(0);
                        fc.paused.store(false, Relaxed);
                    } else {
                        fc.paused.store(!paused, Relaxed);
                    }
                }
                egui::ComboBox::from_id_salt("speed").width(60.0).selected_text(format!("{}배", SPEEDS[self.speed_idx])).show_ui(ui, |ui| {
                    for (i, s) in SPEEDS.iter().enumerate() {
                        if ui.selectable_label(i == self.speed_idx, format!("{s}배")).clicked() {
                            self.speed_idx = i;
                            fc.speed_x100.store((s * 100.0) as u64, Relaxed);
                        }
                    }
                });
                if ui.checkbox(&mut self.looping, "반복").changed() {
                    fc.looping.store(self.looping, Relaxed);
                }
            });
            let pos = fc.position.load(Relaxed) as f32;
            let mut v = self.seek_drag.unwrap_or(pos);
            let resp = ui.add(egui::Slider::new(&mut v, 0.0..=(fc.frame_count - 1) as f32).show_value(false));
            if resp.dragged() {
                self.seek_drag = Some(v);
            } else if resp.drag_stopped() || resp.changed() {
                *fc.seek_to.lock().unwrap() = Some(v as usize);
                self.seek_drag = None;
            }
            let fd = fc.frame_ms as f32 / 1000.0;
            ui.label(format!("{:6.1} / {:.1}초", v * fd, fc.frame_count as f32 * fd));
        });
    }

    fn view(&mut self, ui: &mut egui::Ui) {
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        self.view_rect = rect;
        let d = resp.drag_delta();
        if resp.dragged_by(PointerButton::Primary) {
            self.camera.rotate(d.x, d.y);
        } else if resp.dragged_by(PointerButton::Secondary) || resp.dragged_by(PointerButton::Middle) {
            self.camera.pan(d.x, d.y, rect.height());
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta().y);
            if scroll != 0.0 {
                self.camera.zoom(scroll / 60.0);
            }
            if ui.input(|i| i.key_pressed(egui::Key::R)) {
                self.camera = OrbitCamera::default();
            }
        }
        if resp.double_clicked() {
            self.camera = OrbitCamera::default();
        }
        let ppp = ui.ctx().pixels_per_point();
        let params = DrawParams {
            mvp: self.camera.mvp(rect.width() / rect.height().max(1.0)),
            now: self.ring.now,
            window_s: self.cfg.window_s,
            color_mode: render::color_mode_index(&self.cfg.color_mode),
            hide_tagged: self.cfg.hide_tagged,
            point_size_px: self.cfg.point_size * ppp,
            range: if self.cfg.color_mode == "distance" { [0.0, 20.0] } else { [-1.5, 3.0] },
            grid: self.grid_visible,
            grid_z: self.cfg.grid_z,
            ground: self.ground_index(),
        };
        let gpu = self.gpu.clone();
        let cb = egui_glow::CallbackFn::new(move |_info, painter| {
            gpu.lock().unwrap().paint(painter.gl(), &params);
        });
        ui.painter().add(egui::PaintCallback { rect, callback: Arc::new(cb) });
        ui.painter().text(
            rect.left_top() + Vec2::new(10.0, 8.0),
            Align2::LEFT_TOP,
            format!("화면 점 {} · {:.0} fps", fmt_thousands(self.visible_points), self.fps),
            FontId::proportional(13.0),
            Color32::from_gray(200),
        );
        if self.source.is_none() {
            ui.painter().text(rect.center(), Align2::CENTER_CENTER, "오른쪽 패널에서 연결하거나 LVX2 파일을 여세요", FontId::proportional(16.0), Color32::from_gray(150));
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let mut text = String::new();
            if let Some((m, t, dur)) = &self.message {
                if t.elapsed() < *dur {
                    text = m.clone();
                }
            }
            if let Some(src) = self.source.as_ref().filter(|s| s.is_live()) {
                let stale = src.shared.since_last_point().is_none_or(|s| s > 2.0) && src.shared.uptime_s() > 2.0;
                if stale {
                    text = "데이터 없음: 2초 넘게 점군이 들어오지 않았습니다.".into();
                    if let Some(d) = self.status.point_host.filter(|d| self.mode == Mode::Live && d.ip != self.cfg.host_ip) {
                        text += &format!(" 라이다는 {}로 보내고 있고 PC IP 설정은 {}입니다.", d.ip, self.cfg.host_ip);
                    }
                }
            }
            ui.label(text);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("{} · {}", self.mode.label(), if self.source.is_some() { "연결됨" } else { "연결 안 됨" }));
            });
        });
    }

    fn dialogs(&mut self, ctx: &egui::Context) {
        let Some(dialog) = self.dialog.take() else { return };
        let mut keep = true;
        let mut next: Option<Dialog> = None;
        #[allow(deprecated)] // stable per-dialog id across frames
        let modal = |id: &str| egui::Modal::new(egui::Id::new(id));
        let dialog = match dialog {
            Dialog::Error(title, text) => {
                modal("err").show(ctx, |ui| {
                    ui.heading(&title);
                    ui.label(&text);
                    if ui.button("확인").clicked() {
                        keep = false;
                    }
                });
                Dialog::Error(title, text)
            }
            Dialog::RebootConfirm => {
                modal("reboot").show(ctx, |ui| {
                    ui.heading("재부팅 확인");
                    ui.label("라이다를 재부팅할까요? 수십 초 동안 데이터가 끊깁니다.");
                    ui.horizontal(|ui| {
                        if ui.button("재부팅").clicked() {
                            keep = false;
                            next = Some(Dialog::RebootConfirm);
                        }
                        if ui.button("취소").clicked() {
                            keep = false;
                        }
                    });
                });
                if next.is_some() {
                    next = None;
                    self.reboot();
                }
                Dialog::RebootConfirm
            }
            Dialog::ExtConfirm(changes) => {
                let mut apply = false;
                modal("extc").show(ctx, |ui| {
                    ui.heading("장치 설정 적용 확인");
                    ui.label("다음 값을 라이다에 씁니다.");
                    for (_, _, line) in &changes {
                        ui.label(format!("• {line}"));
                    }
                    ui.label(RichText::new("라이다가 값을 바로 저장합니다. FOV를 좁히면 영역 밖의 점이 들어오지 않습니다.").color(Color32::from_rgb(224, 160, 48)));
                    ui.horizontal(|ui| {
                        if ui.button("적용").clicked() {
                            apply = true;
                            keep = false;
                        }
                        if ui.button("취소").clicked() {
                            keep = false;
                        }
                    });
                });
                if apply {
                    self.apply_ext(changes.clone());
                }
                Dialog::ExtConfirm(changes)
            }
            Dialog::IpEdit(mut f) => {
                let mut err = None;
                modal("ip").show(ctx, |ui| {
                    ui.heading("라이다 IP 설정");
                    egui::Grid::new("ipf").num_columns(2).show(ui, |ui| {
                        ui.label("라이다 IP");
                        ui.text_edit_singleline(&mut f.ip);
                        ui.end_row();
                        ui.label("서브넷 마스크");
                        ui.text_edit_singleline(&mut f.mask);
                        ui.end_row();
                        ui.label("게이트웨이");
                        ui.text_edit_singleline(&mut f.gateway);
                        ui.end_row();
                    });
                    ui.checkbox(&mut f.change_host, "점군 전송 대상(PC IP)도 바꾸기");
                    ui.add_enabled(f.change_host, egui::TextEdit::singleline(&mut f.host));
                    ui.label("저장하면 라이다를 재부팅합니다.");
                    ui.horizontal(|ui| {
                        if ui.button("다음").clicked() {
                            let parse = |s: &str| Ipv4Addr::from_str(s.trim());
                            match (parse(&f.ip), parse(&f.mask), parse(&f.gateway), if f.change_host { parse(&f.host).map(Some) } else { Ok(None) }) {
                                (Ok(ip), Ok(mask), Ok(gateway), Ok(host)) => {
                                    next = Some(Dialog::IpConfirm(f.clone(), LidarIpCfg { ip, mask, gateway }, host));
                                }
                                _ => err = Some("IP 주소 형식이 올바르지 않습니다."),
                            }
                        }
                        if ui.button("취소").clicked() {
                            keep = false;
                        }
                    });
                });
                if let Some(e) = err {
                    self.say(e);
                }
                Dialog::IpEdit(f)
            }
            Dialog::IpConfirm(f, new, host) => {
                let mut apply = false;
                modal("ipc").show(ctx, |ui| {
                    ui.heading("IP 변경 확인");
                    let cur = f.current;
                    let s = |o: Option<Ipv4Addr>| o.map(|v| v.to_string()).unwrap_or("?".into());
                    ui.label(format!("라이다 IP: {} → {}", s(cur.map(|c| c.ip)), new.ip));
                    ui.label(format!("서브넷 마스크: {} → {}", s(cur.map(|c| c.mask)), new.mask));
                    ui.label(format!("게이트웨이: {} → {}", s(cur.map(|c| c.gateway)), new.gateway));
                    if let Some(h) = host {
                        ui.label(format!("점군 전송 대상: {} → {h}", s(f.current_host)));
                    }
                    ui.label(RichText::new("라이다에 저장하고 재부팅합니다. 값이 틀리면 연결이 끊길 수 있습니다.").color(Color32::from_rgb(224, 160, 48)));
                    ui.horizontal(|ui| {
                        if ui.button("저장하고 재부팅").clicked() {
                            apply = true;
                            keep = false;
                        }
                        if ui.button("뒤로").clicked() {
                            next = Some(Dialog::IpEdit(f.clone()));
                        }
                        if ui.button("취소").clicked() {
                            keep = false;
                        }
                    });
                });
                if apply {
                    self.apply_ip(new, host);
                }
                Dialog::IpConfirm(f, new, host)
            }
        };
        self.dialog = match (next, keep) {
            (Some(n), _) => Some(n),
            (None, true) => Some(dialog),
            (None, false) => None,
        };
    }
}

fn fmt_thousands(n: usize) -> String {
    let s = n.to_string();
    let mut out = String::new();
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i) % 3 == 0 {
            out.push(',');
        }
        out.push(c);
    }
    out
}

fn install_korean_font(ctx: &egui::Context) {
    for path in ["C:\\Windows\\Fonts\\malgun.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"] {
        if let Ok(bytes) = std::fs::read(path) {
            use egui::epaint::text::{FontInsert, FontPriority, InsertFontFamily};
            ctx.add_font(FontInsert {
                name: "korean".into(),
                data: egui::FontData::from_owned(bytes),
                families: vec![
                    InsertFontFamily { family: egui::FontFamily::Proportional, priority: FontPriority::Lowest },
                    InsertFontFamily { family: egui::FontFamily::Monospace, priority: FontPriority::Lowest },
                ],
            });
            return;
        }
    }
}

impl eframe::App for ViewerApp {
    fn logic(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        if !self.started_once {
            self.started_once = true;
            match self.start.mode {
                Some(Mode::Sim) => self.connect_sim(),
                Some(Mode::Live) => self.connect_live(),
                Some(Mode::File) => {
                    if let Some(f) = self.start.file.clone() {
                        self.open_file(&f);
                    }
                }
                None => {}
            }
            if let Some(s) = self.start.record_s {
                self.start_record();
                self.record_stop_at = Some(Instant::now() + Duration::from_secs_f32(s));
            }
        }
        if self.record_stop_at.is_some_and(|t| Instant::now() >= t) {
            self.record_stop_at = None;
            self.stop_record();
        }
        self.pump_data();

        // frame statistics
        let now = Instant::now();
        self.frame_times.push_back(now);
        while self.frame_times.front().is_some_and(|t| now.duration_since(*t) > Duration::from_secs(1)) {
            self.frame_times.pop_front();
        }
        self.fps = self.frame_times.len() as f32;
        if let Some(c) = frame.info().cpu_usage {
            self.cpu_ms.push_back(c * 1000.0);
            if self.cpu_ms.len() > 600 {
                self.cpu_ms.pop_front();
            }
        }
        if self.last_panel_calc.elapsed() > Duration::from_millis(250) {
            self.last_panel_calc = Instant::now();
            self.visible_points = self.ring.visible_count(self.cfg.window_s, self.cfg.hide_tagged);
        }
        let gl_err = self.gpu.lock().unwrap().error.take();
        if let Some(e) = gl_err {
            self.error("화면 오류", e);
        }

        // self-test: screenshot + stats, then quit
        if let Some(st) = &mut self.selftest {
            if !st.requested && Instant::now() >= st.deadline {
                st.requested = true;
                let path = self.start.screenshot.clone().unwrap_or_else(|| std::env::temp_dir().join("livox-viewer-selftest.png"));
                self.request_screenshot(ctx, path);
            } else if st.requested && self.finish_screenshot(ctx) {
                println!("{}", self.stats_json());
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        } else {
            self.finish_screenshot(ctx);
        }
        if self.source.is_some() || self.busy > 0 || self.selftest.is_some() || self.recording.is_some() {
            ctx.request_repaint();
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        egui::Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        egui::Panel::right("side").resizable(true).default_size(360.0).show(ui, |ui| self.side_panel(ui));
        egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.view(ui));
        let ctx = ui.ctx().clone();
        self.dialogs(&ctx);
    }

    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        self.apply_ip_fields_quiet();
        self.disconnect();
        if let Some(mut s) = self.sim.take() {
            s.stop();
        }
        self.save_config();
        if let Some(gl) = gl {
            self.gpu.lock().unwrap().destroy(gl);
        }
    }
}

impl ViewerApp {
    fn apply_ip_fields_quiet(&mut self) {
        if let (Ok(l), Ok(h)) = (Ipv4Addr::from_str(self.lidar_ip_text.trim()), Ipv4Addr::from_str(self.host_ip_text.trim())) {
            self.cfg.lidar_ip = l;
            self.cfg.host_ip = h;
        }
    }
}
