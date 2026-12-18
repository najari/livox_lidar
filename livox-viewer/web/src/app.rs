//! The browser app: 3D view in the middle, control panel on the right, status bar below.
//! Mirrors the desktop viewer's layout; device control (IP change, reboot) and recording
//! stay in the desktop app.

use std::collections::VecDeque;
use std::sync::Arc;

use eframe::egui::{self, Align2, Color32, FontId, PointerButton, RichText, Sense, Vec2};
use eframe::egui_glow;
use livox_viewer::cloud::{PointRing, DEFAULT_CAPACITY};
use livox_viewer::device::DeviceStatus;
use livox_viewer::gui::camera::OrbitCamera;
use livox_viewer::gui::render::{self, DrawParams, GpuCloud, SharedGpu, COLOR_MODES};
use livox_viewer::lvx2::Lvx2Reader;
use livox_viewer::protocol::{self as p, ImuSample, PointBatch};
use livox_viewer::sim::{Rng, Scene};
use livox_viewer::wire::{self, BridgeInfo, Notice};
use wasm_bindgen::JsValue;

use crate::net::{self, Slot, Ws, WsEvent};

const WINDOW_STEPS: [f32; 13] = [0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 7.0, 10.0];
const SPEEDS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];
/// Mid-360: about 2,083 packets of 96 points per second.
const SIM_PACKET_RATE: f64 = 2083.0;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Sim,
    Live,
    File,
}

impl Mode {
    fn label(self) -> &'static str {
        match self {
            Mode::Sim => "가상 라이다",
            Mode::Live => "실시간 라이다",
            Mode::File => "LVX2 파일",
        }
    }
}

struct SimSource {
    scene: Scene,
    rng: Rng,
    start: f64,
    sent: u64,
}

struct LiveSource {
    ws: Ws,
    url: String,
    open: bool,
    hello: Option<Notice>,
    loss_prev: Option<u16>,
}

struct FileSource {
    name: String,
    reader: Lvx2Reader,
    pos: usize,
    acc: f64,
    paused: bool,
    finished: bool,
}

enum Source {
    Sim(SimSource),
    Live(LiveSource),
    File(FileSource),
}

#[derive(Default)]
struct Counters {
    packets: u64,
    points: u64,
    lost: u64,
    bad: u64,
    hist: VecDeque<(f64, u64, u64)>,
    pkt_rate: f64,
    pt_rate: f64,
    last_point: Option<f64>,
}

impl Counters {
    fn tick(&mut self, now: f64) {
        self.hist.push_back((now, self.packets, self.points));
        while self.hist.len() > 2 && now - self.hist[0].0 > 1.0 {
            self.hist.pop_front();
        }
        let (t0, p0, n0) = self.hist[0];
        if now - t0 > 0.2 {
            self.pkt_rate = (self.packets - p0) as f64 / (now - t0);
            self.pt_rate = (self.points - n0) as f64 / (now - t0);
        }
    }
}

pub struct WebApp {
    ring: PointRing,
    gpu: SharedGpu,
    staged_generation: u64,
    camera: OrbitCamera,
    source: Option<Source>,
    mode: Mode,
    counters: Counters,
    status: DeviceStatus,
    last_imu: Option<ImuSample>,
    // display
    window_s: f32,
    color_mode: String,
    point_size: f32,
    hide_tagged: bool,
    grid_z: f32,
    grid_visible: bool,
    paused: bool,
    // files and bridge
    bridge_addr: String,
    info: Option<BridgeInfo>,
    info_slot: Slot<Result<String, String>>,
    info_tried: bool,
    chosen_file: usize,
    file_slot: Slot<Result<(String, Vec<u8>), String>>,
    loading: Option<String>,
    looping: bool,
    speed_idx: usize,
    seek_drag: Option<f32>,
    // frame state
    last_time: Option<f64>,
    frame_times: VecDeque<f64>,
    fps: f32,
    visible_points: usize,
    last_calc: f64,
    message: Option<(String, f64)>,
    start_mode: Option<String>,
    started: bool,
}

fn install_korean_font(ctx: &egui::Context) {
    // Noto Sans KR (SIL OFL 1.1), subset to ASCII, common symbols and the 2,350 KS X 1001 Hangul syllables.
    use egui::epaint::text::{FontInsert, FontPriority, InsertFontFamily};
    ctx.add_font(FontInsert {
        name: "korean".into(),
        data: egui::FontData::from_static(include_bytes!("../assets/NotoSansKR-subset.ttf")),
        families: vec![
            InsertFontFamily { family: egui::FontFamily::Proportional, priority: FontPriority::Lowest },
            InsertFontFamily { family: egui::FontFamily::Monospace, priority: FontPriority::Lowest },
        ],
    });
}

fn fmt_thousands(n: u64) -> String {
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

fn fmt_size(b: u64) -> String {
    if b >= 1 << 20 { format!("{:.1} MB", b as f64 / (1 << 20) as f64) } else { format!("{} KB", b.div_ceil(1024)) }
}

impl WebApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        install_korean_font(&cc.egui_ctx);
        let gpu = GpuCloud::new(DEFAULT_CAPACITY);
        if let Some(gl) = cc.gl.as_ref() {
            gpu.lock().unwrap().init(gl);
        }
        let q = |k: &str| net::query_param(k);
        let window_s = q("window").and_then(|w| w.parse::<f32>().ok()).map(|w| *WINDOW_STEPS.iter().min_by(|a, b| (*a - w).abs().total_cmp(&(*b - w).abs())).unwrap()).unwrap_or(1.0);
        Self {
            ring: PointRing::new(DEFAULT_CAPACITY),
            gpu,
            staged_generation: u64::MAX,
            camera: OrbitCamera::default(),
            source: None,
            mode: Mode::Sim,
            counters: Counters::default(),
            status: DeviceStatus::default(),
            last_imu: None,
            window_s,
            color_mode: q("color").filter(|c| COLOR_MODES.iter().any(|(k, _)| k == c)).unwrap_or_else(|| "reflectivity".into()),
            point_size: 2.0,
            hide_tagged: false,
            grid_z: -1.0,
            grid_visible: true,
            paused: false,
            bridge_addr: q("bridge").or_else(net::page_host).unwrap_or_else(|| "127.0.0.1:8080".into()),
            info: None,
            info_slot: net::slot(),
            info_tried: false,
            chosen_file: 0,
            file_slot: net::slot(),
            loading: None,
            looping: true,
            speed_idx: 2,
            seek_drag: None,
            last_time: None,
            frame_times: VecDeque::new(),
            fps: 0.0,
            visible_points: 0,
            last_calc: 0.0,
            message: None,
            start_mode: q("mode"),
            started: false,
        }
    }

    fn say(&mut self, text: impl Into<String>, now: f64) {
        self.message = Some((text.into(), now + 8.0));
    }

    fn reset_view_data(&mut self) {
        self.ring.clear();
        self.counters = Counters::default();
        self.status = DeviceStatus::default();
        self.last_imu = None;
    }

    // ============================================================ sources

    fn start_sim(&mut self, now: f64) {
        self.source = None;
        self.reset_view_data();
        self.status.sn = "SIM360000000001".into();
        self.status.product = "Mid-360 (브라우저 가상 라이다)".into();
        self.status.firmware = "-".into();
        self.status.work_state = Some(1);
        self.status.core_temp_c = Some(45.0);
        self.source = Some(Source::Sim(SimSource { scene: Scene::new(7), rng: Rng::new(11), start: now, sent: 0 }));
        self.mode = Mode::Sim;
        self.say("브라우저 안에서 가상 라이다를 돌립니다 (실제 장비와 같은 패킷을 만들어 해석합니다)", now);
    }

    fn connect_live(&mut self, ctx: &egui::Context, now: f64) {
        self.source = None;
        self.reset_view_data();
        let url = format!("ws://{}/ws", self.bridge_addr.trim());
        match Ws::connect(&url, ctx) {
            Ok(ws) => {
                self.source = Some(Source::Live(LiveSource { ws, url: url.clone(), open: false, hello: None, loss_prev: None }));
                self.mode = Mode::Live;
                self.say(format!("{url} 연결 중…"), now);
            }
            Err(e) => self.say(format!("브리지 연결 실패: {e}"), now),
        }
    }

    fn open_file_bytes(&mut self, name: String, bytes: Vec<u8>, now: f64) {
        match Lvx2Reader::from_bytes(&name, bytes) {
            Ok(reader) if reader.frame_count() > 0 => {
                self.source = None;
                self.reset_view_data();
                let dev = reader.devices.first().cloned();
                self.status.sn = dev.as_ref().map(|d| d.sn.clone()).unwrap_or_default();
                self.status.product = format!("DevType:{} (LVX2 파일)", dev.as_ref().map(|d| p::dev_type_name(d.device_type)).unwrap_or_default());
                let msg = format!("{name}: {} 프레임, {:.1}초", reader.frame_count(), reader.duration_s());
                self.source = Some(Source::File(FileSource { name, reader, pos: 0, acc: 0.0, paused: false, finished: false }));
                self.mode = Mode::File;
                self.say(msg, now);
            }
            Ok(_) => self.say(format!("{name}: 재생할 프레임이 없습니다"), now),
            Err(e) => self.say(format!("{name}: {}", e.0), now),
        }
    }

    fn fetch_remote_file(&mut self, ctx: &egui::Context, name: &str) {
        let url = format!("{}/files/{}", self.http_base(), js_sys::encode_uri_component(name));
        net::fetch_file(url, name.to_string(), ctx.clone(), self.file_slot.clone());
        self.loading = Some(name.to_string());
    }

    fn http_base(&self) -> String {
        format!("http://{}", self.bridge_addr.trim())
    }

    fn disconnect(&mut self, now: f64) {
        if self.source.take().is_some() {
            self.say("연결을 끊었습니다", now);
        }
    }

    // ============================================================ data

    fn add_batch(&mut self, b: &PointBatch) {
        if !self.paused && !b.is_empty() {
            render::append_and_stage(&mut self.ring, &self.gpu, &mut self.staged_generation, b);
        }
    }

    fn pump(&mut self, now: f64, dt: f64) {
        let mut batches: Vec<PointBatch> = Vec::new();
        let mut notes: Vec<String> = Vec::new();
        let mut closed: Option<String> = None;
        match self.source.as_mut() {
            None => {}
            Some(Source::Sim(s)) => {
                let due = ((now - s.start) * SIM_PACKET_RATE) as u64;
                if due > s.sent + SIM_PACKET_RATE as u64 {
                    s.sent = due - 400; // tab was in the background: skip ahead, no burst
                }
                let n = due.saturating_sub(s.sent).min(400);
                let pkts: Vec<Vec<u8>> = (0..n)
                    .map(|i| {
                        let k = s.sent + i;
                        let ts = 1_000_000_000 + (k as f64 / SIM_PACKET_RATE * 1e9) as u64;
                        p::build_point_packet(&s.scene.next_points(96), k as u16, ts, false)
                    })
                    .collect();
                s.sent += n;
                let (b, headers) = p::decode_point_packets(pkts.iter().map(|v| v.as_slice()));
                self.counters.packets += headers.len() as u64;
                self.counters.points += b.len() as u64;
                if n > 0 {
                    self.counters.last_point = Some(now);
                    let noise = |r: &mut Rng| 0.002 * r.normal();
                    let r = &mut s.rng;
                    self.last_imu = Some(ImuSample { t: now, gyro: [noise(r), noise(r), noise(r)], acc: [noise(r), noise(r), 1.0 + noise(r)] });
                }
                batches.push(b);
            }
            Some(Source::Live(l)) => {
                let mut point_pkts: Vec<Vec<u8>> = Vec::new();
                for ev in l.ws.drain() {
                    match ev {
                        WsEvent::Open => {
                            l.open = true;
                            notes.push(format!("{} 연결됨", l.url));
                        }
                        WsEvent::Text(t) => match serde_json::from_str::<Notice>(&t) {
                            Ok(Notice::Error { message }) => notes.push(format!("브리지: {message}")),
                            Ok(h @ Notice::Hello { .. }) => l.hello = Some(h),
                            Err(_) => {}
                        },
                        WsEvent::Binary(msg) => {
                            for (kind, pkt) in wire::records(&msg) {
                                match kind {
                                    wire::KIND_POINT => point_pkts.push(pkt.to_vec()),
                                    wire::KIND_IMU => {
                                        if let Some(s) = p::decode_imu_packet(pkt) {
                                            self.last_imu = Some(s);
                                        }
                                    }
                                    wire::KIND_PUSH => {
                                        if let Some(kv) = p::parse_frame(pkt, true).ok().filter(|f| f.cmd_id == p::CMD_PUSH).and_then(|f| p::decode_push(&f.data).ok()) {
                                            self.status.update(&kv);
                                        }
                                    }
                                    _ => {}
                                }
                            }
                        }
                        WsEvent::Closed(why) => closed = Some(if l.open { format!("브리지 연결이 끊겼습니다 ({why})") } else { format!("{}에 연결하지 못했습니다. livox-web 브리지가 실행 중인지 확인하세요.", l.url) }),
                    }
                }
                if !point_pkts.is_empty() {
                    let (b, headers) = p::decode_point_packets(point_pkts.iter().map(|v| v.as_slice()));
                    let c = &mut self.counters;
                    c.bad += (point_pkts.len() - headers.len()) as u64;
                    for h in &headers {
                        // free-running 16-bit udp_cnt; a jump back is a restart, not loss
                        if let Some(prev) = l.loss_prev.replace(h.udp_cnt) {
                            let d = h.udp_cnt.wrapping_sub(prev);
                            if d > 1 && d <= 1000 {
                                c.lost += (d - 1) as u64;
                            }
                        }
                    }
                    c.packets += headers.len() as u64;
                    c.points += b.len() as u64;
                    c.last_point = Some(now);
                    batches.push(b);
                }
            }
            Some(Source::File(f)) => {
                if !f.paused && !f.finished {
                    let frame_s = f.reader.frame_duration_ms.max(1) as f64 / 1000.0;
                    f.acc += dt * SPEEDS[self.speed_idx] as f64;
                    let mut n = 0;
                    while f.acc >= frame_s && n < 8 && !f.finished {
                        f.acc -= frame_s;
                        n += 1;
                        match f.reader.read_frame(f.pos) {
                            Ok(frame) => {
                                let b = f.reader.decode_frame(&frame);
                                self.counters.packets += frame.packages.len() as u64;
                                self.counters.points += b.len() as u64;
                                self.counters.last_point = Some(now);
                                batches.push(b);
                            }
                            Err(e) => {
                                notes.push(e.0);
                                f.finished = true;
                            }
                        }
                        f.pos += 1;
                        if f.pos >= f.reader.frame_count() {
                            if self.looping {
                                f.pos = 0;
                            } else {
                                f.pos = f.reader.frame_count() - 1;
                                f.finished = true;
                            }
                        }
                    }
                    if f.acc > frame_s {
                        f.acc = 0.0; // fell behind: no catch-up burst
                    }
                }
            }
        }
        for b in &batches {
            self.add_batch(b);
        }
        for n in notes {
            self.say(n, now);
        }
        if let Some(c) = closed {
            self.source = None;
            self.say(c, now);
        }
        self.counters.tick(now);
    }

    fn poll_io(&mut self, ctx: &egui::Context, now: f64) {
        if !self.info_tried {
            self.info_tried = true;
            net::fetch_text(format!("{}/api/info", self.http_base()), ctx.clone(), self.info_slot.clone());
        }
        let info = self.info_slot.borrow_mut().take();
        if let Some(r) = info {
            match r.ok().and_then(|t| serde_json::from_str::<BridgeInfo>(&t).ok()) {
                Some(i) => {
                    self.info = Some(i);
                    if !self.started && self.start_mode.is_none() {
                        self.start_mode = Some("live".into()); // served by the bridge: go live
                    }
                }
                None => {
                    self.info = None;
                    if !self.started && self.start_mode.is_none() {
                        self.start_mode = Some("sim".into()); // no bridge (static hosting): show the simulator
                    }
                }
            }
        }
        let file = self.file_slot.borrow_mut().take();
        if let Some(r) = file {
            self.loading = None;
            match r {
                Ok((name, bytes)) => self.open_file_bytes(name, bytes, now),
                Err(e) => self.say(format!("파일을 읽지 못했습니다: {e}"), now),
            }
        }
        // drag and drop
        let dropped = ctx.input(|i| i.raw.dropped_files.clone());
        if let Some(f) = dropped.into_iter().next() {
            let name = f.path().file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "끌어온 파일".into());
            self.loading = Some(name.clone());
            let (out, c) = (self.file_slot.clone(), ctx.clone());
            wasm_bindgen_futures::spawn_local(async move {
                let r = f.bytes_async().await.map(|b| (name, b));
                *out.borrow_mut() = Some(r);
                c.request_repaint();
            });
        }
        // start-up mode (?mode=sim|live|file&file=NAME), once the bridge check has answered
        if !self.started {
            if let Some(m) = self.start_mode.clone() {
                self.started = true;
                match m.as_str() {
                    "live" => self.connect_live(ctx, now),
                    "file" => match net::query_param("file") {
                        Some(f) => self.fetch_remote_file(ctx, &f),
                        None => self.say("?file=이름 이 필요합니다", now),
                    },
                    _ => self.start_sim(now),
                }
            }
        }
    }

    /// Stats for automated checks, readable from the page as `window.livoxStats`.
    fn publish_stats(&self) {
        let c = &self.counters;
        let v = serde_json::json!({
            "mode": format!("{:?}", self.mode),
            "connected": self.source.is_some(),
            "ring_total": self.ring.total,
            "visible_points": self.visible_points,
            "fps": self.fps,
            "pkt_rate": c.pkt_rate.round(),
            "pt_rate": c.pt_rate.round(),
            "packets": c.packets,
            "lost": c.lost,
            "bad": c.bad,
            "sn": self.status.sn,
            "firmware": self.status.firmware,
            "temp_c": self.status.core_temp_c,
            "imu_acc": self.last_imu.map(|i| i.acc),
            "gl_error": self.gpu.lock().unwrap().error.clone(),
            "file": match &self.source { Some(Source::File(f)) => serde_json::json!({"name": f.name, "pos": f.pos, "frames": f.reader.frame_count()}), _ => serde_json::Value::Null },
        });
        if let Some(w) = web_sys::window() {
            let parsed = js_sys::JSON::parse(&v.to_string()).unwrap_or(JsValue::NULL);
            let _ = js_sys::Reflect::set(&w, &JsValue::from_str("livoxStats"), &parsed);
        }
    }

    // ============================================================ UI

    fn side_panel(&mut self, ui: &mut egui::Ui, now: f64) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            self.group_source(ui, now);
            ui.add_space(6.0);
            self.group_display(ui);
            ui.add_space(6.0);
            self.group_status(ui);
            if matches!(self.source, Some(Source::File(_))) {
                ui.add_space(6.0);
                self.group_playback(ui);
            }
        });
    }

    fn group_source(&mut self, ui: &mut egui::Ui, now: f64) {
        let ctx = ui.ctx().clone();
        egui::CollapsingHeader::new(RichText::new("데이터 소스").strong()).default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("브리지");
                ui.add(egui::TextEdit::singleline(&mut self.bridge_addr).desired_width(150.0));
                if ui.button("다시 확인").on_hover_text("브리지의 /api/info 를 다시 읽습니다").clicked() {
                    self.info_tried = false;
                }
            });
            match &self.info {
                Some(i) => {
                    ui.label(RichText::new(format!("브리지 연결 가능 · 라이다 {} → PC {}{}", i.lidar_ip, i.host_ip, if i.sim { " (가상)" } else { "" })).color(Color32::from_rgb(120, 200, 140)));
                }
                None => {
                    ui.label(RichText::new("브리지 없음: 실시간 보기는 livox-web 실행 후 가능합니다").color(Color32::from_gray(150)));
                }
            }
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                if ui.button("실시간 라이다").clicked() {
                    self.connect_live(&ctx, now);
                }
                if ui.button("가상 라이다").clicked() {
                    self.start_sim(now);
                }
                if ui.button("LVX2 파일 열기…").clicked() {
                    net::pick_file(".lvx2", ctx.clone(), self.file_slot.clone());
                    self.loading = Some("선택한 파일".into());
                }
                if self.source.is_some() && ui.button("끊기").clicked() {
                    self.disconnect(now);
                }
            });
            let files = self.info.as_ref().map(|i| i.files.clone()).unwrap_or_default();
            if !files.is_empty() {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    self.chosen_file = self.chosen_file.min(files.len() - 1);
                    let f = &files[self.chosen_file];
                    egui::ComboBox::from_id_salt("files").width(210.0).selected_text(format!("{} ({})", f.name, fmt_size(f.size))).show_ui(ui, |ui| {
                        for (i, f) in files.iter().enumerate() {
                            ui.selectable_value(&mut self.chosen_file, i, format!("{}/{} · {}", f.folder, f.name, fmt_size(f.size)));
                        }
                    });
                    if ui.add_enabled(self.loading.is_none(), egui::Button::new("재생")).clicked() {
                        let name = files[self.chosen_file].name.clone();
                        self.fetch_remote_file(&ctx, &name);
                    }
                });
            }
            if let Some(l) = &self.loading {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(format!("{l} 불러오는 중…"));
                });
            }
            ui.label(RichText::new("LVX2 파일을 창에 끌어다 놓아도 열립니다").small().color(Color32::from_gray(140)));
        });
    }

    fn group_display(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("표시").strong()).default_open(true).show(ui, |ui| {
            egui::Grid::new("disp").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
                ui.label("누적 시간");
                let mut idx = WINDOW_STEPS.iter().position(|&w| (w - self.window_s).abs() < 1e-3).unwrap_or(5);
                ui.horizontal(|ui| {
                    if ui.add(egui::Slider::new(&mut idx, 0..=WINDOW_STEPS.len() - 1).show_value(false)).changed() {
                        self.window_s = WINDOW_STEPS[idx];
                    }
                    ui.label(format!("{}초", WINDOW_STEPS[idx]));
                });
                ui.end_row();
                ui.label("색상 기준");
                let cur = COLOR_MODES.iter().find(|(k, _)| *k == self.color_mode).map(|(_, l)| *l).unwrap_or("반사도");
                egui::ComboBox::from_id_salt("color").selected_text(cur).show_ui(ui, |ui| {
                    for (k, l) in COLOR_MODES {
                        if ui.selectable_label(self.color_mode == k, l).clicked() {
                            self.color_mode = k.into();
                        }
                    }
                });
                ui.end_row();
                ui.label("점 크기");
                ui.add(egui::Slider::new(&mut self.point_size, 1.0..=8.0).step_by(0.5));
                ui.end_row();
                ui.label("격자 높이");
                ui.add(egui::DragValue::new(&mut self.grid_z).speed(0.05).range(-5.0..=5.0).suffix(" m"));
                ui.end_row();
            });
            ui.checkbox(&mut self.hide_tagged, "잡음 태그 점 숨기기");
            ui.checkbox(&mut self.grid_visible, "격자 표시");
            ui.horizontal(|ui| {
                if ui.button(if self.paused { "다시 표시" } else { "화면 멈춤" }).clicked() {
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
            let c = &self.counters;
            let connected = self.source.is_some();
            egui::Grid::new("status").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                let mut row = |k: &str, v: String| {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                };
                row("시리얼", dash(st.sn.clone()));
                let model = st.model();
                row("기종·펌웨어", dash(if st.firmware.is_empty() { model } else { format!("{model} · {}", st.firmware) }));
                let lidar = st.lidar_ip.map(|c| format!("{} / {}", c.ip, c.mask)).or_else(|| match &self.source {
                    Some(Source::Live(LiveSource { hello: Some(Notice::Hello { lidar_ip, .. }), .. })) => Some(lidar_ip.clone()),
                    _ => None,
                });
                row("라이다 IP", lidar.unwrap_or("-".into()));
                row("동작 상태", st.work_state_text());
                row("내부 온도", st.core_temp_c.map(|t| format!("{t:.1} °C (단위 추정)")).unwrap_or("-".into()));
                row("수신", if connected { format!("{:.0} 패킷/s · {:.0} 점/s", c.pkt_rate, c.pt_rate) } else { "-".into() });
                row("손실 패킷", if connected { format!("{}{}", c.lost, if c.bad > 0 { format!(" (깨진 패킷 {})", c.bad) } else { String::new() }) } else { "-".into() });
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

    fn group_playback(&mut self, ui: &mut egui::Ui) {
        let Some(Source::File(f)) = self.source.as_mut() else { return };
        egui::CollapsingHeader::new(RichText::new("재생").strong()).default_open(true).show(ui, |ui| {
            let n = f.reader.frame_count();
            let frame_s = f.reader.frame_duration_ms as f32 / 1000.0;
            ui.label(RichText::new(&f.name).small());
            ui.horizontal(|ui| {
                let label = if f.paused || f.finished { "재생" } else { "일시정지" };
                if ui.button(label).clicked() {
                    if f.finished {
                        f.pos = 0;
                        f.finished = false;
                        f.paused = false;
                    } else {
                        f.paused = !f.paused;
                    }
                }
                ui.label("속도");
                for (i, s) in SPEEDS.iter().enumerate() {
                    ui.selectable_value(&mut self.speed_idx, i, format!("{s}x"));
                }
                ui.checkbox(&mut self.looping, "반복");
            });
            let shown = self.seek_drag.unwrap_or(f.pos as f32 * frame_s);
            let mut t = shown;
            let total = (n.max(1) - 1) as f32 * frame_s;
            let resp = ui.add(egui::Slider::new(&mut t, 0.0..=total.max(0.05)).suffix(" s").fixed_decimals(1));
            if resp.dragged() {
                self.seek_drag = Some(t);
            }
            // Seek only on the user's own change; display rounding alone must not move playback.
            let user_moved = (t - shown).abs() > frame_s * 0.5 && (resp.dragged() || resp.clicked() || resp.has_focus());
            if resp.drag_stopped() || (user_moved && !resp.dragged()) {
                f.pos = ((t / frame_s) as usize).min(n - 1);
                f.finished = false;
                f.acc = 0.0;
                self.seek_drag = None;
                self.ring.clear();
            }
            ui.label(format!("{} / {} 프레임 · {:.1}초", f.pos + 1, n, n as f32 * frame_s));
        });
    }

    fn view(&mut self, ui: &mut egui::Ui) {
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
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
            window_s: self.window_s,
            color_mode: render::color_mode_index(&self.color_mode),
            hide_tagged: self.hide_tagged,
            point_size_px: self.point_size * ppp,
            range: if self.color_mode == "distance" { [0.0, 20.0] } else { [-1.5, 3.0] },
            grid: self.grid_visible,
            grid_z: self.grid_z,
            ground: 0,
        };
        let gpu = self.gpu.clone();
        let cb = egui_glow::CallbackFn::new(move |_info, painter| {
            gpu.lock().unwrap().paint(painter.gl(), &params);
        });
        ui.painter().add(egui::PaintCallback { rect, callback: Arc::new(cb) });
        ui.painter().text(
            rect.left_top() + Vec2::new(10.0, 8.0),
            Align2::LEFT_TOP,
            format!("화면 점 {} · {:.0} fps", fmt_thousands(self.visible_points as u64), self.fps),
            FontId::proportional(13.0),
            Color32::from_gray(200),
        );
        if self.source.is_none() {
            ui.painter().text(rect.center(), Align2::CENTER_CENTER, "오른쪽 패널에서 소스를 고르거나 LVX2 파일을 끌어다 놓으세요", FontId::proportional(16.0), Color32::from_gray(150));
        }
        if ui.input(|i| !i.raw.hovered_files.is_empty()) {
            ui.painter().rect_filled(rect, 0.0, Color32::from_black_alpha(140));
            ui.painter().text(rect.center(), Align2::CENTER_CENTER, "놓으면 LVX2 파일을 엽니다", FontId::proportional(22.0), Color32::WHITE);
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui, now: f64) {
        ui.horizontal(|ui| {
            let mut text = self.message.as_ref().filter(|(_, until)| now < *until).map(|(m, _)| m.clone()).unwrap_or_default();
            if let Some(Source::Live(l)) = &self.source {
                if l.open && self.counters.last_point.is_none_or(|t| now - t > 2.0) {
                    text = "데이터 없음: 2초 넘게 점군이 들어오지 않았습니다. 라이다 전원과 브리지 창의 메시지를 확인하세요.".into();
                }
            }
            ui.label(text);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("{} · {}", self.mode.label(), if self.source.is_some() { "연결됨" } else { "연결 안 됨" }));
            });
        });
    }
}

impl eframe::App for WebApp {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = ctx.input(|i| i.time);
        let dt = self.last_time.map(|t| (now - t).clamp(0.0, 0.25)).unwrap_or(0.0);
        self.last_time = Some(now);
        self.poll_io(ctx, now);
        self.pump(now, dt);

        self.frame_times.push_back(now);
        while self.frame_times.front().is_some_and(|t| now - *t > 1.0) {
            self.frame_times.pop_front();
        }
        self.fps = self.frame_times.len() as f32;
        if now - self.last_calc > 0.25 {
            self.last_calc = now;
            self.visible_points = self.ring.visible_count(self.window_s, self.hide_tagged);
            self.publish_stats();
        }
        let gl_err = self.gpu.lock().unwrap().error.clone();
        if let Some(e) = gl_err {
            self.message = Some((e, f64::INFINITY));
        }
        if self.source.is_some() || self.loading.is_some() || !self.started {
            ctx.request_repaint();
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let now = ui.ctx().input(|i| i.time);
        egui::Panel::top("title").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.strong("Livox Mid-360 웹 뷰어");
                ui.label(RichText::new("· 왼쪽 드래그 회전 · 오른쪽 드래그 이동 · 휠 확대 · 더블클릭 초기화").color(Color32::from_gray(150)));
            });
        });
        egui::Panel::bottom("status").show(ui, |ui| self.status_bar(ui, now));
        egui::Panel::right("side").resizable(true).default_size(360.0).show(ui, |ui| self.side_panel(ui, now));
        egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.view(ui));
    }
}
