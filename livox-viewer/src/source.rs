//! Where points come from: live UDP (real or simulated lidar) or an LVX2 file.
//!
//! Each source runs its own threads and hands data over only through `poll()`, which the
//! GUI calls once per frame. Nothing here touches the GUI.

use std::collections::VecDeque;
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crossbeam_channel::{bounded, Receiver, Sender, TrySendError};
use socket2::{Domain, Protocol, Socket, Type};

use crate::device::DeviceStatus;
use crate::lvx2::{Lvx2Device, Lvx2Reader};
use crate::protocol::{self as p, ImuSample, KeyValues, PointBatch};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceError(pub String);
impl std::fmt::Display for SourceError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for SourceError {}

/// Counters shared with the receive threads.
#[derive(Default)]
pub struct Counters {
    pub packets: AtomicU64,
    pub points: AtomicU64,
    pub lost: AtomicU64,
    pub bad: AtomicU64,
    pub imu_packets: AtomicU64,
    /// Milliseconds since the source started at the last point packet (0 = never).
    pub last_point_ms: AtomicU64,
}

/// Rates over a ~1 s sliding window, computed on the GUI thread.
#[derive(Default)]
pub struct Rates {
    hist: VecDeque<(Instant, u64, u64)>,
    pub pkt_rate: f64,
    pub pt_rate: f64,
}

impl Rates {
    pub fn tick(&mut self, packets: u64, points: u64) {
        let now = Instant::now();
        self.hist.push_back((now, packets, points));
        while self.hist.len() > 2 && now.duration_since(self.hist[0].0) > Duration::from_secs(1) {
            self.hist.pop_front();
        }
        let (t0, p0, n0) = self.hist[0];
        let dt = now.duration_since(t0).as_secs_f64();
        if dt > 0.2 {
            self.pkt_rate = (packets - p0) as f64 / dt;
            self.pt_rate = (points - n0) as f64 / dt;
        }
    }
}

#[derive(Default)]
pub struct Update {
    pub batches: Vec<PointBatch>,
    /// Newest IMU sample (for the status panel).
    pub imu: Option<ImuSample>,
    /// Every IMU sample since the last poll, oldest first (deskew, MCAP recording).
    pub imu_samples: Vec<ImuSample>,
    pub status: Option<KeyValues>,
    pub errors: Vec<String>,
}

/// Counts lost packets from udp_cnt. On the real Mid-360 udp_cnt is a free-running 16-bit
/// counter (observed 2026-12-02); the protocol text says it restarts each frame. Both work:
/// a jump backwards is a restart, not loss.
#[derive(Default)]
pub struct LossCounter {
    prev: Option<u16>,
}
impl LossCounter {
    pub fn lost(&mut self, cnt: u16) -> u64 {
        let prev = self.prev.replace(cnt);
        let Some(prev) = prev else { return 0 };
        let d = cnt.wrapping_sub(prev);
        if d == 0 || d > 1000 { 0 } else { (d - 1) as u64 }
    }
}

/// IMU samples kept between polls (10 s at 200 Hz).
const IMU_QUEUE_MAX: usize = 2000;

/// The receive thread forwards raw point packets here while recording.
pub type RecordTap = Arc<RwLock<Option<(u32, Sender<(u32, Vec<u8>)>)>>>;

pub struct Shared {
    pub counters: Counters,
    imu_queue: Mutex<VecDeque<ImuSample>>,
    latest_status: Mutex<Option<KeyValues>>,
    errors: Mutex<Vec<String>>,
    stop: AtomicBool,
    started: Instant,
}

impl Shared {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            counters: Counters::default(),
            imu_queue: Mutex::new(VecDeque::new()),
            latest_status: Mutex::new(None),
            errors: Mutex::new(Vec::new()),
            stop: AtomicBool::new(false),
            started: Instant::now(),
        })
    }
    fn mark_points(&self) {
        let ms = self.started.elapsed().as_millis() as u64;
        self.counters.last_point_ms.store(ms.max(1), Ordering::Relaxed);
    }
    pub fn uptime_s(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }
    /// Seconds since the last point packet, None if none arrived yet.
    pub fn since_last_point(&self) -> Option<f64> {
        let ms = self.counters.last_point_ms.load(Ordering::Relaxed);
        (ms > 0).then(|| self.started.elapsed().as_secs_f64() - ms as f64 / 1000.0)
    }
}

/// UDP socket with a large receive buffer and a 50 ms read timeout (also used by the web bridge).
pub fn udp_socket(ip: Ipv4Addr, port: u16, reuse: bool) -> std::io::Result<UdpSocket> {
    let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    if reuse {
        s.set_reuse_address(true)?;
    }
    let _ = s.set_recv_buffer_size(8 << 20);
    s.bind(&SocketAddrV4::new(ip, port).into())?;
    let s: UdpSocket = s.into();
    s.set_read_timeout(Some(Duration::from_millis(50)))?;
    Ok(s)
}

/// Turn a bind failure into a message the user can act on.
pub fn bind_error(ip: Ipv4Addr, port: u16, e: std::io::Error) -> SourceError {
    match (e.kind(), e.raw_os_error()) {
        (ErrorKind::AddrInUse, _) | (_, Some(10048)) => {
            SourceError(format!("UDP {port} 포트를 다른 프로그램이 쓰고 있습니다. Livox Viewer 2 같은 다른 뷰어를 닫고 다시 연결하세요."))
        }
        (ErrorKind::AddrNotAvailable, _) | (_, Some(10049)) => {
            SourceError(format!("이 PC에 {ip} 주소가 없습니다. 네트워크 어댑터에 {ip}를 추가하거나 PC IP 설정을 바꾸세요."))
        }
        _ => SourceError(format!("{ip}:{port} 열기 실패: {e}")),
    }
}

pub enum SourceKind {
    Live,
    File(FileControl),
}

/// Controls for file playback, shared with the playback thread.
#[derive(Clone)]
pub struct FileControl {
    pub paused: Arc<AtomicBool>,
    pub looping: Arc<AtomicBool>,
    pub speed_x100: Arc<AtomicU64>,
    pub position: Arc<AtomicU64>,
    pub seek_to: Arc<Mutex<Option<usize>>>,
    pub finished: Arc<AtomicBool>,
    pub frame_count: usize,
    pub frame_ms: u32,
}

pub struct Source {
    pub kind: SourceKind,
    pub shared: Arc<Shared>,
    rx: Receiver<PointBatch>,
    threads: Vec<JoinHandle<()>>,
    pub rates: Rates,
    pub record_tap: RecordTap,
    pub lidar_ip: Ipv4Addr,
    /// Device identity known from the file header (file playback only).
    pub file_status: Option<DeviceStatus>,
}

impl Source {
    /// Receive point (56301), IMU (56401) and state push (56201) packets.
    /// `push_bind`: 0.0.0.0 for a real lidar (the push goes to 255.255.255.255), the host IP for the simulator.
    pub fn live(host_ip: Ipv4Addr, lidar_ip: Ipv4Addr, push_bind: Ipv4Addr) -> Result<Self, SourceError> {
        let point = udp_socket(host_ip, p::HOST_POINT_PORT, false).map_err(|e| bind_error(host_ip, p::HOST_POINT_PORT, e))?;
        let imu = udp_socket(host_ip, p::HOST_IMU_PORT, false).map_err(|e| bind_error(host_ip, p::HOST_IMU_PORT, e))?;
        let push = udp_socket(push_bind, p::HOST_PUSH_PORT, true).ok(); // optional, shared
        let shared = Shared::new();
        let (tx, rx) = bounded::<PointBatch>(4096);
        let tap: RecordTap = Arc::new(RwLock::new(None));
        let mut threads = Vec::new();
        {
            let (sh, tap) = (shared.clone(), tap.clone());
            threads.push(std::thread::Builder::new().name("rx-point".into()).spawn(move || recv_points(point, sh, tx, tap)).unwrap());
        }
        {
            let sh = shared.clone();
            threads.push(std::thread::Builder::new().name("rx-imu".into()).spawn(move || recv_imu(imu, sh)).unwrap());
        }
        if let Some(push) = push {
            let sh = shared.clone();
            threads.push(std::thread::Builder::new().name("rx-push".into()).spawn(move || recv_push(push, sh, lidar_ip)).unwrap());
        }
        Ok(Self { kind: SourceKind::Live, shared, rx, threads, rates: Rates::default(), record_tap: tap, lidar_ip, file_status: None })
    }

    /// Play an LVX2 file at its own pace (50 ms frames) with pause, seek, speed and loop.
    pub fn file(path: &Path, speed: f32, looping: bool) -> Result<Self, SourceError> {
        let reader = Lvx2Reader::open(path).map_err(|e| SourceError(e.0))?;
        if reader.frame_count() == 0 {
            return Err(SourceError("재생할 프레임이 없습니다".into()));
        }
        let ctl = FileControl {
            paused: Arc::new(AtomicBool::new(false)),
            looping: Arc::new(AtomicBool::new(looping)),
            speed_x100: Arc::new(AtomicU64::new((speed * 100.0) as u64)),
            position: Arc::new(AtomicU64::new(0)),
            seek_to: Arc::new(Mutex::new(None)),
            finished: Arc::new(AtomicBool::new(false)),
            frame_count: reader.frame_count(),
            frame_ms: reader.frame_duration_ms,
        };
        let dev = reader.devices.first().cloned();
        let status = DeviceStatus {
            sn: dev.as_ref().map(|d| d.sn.clone()).unwrap_or_default(),
            product: format!("DevType:{} (LVX2 파일)", dev.as_ref().map(|d| p::dev_type_name(d.device_type)).unwrap_or_default()),
            ..Default::default()
        };
        let lidar_ip = dev.map(|d| d.lidar_ip()).unwrap_or(Ipv4Addr::UNSPECIFIED);
        let shared = Shared::new();
        let (tx, rx) = bounded::<PointBatch>(64);
        let (sh, c) = (shared.clone(), ctl.clone());
        let t = std::thread::Builder::new().name("playback".into()).spawn(move || play(reader, sh, tx, c)).unwrap();
        Ok(Self {
            kind: SourceKind::File(ctl),
            shared,
            rx,
            threads: vec![t],
            rates: Rates::default(),
            record_tap: Arc::new(RwLock::new(None)),
            lidar_ip,
            file_status: Some(status),
        })
    }

    pub fn is_live(&self) -> bool {
        matches!(self.kind, SourceKind::Live)
    }

    pub fn file_control(&self) -> Option<&FileControl> {
        match &self.kind {
            SourceKind::File(c) => Some(c),
            SourceKind::Live => None,
        }
    }

    pub fn poll(&mut self) -> Update {
        let mut u = Update { batches: self.rx.try_iter().collect(), ..Default::default() };
        u.imu_samples = self.shared.imu_queue.lock().unwrap().drain(..).collect();
        u.imu = u.imu_samples.last().copied();
        u.status = self.shared.latest_status.lock().unwrap().take();
        u.errors = std::mem::take(&mut *self.shared.errors.lock().unwrap());
        let c = &self.shared.counters;
        self.rates.tick(c.packets.load(Ordering::Relaxed), c.points.load(Ordering::Relaxed));
        u
    }

    /// Start forwarding raw point packets to a recorder.
    pub fn set_record_tap(&self, tap: Option<Sender<(u32, Vec<u8>)>>) {
        *self.record_tap.write().unwrap() = tap.map(|s| (Lvx2Device::id_from_ip(self.lidar_ip), s));
    }

    pub fn stop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        self.set_record_tap(None);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Drop for Source {
    fn drop(&mut self) {
        self.stop();
    }
}

fn recv_points(sock: UdpSocket, sh: Arc<Shared>, tx: Sender<PointBatch>, tap: RecordTap) {
    let mut buf = [0u8; 2048];
    let mut pending: Vec<Vec<u8>> = Vec::with_capacity(128);
    let mut loss = LossCounter::default();
    let mut last_flush = Instant::now();
    let flush = |pending: &mut Vec<Vec<u8>>, loss: &mut LossCounter| {
        let (batch, headers) = p::decode_point_packets(pending.iter().map(|v| v.as_slice()));
        let c = &sh.counters;
        c.bad.fetch_add((pending.len() - headers.len()) as u64, Ordering::Relaxed);
        let lost: u64 = headers.iter().map(|h| loss.lost(h.udp_cnt)).sum();
        c.lost.fetch_add(lost, Ordering::Relaxed);
        c.packets.fetch_add(headers.len() as u64, Ordering::Relaxed);
        c.points.fetch_add(batch.len() as u64, Ordering::Relaxed);
        sh.mark_points();
        if let Some((id, rec)) = tap.read().unwrap().as_ref() {
            for pk in pending.iter() {
                let _ = rec.send((*id, pk.clone()));
            }
        }
        pending.clear();
        match tx.try_send(batch) {
            Ok(()) | Err(TrySendError::Full(_)) => {} // GUI far behind: dropping beats unbounded memory
            Err(TrySendError::Disconnected(_)) => {}
        }
    };
    while !sh.stop.load(Ordering::Relaxed) {
        match sock.recv(&mut buf) {
            Ok(n) => pending.push(buf[..n].to_vec()),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::ConnectionReset) => {}
            Err(e) => {
                sh.errors.lock().unwrap().push(format!("점군 수신 오류: {e}"));
                std::thread::sleep(Duration::from_millis(100));
            }
        }
        if !pending.is_empty() && (pending.len() >= 64 || last_flush.elapsed() > Duration::from_millis(15)) {
            flush(&mut pending, &mut loss);
            last_flush = Instant::now();
        }
    }
}

fn recv_imu(sock: UdpSocket, sh: Arc<Shared>) {
    let mut buf = [0u8; 2048];
    while !sh.stop.load(Ordering::Relaxed) {
        if let Ok(n) = sock.recv(&mut buf) {
            if let Some(s) = p::decode_imu_packet(&buf[..n]) {
                sh.counters.imu_packets.fetch_add(1, Ordering::Relaxed);
                let mut q = sh.imu_queue.lock().unwrap();
                if q.len() >= IMU_QUEUE_MAX {
                    q.pop_front(); // nobody polling: keep the newest ~10 s
                }
                q.push_back(s);
            }
        }
    }
}

fn recv_push(sock: UdpSocket, sh: Arc<Shared>, lidar_ip: Ipv4Addr) {
    let mut buf = [0u8; 2048];
    while !sh.stop.load(Ordering::Relaxed) {
        let Ok(n) = sock.recv(&mut buf) else { continue };
        let Ok(f) = p::parse_frame(&buf[..n], true) else { continue };
        if f.cmd_id != p::CMD_PUSH {
            continue;
        }
        let Ok(kv) = p::decode_push(&f.data) else { continue };
        if let Some(cfg) = p::kv_get(&kv, p::KEY_LIDAR_IPCFG).and_then(p::LidarIpCfg::decode) {
            if cfg.ip != lidar_ip {
                continue; // another lidar on the network
            }
        }
        *sh.latest_status.lock().unwrap() = Some(kv);
    }
}

fn play(mut reader: Lvx2Reader, sh: Arc<Shared>, tx: Sender<PointBatch>, c: FileControl) {
    let period = Duration::from_millis(reader.frame_duration_ms as u64);
    let mut next = Instant::now();
    while !sh.stop.load(Ordering::Relaxed) {
        if let Some(to) = c.seek_to.lock().unwrap().take() {
            c.position.store(to as u64, Ordering::Relaxed);
            c.finished.store(false, Ordering::Relaxed);
        }
        if c.paused.load(Ordering::Relaxed) || c.finished.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(20));
            next = Instant::now();
            continue;
        }
        let pos = c.position.load(Ordering::Relaxed) as usize;
        match reader.read_frame(pos) {
            Ok(frame) => {
                let batch = reader.decode_frame(&frame);
                let cn = &sh.counters;
                cn.packets.fetch_add(frame.packages.len() as u64, Ordering::Relaxed);
                cn.points.fetch_add(batch.len() as u64, Ordering::Relaxed);
                sh.mark_points();
                let _ = tx.send_timeout(batch, Duration::from_millis(500));
            }
            Err(e) => {
                sh.errors.lock().unwrap().push(e.0);
                c.finished.store(true, Ordering::Relaxed);
                continue;
            }
        }
        let mut np = pos + 1;
        if np >= c.frame_count {
            if c.looping.load(Ordering::Relaxed) {
                np = 0;
            } else {
                np = c.frame_count - 1;
                c.finished.store(true, Ordering::Relaxed);
            }
        }
        c.position.store(np as u64, Ordering::Relaxed);
        let speed = (c.speed_x100.load(Ordering::Relaxed) as f64 / 100.0).max(0.01);
        next += period.div_f64(speed);
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else if now - next > Duration::from_millis(500) {
            next = now; // fell behind: no catch-up burst
        }
    }
}
