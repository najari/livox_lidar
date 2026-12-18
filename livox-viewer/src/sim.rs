//! A fake Mid-360 for tests and demos, speaking the same UDP protocol as the real device:
//! discovery (56000), commands (56100), state push (to host 56201), point cloud (to host
//! 56301, data type 1, 96 points per packet, ~2083 packets/s) and IMU (to host 56401, 200 Hz).
//! Packets mirror the real device (fw 13.18.0221): free-running 16-bit udp_cnt, frame_cnt 0,
//! point packet CRC left 0. The scene is a furnished room with an open roof, ray-cast along a
//! low-discrepancy (non-repeating) scan pattern.

use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::protocol::{self as p, HostIpCfg, LidarIpCfg, RawPoint};

pub const PACKETS_PER_SECOND: u64 = 2083;
pub const POINTS_PER_PACKET: usize = 96;
const ROOM_MIN: [f32; 3] = [-6.0, -4.0, -1.2]; // lidar 1.2 m above the floor
const ROOM_MAX: [f32; 3] = [6.0, 5.0, 2.3];

/// xorshift64* — deterministic, no dependency.
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }
    pub fn normal(&mut self) -> f32 {
        let u1 = self.uniform().max(1e-7);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
    }
}

/// Seconds between two points at the Mid-360's 200 000 points/s.
pub const POINT_STEP_S: f64 = 5e-6;

/// A scan pattern table: one (azimuth, elevation) per point in firing order, radians.
/// Loaded from Livox's livox_laser_simulation `scan_mode/*.csv` (Time/s, Azimuth/deg, Zenith/deg).
#[derive(Debug, Clone, PartialEq)]
pub struct ScanPattern {
    pub az: Vec<f32>,
    pub el: Vec<f32>,
}

impl ScanPattern {
    /// Zenith is read as the angle from +Z, so elevation = 90 deg - zenith. Lines that are not
    /// three numbers (the header) are skipped.
    pub fn parse(text: &str) -> Result<Self, String> {
        let (mut az, mut el) = (Vec::new(), Vec::new());
        for line in text.lines() {
            let mut cols = line.split(',').map(str::trim);
            let (Some(_t), Some(a), Some(z)) = (cols.next(), cols.next(), cols.next()) else { continue };
            let (Ok(a), Ok(z)) = (a.parse::<f32>(), z.parse::<f32>()) else { continue };
            az.push(a.to_radians());
            el.push((90.0 - z).to_radians());
        }
        if az.is_empty() {
            return Err("스캔 패턴 CSV에 읽을 수 있는 줄이 없습니다 (시간, 방위각, 천정각 열이 필요합니다)".into());
        }
        Ok(Self { az, el })
    }

    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("스캔 패턴 파일 {}을 읽을 수 없습니다: {e}", path.display()))?;
        Self::parse(&text)
    }

    pub fn len(&self) -> usize {
        self.az.len()
    }

    pub fn is_empty(&self) -> bool {
        self.az.is_empty()
    }

    /// Lowest and highest elevation, degrees.
    pub fn elevation_range_deg(&self) -> (f32, f32) {
        let lo = self.el.iter().cloned().fold(f32::INFINITY, f32::min).to_degrees();
        let hi = self.el.iter().cloned().fold(f32::NEG_INFINITY, f32::max).to_degrees();
        (lo, hi)
    }

    /// A note when the table does not look like a Mid-360 (elevation -7..52 deg, 5 deg slack):
    /// most likely the zenith column means something else in that file.
    pub fn warning(&self) -> Option<String> {
        let (lo, hi) = self.elevation_range_deg();
        (lo < -12.0 || hi > 57.0).then(|| format!("스캔 패턴의 고각 범위가 {lo:.1}~{hi:.1}도로 Mid-360(-7~52도)과 다릅니다. 천정각 해석을 확인하세요."))
    }
}

pub struct Scene {
    k: u64,
    rng: Rng,
    pattern: Option<Arc<ScanPattern>>,
    /// The sensor turns about its Z axis at this rate (F3 test motion).
    rotate_rad_s: f64,
    /// Enabled FOV windows (sensor frame); all None = the whole FOV.
    fov: [Option<p::FovCfg>; 2],
}

/// Is (azimuth, elevation) in radians inside an FOV window? yaw may wrap past 360.
pub fn in_fov(w: &p::FovCfg, az: f64, el: f64) -> bool {
    let yaw = az.to_degrees().rem_euclid(360.0);
    let pitch = el.to_degrees();
    let (a, b) = (w.yaw_start as f64, w.yaw_stop as f64);
    let yaw_in = if a <= b { yaw >= a && yaw <= b } else { yaw >= a || yaw <= b };
    yaw_in && pitch >= w.pitch_start as f64 && pitch <= w.pitch_stop as f64
}

fn ray_box_inside(d: [f32; 3]) -> (f32, usize, bool) {
    let mut best = (f32::INFINITY, 0, false);
    for a in 0..3 {
        let t = if d[a] > 0.0 { ROOM_MAX[a] / d[a] } else if d[a] < 0.0 { ROOM_MIN[a] / d[a] } else { f32::INFINITY };
        if t < best.0 {
            best = (t, a, d[a] > 0.0);
        }
    }
    best
}

fn ray_box_enter(d: [f32; 3], lo: [f32; 3], hi: [f32; 3]) -> f32 {
    let (mut tmin, mut tmax) = (f32::NEG_INFINITY, f32::INFINITY);
    for a in 0..3 {
        if d[a].abs() < 1e-9 {
            if 0.0 < lo[a] || 0.0 > hi[a] {
                return f32::INFINITY;
            }
            continue;
        }
        let (t1, t2) = (lo[a] / d[a], hi[a] / d[a]);
        tmin = tmin.max(t1.min(t2));
        tmax = tmax.min(t1.max(t2));
    }
    if tmax >= tmin.max(0.0) && tmin > 0.0 { tmin } else { f32::INFINITY }
}

fn ray_sphere(d: [f32; 3], c: [f32; 3], r: f32) -> f32 {
    let oc = [-c[0], -c[1], -c[2]];
    let b = d[0] * oc[0] + d[1] * oc[1] + d[2] * oc[2];
    let cc = oc[0] * oc[0] + oc[1] * oc[1] + oc[2] * oc[2] - r * r;
    let disc = b * b - cc;
    let t = -b - disc.max(0.0).sqrt();
    if disc >= 0.0 && t > 0.0 { t } else { f32::INFINITY }
}

fn ray_cylinder_z(d: [f32; 3], cx: f32, cy: f32, r: f32, z0: f32, z1: f32) -> f32 {
    let (ox, oy) = (-cx, -cy);
    let a = d[0] * d[0] + d[1] * d[1];
    let b = ox * d[0] + oy * d[1];
    let c = ox * ox + oy * oy - r * r;
    let disc = b * b - a * c;
    if disc < 0.0 || a < 1e-12 {
        return f32::INFINITY;
    }
    let t = (-b - disc.sqrt()) / a;
    let z = t * d[2];
    if t > 0.0 && z >= z0 && z <= z1 { t } else { f32::INFINITY }
}

impl Scene {
    pub fn new(seed: u64) -> Self {
        Self { k: 0, rng: Rng::new(seed), pattern: None, rotate_rad_s: 0.0, fov: [None, None] }
    }

    /// Fire along a real scan pattern table instead of the golden-ratio sequence.
    pub fn with_pattern(mut self, pattern: Option<Arc<ScanPattern>>) -> Self {
        self.pattern = pattern.filter(|p| !p.is_empty());
        self
    }

    /// The sensor turns about Z at `dps` degrees per second; points stay in the sensor frame.
    pub fn with_rotation(mut self, dps: f32) -> Self {
        self.rotate_rad_s = (dps as f64).to_radians();
        self
    }

    pub fn set_fov(&mut self, windows: [Option<p::FovCfg>; 2]) {
        self.fov = windows;
    }

    /// Sensor-frame firing direction of point k: (azimuth, elevation), radians.
    fn direction(&self, k: u64) -> (f64, f64) {
        match &self.pattern {
            Some(p) => {
                let i = (k % p.len() as u64) as usize;
                (p.az[i] as f64, p.el[i] as f64)
            }
            None => {
                let k = k as f64;
                let az = std::f64::consts::TAU * ((k * 0.618_033_988_749_894_9) % 1.0);
                let el = (-7.0 + 59.0 * ((k * 0.754_877_666_246_692_7) % 1.0)).to_radians(); // FOV -7..52 deg
                (az, el)
            }
        }
    }

    /// `n` points on the sensor's own clock (5 us apart).
    pub fn next_points(&mut self, n: usize) -> Vec<RawPoint> {
        let t = self.k as f64 * POINT_STEP_S;
        self.next_points_at(n, t, POINT_STEP_S)
    }

    /// `n` points, point i fired at `t0 + i * step` seconds (only matters when rotating).
    pub fn next_points_at(&mut self, n: usize, t0: f64, step: f64) -> Vec<RawPoint> {
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let (az, el) = self.direction(self.k);
            self.k += 1;
            if self.fov.iter().any(Option::is_some) && !self.fov.iter().flatten().any(|w| in_fov(w, az, el)) {
                out.push(RawPoint::default()); // outside the FOV windows: depth 0
                continue;
            }
            let ds = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            // World direction = Rz(yaw) * sensor direction; the room stays still.
            let yaw = self.rotate_rad_s * (t0 + i as f64 * step);
            let (sy, cy) = yaw.sin_cos();
            let d = [(cy * ds[0] - sy * ds[1]) as f32, (sy * ds[0] + cy * ds[1]) as f32, ds[2] as f32];
            let ds = ds.map(|v| v as f32);
            let (t_room, axis, positive) = ray_box_inside(d);
            let mut t = t_room;
            let mut refl: i32 = if axis == 2 { if positive { 20 } else { 35 } } else { 60 };
            for (t_obj, r_obj) in [
                (ray_box_enter(d, [2.0, -2.5, -1.2], [3.2, -1.7, -0.45]), 90), // table
                (ray_cylinder_z(d, -2.0, 2.0, 0.3, -1.2, 2.3), 120),            // pillar
                (ray_sphere(d, [-2.5, -1.5, -0.7], 0.5), 220),                  // retro-reflective ball
            ] {
                if t_obj < t {
                    t = t_obj;
                    refl = r_obj;
                }
            }
            let hit = [d[0] * t, d[1] * t, d[2] * t];
            let doorway = axis == 0 && positive && hit[1].abs() < 0.6 && hit[2] < 0.9 && t >= t_room;
            let roof = axis == 2 && positive && t >= t_room;
            if doorway || roof {
                out.push(RawPoint::default()); // no return
                continue;
            }
            let hit = [ds[0] * t, ds[1] * t, ds[2] * t]; // back in the sensor frame
            let mut xyz = [hit[0] + 0.008 * self.rng.normal(), hit[1] + 0.008 * self.rng.normal(), hit[2] + 0.008 * self.rng.normal()];
            let mut tag = 0u8;
            if self.rng.uniform() < 0.02 {
                // "dust" floating in front of the sensor, tagged as particle noise (bits 2-3)
                let s = 0.05 + 0.35 * self.rng.uniform();
                xyz = xyz.map(|v| v * s);
                tag = 0b0000_0100;
            }
            refl += (self.rng.uniform() * 13.0) as i32 - 6;
            out.push(RawPoint {
                x: (xyz[0] * 1000.0).round() as i32,
                y: (xyz[1] * 1000.0).round() as i32,
                z: (xyz[2] * 1000.0).round() as i32,
                refl: refl.clamp(0, 255) as u8,
                tag,
            });
        }
        out
    }
}

struct SimState {
    lidar_cfg: LidarIpCfg,
    pending_cfg: Option<LidarIpCfg>,
    state_host: HostIpCfg,
    point_host: HostIpCfg,
    imu_host: HostIpCfg,
    work_mode: u8,
    work_state: u8,
    reboots: u32,
    paused_until: Instant,
    /// Writable F1 keys, stored as sent (install attitude, FOV, detect mode, ...).
    ext: Vec<(u16, Vec<u8>)>,
}

impl SimState {
    fn ext(&self, key: u16) -> Option<&[u8]> {
        p::kv_get(&self.ext, key)
    }
    fn set_ext(&mut self, key: u16, v: Vec<u8>) {
        match self.ext.iter_mut().find(|(k, _)| *k == key) {
            Some(slot) => slot.1 = v,
            None => self.ext.push((key, v)),
        }
    }
    /// The FOV windows the scene should honour.
    fn fov_windows(&self) -> [Option<p::FovCfg>; 2] {
        let en = self.ext(p::KEY_FOV_CFG_EN).and_then(|v| v.first().copied()).unwrap_or(0);
        let w = |bit: u8, key: u16| if en & bit != 0 { self.ext(key).and_then(p::FovCfg::decode) } else { None };
        [w(1, p::KEY_FOV_CFG0), w(2, p::KEY_FOV_CFG1)]
    }
}

fn default_ext() -> Vec<(u16, Vec<u8>)> {
    vec![
        (p::KEY_INSTALL_ATTITUDE, p::InstallAttitude::default().encode()),
        (p::KEY_FOV_CFG0, p::FovCfg::default().encode()),
        (p::KEY_FOV_CFG1, p::FovCfg::default().encode()),
        (p::KEY_FOV_CFG_EN, vec![0]),
        (p::KEY_DETECT_MODE, vec![0]),
        (p::KEY_TIME_FILTER, vec![0]),
        (p::KEY_IMU_SENSOR_CFG, p::ImuSensorCfg::default().encode()),
    ]
}

/// How the simulator behaves beyond the defaults.
#[derive(Clone, Default)]
pub struct SimOptions {
    /// Real scan pattern table (F2); None = golden-ratio pattern.
    pub pattern: Option<Arc<ScanPattern>>,
    /// Turn the sensor about Z at this many degrees per second (F3 test motion).
    pub rotate_dps: f32,
}

pub struct FakeLidar {
    pub sn: String,
    state: Arc<Mutex<SimState>>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
    pub packets_sent: Arc<AtomicU64>,
}

impl FakeLidar {
    /// Starts on 127.0.0.1 with the real ports, sending to 127.0.0.1.
    pub fn start() -> std::io::Result<Self> {
        Self::start_on(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST)
    }

    pub fn start_on(bind_ip: Ipv4Addr, host_ip: Ipv4Addr) -> std::io::Result<Self> {
        Self::start_with(bind_ip, host_ip, SimOptions::default())
    }

    pub fn start_with(bind_ip: Ipv4Addr, host_ip: Ipv4Addr, opts: SimOptions) -> std::io::Result<Self> {
        let sn = "SIM360000000001".to_string();
        let disc = UdpSocket::bind((bind_ip, p::DISCOVERY_PORT))?;
        let cmd = UdpSocket::bind((bind_ip, p::LIDAR_CMD_PORT))?;
        let out = UdpSocket::bind((bind_ip, 0))?;
        for s in [&disc, &cmd] {
            s.set_read_timeout(Some(Duration::from_millis(30)))?;
        }
        let state = Arc::new(Mutex::new(SimState {
            lidar_cfg: LidarIpCfg { ip: bind_ip, mask: Ipv4Addr::new(255, 255, 255, 0), gateway: Ipv4Addr::UNSPECIFIED },
            pending_cfg: None,
            state_host: HostIpCfg { ip: host_ip, host_port: p::HOST_PUSH_PORT, lidar_port: p::LIDAR_PUSH_PORT },
            point_host: HostIpCfg { ip: host_ip, host_port: p::HOST_POINT_PORT, lidar_port: p::LIDAR_POINT_PORT },
            imu_host: HostIpCfg { ip: host_ip, host_port: p::HOST_IMU_PORT, lidar_port: p::LIDAR_IMU_PORT },
            work_mode: p::WORK_MODE_SAMPLING,
            work_state: 1,
            reboots: 0,
            paused_until: Instant::now(),
            ext: default_ext(),
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let packets_sent = Arc::new(AtomicU64::new(0));
        let t0 = Instant::now();
        let mut threads = Vec::new();
        for (sock, is_disc) in [(disc, true), (cmd, false)] {
            let (st, stop, sn) = (state.clone(), stop.clone(), sn.clone());
            threads.push(std::thread::spawn(move || serve(sock, is_disc, &st, &stop, &sn, t0)));
        }
        {
            let (st, stop, sn, sent) = (state.clone(), stop.clone(), sn.clone(), packets_sent.clone());
            threads.push(std::thread::spawn(move || stream(out, &st, &stop, &sn, &sent, t0, opts)));
        }
        Ok(Self { sn, state, stop, threads, packets_sent })
    }

    pub fn reboots(&self) -> u32 {
        self.state.lock().unwrap().reboots
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Drop for FakeLidar {
    fn drop(&mut self) {
        self.stop();
    }
}

fn params(st: &SimState, sn: &str, t0: Instant) -> Vec<(u16, Vec<u8>)> {
    let temp = 4500 + (300.0 * (t0.elapsed().as_secs_f32() / 30.0).sin()) as i32;
    let pad = |s: &str, n: usize| {
        let mut v = s.as_bytes().to_vec();
        v.resize(n, 0);
        v
    };
    vec![
        (p::KEY_PCL_DATA_TYPE, vec![p::DT_CART_HIGH]),
        (p::KEY_PATTERN_MODE, vec![0]),
        (p::KEY_LIDAR_IPCFG, st.lidar_cfg.encode()),
        (p::KEY_STATE_INFO_HOST, st.state_host.encode()),
        (p::KEY_POINT_HOST, st.point_host.encode()),
        (p::KEY_IMU_HOST, st.imu_host.encode()),
        (p::KEY_WORK_MODE, vec![st.work_mode]),
        (p::KEY_IMU_DATA_EN, vec![1]),
        (p::KEY_SN, pad(sn, 16)),
        (p::KEY_PRODUCT_INFO, pad("DevType:Mid-360 FmType:App FmVer:13180221 Simulated", 64)),
        (p::KEY_VERSION_APP, vec![13, 18, 2, 21]),
        (p::KEY_VERSION_LOADER, vec![13, 18, 0, 1]),
        (p::KEY_VERSION_HARDWARE, vec![0, 0, 0, 0]),
        (p::KEY_MAC, vec![2, 0, 0, 0, 0, 1]),
        (p::KEY_CUR_WORK_STATE, vec![st.work_state]),
        (p::KEY_CORE_TEMP, temp.to_le_bytes().to_vec()),
        (p::KEY_POWERUP_CNT, (1 + st.reboots).to_le_bytes().to_vec()),
    ]
    .into_iter()
    .chain(st.ext.iter().cloned())
    .chain([
        (p::KEY_TIME_SYNC_TYPE, vec![0]),
        (p::KEY_TIME_OFFSET, 0i64.to_le_bytes().to_vec()),
        (p::KEY_DIAG_STATUS, 0u16.to_le_bytes().to_vec()),
        (p::KEY_HMS_CODE, vec![0; 32]),
    ])
    .collect()
}

fn apply(st: &mut SimState, kv: &[(u16, Vec<u8>)]) -> (u8, u16) {
    for (k, v) in kv {
        match *k {
            p::KEY_WORK_MODE => {
                if v.len() != 1 || !matches!(v[0], p::WORK_MODE_SAMPLING | p::WORK_MODE_IDLE) {
                    return (0x03, *k);
                }
                st.work_mode = v[0];
                st.work_state = if v[0] == p::WORK_MODE_SAMPLING { 1 } else { 2 };
            }
            p::KEY_LIDAR_IPCFG => match LidarIpCfg::decode(v) {
                Some(c) if v.len() == 12 => st.pending_cfg = Some(c),
                _ => return (0x23, *k),
            },
            p::KEY_STATE_INFO_HOST | p::KEY_POINT_HOST | p::KEY_IMU_HOST => {
                let Some(h) = HostIpCfg::decode(v) else { return (0x23, *k) };
                match *k {
                    p::KEY_STATE_INFO_HOST => st.state_host = h,
                    p::KEY_POINT_HOST => st.point_host = h,
                    _ => st.imu_host = h,
                }
            }
            p::KEY_INSTALL_ATTITUDE => {
                if v.len() != p::InstallAttitude::LEN {
                    return (0x23, *k);
                }
                st.set_ext(*k, v.clone());
            }
            p::KEY_FOV_CFG0 | p::KEY_FOV_CFG1 => match p::FovCfg::decode(v) {
                Some(c) if v.len() == p::FovCfg::LEN && c.validate().is_ok() => st.set_ext(*k, v.clone()),
                Some(_) if v.len() == p::FovCfg::LEN => return (0x03, *k),
                _ => return (0x23, *k),
            },
            p::KEY_FOV_CFG_EN | p::KEY_DETECT_MODE | p::KEY_TIME_FILTER => {
                let max = if *k == p::KEY_FOV_CFG_EN { 3 } else { 1 };
                match v.as_slice() {
                    [x] if *x <= max => st.set_ext(*k, v.clone()),
                    [_] => return (0x03, *k),
                    _ => return (0x23, *k),
                }
            }
            p::KEY_IMU_SENSOR_CFG => match p::ImuSensorCfg::decode(v) {
                Some(c) if v.len() == 3 && c.valid() => st.set_ext(*k, v.clone()),
                Some(_) if v.len() == 3 => return (0x03, *k),
                _ => return (0x23, *k),
            },
            k if k >= 0x8000 => return (0x22, k),
            k => return (0x20, k),
        }
    }
    (0, 0)
}

fn serve(sock: UdpSocket, is_disc: bool, st: &Mutex<SimState>, stop: &AtomicBool, sn: &str, t0: Instant) {
    let mut buf = [0u8; 2048];
    while !stop.load(Ordering::Relaxed) {
        let Ok((n, from)) = sock.recv_from(&mut buf) else { continue };
        let Ok(f) = p::parse_frame(&buf[..n], true) else { continue };
        if f.cmd_type != p::CMD_TYPE_REQ {
            continue;
        }
        let reply = {
            let mut s = st.lock().unwrap();
            match (is_disc, f.cmd_id) {
                (true, p::CMD_DISCOVERY) => Some(p::encode_discovery_ack(&p::DiscoveryInfo {
                    dev_type: 9,
                    sn: sn.into(),
                    ip: s.lidar_cfg.ip,
                    cmd_port: p::LIDAR_CMD_PORT,
                })),
                (false, p::CMD_QUERY_PARAM) => {
                    let keys = p::decode_query_request(&f.data).unwrap_or_default();
                    let all = params(&s, sn, t0);
                    let kv: Vec<_> = all.into_iter().filter(|(k, _)| keys.contains(k)).collect();
                    Some(p::encode_query_ack(0, &kv))
                }
                (false, p::CMD_SET_PARAM) => {
                    let (ret, key) = match p::decode_push(&f.data) {
                        Ok(kv) => apply(&mut s, &kv),
                        Err(_) => (0x23, 0),
                    };
                    let mut r = vec![ret];
                    r.extend_from_slice(&key.to_le_bytes());
                    Some(r)
                }
                (false, p::CMD_REBOOT) => {
                    let delay = if f.data.len() >= 2 { p::u16le(&f.data, 0) } else { 0 };
                    s.paused_until = Instant::now() + Duration::from_millis(delay as u64 + 1000);
                    s.reboots += 1;
                    if let Some(c) = s.pending_cfg.take() {
                        s.lidar_cfg = c;
                    }
                    Some(vec![0])
                }
                _ => None,
            }
        };
        if let Some(data) = reply {
            let _ = sock.send_to(&p::build_frame(f.cmd_id, &data, f.seq, p::CMD_TYPE_ACK, p::SENDER_LIDAR), from);
        }
    }
}

fn stream(out: UdpSocket, st: &Mutex<SimState>, stop: &AtomicBool, sn: &str, sent_total: &AtomicU64, t0: Instant, opts: SimOptions) {
    let mut scene = Scene::new(1).with_pattern(opts.pattern.clone()).with_rotation(opts.rotate_dps);
    let rot = (opts.rotate_dps as f64).to_radians() as f32;
    let step = p::point_step_s(p::MID360_TIME_INTERVAL, POINTS_PER_PACKET);
    let start = Instant::now();
    let mut sent: u64 = 0;
    let mut imu_sent: u64 = 0;
    let mut udp_cnt: u16 = 0;
    let mut next_push = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let now = Instant::now();
        let ts = t0.elapsed().as_nanos() as u64;
        let (running, point_dest, imu_dest, push_dest, push) = {
            let s = st.lock().unwrap();
            scene.set_fov(s.fov_windows());
            let push = (now >= next_push).then(|| p::build_frame(p::CMD_PUSH, &p::encode_kv(&params(&s, sn, t0)), 0, p::CMD_TYPE_REQ, p::SENDER_LIDAR));
            (
                now >= s.paused_until && s.work_mode == p::WORK_MODE_SAMPLING,
                SocketAddrV4::new(s.point_host.ip, s.point_host.host_port),
                SocketAddrV4::new(s.imu_host.ip, s.imu_host.host_port),
                SocketAddrV4::new(s.state_host.ip, s.state_host.host_port),
                push,
            )
        };
        if let Some(frame) = push {
            next_push = now + Duration::from_secs(1);
            let _ = out.send_to(&frame, push_dest);
        }
        let elapsed = start.elapsed().as_secs_f64();
        let due = (elapsed * PACKETS_PER_SECOND as f64) as u64;
        if !running {
            sent = due; // no burst when resuming
        }
        let n_pk = (due - sent).min(200) as usize;
        if n_pk > 0 {
            for i in 0..n_pk {
                let t = ts.saturating_sub((n_pk - 1 - i) as u64 * 480_000);
                let chunk = scene.next_points_at(POINTS_PER_PACKET, t as f64 * 1e-9, step);
                let _ = out.send_to(&p::build_point_packet(&chunk, udp_cnt, t, false), point_dest);
                udp_cnt = udp_cnt.wrapping_add(1);
            }
            sent += n_pk as u64;
            sent_total.fetch_add(n_pk as u64, Ordering::Relaxed);
        }
        // 200 Hz IMU, one packet per 5 ms tick, stamped on that tick (the loop wakes every ~2 ms).
        let imu_due = (elapsed * 200.0) as u64;
        if running {
            let offset = t0.elapsed().as_secs_f64() - elapsed; // stream start on the t0 clock
            for j in imu_sent.max(imu_due.saturating_sub(10))..imu_due {
                let te = j as f64 / 200.0;
                let w = (te * 2.0).sin() as f32;
                let ts_j = ((te + offset) * 1e9) as u64;
                let _ = out.send_to(&p::build_imu_packet([0.002 * w, -0.001, 0.0005 + rot], [0.01 * w, -0.005, 1.0], ts_j), imu_dest);
            }
        }
        imu_sent = imu_due;
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scan_pattern_csv() {
        // rays chosen to hit walls (not the open roof or the doorway)
        let text = "Time/s,Azimuth/deg,Zenith/deg\n0.000000,10.0,90.0\n0.000005,90.0,80.0\nbad,line\n0.000010,180.0,97.0\n";
        let pat = ScanPattern::parse(text).unwrap();
        assert_eq!(pat.len(), 3);
        assert!((pat.az[1] - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert!((pat.el[1] - 10f32.to_radians()).abs() < 1e-6);
        let (lo, hi) = pat.elevation_range_deg();
        assert!((lo + 7.0).abs() < 1e-4 && (hi - 10.0).abs() < 1e-4);
        assert!(pat.warning().is_none());
        assert!(ScanPattern::parse("0,0,150\n").unwrap().warning().is_some()); // elevation -60
        assert!(ScanPattern::parse("Time/s,Azimuth/deg,Zenith/deg\n").is_err());
        assert!(ScanPattern::load(std::path::Path::new("no/such/mid360.csv")).is_err());

        // the scene walks the table in order and wraps around
        let mut s = Scene::new(1).with_pattern(Some(Arc::new(pat)));
        let pts = s.next_points(6);
        let dir = |q: &RawPoint| (q.y as f32).atan2(q.x as f32).to_degrees();
        assert!((dir(&pts[0]) - 10.0).abs() < 1.0 && (dir(&pts[3]) - 10.0).abs() < 1.0, "{pts:?}");
        assert!((dir(&pts[1]) - 90.0).abs() < 1.0 && (dir(&pts[4]) - 90.0).abs() < 1.0);
    }

    #[test]
    fn fov_window_wraps() {
        let w = p::FovCfg { yaw_start: 300, yaw_stop: 30, pitch_start: 0, pitch_stop: 20 };
        let r = |d: f64| d.to_radians();
        assert!(in_fov(&w, r(350.0), r(10.0)) && in_fov(&w, r(-10.0), r(10.0)) && in_fov(&w, r(20.0), r(0.0)));
        assert!(!in_fov(&w, r(100.0), r(10.0)) && !in_fov(&w, r(0.0), r(25.0)));
    }

    #[test]
    fn rotation_off_keeps_old_scene() {
        let a = Scene::new(3).next_points(500);
        let b = Scene::new(3).with_rotation(0.0).next_points_at(500, 123.0, 5e-6);
        assert_eq!(a, b);
    }
}
