//! Talking to a lidar: discovery, parameter query/set, reboot, and status parsing.

use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::protocol::{self as p, DiagStatus, FovCfg, HostIpCfg, ImuSensorCfg, InstallAttitude, KeyValues, LidarIpCfg};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceError(pub String);

impl std::fmt::Display for DeviceError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for DeviceError {}

/// Where to send the discovery broadcast and which local address to listen on.
#[derive(Debug, Clone)]
pub struct DiscoverOptions {
    pub bind: Ipv4Addr,
    pub targets: Vec<SocketAddrV4>,
    pub timeout: Duration,
}

impl DiscoverOptions {
    /// Real network: limited broadcast plus the directed broadcast of each subnet we know about.
    pub fn network(extra_hosts: &[Ipv4Addr]) -> Self {
        let mut targets = vec![SocketAddrV4::new(Ipv4Addr::BROADCAST, p::DISCOVERY_PORT)];
        for h in extra_hosts {
            let o = h.octets();
            let b = SocketAddrV4::new(Ipv4Addr::new(o[0], o[1], o[2], 255), p::DISCOVERY_PORT);
            if !targets.contains(&b) {
                targets.push(b);
            }
        }
        Self { bind: Ipv4Addr::UNSPECIFIED, targets, timeout: Duration::from_millis(1500) }
    }
    /// The simulator on 127.0.0.1.
    pub fn loopback() -> Self {
        Self {
            bind: Ipv4Addr::LOCALHOST,
            targets: vec![SocketAddrV4::new(Ipv4Addr::LOCALHOST, p::DISCOVERY_PORT)],
            timeout: Duration::from_millis(500),
        }
    }
}

/// Broadcast 0x0000 and collect ACKs. The lidar answers by broadcast, so this also
/// finds lidars on another subnet.
pub fn discover(opts: &DiscoverOptions) -> Result<Vec<p::DiscoveryInfo>, DeviceError> {
    let sock = UdpSocket::bind((opts.bind, p::DISCOVERY_PORT))
        .or_else(|_| UdpSocket::bind((opts.bind, 0))) // port taken: broadcast replies may still reach us
        .map_err(|e| DeviceError(format!("탐색 소켓을 열 수 없습니다: {e}")))?;
    sock.set_broadcast(true).ok();
    sock.set_read_timeout(Some(Duration::from_millis(50))).ok();
    let req = p::request(p::CMD_DISCOVERY, &[], 1);
    for t in &opts.targets {
        let _ = sock.send_to(&req, t);
    }
    let mut found: Vec<p::DiscoveryInfo> = Vec::new();
    let end = Instant::now() + opts.timeout;
    let mut buf = [0u8; 2048];
    while Instant::now() < end {
        let Ok((n, _)) = sock.recv_from(&mut buf) else { continue };
        let Ok(f) = p::parse_frame(&buf[..n], true) else { continue };
        if f.cmd_id == p::CMD_DISCOVERY && f.cmd_type == p::CMD_TYPE_ACK {
            if let Ok(info) = p::decode_discovery_ack(&f.data) {
                if !found.iter().any(|d| d.sn == info.sn) {
                    found.push(info);
                }
            }
        }
    }
    Ok(found)
}

/// Everything the status panel shows, filled from a push message or a query.
#[derive(Debug, Clone, Default)]
pub struct DeviceStatus {
    pub sn: String,
    pub product: String,
    pub firmware: String,
    pub lidar_ip: Option<LidarIpCfg>,
    pub point_host: Option<HostIpCfg>,
    pub imu_host: Option<HostIpCfg>,
    pub state_host: Option<HostIpCfg>,
    pub work_state: Option<u8>,
    pub work_mode: Option<u8>,
    pub pcl_data_type: Option<u8>,
    pub imu_enabled: Option<bool>,
    /// SDK2 types this as int32 with no documented unit. A Mid-360 reported 6164;
    /// 0.01 degC (61.6 degC core) is the plausible reading, so the UI marks it as estimated.
    pub core_temp_c: Option<f32>,
}

impl DeviceStatus {
    pub fn update(&mut self, kv: &KeyValues) -> &mut Self {
        for (k, v) in kv {
            match *k {
                p::KEY_SN => self.sn = p::cstr(v),
                p::KEY_PRODUCT_INFO => self.product = p::cstr(v),
                p::KEY_VERSION_APP => self.firmware = p::version_str(v),
                p::KEY_LIDAR_IPCFG => self.lidar_ip = LidarIpCfg::decode(v),
                p::KEY_POINT_HOST => self.point_host = HostIpCfg::decode(v),
                p::KEY_IMU_HOST => self.imu_host = HostIpCfg::decode(v),
                p::KEY_STATE_INFO_HOST => self.state_host = HostIpCfg::decode(v),
                p::KEY_CUR_WORK_STATE if !v.is_empty() => self.work_state = Some(v[0]),
                p::KEY_WORK_MODE if !v.is_empty() => self.work_mode = Some(v[0]),
                p::KEY_PCL_DATA_TYPE if !v.is_empty() => self.pcl_data_type = Some(v[0]),
                p::KEY_IMU_DATA_EN if !v.is_empty() => self.imu_enabled = Some(v[0] != 0),
                p::KEY_CORE_TEMP if v.len() >= 4 => self.core_temp_c = Some(p::i32le(v, 0) as f32 / 100.0),
                _ => {}
            }
        }
        self
    }

    pub fn work_state_text(&self) -> String {
        self.work_state.map(p::work_state_text).unwrap_or_else(|| "-".into())
    }

    /// "Mid-360" out of "DevType:Mid-360 FmType:App ..."
    pub fn model(&self) -> String {
        self.product.split_whitespace().next().unwrap_or("").trim_start_matches("DevType:").to_string()
    }
}

pub const STATUS_KEYS: &[u16] = &[
    p::KEY_PCL_DATA_TYPE,
    p::KEY_LIDAR_IPCFG,
    p::KEY_STATE_INFO_HOST,
    p::KEY_POINT_HOST,
    p::KEY_IMU_HOST,
    p::KEY_WORK_MODE,
    p::KEY_IMU_DATA_EN,
    p::KEY_SN,
    p::KEY_PRODUCT_INFO,
    p::KEY_VERSION_APP,
    p::KEY_CUR_WORK_STATE,
    p::KEY_CORE_TEMP,
];

/// Settings and diagnostics beyond the basic status (F1). Queried apart from STATUS_KEYS, so
/// a firmware that refuses one of these keys never breaks the status panel.
pub const EXT_KEYS: &[u16] = &[
    p::KEY_INSTALL_ATTITUDE,
    p::KEY_FOV_CFG0,
    p::KEY_FOV_CFG1,
    p::KEY_FOV_CFG_EN,
    p::KEY_DETECT_MODE,
    p::KEY_TIME_FILTER,
    p::KEY_IMU_SENSOR_CFG,
    p::KEY_TIME_SYNC_TYPE,
    p::KEY_TIME_OFFSET,
    p::KEY_DIAG_STATUS,
    p::KEY_HMS_CODE,
];

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ExtSettings {
    pub install: Option<InstallAttitude>,
    pub fov: [Option<FovCfg>; 2],
    pub fov_en: Option<u8>,
    pub detect_mode: Option<u8>,
    pub time_filter: Option<u8>,
    pub imu_cfg: Option<ImuSensorCfg>,
    pub time_sync_type: Option<u8>,
    pub time_offset_ns: Option<i64>,
    pub diag: Option<DiagStatus>,
    pub hms: Option<Vec<u32>>,
    /// Keys the lidar left out of its answers.
    pub missing: Vec<u16>,
}

pub fn detect_mode_text(m: u8) -> String {
    match m {
        0 => "보통".into(),
        1 => "민감".into(),
        other => format!("0x{other:02X}"),
    }
}

impl ExtSettings {
    pub fn update(&mut self, kv: &KeyValues) -> &mut Self {
        for (k, v) in kv {
            match *k {
                p::KEY_INSTALL_ATTITUDE => self.install = InstallAttitude::decode(v),
                p::KEY_FOV_CFG0 => self.fov[0] = FovCfg::decode(v),
                p::KEY_FOV_CFG1 => self.fov[1] = FovCfg::decode(v),
                p::KEY_FOV_CFG_EN if !v.is_empty() => self.fov_en = Some(v[0]),
                p::KEY_DETECT_MODE if !v.is_empty() => self.detect_mode = Some(v[0]),
                p::KEY_TIME_FILTER if !v.is_empty() => self.time_filter = Some(v[0]),
                p::KEY_IMU_SENSOR_CFG => self.imu_cfg = ImuSensorCfg::decode(v),
                p::KEY_TIME_SYNC_TYPE if !v.is_empty() => self.time_sync_type = Some(v[0]),
                p::KEY_TIME_OFFSET if v.len() >= 8 => self.time_offset_ns = Some(p::u64le(v, 0) as i64),
                p::KEY_DIAG_STATUS if v.len() >= 2 => self.diag = Some(DiagStatus(p::u16le(v, 0))),
                p::KEY_HMS_CODE => self.hms = Some(p::hms_codes(v)),
                _ => {}
            }
        }
        self
    }

    fn has(&self, key: u16) -> bool {
        match key {
            p::KEY_INSTALL_ATTITUDE => self.install.is_some(),
            p::KEY_FOV_CFG0 => self.fov[0].is_some(),
            p::KEY_FOV_CFG1 => self.fov[1].is_some(),
            p::KEY_FOV_CFG_EN => self.fov_en.is_some(),
            p::KEY_DETECT_MODE => self.detect_mode.is_some(),
            p::KEY_TIME_FILTER => self.time_filter.is_some(),
            p::KEY_IMU_SENSOR_CFG => self.imu_cfg.is_some(),
            p::KEY_TIME_SYNC_TYPE => self.time_sync_type.is_some(),
            p::KEY_TIME_OFFSET => self.time_offset_ns.is_some(),
            p::KEY_DIAG_STATUS => self.diag.is_some(),
            p::KEY_HMS_CODE => self.hms.is_some(),
            _ => false,
        }
    }

    /// The writable keys whose value in `new` differs from `self`, each with a line for the
    /// confirmation dialog. A key `self` does not know (None) is written when `new` has it.
    pub fn changes(&self, new: &ExtSettings) -> Vec<(u16, Vec<u8>, String)> {
        let mut out = Vec::new();
        let opt = |o: Option<String>| o.unwrap_or_else(|| "?".into());
        if let Some(n) = new.install.filter(|n| self.install != Some(*n)) {
            let f = |a: InstallAttitude| format!("roll {} pitch {} yaw {}°, x {} y {} z {} mm", a.roll_deg, a.pitch_deg, a.yaw_deg, a.x_mm, a.y_mm, a.z_mm);
            out.push((p::KEY_INSTALL_ATTITUDE, n.encode(), format!("설치 자세: {} → {}", opt(self.install.map(f)), f(n))));
        }
        for i in 0..2 {
            if let Some(n) = new.fov[i].filter(|n| self.fov[i] != Some(*n)) {
                let f = |c: FovCfg| format!("yaw {}~{}°, pitch {}~{}°", c.yaw_start, c.yaw_stop, c.pitch_start, c.pitch_stop);
                out.push((if i == 0 { p::KEY_FOV_CFG0 } else { p::KEY_FOV_CFG1 }, n.encode(), format!("FOV 영역 {i}: {} → {}", opt(self.fov[i].map(f)), f(n))));
            }
        }
        if let Some(n) = new.fov_en.filter(|n| self.fov_en != Some(*n)) {
            let f = |e: u8| format!("영역0 {}, 영역1 {}", if e & 1 != 0 { "켬" } else { "끔" }, if e & 2 != 0 { "켬" } else { "끔" });
            out.push((p::KEY_FOV_CFG_EN, vec![n], format!("FOV 사용: {} → {}", opt(self.fov_en.map(f)), f(n))));
        }
        if let Some(n) = new.detect_mode.filter(|n| self.detect_mode != Some(*n)) {
            out.push((p::KEY_DETECT_MODE, vec![n], format!("감지 모드: {} → {}", opt(self.detect_mode.map(detect_mode_text)), detect_mode_text(n))));
        }
        if let Some(n) = new.time_filter.filter(|n| self.time_filter != Some(*n)) {
            let f = |v: u8| if v == 0 { "끔".to_string() } else { "켬".to_string() };
            out.push((p::KEY_TIME_FILTER, vec![n], format!("GPS 시간 역행 거르기: {} → {}", opt(self.time_filter.map(f)), f(n))));
        }
        if let Some(n) = new.imu_cfg.filter(|n| self.imu_cfg != Some(*n)) {
            let f = |c: ImuSensorCfg| {
                let g = |list: &[&str], i: u8| list.get(i as usize).copied().unwrap_or("?").to_string();
                format!("{}, {}, {}", g(&p::IMU_RATES, c.rate), g(&p::IMU_ACCEL_RANGES, c.accel_range), g(&p::IMU_GYRO_RANGES, c.gyro_range))
            };
            out.push((p::KEY_IMU_SENSOR_CFG, n.encode(), format!("IMU 설정: {} → {}", opt(self.imu_cfg.map(f)), f(n))));
        }
        out
    }
}

/// Request/response over the command channel (lidar UDP 56100). Safe to share between threads.
pub struct ControlClient {
    sock: UdpSocket,
    addr: SocketAddrV4,
    timeout: Duration,
    retries: u32,
    seq: Mutex<u32>,
}

impl ControlClient {
    pub fn new(lidar_ip: Ipv4Addr, host_ip: Ipv4Addr) -> std::io::Result<Self> {
        let sock = UdpSocket::bind((host_ip, p::HOST_CMD_PORT)).or_else(|_| UdpSocket::bind((host_ip, 0)))?;
        sock.set_read_timeout(Some(Duration::from_millis(100)))?;
        Ok(Self {
            sock,
            addr: SocketAddrV4::new(lidar_ip, p::LIDAR_CMD_PORT),
            timeout: Duration::from_secs(1),
            retries: 2,
            seq: Mutex::new(100),
        })
    }

    pub fn with_timeout(mut self, timeout: Duration, retries: u32) -> Self {
        self.timeout = timeout;
        self.retries = retries;
        self
    }

    pub fn lidar_ip(&self) -> Ipv4Addr {
        *self.addr.ip()
    }

    pub fn request(&self, cmd_id: u16, data: &[u8]) -> Result<Vec<u8>, DeviceError> {
        let mut seq_guard = self.seq.lock().unwrap(); // one request at a time
        let mut buf = [0u8; 2048];
        for _ in 0..=self.retries {
            *seq_guard = seq_guard.wrapping_add(1);
            let seq = *seq_guard;
            self.sock
                .send_to(&p::request(cmd_id, data, seq), self.addr)
                .map_err(|e| DeviceError(format!("명령 전송 실패: {e}")))?;
            let end = Instant::now() + self.timeout;
            while Instant::now() < end {
                let n = match self.sock.recv_from(&mut buf) {
                    Ok((n, _)) => n,
                    // Windows reports an earlier ICMP "port unreachable" as ConnectionReset on the next recv.
                    Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::ConnectionReset) => continue,
                    Err(e) => return Err(DeviceError(format!("수신 오류: {e}"))),
                };
                let Ok(f) = p::parse_frame(&buf[..n], true) else { continue };
                if f.cmd_id == cmd_id && f.cmd_type == p::CMD_TYPE_ACK && f.seq == seq {
                    return Ok(f.data);
                }
            }
        }
        Err(DeviceError(format!("라이다 {}가 응답하지 않습니다 (명령 0x{cmd_id:04X})", self.addr.ip())))
    }

    pub fn query(&self, keys: &[u16]) -> Result<KeyValues, DeviceError> {
        let (ret, kv) = self.query_raw(keys)?;
        if ret != 0 {
            return Err(DeviceError(format!("조회 실패: {}", p::ret_code_text(ret))));
        }
        Ok(kv)
    }

    /// Return code and whatever values came back. Errs only when there is no answer.
    pub fn query_raw(&self, keys: &[u16]) -> Result<(u8, KeyValues), DeviceError> {
        let ack = self.request(p::CMD_QUERY_PARAM, &p::encode_query(keys))?;
        p::decode_query_ack(&ack).map_err(|e| DeviceError(e.0))
    }

    /// All EXT_KEYS. When the lidar rejects the whole list, asks one key at a time.
    pub fn query_extended(&self) -> Result<ExtSettings, DeviceError> {
        let mut ext = ExtSettings::default();
        let (ret, kv) = self.query_raw(EXT_KEYS)?;
        ext.update(&kv);
        if ret != 0 {
            let missing: Vec<u16> = EXT_KEYS.iter().copied().filter(|&k| !ext.has(k)).collect();
            for k in missing {
                if let Ok((0, kv)) = self.query_raw(&[k]) {
                    ext.update(&kv);
                }
            }
        }
        ext.missing = EXT_KEYS.iter().copied().filter(|&k| !ext.has(k)).collect();
        Ok(ext)
    }

    pub fn status(&self) -> Result<DeviceStatus, DeviceError> {
        let mut st = DeviceStatus::default();
        st.update(&self.query(STATUS_KEYS)?);
        Ok(st)
    }

    pub fn set_params(&self, items: &[(u16, Vec<u8>)]) -> Result<(), DeviceError> {
        let ack = self.request(p::CMD_SET_PARAM, &p::encode_kv(items))?;
        let (ret, key) = p::decode_set_ack(&ack).map_err(|e| DeviceError(e.0))?;
        if ret != 0 {
            return Err(DeviceError(format!("설정 실패: {} (키 0x{key:04X})", p::ret_code_text(ret))));
        }
        Ok(())
    }

    pub fn set_work_mode(&self, mode: u8) -> Result<(), DeviceError> {
        self.set_params(&[(p::KEY_WORK_MODE, vec![mode])])
    }

    /// Takes effect after reboot. The caller must have confirmed with the user.
    pub fn set_lidar_ip(&self, cfg: &LidarIpCfg) -> Result<(), DeviceError> {
        self.set_params(&[(p::KEY_LIDAR_IPCFG, cfg.encode())])
    }

    /// Point cloud / IMU / state push destination.
    pub fn set_host_ip(&self, host: Ipv4Addr) -> Result<(), DeviceError> {
        self.set_params(&[
            (p::KEY_STATE_INFO_HOST, HostIpCfg { ip: host, host_port: p::HOST_PUSH_PORT, lidar_port: p::LIDAR_PUSH_PORT }.encode()),
            (p::KEY_POINT_HOST, HostIpCfg { ip: host, host_port: p::HOST_POINT_PORT, lidar_port: p::LIDAR_POINT_PORT }.encode()),
            (p::KEY_IMU_HOST, HostIpCfg { ip: host, host_port: p::HOST_IMU_PORT, lidar_port: p::LIDAR_IMU_PORT }.encode()),
        ])
    }

    pub fn reboot(&self, delay_ms: u16) -> Result<(), DeviceError> {
        let ack = self.request(p::CMD_REBOOT, &delay_ms.to_le_bytes())?;
        match ack.first() {
            Some(0) | None => Ok(()),
            Some(&r) => Err(DeviceError(format!("재부팅 실패: {}", p::ret_code_text(r)))),
        }
    }
}
