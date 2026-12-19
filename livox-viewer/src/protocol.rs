//! Livox SDK2 / Mid-360 wire protocol: command frames, parameter keys, data packets.
//!
//! Pure functions only (no sockets). Sources: Mid-360 communication protocol (livox-wiki-en),
//! Livox-SDK2 `include/livox_lidar_def.h`, and packets captured from a real Mid-360
//! (firmware 13.18.0221) on 2026-12-02.

use std::fmt;
use std::net::Ipv4Addr;

// ------------------------------------------------------------------ ports
pub const DISCOVERY_PORT: u16 = 56000;
pub const LIDAR_CMD_PORT: u16 = 56100;
pub const LIDAR_PUSH_PORT: u16 = 56200;
pub const LIDAR_POINT_PORT: u16 = 56300;
pub const LIDAR_IMU_PORT: u16 = 56400;
pub const HOST_CMD_PORT: u16 = 56101;
pub const HOST_PUSH_PORT: u16 = 56201;
pub const HOST_POINT_PORT: u16 = 56301;
pub const HOST_IMU_PORT: u16 = 56401;

// ------------------------------------------------------------------ commands
pub const CMD_DISCOVERY: u16 = 0x0000;
pub const CMD_SET_PARAM: u16 = 0x0100;
pub const CMD_QUERY_PARAM: u16 = 0x0101;
pub const CMD_PUSH: u16 = 0x0102;
pub const CMD_REBOOT: u16 = 0x0200;

pub const CMD_TYPE_REQ: u8 = 0;
pub const CMD_TYPE_ACK: u8 = 1;
pub const SENDER_HOST: u8 = 0;
pub const SENDER_LIDAR: u8 = 1;

// ------------------------------------------------------------------ parameter keys
pub const KEY_PCL_DATA_TYPE: u16 = 0x0000;
pub const KEY_PATTERN_MODE: u16 = 0x0001;
pub const KEY_LIDAR_IPCFG: u16 = 0x0004;
pub const KEY_STATE_INFO_HOST: u16 = 0x0005;
pub const KEY_POINT_HOST: u16 = 0x0006;
pub const KEY_IMU_HOST: u16 = 0x0007;
pub const KEY_WORK_MODE: u16 = 0x001A;
pub const KEY_IMU_DATA_EN: u16 = 0x001C;
pub const KEY_SN: u16 = 0x8000;
pub const KEY_PRODUCT_INFO: u16 = 0x8001;
pub const KEY_VERSION_APP: u16 = 0x8002;
pub const KEY_VERSION_LOADER: u16 = 0x8003;
pub const KEY_VERSION_HARDWARE: u16 = 0x8004;
pub const KEY_MAC: u16 = 0x8005;
pub const KEY_CUR_WORK_STATE: u16 = 0x8006;
pub const KEY_CORE_TEMP: u16 = 0x8007;
pub const KEY_POWERUP_CNT: u16 = 0x8008;
// Settings and diagnostics added in the 2026-12 extension (Mid-360 protocol key table).
pub const KEY_INSTALL_ATTITUDE: u16 = 0x0012;
pub const KEY_FOV_CFG0: u16 = 0x0015;
pub const KEY_FOV_CFG1: u16 = 0x0016;
pub const KEY_FOV_CFG_EN: u16 = 0x0017;
pub const KEY_DETECT_MODE: u16 = 0x0018;
pub const KEY_TIME_FILTER: u16 = 0x0026;
pub const KEY_IMU_SENSOR_CFG: u16 = 0x002B;
pub const KEY_TIME_OFFSET: u16 = 0x800B;
pub const KEY_TIME_SYNC_TYPE: u16 = 0x800C;
pub const KEY_DIAG_STATUS: u16 = 0x800E;
pub const KEY_HMS_CODE: u16 = 0x8011;

pub const WORK_MODE_SAMPLING: u8 = 0x01;
pub const WORK_MODE_IDLE: u8 = 0x02;

pub fn work_state_text(s: u8) -> String {
    match s {
        0x01 => "측정 중".into(),
        0x02 => "대기".into(),
        0x03 => "절전".into(),
        0x04 => "오류".into(),
        0x05 => "자가 점검".into(),
        0x06 => "모터 기동".into(),
        0x07 => "모터 정지".into(),
        0x08 => "펌웨어 갱신".into(),
        0x09 => "준비".into(),
        other => format!("0x{other:02X}"),
    }
}

pub fn ret_code_text(r: u8) -> String {
    match r {
        0x00 => "성공".into(),
        0x01 => "실패".into(),
        0x02 => "현재 상태에서 허용되지 않음".into(),
        0x03 => "범위 밖".into(),
        0x20 => "지원하지 않는 설정".into(),
        0x21 => "재부팅 필요".into(),
        0x22 => "읽기 전용".into(),
        0x23 => "길이 오류".into(),
        0x24 => "키 개수 불일치".into(),
        other => format!("0x{other:02X}"),
    }
}

pub fn dev_type_name(t: u8) -> String {
    match t {
        9 => "Mid-360".into(),
        10 => "HAP(industrial)".into(),
        15 => "HAP".into(),
        35 => "Mid-360S".into(),
        40 => "Avia 2".into(),
        41 => "Mid-360L".into(),
        other => format!("type {other}"),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProtocolError(pub String);

impl fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for ProtocolError {}

fn perr<T>(msg: impl Into<String>) -> Result<T, ProtocolError> {
    Err(ProtocolError(msg.into()))
}

// ------------------------------------------------------------------ little-endian helpers
#[inline]
pub fn u16le(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
#[inline]
pub fn u32le(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
#[inline]
pub fn i32le(b: &[u8], o: usize) -> i32 {
    i32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
#[inline]
pub fn i16le(b: &[u8], o: usize) -> i16 {
    i16::from_le_bytes([b[o], b[o + 1]])
}
#[inline]
pub fn u64le(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}
#[inline]
pub fn f32le(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}

// ------------------------------------------------------------------ CRC
const fn crc16_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut j = 0;
        while j < 8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}
static CRC16_TABLE: [u16; 256] = crc16_table();

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc = (crc << 8) ^ CRC16_TABLE[(((crc >> 8) as u8) ^ b) as usize];
    }
    crc
}

/// Standard reflected CRC-32.
pub fn crc32(data: &[u8]) -> u32 {
    crc32fast::hash(data)
}

// ------------------------------------------------------------------ command frames
pub const HEADER_LEN: usize = 24;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub seq: u32,
    pub cmd_id: u16,
    pub cmd_type: u8,
    pub sender: u8,
    pub data: Vec<u8>,
}

pub fn build_frame(cmd_id: u16, data: &[u8], seq: u32, cmd_type: u8, sender: u8) -> Vec<u8> {
    let length = HEADER_LEN + data.len();
    assert!(length <= 1400, "frame too long: {length}");
    let mut p = Vec::with_capacity(length);
    p.push(0xAA);
    p.push(0);
    p.extend_from_slice(&(length as u16).to_le_bytes());
    p.extend_from_slice(&seq.to_le_bytes());
    p.extend_from_slice(&cmd_id.to_le_bytes());
    p.push(cmd_type);
    p.push(sender);
    p.extend_from_slice(&[0u8; 6]);
    let c16 = crc16(&p[..18]);
    p.extend_from_slice(&c16.to_le_bytes());
    let c32 = if data.is_empty() { 0 } else { crc32(data) };
    p.extend_from_slice(&c32.to_le_bytes());
    p.extend_from_slice(data);
    p
}

/// A host request frame.
pub fn request(cmd_id: u16, data: &[u8], seq: u32) -> Vec<u8> {
    build_frame(cmd_id, data, seq, CMD_TYPE_REQ, SENDER_HOST)
}

pub fn parse_frame(pkt: &[u8], check_crc: bool) -> Result<Frame, ProtocolError> {
    if pkt.len() < HEADER_LEN {
        return perr("short frame");
    }
    if pkt[0] != 0xAA {
        return perr("bad sof");
    }
    let length = u16le(pkt, 2) as usize;
    if length < HEADER_LEN || length > pkt.len() {
        return perr(format!("bad length {length} (packet {})", pkt.len()));
    }
    let data = &pkt[HEADER_LEN..length];
    if check_crc {
        if u16le(pkt, 18) != crc16(&pkt[..18]) {
            return perr("header crc mismatch");
        }
        if !data.is_empty() && u32le(pkt, 20) != crc32(data) {
            return perr("data crc mismatch");
        }
    }
    Ok(Frame {
        seq: u32le(pkt, 4),
        cmd_id: u16le(pkt, 8),
        cmd_type: pkt[10],
        sender: pkt[11],
        data: data.to_vec(),
    })
}

// ------------------------------------------------------------------ key/value lists
pub type KeyValues = Vec<(u16, Vec<u8>)>;

pub fn kv_get(kv: &KeyValues, key: u16) -> Option<&[u8]> {
    kv.iter().find(|(k, _)| *k == key).map(|(_, v)| v.as_slice())
}

/// key_num(2) rsvd(2) + [key(2) len(2) value]... (set request and push payload)
pub fn encode_kv(items: &[(u16, Vec<u8>)]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&(items.len() as u16).to_le_bytes());
    out.extend_from_slice(&[0, 0]);
    for (k, v) in items {
        out.extend_from_slice(&k.to_le_bytes());
        out.extend_from_slice(&(v.len() as u16).to_le_bytes());
        out.extend_from_slice(v);
    }
    out
}

pub fn decode_kv_list(data: &[u8], mut off: usize, count: usize) -> Result<KeyValues, ProtocolError> {
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        if off + 4 > data.len() {
            return perr("truncated key/value list");
        }
        let key = u16le(data, off);
        let len = u16le(data, off + 2) as usize;
        off += 4;
        if off + len > data.len() {
            return perr("truncated value");
        }
        out.push((key, data[off..off + len].to_vec()));
        off += len;
    }
    Ok(out)
}

pub fn encode_query(keys: &[u16]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&(keys.len() as u16).to_le_bytes());
    out.extend_from_slice(&[0, 0]);
    for k in keys {
        out.extend_from_slice(&k.to_le_bytes());
    }
    out
}

pub fn decode_query_request(data: &[u8]) -> Result<Vec<u16>, ProtocolError> {
    if data.len() < 4 {
        return perr("short query");
    }
    let n = u16le(data, 0) as usize;
    if data.len() < 4 + 2 * n {
        return perr("truncated query");
    }
    Ok((0..n).map(|i| u16le(data, 4 + 2 * i)).collect())
}

/// ACK of 0x0101: ret_code(1) key_num(2) then key/value list.
pub fn decode_query_ack(data: &[u8]) -> Result<(u8, KeyValues), ProtocolError> {
    if data.len() < 3 {
        return perr("short query ack");
    }
    let n = u16le(data, 1) as usize;
    Ok((data[0], decode_kv_list(data, 3, n)?))
}

pub fn encode_query_ack(ret: u8, kv: &[(u16, Vec<u8>)]) -> Vec<u8> {
    let mut out = vec![ret];
    out.extend_from_slice(&(kv.len() as u16).to_le_bytes());
    for (k, v) in kv {
        out.extend_from_slice(&k.to_le_bytes());
        out.extend_from_slice(&(v.len() as u16).to_le_bytes());
        out.extend_from_slice(v);
    }
    out
}

/// ACK of 0x0100: ret_code(1) error_key(2).
pub fn decode_set_ack(data: &[u8]) -> Result<(u8, u16), ProtocolError> {
    if data.is_empty() {
        return perr("short set ack");
    }
    let key = if data.len() >= 3 { u16le(data, 1) } else { 0 };
    Ok((data[0], key))
}

/// Payload of 0x0102 push and of 0x0100 set: key_num(2) rsvd(2) then key/value list.
pub fn decode_push(data: &[u8]) -> Result<KeyValues, ProtocolError> {
    if data.len() < 4 {
        return perr("short push");
    }
    decode_kv_list(data, 4, u16le(data, 0) as usize)
}

// ------------------------------------------------------------------ typed values
pub fn ip_from(b: &[u8]) -> Ipv4Addr {
    Ipv4Addr::new(b[0], b[1], b[2], b[3])
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LidarIpCfg {
    pub ip: Ipv4Addr,
    pub mask: Ipv4Addr,
    pub gateway: Ipv4Addr,
}

impl LidarIpCfg {
    pub fn encode(&self) -> Vec<u8> {
        [self.ip.octets(), self.mask.octets(), self.gateway.octets()].concat()
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() >= 12).then(|| Self { ip: ip_from(&b[0..]), mask: ip_from(&b[4..]), gateway: ip_from(&b[8..]) })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostIpCfg {
    pub ip: Ipv4Addr,
    pub host_port: u16,
    pub lidar_port: u16,
}

impl HostIpCfg {
    pub fn encode(&self) -> Vec<u8> {
        let mut v = self.ip.octets().to_vec();
        v.extend_from_slice(&self.host_port.to_le_bytes());
        v.extend_from_slice(&self.lidar_port.to_le_bytes());
        v
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() >= 8).then(|| Self { ip: ip_from(b), host_port: u16le(b, 4), lidar_port: u16le(b, 6) })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiscoveryInfo {
    pub dev_type: u8,
    pub sn: String,
    pub ip: Ipv4Addr,
    pub cmd_port: u16,
}

impl DiscoveryInfo {
    pub fn model(&self) -> String {
        dev_type_name(self.dev_type)
    }
}

pub fn encode_discovery_ack(info: &DiscoveryInfo) -> Vec<u8> {
    let mut out = vec![0, info.dev_type];
    let mut sn = info.sn.as_bytes().to_vec();
    sn.resize(16, 0);
    out.extend_from_slice(&sn[..16]);
    out.extend_from_slice(&info.ip.octets());
    out.extend_from_slice(&info.cmd_port.to_le_bytes());
    out
}

pub fn decode_discovery_ack(data: &[u8]) -> Result<DiscoveryInfo, ProtocolError> {
    if data.len() < 24 {
        return perr("short discovery ack");
    }
    Ok(DiscoveryInfo { dev_type: data[1], sn: cstr(&data[2..18]), ip: ip_from(&data[18..]), cmd_port: u16le(data, 22) })
}

/// 0x0012: where the lidar sits on the user's machine. The lidar only stores it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct InstallAttitude {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub x_mm: i32,
    pub y_mm: i32,
    pub z_mm: i32,
}

impl InstallAttitude {
    pub const LEN: usize = 24;
    pub fn encode(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(Self::LEN);
        for f in [self.roll_deg, self.pitch_deg, self.yaw_deg] {
            v.extend_from_slice(&f.to_le_bytes());
        }
        for i in [self.x_mm, self.y_mm, self.z_mm] {
            v.extend_from_slice(&i.to_le_bytes());
        }
        v
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() >= Self::LEN).then(|| Self {
            roll_deg: f32le(b, 0),
            pitch_deg: f32le(b, 4),
            yaw_deg: f32le(b, 8),
            x_mm: i32le(b, 12),
            y_mm: i32le(b, 16),
            z_mm: i32le(b, 20),
        })
    }
    pub fn is_identity(&self) -> bool {
        *self == Self::default()
    }
    /// R = Rz(yaw) * Ry(pitch) * Rx(roll), row-major (same convention as LVX2 extrinsics).
    pub fn rotation(&self) -> [[f32; 3]; 3] {
        rpy_matrix(self.roll_deg, self.pitch_deg, self.yaw_deg)
    }
    /// Lidar frame -> machine frame, metres.
    pub fn transform(&self, pts: &mut [[f32; 3]]) {
        let r = self.rotation();
        let t = [self.x_mm as f32 * 1e-3, self.y_mm as f32 * 1e-3, self.z_mm as f32 * 1e-3];
        for p in pts {
            *p = [0, 1, 2].map(|i| r[i][0] * p[0] + r[i][1] * p[1] + r[i][2] * p[2] + t[i]);
        }
    }
}

/// R = Rz(yaw) * Ry(pitch) * Rx(roll), angles in degrees, row-major.
pub fn rpy_matrix(roll_deg: f32, pitch_deg: f32, yaw_deg: f32) -> [[f32; 3]; 3] {
    let [r, pch, y] = [roll_deg, pitch_deg, yaw_deg].map(f32::to_radians);
    let (sr, cr, sp, cp, sy, cy) = (r.sin(), r.cos(), pch.sin(), pch.cos(), y.sin(), y.cos());
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// 0x0015 / 0x0016: one FOV window, whole degrees. Points outside come back with depth 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FovCfg {
    pub yaw_start: i32,
    pub yaw_stop: i32,
    pub pitch_start: i32,
    pub pitch_stop: i32,
}

/// The factory value of both windows on a Mid-360: yaw 0..0 (an empty window, harmless while
/// its fov_cfg_en bit is off), pitch -7..52. Seen on fw 13.18.0221 (yaw) and reported for
/// 13.18.0244 (both).
impl Default for FovCfg {
    fn default() -> Self {
        Self { yaw_start: 0, yaw_stop: 0, pitch_start: -7, pitch_stop: 52 }
    }
}

impl FovCfg {
    pub const LEN: usize = 20;
    pub fn encode(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(Self::LEN);
        for i in [self.yaw_start, self.yaw_stop, self.pitch_start, self.pitch_stop, 0] {
            v.extend_from_slice(&i.to_le_bytes());
        }
        v
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() >= 16).then(|| Self { yaw_start: i32le(b, 0), yaw_stop: i32le(b, 4), pitch_start: i32le(b, 8), pitch_stop: i32le(b, 12) })
    }
    /// The ranges the protocol allows: yaw [0, 360), pitch (-10, 60). The device does not wrap
    /// yaw past 360 (a reversed window is refused with 0x03) and an equal start and stop keeps
    /// no points, so start must be below stop; cover 300..60 with two windows.
    pub fn validate(&self) -> Result<(), String> {
        let yaw_ok = |v: i32| (0..360).contains(&v);
        let pitch_ok = |v: i32| v > -10 && v < 60;
        if !yaw_ok(self.yaw_start) || !yaw_ok(self.yaw_stop) {
            return Err("yaw는 0 이상 360 미만이어야 합니다".into());
        }
        if self.yaw_start >= self.yaw_stop {
            return Err("yaw는 시작이 끝보다 작아야 합니다 (0°를 넘어 감는 영역은 영역 두 개로 나누세요. 시작과 끝이 같으면 점이 모두 사라집니다)".into());
        }
        if !pitch_ok(self.pitch_start) || !pitch_ok(self.pitch_stop) || self.pitch_start >= self.pitch_stop {
            return Err("pitch는 -10 초과 60 미만이고 시작이 끝보다 작아야 합니다".into());
        }
        Ok(())
    }
}

/// 0x002B: IMU output rate and ranges, as option indices.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImuSensorCfg {
    pub rate: u8,
    pub accel_range: u8,
    pub gyro_range: u8,
}

pub const IMU_RATES: [&str; 4] = ["200 Hz", "500 Hz", "100 Hz", "50 Hz"];
pub const IMU_ACCEL_RANGES: [&str; 4] = ["±4 g", "±8 g", "±16 g", "±32 g"];
pub const IMU_GYRO_RANGES: [&str; 8] = ["±2000 dps", "±1000 dps", "±500 dps", "±250 dps", "±125 dps", "±62.5 dps", "±31.25 dps", "±15.625 dps"];

impl ImuSensorCfg {
    pub fn encode(&self) -> Vec<u8> {
        vec![self.rate, self.accel_range, self.gyro_range]
    }
    pub fn decode(b: &[u8]) -> Option<Self> {
        (b.len() >= 3).then(|| Self { rate: b[0], accel_range: b[1], gyro_range: b[2] })
    }
    pub fn valid(&self) -> bool {
        (self.rate as usize) < IMU_RATES.len() && (self.accel_range as usize) < IMU_ACCEL_RANGES.len() && (self.gyro_range as usize) < IMU_GYRO_RANGES.len()
    }
}

/// 0x800E: a 4-bit level per module.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DiagStatus(pub u16);

pub const DIAG_MODULES: [&str; 4] = ["시스템", "스캔", "측거", "통신"];

impl DiagStatus {
    /// [system, scan, ranging, communication]
    pub fn levels(&self) -> [u8; 4] {
        [0, 1, 2, 3].map(|i| ((self.0 >> (4 * i)) & 0xF) as u8)
    }
    pub fn worst(&self) -> u8 {
        self.levels().into_iter().max().unwrap_or(0)
    }
}

pub fn diag_level_text(l: u8) -> &'static str {
    match l {
        0 => "정상",
        1 => "경고",
        2 => "오류",
        3 => "안전 오류",
        _ => "알 수 없음",
    }
}

pub fn time_sync_text(t: u8) -> String {
    match t {
        0 => "동기 없음".into(),
        1 => "PTP".into(),
        2 => "GPS".into(),
        other => format!("0x{other:02X}"),
    }
}

/// One HMS code in words: level (byte 0) and the meaning of its id (bytes 3..2), from the
/// Livox wiki "Mid-360 HMS code" table.
pub fn hms_text(code: u32) -> String {
    let level = match code & 0xFF {
        1 => "정보",
        2 => "경고",
        3 => "오류",
        4 => "치명",
        _ => "?",
    };
    let id = code >> 16;
    let what = match id {
        0x0102 | 0x0103 => "주변 온도가 높음",
        0x0104 => "창이 더러움, 점군 신뢰도 저하",
        0x0105 => "펌웨어 업그레이드 중 오류",
        0x0111 | 0x0112 => "내부 부품 온도 이상",
        0x0113 => "IMU 정지",
        0x0114 => "주변 온도 높음",
        0x0115 => "온도 한계 초과로 작동 정지",
        0x0116 => "외부 전압 이상",
        0x0117 => "라이다 파라미터 이상",
        0x0118 => "내부 부품 손상",
        0x0201 => "스캔 모듈 예열 중",
        0x0210..=0x0219 => "스캔 모듈 이상",
        0x021C => "스캔 모듈 코드 디스크 오염, 회전 속도 이상",
        0x0304 => "TIA DC 이상, 측거 점군 이상",
        0x0401 => "통신 링크가 끊겼다가 복구됨, 케이블·연결 확인",
        0x0402 => "PTP 시간 동기 중단 또는 시간 차 과다",
        0x0403 => "지원하지 않는 PTP 버전(1588-v2.1)",
        0x0404 => "PPS 시간 동기 이상",
        0x0405 => "시간 동기 예외 발생",
        0x0406 => "시간 동기 정확도 낮음",
        0x0407 => "GPS 신호 끊김으로 PPS 동기 실패",
        0x0408 => "PPS 신호 끊김으로 PPS 동기 실패",
        0x0409 => "GPS 신호 이상",
        0x040A => "PTP와 gPTP 신호가 함께 있음",
        _ => "설명 없음",
    };
    format!("{code:08X} {level}: {what}")
}

/// 0x8011: the non-zero diagnostic trouble codes.
pub fn hms_codes(b: &[u8]) -> Vec<u32> {
    b.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).filter(|&c| c != 0).collect()
}

/// NUL-terminated bytes to a string.
pub fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).into_owned()
}

/// Firmware version bytes, e.g. [13, 18, 2, 21] -> "13.18.0221".
pub fn version_str(b: &[u8]) -> String {
    if b.len() < 4 {
        return "?".into();
    }
    format!("{}.{:02}.{:02}{:02}", b[0], b[1], b[2], b[3])
}

// ------------------------------------------------------------------ point / IMU packets
pub const POINT_HEADER_LEN: usize = 36;
pub const DT_IMU: u8 = 0;
pub const DT_CART_HIGH: u8 = 1;
pub const DT_CART_LOW: u8 = 2;
pub const DT_SPHERICAL: u8 = 3;

/// Bytes per record for a data type.
pub fn record_size(data_type: u8) -> Option<usize> {
    match data_type {
        DT_IMU => Some(24),
        DT_CART_HIGH => Some(14),
        DT_CART_LOW => Some(8),
        DT_SPHERICAL => Some(10),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketHeader {
    pub version: u8,
    pub length: u16,
    pub time_interval: u16, // 0.1 us
    pub dot_num: u16,
    pub udp_cnt: u16,
    pub frame_cnt: u8,
    pub data_type: u8,
    pub time_type: u8,
    pub crc32: u32,
    pub timestamp: u64, // ns
}

pub fn parse_point_header(p: &[u8]) -> Result<PacketHeader, ProtocolError> {
    if p.len() < POINT_HEADER_LEN {
        return perr("short data packet");
    }
    Ok(PacketHeader {
        version: p[0],
        length: u16le(p, 1),
        time_interval: u16le(p, 3),
        dot_num: u16le(p, 5),
        udp_cnt: u16le(p, 7),
        frame_cnt: p[9],
        data_type: p[10],
        time_type: p[11],
        crc32: u32le(p, 24),
        timestamp: u64le(p, 28),
    })
}

/// Raw high-precision cartesian record (data type 1): mm.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RawPoint {
    pub x: i32,
    pub y: i32,
    pub z: i32,
    pub refl: u8,
    pub tag: u8,
}

pub fn encode_high(points: &[RawPoint]) -> Vec<u8> {
    let mut out = Vec::with_capacity(points.len() * 14);
    for p in points {
        out.extend_from_slice(&p.x.to_le_bytes());
        out.extend_from_slice(&p.y.to_le_bytes());
        out.extend_from_slice(&p.z.to_le_bytes());
        out.push(p.refl);
        out.push(p.tag);
    }
    out
}

/// Inverse of decoding, for the simulator and tests. `body` holds `dot_num` records.
///
/// The CRC-32 covers timestamp + data (bytes 28..). A real Mid-360 on firmware 13.18.0221
/// fills it in IMU packets but sends 0 in point packets, so decoders must not require it.
#[allow(clippy::too_many_arguments)]
pub fn build_data_packet(
    data_type: u8,
    body: &[u8],
    dot_num: u16,
    udp_cnt: u16,
    timestamp_ns: u64,
    frame_cnt: u8,
    time_interval: u16,
    with_crc: bool,
) -> Vec<u8> {
    let length = POINT_HEADER_LEN + body.len();
    let mut p = Vec::with_capacity(length);
    p.push(0);
    p.extend_from_slice(&(length as u16).to_le_bytes());
    p.extend_from_slice(&time_interval.to_le_bytes());
    p.extend_from_slice(&dot_num.to_le_bytes());
    p.extend_from_slice(&udp_cnt.to_le_bytes());
    p.push(frame_cnt);
    p.push(data_type);
    p.push(0); // time_type: no sync
    p.extend_from_slice(&[0u8; 12]);
    p.extend_from_slice(&[0u8; 4]); // crc placeholder
    p.extend_from_slice(&timestamp_ns.to_le_bytes());
    p.extend_from_slice(body);
    if with_crc {
        let c = crc32(&p[28..]);
        p[24..28].copy_from_slice(&c.to_le_bytes());
    }
    p
}

pub fn build_point_packet(points: &[RawPoint], udp_cnt: u16, timestamp_ns: u64, with_crc: bool) -> Vec<u8> {
    build_data_packet(DT_CART_HIGH, &encode_high(points), points.len() as u16, udp_cnt, timestamp_ns, 0, MID360_TIME_INTERVAL, with_crc)
}

pub fn build_imu_packet(gyro: [f32; 3], acc: [f32; 3], timestamp_ns: u64) -> Vec<u8> {
    let mut body = Vec::with_capacity(24);
    for v in gyro.iter().chain(acc.iter()) {
        body.extend_from_slice(&v.to_le_bytes());
    }
    build_data_packet(DT_IMU, &body, 1, 0, timestamp_ns, 0, 0, true)
}

/// Decoded points, in metres.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PointBatch {
    pub xyz: Vec<[f32; 3]>,
    pub refl: Vec<u8>,
    pub tag: Vec<u8>,
    /// Seconds (packet timestamp of each point).
    pub t: Vec<f64>,
}

impl PointBatch {
    pub fn len(&self) -> usize {
        self.refl.len()
    }
    pub fn is_empty(&self) -> bool {
        self.refl.is_empty()
    }
    pub fn with_capacity(n: usize) -> Self {
        Self { xyz: Vec::with_capacity(n), refl: Vec::with_capacity(n), tag: Vec::with_capacity(n), t: Vec::with_capacity(n) }
    }
    pub fn push(&mut self, xyz: [f32; 3], refl: u8, tag: u8, t: f64) {
        self.xyz.push(xyz);
        self.refl.push(refl);
        self.tag.push(tag);
        self.t.push(t);
    }
    pub fn extend(&mut self, o: &PointBatch) {
        self.xyz.extend_from_slice(&o.xyz);
        self.refl.extend_from_slice(&o.refl);
        self.tag.extend_from_slice(&o.tag);
        self.t.extend_from_slice(&o.t);
    }
}

/// time_interval a real Mid-360 puts in every point packet (fw 13.18.0221): 4750 x 0.1 us
/// for 96 points. LVX2 packages carry no time_interval, so their points use this one.
pub const MID360_TIME_INTERVAL: u16 = 4750;

/// Seconds between two points of a packet. livox_ros_driver2 spreads time_interval evenly
/// over dot_num the same way.
pub fn point_step_s(time_interval: u16, dot_num: usize) -> f64 {
    if dot_num == 0 { 0.0 } else { time_interval as f64 * 1e-7 / dot_num as f64 }
}

/// Decode `dot_num` records of `data_type` from `body` and append valid points (zero = no return).
/// Record i is stamped `t + i * step` (seconds).
pub fn decode_records(data_type: u8, body: &[u8], dot_num: usize, t: f64, step: f64, out: &mut PointBatch) {
    let ti = |i: usize| t + i as f64 * step;
    match data_type {
        DT_CART_HIGH => {
            for (i, r) in body.chunks_exact(14).take(dot_num).enumerate() {
                let (x, y, z) = (i32le(r, 0), i32le(r, 4), i32le(r, 8));
                if x != 0 || y != 0 || z != 0 {
                    out.push([x as f32 * 1e-3, y as f32 * 1e-3, z as f32 * 1e-3], r[12], r[13], ti(i));
                }
            }
        }
        DT_CART_LOW => {
            for (i, r) in body.chunks_exact(8).take(dot_num).enumerate() {
                let (x, y, z) = (i16le(r, 0), i16le(r, 2), i16le(r, 4));
                if x != 0 || y != 0 || z != 0 {
                    out.push([x as f32 * 1e-2, y as f32 * 1e-2, z as f32 * 1e-2], r[6], r[7], ti(i));
                }
            }
        }
        DT_SPHERICAL => {
            for (i, r) in body.chunks_exact(10).take(dot_num).enumerate() {
                let depth = u32le(r, 0);
                if depth == 0 {
                    continue;
                }
                let d = depth as f32 * 1e-3;
                let theta = (u16le(r, 4) as f32 * 0.01).to_radians(); // zenith
                let phi = (u16le(r, 6) as f32 * 0.01).to_radians(); // azimuth
                out.push([d * theta.sin() * phi.cos(), d * theta.sin() * phi.sin(), d * theta.cos()], r[8], r[9], ti(i));
            }
        }
        _ => {}
    }
}

/// Decode many point packets. Malformed packets are skipped, never panic.
pub fn decode_point_packets<'a>(pkts: impl IntoIterator<Item = &'a [u8]>) -> (PointBatch, Vec<PacketHeader>) {
    let mut out = PointBatch::with_capacity(4096);
    let mut headers = Vec::new();
    for p in pkts {
        let Ok(h) = parse_point_header(p) else { continue };
        if h.data_type == DT_IMU {
            continue;
        }
        let Some(size) = record_size(h.data_type) else { continue };
        let n = h.dot_num as usize;
        if POINT_HEADER_LEN + n * size > p.len() {
            continue;
        }
        decode_records(h.data_type, &p[POINT_HEADER_LEN..], n, h.timestamp as f64 * 1e-9, point_step_s(h.time_interval, n), &mut out);
        headers.push(h);
    }
    (out, headers)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub t: f64,
    pub gyro: [f32; 3], // rad/s
    pub acc: [f32; 3],  // g
}

pub fn decode_imu_packet(p: &[u8]) -> Option<ImuSample> {
    let h = parse_point_header(p).ok()?;
    if h.data_type != DT_IMU || p.len() < POINT_HEADER_LEN + 24 {
        return None;
    }
    let b = &p[POINT_HEADER_LEN..];
    Some(ImuSample {
        t: h.timestamp as f64 * 1e-9,
        gyro: [f32le(b, 0), f32le(b, 4), f32le(b, 8)],
        acc: [f32le(b, 12), f32le(b, 16), f32le(b, 20)],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Query ACK captured from the real Mid-360 (SN 47MDLC10020123) on 2026-12-02.
    const REAL_QUERY_ACK: &str = "00050004000c00c0a80103ffffff00c0a8010105000800ffffffff89db000006000800c0a80105eddb000007000800c0a8010551dc00001a00010001";

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn crc_check_values() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn frame_roundtrip() {
        let data = encode_query(&[KEY_LIDAR_IPCFG, KEY_POINT_HOST]);
        let pkt = request(CMD_QUERY_PARAM, &data, 7);
        assert_eq!(pkt[0], 0xAA);
        assert_eq!(u16le(&pkt, 2) as usize, pkt.len());
        let f = parse_frame(&pkt, true).unwrap();
        assert_eq!((f.seq, f.cmd_id, f.cmd_type, f.sender), (7, CMD_QUERY_PARAM, 0, 0));
        assert_eq!(decode_query_request(&f.data).unwrap(), vec![KEY_LIDAR_IPCFG, KEY_POINT_HOST]);
        let disc = request(CMD_DISCOVERY, &[], 1);
        assert_eq!(disc.len(), 24);
        assert_eq!(&disc[20..24], &[0, 0, 0, 0]);
    }

    #[test]
    fn corrupt_frames_rejected() {
        let pkt = request(CMD_QUERY_PARAM, &[1, 0, 0, 0, 4, 0], 3);
        assert!(parse_frame(&pkt[..10], true).is_err());
        let mut bad = pkt.clone();
        bad[0] = 0x55;
        assert!(parse_frame(&bad, true).is_err());
        let mut bad = pkt.clone();
        *bad.last_mut().unwrap() ^= 0xFF;
        assert_eq!(parse_frame(&bad, true).unwrap_err().0, "data crc mismatch");
        let mut bad = pkt.clone();
        bad[5] ^= 0xFF;
        assert_eq!(parse_frame(&bad, true).unwrap_err().0, "header crc mismatch");
    }

    #[test]
    fn real_query_ack_decodes() {
        let (ret, kv) = decode_query_ack(&hex(REAL_QUERY_ACK)).unwrap();
        assert_eq!(ret, 0);
        let ip = LidarIpCfg::decode(kv_get(&kv, KEY_LIDAR_IPCFG).unwrap()).unwrap();
        assert_eq!(ip.ip, Ipv4Addr::new(192, 168, 1, 3));
        assert_eq!(ip.mask, Ipv4Addr::new(255, 255, 255, 0));
        assert_eq!(ip.gateway, Ipv4Addr::new(192, 168, 1, 1));
        let pt = HostIpCfg::decode(kv_get(&kv, KEY_POINT_HOST).unwrap()).unwrap();
        assert_eq!((pt.ip, pt.host_port), (Ipv4Addr::new(192, 168, 1, 5), 56301));
        let imu = HostIpCfg::decode(kv_get(&kv, KEY_IMU_HOST).unwrap()).unwrap();
        assert_eq!(imu.host_port, 56401);
        assert_eq!(HostIpCfg::decode(kv_get(&kv, KEY_STATE_INFO_HOST).unwrap()).unwrap().ip, Ipv4Addr::BROADCAST);
        assert_eq!(kv_get(&kv, KEY_WORK_MODE).unwrap(), &[1]);
    }

    #[test]
    fn kv_and_discovery_roundtrip() {
        let cfg = LidarIpCfg { ip: Ipv4Addr::new(192, 168, 1, 30), mask: Ipv4Addr::new(255, 255, 255, 0), gateway: Ipv4Addr::new(192, 168, 1, 1) };
        let kv = decode_push(&encode_kv(&[(KEY_LIDAR_IPCFG, cfg.encode())])).unwrap();
        assert_eq!(LidarIpCfg::decode(kv_get(&kv, KEY_LIDAR_IPCFG).unwrap()), Some(cfg));
        let info = DiscoveryInfo { dev_type: 9, sn: "47MDLC10020123".into(), ip: Ipv4Addr::new(192, 168, 1, 3), cmd_port: 56100 };
        assert_eq!(decode_discovery_ack(&encode_discovery_ack(&info)).unwrap(), info);
        assert_eq!(info.model(), "Mid-360");
        assert_eq!(version_str(&[13, 18, 2, 21]), "13.18.0221");
    }

    fn sample_points(n: usize) -> Vec<RawPoint> {
        (0..n)
            .map(|i| RawPoint { x: i as i32 * 37 - 1500, y: 2000 - i as i32 * 11, z: (i as i32 % 7) * 100, refl: (i * 3) as u8, tag: (i % 4) as u8 })
            .collect()
    }

    #[test]
    fn point_packet_matches_real_size_and_decodes() {
        let mut pts = sample_points(96);
        pts[5] = RawPoint::default(); // no return
        let pkt = build_point_packet(&pts, 3, 1_500_000_000, true);
        assert_eq!(pkt.len(), 1380); // 36 + 96 * 14, as measured on the real lidar
        let h = parse_point_header(&pkt).unwrap();
        assert_eq!((h.dot_num, h.udp_cnt, h.data_type, h.timestamp), (96, 3, 1, 1_500_000_000));
        assert_eq!(h.crc32, crc32(&pkt[28..]));
        let (b, hs) = decode_point_packets([pkt.as_slice()]);
        assert_eq!((hs.len(), b.len()), (1, 95));
        let kept: Vec<_> = pts.iter().enumerate().filter(|(i, _)| *i != 5).map(|(_, p)| p).collect();
        for (i, p) in kept.iter().enumerate() {
            assert!((b.xyz[i][0] - p.x as f32 / 1000.0).abs() < 1e-6);
            assert_eq!((b.refl[i], b.tag[i]), (p.refl, p.tag));
        }
        // per-point time: record i at t0 + i * 475 us / 96; the last point ~470 us after the first
        assert_eq!(b.t[0], 1.5);
        let step = point_step_s(MID360_TIME_INTERVAL, 96);
        assert!((b.t[94] - (1.5 + 95.0 * step)).abs() < 1e-12); // record 95 (record 5 was dropped)
        assert!((b.t[94] - b.t[0] - 470.05e-6).abs() < 0.1e-6);
        assert!(b.t.windows(2).all(|w| w[1] > w[0]));
    }

    #[test]
    fn extension_keys_roundtrip() {
        let att = InstallAttitude { roll_deg: 1.5, pitch_deg: -2.0, yaw_deg: 90.0, x_mm: 100, y_mm: -200, z_mm: 300 };
        let b = att.encode();
        assert_eq!(b.len(), InstallAttitude::LEN);
        assert_eq!(InstallAttitude::decode(&b), Some(att));
        let mut pts = [[1.0f32, 0.0, 0.0]];
        InstallAttitude { yaw_deg: 90.0, x_mm: 1000, ..Default::default() }.transform(&mut pts);
        assert!((pts[0][0] - 1.0).abs() < 1e-6 && (pts[0][1] - 1.0).abs() < 1e-6 && pts[0][2].abs() < 1e-6);

        let fov = FovCfg { yaw_start: 10, yaw_stop: 200, pitch_start: -5, pitch_stop: 40 };
        assert_eq!(fov.encode().len(), FovCfg::LEN);
        assert_eq!(FovCfg::decode(&fov.encode()), Some(fov));
        assert!(fov.validate().is_ok());
        assert!(FovCfg { yaw_stop: 360, ..fov }.validate().is_err());
        assert!(FovCfg { yaw_start: 300, yaw_stop: 30, ..fov }.validate().is_err()); // no wrap
        assert!(FovCfg::default().validate().is_err()); // factory 0..0 is an empty window
        assert!(FovCfg { pitch_start: -10, ..fov }.validate().is_err());
        assert!(FovCfg { pitch_start: 40, ..fov }.validate().is_err());

        let imu = ImuSensorCfg { rate: 1, accel_range: 2, gyro_range: 7 };
        assert_eq!(ImuSensorCfg::decode(&imu.encode()), Some(imu));
        assert!(imu.valid() && !ImuSensorCfg { gyro_range: 8, ..imu }.valid());

        let d = DiagStatus(0x1230);
        assert_eq!(d.levels(), [0, 3, 2, 1]); // system, scan, ranging, communication
        assert_eq!(d.worst(), 3);
        let mut hms = vec![0u8; 32];
        hms[4..8].copy_from_slice(&0x0102_0304u32.to_le_bytes());
        assert_eq!(hms_codes(&hms), vec![0x0102_0304]);
        assert_eq!(hms_text(0x0401_0002), "04010002 경고: 통신 링크가 끊겼다가 복구됨, 케이블·연결 확인");
        assert!(hms_text(0x0212_0004).contains("치명: 스캔 모듈 이상"));
    }

    #[test]
    fn low_and_spherical() {
        let mut body = Vec::new();
        for v in [100i16, -200, 300] {
            body.extend_from_slice(&v.to_le_bytes());
        }
        body.extend_from_slice(&[9, 1]);
        let (b, _) = decode_point_packets([build_data_packet(DT_CART_LOW, &body, 1, 0, 0, 0, 0, true).as_slice()]);
        assert_eq!(b.xyz, vec![[1.0, -2.0, 3.0]]);
        let mut body = Vec::new();
        for (d, th, ph) in [(1000u32, 9000u16, 9000u16), (2000, 0, 0)] {
            body.extend_from_slice(&d.to_le_bytes());
            body.extend_from_slice(&th.to_le_bytes());
            body.extend_from_slice(&ph.to_le_bytes());
            body.extend_from_slice(&[0, 0]);
        }
        let (b, _) = decode_point_packets([build_data_packet(DT_SPHERICAL, &body, 2, 0, 0, 0, 0, true).as_slice()]);
        let want = [[0.0, 1.0, 0.0], [0.0, 0.0, 2.0]];
        for (g, w) in b.xyz.iter().zip(want) {
            for k in 0..3 {
                assert!((g[k] - w[k]).abs() < 1e-4, "{g:?} vs {w:?}");
            }
        }
    }

    #[test]
    fn malformed_packets_never_panic() {
        let good = build_point_packet(&sample_points(96), 0, 10, false);
        let mut unknown = good.clone();
        unknown[10] = 0x7F;
        let mut lying = good.clone();
        lying[5..7].copy_from_slice(&500u16.to_le_bytes()); // dot_num larger than the packet
        let imu = build_imu_packet([0.0; 3], [0.0, 0.0, 1.0], 5);
        let pkts: Vec<&[u8]> = vec![&good, &good[..500], &[0u8; 10], &unknown, &lying, &imu, &good];
        let (b, hs) = decode_point_packets(pkts);
        assert_eq!(hs.len(), 2);
        assert_eq!(b.len(), 2 * 96); // sample_points has no zero (no-return) points
    }

    #[test]
    fn imu_packet() {
        let p = build_imu_packet([0.1, -0.2, 0.3], [0.01, 0.02, 0.98], 2_000_000_000);
        let s = decode_imu_packet(&p).unwrap();
        assert_eq!(s.t, 2.0);
        assert_eq!(s.gyro, [0.1, -0.2, 0.3]);
        assert_eq!(s.acc, [0.01, 0.02, 0.98]);
        assert!(decode_imu_packet(b"short").is_none());
    }
}
