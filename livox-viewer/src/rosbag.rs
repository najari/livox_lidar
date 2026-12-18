//! F4: ROS 2 bags in MCAP (the rosbag2 default storage since Iron), readable by `ros2 bag play`,
//! Foxglove and RViz.
//!
//! - `/livox/lidar`: sensor_msgs/msg/PointCloud2, one message per 100 ms of points, laid out
//!   like livox_ros_driver2's PointXYZRTLT: x y z intensity (f32), tag line (u8), timestamp
//!   (f64, ns), 26 bytes per point.
//! - `/livox/imu`: sensor_msgs/msg/Imu, one message per sample; rad/s and m/s^2 (the lidar
//!   sends g), orientation unknown (covariance[0] = -1, per REP 145).
//!
//! - or `/livox/lidar` as livox_ros_driver2/msg/CustomMsg (PointsFormat::LivoxCustom), the
//!   form FAST-LIO's Mid-360 config subscribes to: timebase + per-point offset_time (ns).
//!
//! Message times are the lidar's own clock, so points and IMU line up. Points are stored in
//! the lidar frame as received: no deskew, no install attitude.
//! The MCAP container comes from the `mcap` crate; the CDR bodies are written here.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;

use crossbeam_channel::{unbounded, Sender};
use mcap::records::MessageHeader;

use crate::lvx2::Lvx2Reader;
use crate::protocol::{ImuSample, PointBatch};

pub const POINTS_TOPIC: &str = "/livox/lidar";
pub const IMU_TOPIC: &str = "/livox/imu";
pub const FRAME_ID: &str = "livox_frame";
/// One PointCloud2 per this many seconds of points (livox_ros_driver2 publishes at 10 Hz).
pub const FRAME_PERIOD_S: f64 = 0.1;
pub const POINT_STEP: usize = 26;
const G: f64 = 9.80665;

// ------------------------------------------------------------------ CDR (little endian)
/// XCDR1 little-endian writer. Alignment counts from after the 4-byte encapsulation header.
pub struct Cdr {
    pub buf: Vec<u8>,
}

impl Default for Cdr {
    fn default() -> Self {
        Self::new()
    }
}

impl Cdr {
    pub fn new() -> Self {
        Self { buf: vec![0x00, 0x01, 0x00, 0x00] }
    }
    fn align(&mut self, n: usize) {
        while !(self.buf.len() - 4).is_multiple_of(n) {
            self.buf.push(0);
        }
    }
    pub fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    pub fn u32(&mut self, v: u32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn i32(&mut self, v: i32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn f64(&mut self, v: f64) {
        self.align(8);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn f32(&mut self, v: f32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn u64(&mut self, v: u64) {
        self.align(8);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn string(&mut self, s: &str) {
        self.u32(s.len() as u32 + 1);
        self.buf.extend_from_slice(s.as_bytes());
        self.buf.push(0);
    }
    pub fn bytes(&mut self, b: &[u8]) {
        self.u32(b.len() as u32);
        self.buf.extend_from_slice(b);
    }
    /// std_msgs/Header
    pub fn header(&mut self, stamp_ns: u64, frame_id: &str) {
        self.i32((stamp_ns / 1_000_000_000) as i32);
        self.u32((stamp_ns % 1_000_000_000) as u32);
        self.string(frame_id);
    }
}

/// Reads back what `Cdr` wrote (tests, and a check that the layout is self-consistent).
pub struct CdrReader<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> CdrReader<'a> {
    pub fn new(b: &'a [u8]) -> Self {
        Self { b, pos: 4 }
    }
    fn align(&mut self, n: usize) {
        while !(self.pos - 4).is_multiple_of(n) {
            self.pos += 1;
        }
    }
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.b.get(self.pos..self.pos + n)?;
        self.pos += n;
        Some(s)
    }
    pub fn u8(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    pub fn u32(&mut self) -> Option<u32> {
        self.align(4);
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    pub fn i32(&mut self) -> Option<i32> {
        self.align(4);
        Some(i32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    pub fn f64(&mut self) -> Option<f64> {
        self.align(8);
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    pub fn f32(&mut self) -> Option<f32> {
        self.align(4);
        Some(f32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    pub fn u64(&mut self) -> Option<u64> {
        self.align(8);
        Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    pub fn string(&mut self) -> Option<String> {
        let n = self.u32()? as usize;
        let s = self.take(n)?;
        Some(String::from_utf8_lossy(&s[..n.saturating_sub(1)]).into_owned())
    }
    pub fn bytes(&mut self) -> Option<&'a [u8]> {
        let n = self.u32()? as usize;
        self.take(n)
    }
    pub fn header(&mut self) -> Option<(u64, String)> {
        let sec = self.i32()? as i64;
        let nsec = self.u32()? as i64;
        Some(((sec * 1_000_000_000 + nsec) as u64, self.string()?))
    }
}

// ------------------------------------------------------------------ message definitions
const HEADER_DEFS: &str = "================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
";

pub fn pointcloud2_schema() -> String {
    format!(
        "std_msgs/Header header
uint32 height
uint32 width
PointField[] fields
bool    is_bigendian
uint32  point_step
uint32  row_step
uint8[] data
bool is_dense
{HEADER_DEFS}================================================================================
MSG: sensor_msgs/PointField
uint8 INT8    = 1
uint8 UINT8   = 2
uint8 INT16   = 3
uint8 UINT16  = 4
uint8 INT32   = 5
uint8 UINT32  = 6
uint8 FLOAT32 = 7
uint8 FLOAT64 = 8
string name
uint32 offset
uint8  datatype
uint32 count
"
    )
}

pub fn imu_schema() -> String {
    format!(
        "std_msgs/Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
{HEADER_DEFS}================================================================================
MSG: geometry_msgs/Quaternion
float64 x 0
float64 y 0
float64 z 0
float64 w 1
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
"
    )
}

pub fn custom_msg_schema() -> String {
    format!(
        "std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
CustomPoint[] points
{HEADER_DEFS}================================================================================
MSG: livox_ros_driver2/CustomPoint
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"
    )
}

/// How `/livox/lidar` is written.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PointsFormat {
    /// sensor_msgs/msg/PointCloud2 (Foxglove, RViz, most tools)
    #[default]
    PointCloud2,
    /// livox_ros_driver2/msg/CustomMsg (FAST-LIO, Point-LIO)
    LivoxCustom,
}

impl PointsFormat {
    pub fn schema_name(self) -> &'static str {
        match self {
            PointsFormat::PointCloud2 => "sensor_msgs/msg/PointCloud2",
            PointsFormat::LivoxCustom => "livox_ros_driver2/msg/CustomMsg",
        }
    }
    fn schema(self) -> String {
        match self {
            PointsFormat::PointCloud2 => pointcloud2_schema(),
            PointsFormat::LivoxCustom => custom_msg_schema(),
        }
    }
    fn encode(self, b: &PointBatch) -> Vec<u8> {
        match self {
            PointsFormat::PointCloud2 => encode_pointcloud2(b, 0..b.len()),
            PointsFormat::LivoxCustom => encode_custom_msg(b),
        }
    }
}

/// All points of `b` as one CustomMsg. timebase = the first point's time; offset_time is
/// relative to it (a late point earlier than the first is clamped to 0).
pub fn encode_custom_msg(b: &PointBatch) -> Vec<u8> {
    let base = b.t.first().map(|t| (t * 1e9).round() as u64).unwrap_or(0);
    let mut c = Cdr::new();
    c.header(base, FRAME_ID);
    c.u64(base);
    c.u32(b.len() as u32);
    c.u8(0); // lidar_id
    for _ in 0..3 {
        c.u8(0); // rsvd
    }
    c.u32(b.len() as u32);
    for i in 0..b.len() {
        let t = (b.t[i] * 1e9).round() as u64;
        c.u32(t.saturating_sub(base).min(u32::MAX as u64) as u32);
        for v in b.xyz[i] {
            c.f32(v);
        }
        c.u8(b.refl[i]);
        c.u8(b.tag[i]);
        c.u8(0); // line
    }
    c.buf
}

/// One CustomPoint read back: (offset_time ns, xyz, reflectivity, tag).
pub type CustomPoint = (u32, [f32; 3], u8, u8);

/// (timebase ns, points)
pub fn decode_custom_msg(body: &[u8]) -> Option<(u64, Vec<CustomPoint>)> {
    let mut r = CdrReader::new(body);
    r.header()?;
    let base = r.u64()?;
    let _num = r.u32()?;
    for _ in 0..4 {
        r.u8()?;
    }
    let n = r.u32()? as usize;
    let mut pts = Vec::with_capacity(n);
    for _ in 0..n {
        let off = r.u32()?;
        let xyz = [r.f32()?, r.f32()?, r.f32()?];
        let (refl, tag, _line) = (r.u8()?, r.u8()?, r.u8()?);
        pts.push((off, xyz, refl, tag));
    }
    Some((base, pts))
}

const FLOAT32: u8 = 7;
const FLOAT64: u8 = 8;
const UINT8: u8 = 2;
/// (name, offset, datatype): livox_ros_driver2 PointXYZRTLT.
pub const FIELDS: [(&str, u32, u8); 7] =
    [("x", 0, FLOAT32), ("y", 4, FLOAT32), ("z", 8, FLOAT32), ("intensity", 12, FLOAT32), ("tag", 16, UINT8), ("line", 17, UINT8), ("timestamp", 18, FLOAT64)];

/// Points `range` of `b` as one PointCloud2 body. Header stamp = the first point's time.
pub fn encode_pointcloud2(b: &PointBatch, range: std::ops::Range<usize>) -> Vec<u8> {
    let n = range.len();
    let stamp = range.clone().next().map(|i| (b.t[i] * 1e9).round() as u64).unwrap_or(0);
    let mut data = Vec::with_capacity(n * POINT_STEP);
    for i in range {
        for v in b.xyz[i] {
            data.extend_from_slice(&v.to_le_bytes());
        }
        data.extend_from_slice(&(b.refl[i] as f32).to_le_bytes());
        data.push(b.tag[i]);
        data.push(0); // line: the Mid-360 point record does not carry it
        data.extend_from_slice(&(b.t[i] * 1e9).round().to_le_bytes());
    }
    let mut c = Cdr::new();
    c.header(stamp, FRAME_ID);
    c.u32(1);
    c.u32(n as u32);
    c.u32(FIELDS.len() as u32);
    for (name, off, dt) in FIELDS {
        c.string(name);
        c.u32(off);
        c.u8(dt);
        c.u32(1);
    }
    c.u8(0); // is_bigendian
    c.u32(POINT_STEP as u32);
    c.u32((n * POINT_STEP) as u32);
    c.bytes(&data);
    c.u8(1); // is_dense: no-return points never reach the batch
    c.buf
}

/// What a PointCloud2 body holds, for tests and checks.
#[derive(Debug, Clone, PartialEq)]
pub struct DecodedCloud {
    pub stamp_ns: u64,
    pub frame_id: String,
    pub width: u32,
    pub fields: Vec<(String, u32, u8)>,
    pub point_step: u32,
    pub xyz: Vec<[f32; 3]>,
    pub intensity: Vec<f32>,
    pub t_ns: Vec<f64>,
}

pub fn decode_pointcloud2(body: &[u8]) -> Option<DecodedCloud> {
    let mut r = CdrReader::new(body);
    let (stamp_ns, frame_id) = r.header()?;
    let _height = r.u32()?;
    let width = r.u32()?;
    let nf = r.u32()?;
    let mut fields = Vec::new();
    for _ in 0..nf {
        let name = r.string()?;
        let off = r.u32()?;
        let dt = r.u8()?;
        let _count = r.u32()?;
        fields.push((name, off, dt));
    }
    let _be = r.u8()?;
    let point_step = r.u32()?;
    let _row = r.u32()?;
    let data = r.bytes()?;
    let mut out = DecodedCloud { stamp_ns, frame_id, width, fields, point_step, xyz: vec![], intensity: vec![], t_ns: vec![] };
    for p in data.chunks_exact(point_step as usize) {
        let f = |o: usize| f32::from_le_bytes(p[o..o + 4].try_into().unwrap());
        out.xyz.push([f(0), f(4), f(8)]);
        out.intensity.push(f(12));
        out.t_ns.push(f64::from_le_bytes(p[18..26].try_into().unwrap()));
    }
    Some(out)
}

pub fn encode_imu(s: &ImuSample) -> Vec<u8> {
    let mut c = Cdr::new();
    c.header((s.t * 1e9).round() as u64, FRAME_ID);
    for v in [0.0, 0.0, 0.0, 1.0] {
        c.f64(v);
    }
    for i in 0..9 {
        c.f64(if i == 0 { -1.0 } else { 0.0 }); // orientation not provided
    }
    for v in s.gyro {
        c.f64(v as f64);
    }
    for _ in 0..9 {
        c.f64(0.0);
    }
    for v in s.acc {
        c.f64(v as f64 * G);
    }
    for _ in 0..9 {
        c.f64(0.0);
    }
    c.buf
}

/// (stamp ns, gyro rad/s, acc m/s^2)
pub fn decode_imu(body: &[u8]) -> Option<(u64, [f64; 3], [f64; 3])> {
    let mut r = CdrReader::new(body);
    let (stamp, _) = r.header()?;
    for _ in 0..13 {
        r.f64()?;
    }
    let gyro = [r.f64()?, r.f64()?, r.f64()?];
    for _ in 0..9 {
        r.f64()?;
    }
    let acc = [r.f64()?, r.f64()?, r.f64()?];
    Some((stamp, gyro, acc))
}

// ------------------------------------------------------------------ writer
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BagStats {
    pub cloud_messages: u64,
    pub imu_messages: u64,
    pub points: u64,
    pub bytes: u64,
}

/// Live counters, shared with the GUI while recording.
#[derive(Default)]
pub struct BagCounters {
    pub cloud_messages: AtomicU64,
    pub imu_messages: AtomicU64,
    pub points: AtomicU64,
    pub bytes: AtomicU64,
}

impl BagCounters {
    pub fn snapshot(&self) -> BagStats {
        BagStats {
            cloud_messages: self.cloud_messages.load(Ordering::Relaxed),
            imu_messages: self.imu_messages.load(Ordering::Relaxed),
            points: self.points.load(Ordering::Relaxed),
            bytes: self.bytes.load(Ordering::Relaxed),
        }
    }
}

fn merr(e: mcap::McapError) -> String {
    format!("MCAP 쓰기 오류: {e}")
}

pub struct BagWriter {
    w: mcap::Writer<BufWriter<File>>,
    cloud_ch: u16,
    imu_ch: Option<u16>,
    format: PointsFormat,
    seq_cloud: u32,
    seq_imu: u32,
    /// Points of the 100 ms frame being filled, and that frame's index.
    pending: PointBatch,
    frame: Option<i64>,
    pub path: PathBuf,
    pub counters: Arc<BagCounters>,
}

impl BagWriter {
    pub fn create(path: &Path, with_imu: bool, format: PointsFormat) -> Result<Self, String> {
        let file = File::create(path).map_err(|e| format!("{} 파일을 만들 수 없습니다: {e}", path.display()))?;
        let mut w = mcap::WriteOptions::new()
            .profile("ros2")
            .library("livox-viewer")
            .compression(None)
            .create(BufWriter::new(file))
            .map_err(merr)?;
        let none = BTreeMap::new();
        let s = w.add_schema(format.schema_name(), "ros2msg", format.schema().as_bytes()).map_err(merr)?;
        let cloud_ch = w.add_channel(s, POINTS_TOPIC, "cdr", &none).map_err(merr)?;
        let imu_ch = if with_imu {
            let s = w.add_schema("sensor_msgs/msg/Imu", "ros2msg", imu_schema().as_bytes()).map_err(merr)?;
            Some(w.add_channel(s, IMU_TOPIC, "cdr", &none).map_err(merr)?)
        } else {
            None
        };
        Ok(Self {
            w,
            cloud_ch,
            imu_ch,
            format,
            seq_cloud: 0,
            seq_imu: 0,
            pending: PointBatch::default(),
            frame: None,
            path: path.to_path_buf(),
            counters: Arc::new(BagCounters::default()),
        })
    }

    /// Add points; every full 100 ms of point time becomes one PointCloud2.
    pub fn add_points(&mut self, b: &PointBatch) -> Result<(), String> {
        for i in 0..b.len() {
            let idx = (b.t[i] / FRAME_PERIOD_S).floor() as i64;
            match self.frame {
                Some(f) if idx > f => {
                    self.flush_frame()?;
                    self.frame = Some(idx);
                }
                None => self.frame = Some(idx),
                _ => {} // same frame, or a late point: keep it in the open frame
            }
            self.pending.push(b.xyz[i], b.refl[i], b.tag[i], b.t[i]);
        }
        Ok(())
    }

    fn flush_frame(&mut self) -> Result<(), String> {
        if self.pending.is_empty() {
            return Ok(());
        }
        let body = self.format.encode(&self.pending);
        let t = (self.pending.t[0] * 1e9).round() as u64;
        self.w
            .write_to_known_channel(&MessageHeader { channel_id: self.cloud_ch, sequence: self.seq_cloud, log_time: t, publish_time: t }, &body)
            .map_err(merr)?;
        self.seq_cloud += 1;
        let c = &self.counters;
        c.cloud_messages.fetch_add(1, Ordering::Relaxed);
        c.points.fetch_add(self.pending.len() as u64, Ordering::Relaxed);
        c.bytes.fetch_add(body.len() as u64, Ordering::Relaxed);
        self.pending = PointBatch::with_capacity(20_000);
        Ok(())
    }

    pub fn add_imu(&mut self, s: &ImuSample) -> Result<(), String> {
        let Some(ch) = self.imu_ch else { return Ok(()) };
        let body = encode_imu(s);
        let t = (s.t * 1e9).round() as u64;
        self.w.write_to_known_channel(&MessageHeader { channel_id: ch, sequence: self.seq_imu, log_time: t, publish_time: t }, &body).map_err(merr)?;
        self.seq_imu += 1;
        self.counters.imu_messages.fetch_add(1, Ordering::Relaxed);
        self.counters.bytes.fetch_add(body.len() as u64, Ordering::Relaxed);
        Ok(())
    }

    /// Write the last partial frame, the summary and the footer.
    pub fn finish(mut self) -> Result<BagStats, String> {
        self.flush_frame()?;
        self.w.finish().map_err(merr)?;
        drop(self.w);
        let mut st = self.counters.snapshot();
        st.bytes = std::fs::metadata(&self.path).map(|m| m.len()).unwrap_or(st.bytes);
        Ok(st)
    }
}

// ------------------------------------------------------------------ live recording
pub enum RecItem {
    Points(PointBatch),
    Imu(Vec<ImuSample>),
}

/// Writes on its own thread; the GUI hands over what each poll brought.
pub struct BagRecorder {
    tx: Option<Sender<RecItem>>,
    thread: Option<JoinHandle<Result<BagStats, String>>>,
    pub path: PathBuf,
    pub counters: Arc<BagCounters>,
}

impl BagRecorder {
    pub fn start(path: &Path, format: PointsFormat) -> Result<Self, String> {
        let mut w = BagWriter::create(path, true, format)?;
        let counters = w.counters.clone();
        let (tx, rx) = unbounded::<RecItem>();
        let thread = std::thread::Builder::new()
            .name("mcap-writer".into())
            .spawn(move || {
                let mut first_err: Option<String> = None;
                for item in rx {
                    let r = match item {
                        RecItem::Points(b) => w.add_points(&b),
                        RecItem::Imu(v) => v.iter().try_for_each(|s| w.add_imu(s)),
                    };
                    if let Err(e) = r {
                        first_err.get_or_insert(e);
                    }
                }
                let st = w.finish()?;
                first_err.map_or(Ok(st), Err)
            })
            .map_err(|e| e.to_string())?;
        Ok(Self { tx: Some(tx), thread: Some(thread), path: path.to_path_buf(), counters })
    }

    pub fn points(&self, b: &PointBatch) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(RecItem::Points(b.clone()));
        }
    }

    pub fn imu(&self, s: &[ImuSample]) {
        if let (Some(tx), false) = (&self.tx, s.is_empty()) {
            let _ = tx.send(RecItem::Imu(s.to_vec()));
        }
    }

    pub fn finish(mut self) -> Result<BagStats, String> {
        self.tx = None; // ends the writer loop
        self.thread.take().map(|t| t.join().unwrap_or_else(|_| Err("MCAP 기록 스레드가 멈췄습니다".into()))).unwrap_or_else(|| Err("이미 끝났습니다".into()))
    }
}

impl Drop for BagRecorder {
    fn drop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// LVX2 -> MCAP: points only (LVX2 has no IMU), lidar frame (no extrinsics).
pub fn convert_lvx2(src: &Path, dst: &Path, format: PointsFormat) -> Result<BagStats, String> {
    let mut r = Lvx2Reader::open(src).map_err(|e| e.0)?;
    if r.frame_count() == 0 {
        return Err("변환할 프레임이 없습니다".into());
    }
    let mut w = BagWriter::create(dst, false, format)?;
    for i in 0..r.frame_count() {
        let f = r.read_frame(i).map_err(|e| e.0)?;
        w.add_points(&r.decode_frame_raw(&f))?;
    }
    w.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cdr_alignment() {
        let mut c = Cdr::new();
        c.u8(1);
        c.u32(2); // pads 3
        c.u8(3);
        c.f64(4.0); // pads 7 (offset 9 -> 16)
        assert_eq!(c.buf.len(), 4 + 16 + 8);
        let mut r = CdrReader::new(&c.buf);
        assert_eq!((r.u8(), r.u32(), r.u8(), r.f64()), (Some(1), Some(2), Some(3), Some(4.0)));
    }

    #[test]
    fn pointcloud2_and_imu_roundtrip() {
        let mut b = PointBatch::default();
        b.push([1.0, -2.0, 0.5], 77, 4, 12.000_000_5);
        b.push([3.0, 4.0, 5.0], 200, 0, 12.000_005_5);
        let d = decode_pointcloud2(&encode_pointcloud2(&b, 0..2)).unwrap();
        assert_eq!((d.width, d.point_step, d.frame_id.as_str()), (2, 26, FRAME_ID));
        assert_eq!(d.stamp_ns, 12_000_000_500);
        assert_eq!(d.fields.len(), 7);
        assert_eq!(d.fields[6], ("timestamp".to_string(), 18, FLOAT64));
        assert_eq!(d.xyz, b.xyz);
        assert_eq!(d.intensity, vec![77.0, 200.0]);
        assert_eq!(d.t_ns, vec![12_000_000_500.0, 12_000_005_500.0]);

        let s = ImuSample { t: 3.25, gyro: [0.1, -0.2, 0.3], acc: [0.0, 0.0, 1.0] };
        let (t, g, a) = decode_imu(&encode_imu(&s)).unwrap();
        assert_eq!(t, 3_250_000_000);
        assert!((g[1] + 0.2).abs() < 1e-7);
        assert!((a[2] - 9.80665).abs() < 1e-9);
    }

    #[test]
    fn custom_msg_roundtrip_and_bag() {
        let mut b = PointBatch::default();
        b.push([1.0, -2.0, 0.5], 77, 0x10, 7.000_000_000);
        b.push([3.0, 4.0, 5.0], 200, 0x00, 7.000_004_950);
        let (base, pts) = decode_custom_msg(&encode_custom_msg(&b)).unwrap();
        assert_eq!(base, 7_000_000_000);
        assert_eq!(pts, vec![(0, [1.0, -2.0, 0.5], 77, 0x10), (4950, [3.0, 4.0, 5.0], 200, 0)]);

        let path = std::env::temp_dir().join(format!("lv-bag-custom-{}.mcap", std::process::id()));
        let mut w = BagWriter::create(&path, false, PointsFormat::LivoxCustom).unwrap();
        w.add_points(&b).unwrap();
        w.finish().unwrap();
        let bytes = std::fs::read(&path).unwrap();
        let m = mcap::MessageStream::new(&bytes).unwrap().next().unwrap().unwrap();
        assert_eq!(m.channel.schema.as_ref().unwrap().name, "livox_ros_driver2/msg/CustomMsg");
        assert_eq!(decode_custom_msg(&m.data).unwrap().1.len(), 2);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn writer_frames_by_100ms_and_reads_back() {
        let path = std::env::temp_dir().join(format!("lv-bag-{}.mcap", std::process::id()));
        let mut w = BagWriter::create(&path, true, PointsFormat::PointCloud2).unwrap();
        // 0.35 s of points at 1 kHz -> frames [5.0,5.1) [5.1,5.2) [5.2,5.3) [5.3,5.35)
        let mut b = PointBatch::default();
        for i in 0..350 {
            b.push([i as f32, 0.0, 0.0], 1, 0, 5.0 + i as f64 * 1e-3 + 1e-6);
        }
        w.add_points(&b).unwrap();
        for i in 0..70 {
            w.add_imu(&ImuSample { t: 5.0 + i as f64 * 0.005, gyro: [0.0; 3], acc: [0.0, 0.0, 1.0] }).unwrap();
        }
        let st = w.finish().unwrap();
        assert_eq!((st.cloud_messages, st.imu_messages, st.points), (4, 70, 350));

        let bytes = std::fs::read(&path).unwrap();
        let mut widths = Vec::new();
        let mut imu = 0;
        for m in mcap::MessageStream::new(&bytes).unwrap() {
            let m = m.unwrap();
            match m.channel.topic.as_str() {
                POINTS_TOPIC => {
                    assert_eq!(m.channel.schema.as_ref().unwrap().name, "sensor_msgs/msg/PointCloud2");
                    assert_eq!(m.channel.message_encoding, "cdr");
                    widths.push(decode_pointcloud2(&m.data).unwrap().width);
                }
                IMU_TOPIC => imu += 1,
                t => panic!("unexpected topic {t}"),
            }
        }
        assert_eq!(widths, vec![100, 100, 100, 50]);
        assert_eq!(imu, 70);
        let summary = mcap::Summary::read(&bytes).unwrap().expect("indexed file");
        assert_eq!(summary.stats.unwrap().message_count, 74);
        let _ = std::fs::remove_file(&path);
    }
}
