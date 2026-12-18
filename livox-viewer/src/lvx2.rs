//! LVX2 v2.0.0.0 reader and writer (Livox "LVX2 Specifications" v1.0, 2023-06).
//!
//! public header (24) | private header (5) | device info (63 x N) | frames.
//! Frame = header (current offset, next offset, index: 3 x i64) + packages.
//! Package = 27-byte header + points (14 bytes each for data type 1, 8 for type 2).

use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;

use crossbeam_channel::{unbounded, Sender};

use crate::protocol::{self as p, PointBatch};

pub const SIGNATURE: &[u8] = b"livox_tech";
pub const MAGIC: u32 = 0xAC0E_A767;
pub const FRAME_MS: u32 = 50;
const PUB_LEN: usize = 24;
const PRIV_LEN: usize = 5;
const DEV_LEN: usize = 63;
const FRAME_HDR_LEN: usize = 24;
const PKG_LEN: usize = 27;

#[derive(Debug)]
pub struct Lvx2Error(pub String);
impl std::fmt::Display for Lvx2Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for Lvx2Error {}
impl From<std::io::Error> for Lvx2Error {
    fn from(e: std::io::Error) -> Self {
        Lvx2Error(format!("파일 오류: {e}"))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Lvx2Device {
    pub sn: String,
    pub hub_sn: [u8; 16],
    pub lidar_id: u32,
    pub lidar_type: u8,
    pub device_type: u8,
    pub extrinsic_enable: bool,
    pub rpy_deg: [f32; 3],
    pub xyz_m: [f32; 3],
}

impl Lvx2Device {
    pub fn new(sn: &str, lidar_id: u32) -> Self {
        Self { sn: sn.into(), hub_sn: [0; 16], lidar_id, lidar_type: 0, device_type: 9, extrinsic_enable: false, rpy_deg: [0.0; 3], xyz_m: [0.0; 3] }
    }

    /// The official files store the lidar IP in the LiDAR ID field (little-endian bytes = octets).
    pub fn lidar_ip(&self) -> Ipv4Addr {
        let b = self.lidar_id.to_le_bytes();
        Ipv4Addr::new(b[0], b[1], b[2], b[3])
    }

    pub fn id_from_ip(ip: Ipv4Addr) -> u32 {
        u32::from_le_bytes(ip.octets())
    }

    /// R = Rz(yaw) * Ry(pitch) * Rx(roll), row-major.
    pub fn rotation(&self) -> [[f32; 3]; 3] {
        p::rpy_matrix(self.rpy_deg[0], self.rpy_deg[1], self.rpy_deg[2])
    }
}

#[derive(Debug, Clone)]
pub struct Package {
    pub lidar_id: u32,
    pub time_type: u8,
    pub timestamp: u64,
    pub udp_cnt: u16,
    pub data_type: u8,
    pub frame_cnt: u8,
    pub points: Vec<u8>,
}

impl Package {
    pub fn dot_num(&self) -> usize {
        p::record_size(self.data_type).map(|s| self.points.len() / s).unwrap_or(0)
    }
}

#[derive(Debug, Clone)]
pub struct Frame {
    pub index: i64,
    pub packages: Vec<Package>,
}

/// Anything the reader can seek in: a file natively, an in-memory buffer in the browser.
pub trait ReadSeek: Read + Seek + Send {}
impl<T: Read + Seek + Send> ReadSeek for T {}

pub struct Lvx2Reader {
    pub path: PathBuf,
    file: Box<dyn ReadSeek>,
    size: u64,
    pub version: [u8; 4],
    pub frame_duration_ms: u32,
    pub devices: Vec<Lvx2Device>,
    data_offset: u64,
    offsets: Vec<u64>,
}

impl Lvx2Reader {
    pub fn open(path: impl AsRef<Path>) -> Result<Self, Lvx2Error> {
        let path = path.as_ref().to_path_buf();
        let file = File::open(&path)?;
        let size = file.metadata()?.len();
        Self::from_source(path, Box::new(file), size)
    }

    /// Read a whole file already in memory (browser upload or download).
    pub fn from_bytes(name: &str, bytes: Vec<u8>) -> Result<Self, Lvx2Error> {
        let size = bytes.len() as u64;
        Self::from_source(PathBuf::from(name), Box::new(std::io::Cursor::new(bytes)), size)
    }

    fn from_source(path: PathBuf, mut file: Box<dyn ReadSeek>, size: u64) -> Result<Self, Lvx2Error> {
        let mut hdr = [0u8; PUB_LEN + PRIV_LEN];
        file.read_exact(&mut hdr).map_err(|_| Lvx2Error("LVX2 파일이 아닙니다 (너무 짧음)".into()))?;
        if &hdr[..10] != SIGNATURE {
            return Err(Lvx2Error("LVX2 파일이 아닙니다 (서명 불일치)".into()));
        }
        let version = [hdr[16], hdr[17], hdr[18], hdr[19]];
        let magic = p::u32le(&hdr, 20);
        if magic != MAGIC {
            return Err(Lvx2Error(format!("LVX2 매직 코드 불일치: 0x{magic:08X}")));
        }
        if version[0] != 2 {
            return Err(Lvx2Error(format!("지원하지 않는 LVX 버전 {}.{}.{}.{}", version[0], version[1], version[2], version[3])));
        }
        let frame_duration_ms = p::u32le(&hdr, 24);
        let n_dev = hdr[28] as usize;
        let mut devices = Vec::with_capacity(n_dev);
        for _ in 0..n_dev {
            let mut d = [0u8; DEV_LEN];
            file.read_exact(&mut d).map_err(|_| Lvx2Error("장치 정보가 잘렸습니다".into()))?;
            let f = |o: usize| p::f32le(&d, o);
            devices.push(Lvx2Device {
                sn: p::cstr(&d[0..16]),
                hub_sn: d[16..32].try_into().unwrap(),
                lidar_id: p::u32le(&d, 32),
                lidar_type: d[36],
                device_type: d[37],
                extrinsic_enable: d[38] != 0,
                rpy_deg: [f(39), f(43), f(47)],
                xyz_m: [f(51), f(55), f(59)],
            });
        }
        let data_offset = (PUB_LEN + PRIV_LEN + DEV_LEN * n_dev) as u64;
        let mut r = Self { path, file, size, version, frame_duration_ms, devices, data_offset, offsets: Vec::new() };
        r.index_frames()?;
        Ok(r)
    }

    /// Follow the next-offset chain (reads 24 bytes per frame).
    fn index_frames(&mut self) -> Result<(), Lvx2Error> {
        let mut off = self.data_offset;
        let mut h = [0u8; FRAME_HDR_LEN];
        while off + FRAME_HDR_LEN as u64 <= self.size {
            self.file.seek(SeekFrom::Start(off))?;
            self.file.read_exact(&mut h)?;
            let cur = p::u64le(&h, 0);
            let next = p::u64le(&h, 8);
            if cur != off || next <= off {
                break;
            }
            self.offsets.push(off);
            off = next;
        }
        Ok(())
    }

    pub fn frame_count(&self) -> usize {
        self.offsets.len()
    }

    pub fn duration_s(&self) -> f64 {
        self.frame_count() as f64 * self.frame_duration_ms as f64 / 1000.0
    }

    pub fn read_frame(&mut self, i: usize) -> Result<Frame, Lvx2Error> {
        let off = *self.offsets.get(i).ok_or_else(|| Lvx2Error(format!("프레임 {i} 없음")))?;
        self.file.seek(SeekFrom::Start(off))?;
        let mut h = [0u8; FRAME_HDR_LEN];
        self.file.read_exact(&mut h)?;
        let next = p::u64le(&h, 8).min(self.size);
        let mut body = vec![0u8; (next - off) as usize - FRAME_HDR_LEN];
        self.file.read_exact(&mut body)?;
        let mut frame = Frame { index: p::u64le(&h, 16) as i64, packages: Vec::new() };
        let mut pos = 0;
        while pos + PKG_LEN <= body.len() {
            let b = &body[pos..];
            let data_type = b[17];
            let len = p::u32le(b, 18) as usize;
            pos += PKG_LEN;
            if !matches!(data_type, p::DT_CART_HIGH | p::DT_CART_LOW) || pos + len > body.len() {
                break;
            }
            frame.packages.push(Package {
                lidar_id: p::u32le(b, 1),
                time_type: b[6],
                timestamp: p::u64le(b, 7),
                udp_cnt: p::u16le(b, 15),
                data_type,
                frame_cnt: b[22],
                points: body[pos..pos + len].to_vec(),
            });
            pos += len;
        }
        Ok(frame)
    }

    /// All points of a frame in metres, extrinsics applied where enabled.
    pub fn decode_frame(&self, frame: &Frame) -> PointBatch {
        self.decode_frame_with(frame, true)
    }

    /// Points of a frame in the lidar's own frame (no extrinsics), for export to other tools.
    pub fn decode_frame_raw(&self, frame: &Frame) -> PointBatch {
        self.decode_frame_with(frame, false)
    }

    fn decode_frame_with(&self, frame: &Frame, extrinsics: bool) -> PointBatch {
        let mut out = PointBatch::with_capacity(frame.packages.len() * 96);
        for pk in &frame.packages {
            let start = out.len();
            let n = pk.dot_num();
            let step = p::point_step_s(p::MID360_TIME_INTERVAL, n);
            p::decode_records(pk.data_type, &pk.points, n, pk.timestamp as f64 * 1e-9, step, &mut out);
            if !extrinsics {
                continue;
            }
            if let Some(dev) = self.devices.iter().find(|d| d.lidar_id == pk.lidar_id && d.extrinsic_enable) {
                let r = dev.rotation();
                let t = dev.xyz_m;
                for v in &mut out.xyz[start..] {
                    let [x, y, z] = *v;
                    *v = [
                        r[0][0] * x + r[0][1] * y + r[0][2] * z + t[0],
                        r[1][0] * x + r[1][1] * y + r[1][2] * z + t[1],
                        r[2][0] * x + r[2][1] * y + r[2][2] * z + t[2],
                    ];
                }
            }
        }
        out
    }
}

/// Writes raw Mid-360 point packets as LVX2 on its own thread. Packets are grouped into
/// 50 ms frames by their own timestamps. IMU packets are skipped (LVX2 holds points only).
pub struct Lvx2Writer {
    pub path: PathBuf,
    tx: Option<Sender<(u32, Vec<u8>)>>,
    handle: Option<JoinHandle<Result<(), Lvx2Error>>>,
    pub stats: Arc<WriterStats>,
}

#[derive(Default)]
pub struct WriterStats {
    pub frames: AtomicU64,
    pub packets: AtomicU64,
    pub bytes: AtomicU64,
}

impl Lvx2Writer {
    pub fn create(path: impl AsRef<Path>, devices: &[Lvx2Device]) -> Result<Self, Lvx2Error> {
        let path = path.as_ref().to_path_buf();
        let mut out = BufWriter::with_capacity(1 << 20, File::create(&path)?);
        let mut sig = [0u8; 16];
        sig[..10].copy_from_slice(SIGNATURE);
        out.write_all(&sig)?;
        out.write_all(&[2, 0, 0, 0])?;
        out.write_all(&MAGIC.to_le_bytes())?;
        out.write_all(&FRAME_MS.to_le_bytes())?;
        out.write_all(&[devices.len() as u8])?;
        for d in devices {
            let mut sn = d.sn.as_bytes().to_vec();
            sn.resize(16, 0);
            out.write_all(&sn[..16])?;
            out.write_all(&d.hub_sn)?;
            out.write_all(&d.lidar_id.to_le_bytes())?;
            out.write_all(&[d.lidar_type, d.device_type, d.extrinsic_enable as u8])?;
            for v in d.rpy_deg.iter().chain(d.xyz_m.iter()) {
                out.write_all(&v.to_le_bytes())?;
            }
        }
        let header_len = (PUB_LEN + PRIV_LEN + DEV_LEN * devices.len()) as u64;
        let stats = Arc::new(WriterStats::default());
        stats.bytes.store(header_len, Ordering::Relaxed);
        let (tx, rx) = unbounded::<(u32, Vec<u8>)>();
        let st = stats.clone();
        let handle = std::thread::Builder::new()
            .name("lvx2-writer".into())
            .spawn(move || {
                let mut w = FrameAssembler { out, offset: header_len, pending: Vec::new(), frame_start: None, stats: st };
                for (id, pkt) in rx {
                    w.add(id, &pkt)?;
                }
                w.flush_frame()?;
                w.out.flush()?;
                Ok(())
            })
            .map_err(|e| Lvx2Error(e.to_string()))?;
        Ok(Self { path, tx: Some(tx), handle: Some(handle), stats })
    }

    /// Thread-safe sender for the receive thread.
    pub fn sender(&self) -> Sender<(u32, Vec<u8>)> {
        self.tx.as_ref().unwrap().clone()
    }

    pub fn add_packet(&self, lidar_id: u32, pkt: Vec<u8>) {
        if let Some(tx) = &self.tx {
            let _ = tx.send((lidar_id, pkt));
        }
    }

    /// Flushes and closes. All senders handed out must have been dropped.
    pub fn close(self) -> Result<(), Lvx2Error> {
        self.close_with_sn(&[])
    }

    /// Like `close`, then rewrites device serial numbers in the header (fixed 16-byte fields).
    /// A recording can start before the lidar has told us its serial.
    pub fn close_with_sn(mut self, serials: &[(usize, &str)]) -> Result<(), Lvx2Error> {
        self.tx = None;
        match self.handle.take().map(|h| h.join()) {
            Some(Ok(r)) => r?,
            Some(Err(_)) => return Err(Lvx2Error("녹화 스레드가 비정상 종료했습니다".into())),
            None => {}
        }
        if !serials.is_empty() {
            let mut f = std::fs::OpenOptions::new().write(true).open(&self.path)?;
            for (i, sn) in serials {
                let mut b = sn.as_bytes().to_vec();
                b.resize(16, 0);
                f.seek(SeekFrom::Start((PUB_LEN + PRIV_LEN + DEV_LEN * i) as u64))?;
                f.write_all(&b[..16])?;
            }
        }
        Ok(())
    }
}

struct FrameAssembler {
    out: BufWriter<File>,
    offset: u64,
    pending: Vec<u8>,
    frame_start: Option<u64>,
    stats: Arc<WriterStats>,
}

impl FrameAssembler {
    fn add(&mut self, lidar_id: u32, pkt: &[u8]) -> Result<(), Lvx2Error> {
        let Ok(h) = p::parse_point_header(pkt) else { return Ok(()) };
        if !matches!(h.data_type, p::DT_CART_HIGH | p::DT_CART_LOW) {
            return Ok(());
        }
        let size = p::record_size(h.data_type).unwrap();
        let end = (p::POINT_HEADER_LEN + h.dot_num as usize * size).min(pkt.len());
        let points = &pkt[p::POINT_HEADER_LEN..end];
        let frame_ns = FRAME_MS as u64 * 1_000_000;
        let start = *self.frame_start.get_or_insert(h.timestamp);
        if h.timestamp >= start + frame_ns && !self.pending.is_empty() {
            self.flush_frame()?;
            let steps = ((h.timestamp - start) / frame_ns).max(1);
            self.frame_start = Some(start + steps * frame_ns);
        }
        let b = &mut self.pending;
        b.push(h.version);
        b.extend_from_slice(&lidar_id.to_le_bytes());
        b.push(8); // LiDAR_Type: reserved; the official sample files carry 8
        b.push(h.time_type);
        b.extend_from_slice(&h.timestamp.to_le_bytes());
        b.extend_from_slice(&h.udp_cnt.to_le_bytes());
        b.push(h.data_type);
        b.extend_from_slice(&(points.len() as u32).to_le_bytes());
        b.push(h.frame_cnt);
        b.extend_from_slice(&[0; 4]);
        b.extend_from_slice(points);
        self.stats.packets.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    fn flush_frame(&mut self) -> Result<(), Lvx2Error> {
        if self.pending.is_empty() {
            return Ok(());
        }
        let cur = self.offset;
        let next = cur + (FRAME_HDR_LEN + self.pending.len()) as u64;
        let index = self.stats.frames.load(Ordering::Relaxed);
        self.out.write_all(&cur.to_le_bytes())?;
        self.out.write_all(&next.to_le_bytes())?;
        self.out.write_all(&index.to_le_bytes())?;
        self.out.write_all(&self.pending)?;
        self.pending.clear();
        self.offset = next;
        self.stats.frames.fetch_add(1, Ordering::Relaxed);
        self.stats.bytes.store(next, Ordering::Relaxed);
        Ok(())
    }
}
