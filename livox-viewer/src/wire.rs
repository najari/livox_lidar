//! What the `livox-web` bridge sends to the browser over its WebSocket.
//!
//! Binary message: several UDP packets back to back, each as
//! `kind (u8) | length (u16 LE) | packet bytes`. The packets are forwarded unchanged;
//! the browser decodes them with the same `protocol` code as the desktop viewer.
//! Text message: one JSON `Notice`.

use serde::{Deserialize, Serialize};

pub const KIND_POINT: u8 = 1;
pub const KIND_IMU: u8 = 2;
pub const KIND_PUSH: u8 = 3;

pub fn push_record(buf: &mut Vec<u8>, kind: u8, pkt: &[u8]) {
    let len = pkt.len().min(u16::MAX as usize);
    buf.push(kind);
    buf.extend_from_slice(&(len as u16).to_le_bytes());
    buf.extend_from_slice(&pkt[..len]);
}

/// Split a binary message back into (kind, packet). Stops at a truncated record.
pub fn records(msg: &[u8]) -> impl Iterator<Item = (u8, &[u8])> {
    let mut pos = 0;
    std::iter::from_fn(move || {
        if pos + 3 > msg.len() {
            return None;
        }
        let kind = msg[pos];
        let len = u16::from_le_bytes([msg[pos + 1], msg[pos + 2]]) as usize;
        let start = pos + 3;
        if start + len > msg.len() {
            return None;
        }
        pos = start + len;
        Some((kind, &msg[start..pos]))
    })
}

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Notice {
    /// Sent once when the browser connects.
    Hello { lidar_ip: String, host_ip: String, sim: bool },
    Error { message: String },
}

/// The bridge's `/api/info`: what it listens to, and the LVX2 files it can serve.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq, Default)]
pub struct BridgeInfo {
    pub lidar_ip: String,
    pub host_ip: String,
    pub sim: bool,
    pub files: Vec<FileEntry>,
}

/// One entry of the bridge's file list (LVX2 recordings and samples).
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub struct FileEntry {
    pub name: String,
    pub size: u64,
    pub folder: String,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn records_roundtrip_and_truncation() {
        let mut m = Vec::new();
        push_record(&mut m, KIND_POINT, &[1, 2, 3]);
        push_record(&mut m, KIND_IMU, &[]);
        push_record(&mut m, KIND_PUSH, &[9; 300]);
        let got: Vec<(u8, Vec<u8>)> = records(&m).map(|(k, p)| (k, p.to_vec())).collect();
        assert_eq!(got, vec![(1, vec![1, 2, 3]), (2, vec![]), (3, vec![9; 300])]);
        assert_eq!(records(&m[..m.len() - 1]).count(), 2);
    }

    #[test]
    fn notice_json() {
        let n = Notice::Hello { lidar_ip: "192.168.1.3".into(), host_ip: "192.168.1.5".into(), sim: false };
        let s = serde_json::to_string(&n).unwrap();
        assert!(s.starts_with(r#"{"type":"hello""#), "{s}");
        assert_eq!(serde_json::from_str::<Notice>(&s).unwrap(), n);
    }
}
