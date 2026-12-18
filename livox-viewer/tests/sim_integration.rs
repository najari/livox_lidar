//! UDP end to end against the fake lidar on 127.0.0.1 with the real ports.
//! The fake lidar binds fixed ports, so these tests run one at a time.

use std::net::Ipv4Addr;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use livox_viewer::device::{discover, ControlClient, DiscoverOptions};
use livox_viewer::protocol::{self as p, LidarIpCfg};
use livox_viewer::sim::FakeLidar;
use livox_viewer::source::{LossCounter, Source};

static SERIAL: Mutex<()> = Mutex::new(());
const LO: Ipv4Addr = Ipv4Addr::LOCALHOST;

fn lidar() -> (std::sync::MutexGuard<'static, ()>, FakeLidar) {
    let g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    (g, FakeLidar::start().expect("fake lidar ports busy"))
}

fn client() -> ControlClient {
    ControlClient::new(LO, LO).unwrap()
}

#[test]
fn discovery_and_status() {
    let (_g, _l) = lidar();
    let found = discover(&DiscoverOptions::loopback()).unwrap();
    assert_eq!(found.len(), 1);
    assert_eq!((found[0].sn.as_str(), found[0].ip, found[0].model()), ("SIM360000000001", LO, "Mid-360".to_string()));
    let st = client().status().unwrap();
    assert_eq!((st.sn.as_str(), st.firmware.as_str(), st.model().as_str()), ("SIM360000000001", "13.18.0221", "Mid-360"));
    assert_eq!(st.point_host.unwrap().host_port, 56301);
    assert_eq!(st.work_state_text(), "측정 중");
}

fn receive(secs: f32) -> (u64, u64, u64, u64, bool, bool) {
    let mut src = Source::live(LO, LO, LO).unwrap();
    let (mut points, mut imu, mut status) = (0u64, false, false);
    let end = Instant::now() + Duration::from_secs_f32(secs);
    while Instant::now() < end {
        std::thread::sleep(Duration::from_millis(50));
        let u = src.poll();
        points += u.batches.iter().map(|b| b.len() as u64).sum::<u64>();
        imu |= u.imu.is_some_and(|i| (i.acc[2] - 1.0).abs() < 0.05);
        status |= u.status.is_some_and(|kv| p::kv_get(&kv, p::KEY_SN).map(p::cstr).as_deref() == Some("SIM360000000001"));
    }
    let c = &src.shared.counters;
    let r = (c.packets.load(Relaxed), points, c.lost.load(Relaxed), c.bad.load(Relaxed), imu, status);
    src.stop();
    r
}

#[test]
fn live_stream_rate_push_and_imu() {
    let (_g, _l) = lidar();
    std::thread::sleep(Duration::from_millis(200));
    let (packets, points, lost, bad, imu, status) = receive(2.2);
    // the receive path keeps up with ~2083 packets/s (200k raw points/s); valid points are fewer
    // because the simulated room has an open roof and a doorway (no return)
    assert!(packets as f32 / 2.2 > 1900.0, "packets {packets}");
    assert!(points > packets * 96 * 3 / 10, "points {points}");
    assert_eq!((lost, bad), (0, 0));
    assert!(imu && status);
}

#[test]
fn work_mode_stops_and_resumes_points() {
    let (_g, _l) = lidar();
    let c = client();
    c.set_work_mode(p::WORK_MODE_IDLE).unwrap();
    assert_eq!(c.status().unwrap().work_state_text(), "대기");
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(receive(0.6).0, 0);
    c.set_work_mode(p::WORK_MODE_SAMPLING).unwrap();
    assert!(receive(0.6).0 > 500);
}

#[test]
fn ip_change_takes_effect_after_reboot() {
    let (_g, l) = lidar();
    let c = client();
    let new = LidarIpCfg { ip: Ipv4Addr::new(192, 168, 1, 30), mask: Ipv4Addr::new(255, 255, 255, 0), gateway: Ipv4Addr::new(192, 168, 1, 1) };
    c.set_lidar_ip(&new).unwrap();
    assert_eq!(c.status().unwrap().lidar_ip.unwrap().ip, LO);
    c.reboot(100).unwrap();
    assert_eq!(c.status().unwrap().lidar_ip, Some(new));
    assert_eq!(l.reboots(), 1);
    c.set_host_ip(LO).unwrap();
    let st = c.status().unwrap();
    assert_eq!((st.imu_host.unwrap().host_port, st.state_host.unwrap().host_port), (56401, 56201));
    let err = c.set_params(&[(p::KEY_SN, vec![b'x'; 16])]).unwrap_err();
    assert!(err.0.contains("읽기 전용"), "{err}");
}

#[test]
fn no_answer_fails_fast() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let t = Instant::now();
    let c = client().with_timeout(Duration::from_millis(200), 2);
    let err = c.query(&[p::KEY_SN]).unwrap_err();
    assert!(err.0.contains("응답하지 않습니다"));
    assert!(t.elapsed() < Duration::from_millis(1500));
}

#[test]
fn port_in_use_is_reported() {
    let (_g, _l) = lidar();
    let first = Source::live(LO, LO, LO).unwrap();
    let err = Source::live(LO, LO, LO).err().expect("second bind must fail");
    assert!(err.0.contains("다른 프로그램이 쓰고 있습니다"), "{err}");
    drop(first);
}

#[test]
fn loss_counter() {
    let mut lc = LossCounter::default();
    let lost: u64 = [0u16, 1, 2, 5, 6, 0, 1, 3, 3, 65535, 0].iter().map(|&c| lc.lost(c)).sum();
    assert_eq!(lost, 2 + 1 + 0); // 3,4 and 2 missing; restart, duplicate and 16-bit wrap are not loss
}

// ------------------------------------------------------------------ 2026-12 extension

#[test]
fn extended_settings_read_write() {
    use livox_viewer::protocol::{FovCfg, ImuSensorCfg, InstallAttitude};
    let (_g, _l) = lidar();
    let c = client();
    let cur = c.query_extended().unwrap();
    assert!(cur.missing.is_empty(), "{:?}", cur.missing);
    assert_eq!((cur.detect_mode, cur.fov_en, cur.time_sync_type), (Some(0), Some(0), Some(0)));
    assert_eq!(cur.diag.unwrap().worst(), 0);
    assert_eq!(cur.hms.as_deref(), Some(&[][..]));

    let mut want = cur.clone();
    want.install = Some(InstallAttitude { roll_deg: 0.5, pitch_deg: -1.0, yaw_deg: 90.0, x_mm: 10, y_mm: 20, z_mm: 300 });
    want.fov[0] = Some(FovCfg { yaw_start: 0, yaw_stop: 90, pitch_start: -5, pitch_stop: 30 });
    want.fov_en = Some(1);
    want.detect_mode = Some(1);
    want.imu_cfg = Some(ImuSensorCfg { rate: 0, accel_range: 1, gyro_range: 0 });
    let changes = cur.changes(&want);
    assert_eq!(changes.len(), 5, "{changes:?}");
    assert!(changes.iter().any(|(_, _, l)| l.contains("감지 모드: 보통 → 민감")));
    c.set_params(&changes.iter().map(|(k, v, _)| (*k, v.clone())).collect::<Vec<_>>()).unwrap();
    let got = c.query_extended().unwrap();
    assert_eq!((got.install, got.fov[0], got.fov_en, got.detect_mode, got.imu_cfg), (want.install, want.fov[0], want.fov_en, want.detect_mode, want.imu_cfg));
    assert!(got.changes(&want).is_empty());

    // the simulator refuses what the protocol forbids
    let bad = FovCfg { yaw_start: 0, yaw_stop: 400, pitch_start: 0, pitch_stop: 10 };
    let err = c.set_params(&[(p::KEY_FOV_CFG1, bad.encode())]).unwrap_err();
    assert!(err.0.contains("범위 밖"), "{err}");
}

#[test]
fn fov_window_cuts_points() {
    use livox_viewer::protocol::FovCfg;
    let (_g, _l) = lidar();
    let c = client();
    let w = FovCfg { yaw_start: 0, yaw_stop: 90, pitch_start: -7, pitch_stop: 52 };
    c.set_params(&[(p::KEY_FOV_CFG0, w.encode()), (p::KEY_FOV_CFG_EN, vec![1])]).unwrap();
    std::thread::sleep(Duration::from_millis(100));
    let mut src = Source::live(LO, LO, LO).unwrap();
    std::thread::sleep(Duration::from_millis(600));
    let u = src.poll();
    src.stop();
    let pts: Vec<_> = u.batches.iter().flat_map(|b| b.xyz.iter().copied()).collect();
    assert!(pts.len() > 10_000, "{}", pts.len());
    // dust points sit close to the sensor but keep their direction, so every point is in yaw 0..90
    let outside = pts.iter().filter(|q| q[1].atan2(q[0]).to_degrees() < -1.0 || q[1].atan2(q[0]).to_degrees() > 91.0).count();
    assert_eq!(outside, 0);
}

#[test]
fn imu_samples_are_all_delivered() {
    let (_g, _l) = lidar();
    std::thread::sleep(Duration::from_millis(100));
    let mut src = Source::live(LO, LO, LO).unwrap();
    let mut samples = Vec::new();
    let end = Instant::now() + Duration::from_secs(1);
    while Instant::now() < end {
        std::thread::sleep(Duration::from_millis(100));
        samples.extend(src.poll().imu_samples);
    }
    src.stop();
    assert!((180..=210).contains(&samples.len()), "{} samples in 1 s", samples.len());
    assert!(samples.windows(2).all(|w| w[1].t > w[0].t));
}
