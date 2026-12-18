use std::net::Ipv4Addr;
use std::path::PathBuf;

use livox_viewer::export;
use livox_viewer::lvx2::{Lvx2Device, Lvx2Reader, Lvx2Writer};
use livox_viewer::protocol::{self as p, PointBatch};
use livox_viewer::sim::Scene;

fn sample() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..").join("samples").join("Indoor_sampledata.lvx2")
}

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("lv-test-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d.join(name)
}

#[test]
fn official_indoor_sample() {
    let path = sample();
    if !path.exists() {
        eprintln!("skipped: {} not downloaded", path.display());
        return;
    }
    let mut r = Lvx2Reader::open(&path).unwrap();
    assert_eq!(r.version, [2, 0, 0, 0]);
    assert_eq!(r.frame_duration_ms, 50);
    assert_eq!(r.devices.len(), 1);
    let d = &r.devices[0];
    assert_eq!((d.sn.as_str(), d.device_type, d.lidar_ip()), ("47MDK9DF710030", 9, Ipv4Addr::new(192, 168, 1, 44)));
    assert_eq!(r.frame_count(), 1534);
    let f = r.read_frame(0).unwrap();
    assert_eq!(f.packages.len(), 104);
    assert!(f.packages.iter().all(|p| p.dot_num() == 96));
    let b = r.decode_frame(&f);
    assert!(b.len() > 5000 && b.len() <= 104 * 96, "{}", b.len());
    assert!(b.xyz.iter().all(|v| v.iter().all(|c| c.abs() < 100.0)));
    let ts: Vec<u64> = f.packages.iter().map(|p| p.timestamp).collect();
    let span = (ts.iter().max().unwrap() - ts.iter().min().unwrap()) as f64 / 1e9;
    assert!(span > 0.040 && span < 0.051, "{span}");
    assert!(!r.read_frame(r.frame_count() - 1).unwrap().packages.is_empty());
}

#[test]
fn rejects_non_lvx2() {
    let p = tmp("bad.lvx2");
    std::fs::write(&p, [b"not a livox file".as_slice(), &[0u8; 100]].concat()).unwrap();
    assert!(Lvx2Reader::open(&p).is_err());
}

fn sim_packets(n: usize) -> Vec<Vec<u8>> {
    let mut scene = Scene::new(5);
    (0..n).map(|i| p::build_point_packet(&scene.next_points(96), i as u16, 1_000_000_000 + i as u64 * 480_000, false)).collect()
}

#[test]
fn writer_reader_roundtrip() {
    let pkts = sim_packets(520); // 520 x 0.48 ms ~ 250 ms -> 5 frames of 50 ms
    let path = tmp("rec.lvx2");
    let dev = Lvx2Device::new("SIM360000000001", Lvx2Device::id_from_ip(Ipv4Addr::new(192, 168, 1, 3)));
    let w = Lvx2Writer::create(&path, &[dev.clone()]).unwrap();
    for (i, pk) in pkts.iter().enumerate() {
        if i == 10 {
            w.add_packet(dev.lidar_id, p::build_imu_packet([0.0; 3], [0.0, 0.0, 1.0], 1_000_000_000)); // skipped
        }
        w.add_packet(dev.lidar_id, pk.clone());
    }
    let stats = w.stats.clone();
    w.close_with_sn(&[(0, "47MDLC10020123")]).unwrap();
    assert_eq!(stats.packets.load(std::sync::atomic::Ordering::Relaxed), 520);
    let mut r = Lvx2Reader::open(&path).unwrap();
    assert_eq!(r.devices[0].sn, "47MDLC10020123"); // patched at close
    assert_eq!(r.devices[0].lidar_ip(), Ipv4Addr::new(192, 168, 1, 3));
    assert_eq!(r.frame_count(), 5);
    let mut got = PointBatch::default();
    let mut n_pk = 0;
    for i in 0..r.frame_count() {
        let f = r.read_frame(i).unwrap();
        assert_eq!(f.index, i as i64);
        n_pk += f.packages.len();
        got.extend(&r.decode_frame(&f));
    }
    assert_eq!(n_pk, 520);
    let (want, _) = p::decode_point_packets(pkts.iter().map(|v| v.as_slice()));
    assert_eq!(got, want);
}

#[test]
fn extrinsics_applied() {
    let pkts = sim_packets(10);
    let path = tmp("ext.lvx2");
    let mut dev = Lvx2Device::new("X", 1);
    dev.extrinsic_enable = true;
    dev.rpy_deg = [0.0, 0.0, 90.0];
    dev.xyz_m = [1.0, 2.0, 3.0];
    let w = Lvx2Writer::create(&path, &[dev]).unwrap();
    for pk in &pkts {
        w.add_packet(1, pk.clone());
    }
    w.close().unwrap();
    let (raw, _) = p::decode_point_packets(pkts.iter().map(|v| v.as_slice()));
    let mut r = Lvx2Reader::open(&path).unwrap();
    let f = r.read_frame(0).unwrap();
    let got = r.decode_frame(&f);
    for (g, w) in got.xyz.iter().zip(&raw.xyz) {
        // yaw 90 deg: (x, y) -> (-y, x), then translate
        assert!((g[0] - (-w[1] + 1.0)).abs() < 1e-4 && (g[1] - (w[0] + 2.0)).abs() < 1e-4 && (g[2] - (w[2] + 3.0)).abs() < 1e-4);
    }
}

#[test]
fn pcd_ply_roundtrip() {
    let mut scene = Scene::new(3);
    let (b, _) = p::decode_point_packets([p::build_point_packet(&scene.next_points(96), 0, 0, false).as_slice()]);
    for name in ["a.pcd", "a.ply"] {
        let path = tmp(name);
        assert_eq!(export::export(&path, &b.xyz, &b.refl).unwrap(), b.len());
        let (xyz, refl) = export::read_back(&path).unwrap();
        assert_eq!((xyz, refl), (b.xyz.clone(), b.refl.clone()));
    }
    let head = std::fs::read(tmp("a.pcd")).unwrap();
    let head = String::from_utf8_lossy(&head[..200]);
    assert!(head.contains(&format!("POINTS {}", b.len())) && head.contains("DATA binary"));
}

#[test]
fn lvx2_to_mcap_keeps_every_point() {
    use livox_viewer::rosbag;
    let pkts = sim_packets(520); // ~250 ms
    let path = tmp("conv.lvx2");
    let mut dev = Lvx2Device::new("X", 1);
    dev.extrinsic_enable = true; // conversion must ignore it (lidar frame)
    dev.rpy_deg = [0.0, 0.0, 90.0];
    let w = Lvx2Writer::create(&path, &[dev]).unwrap();
    for pk in &pkts {
        w.add_packet(1, pk.clone());
    }
    w.close().unwrap();
    let out = tmp("conv.mcap");
    let st = rosbag::convert_lvx2(&path, &out, rosbag::PointsFormat::PointCloud2).unwrap();
    let (raw, _) = p::decode_point_packets(pkts.iter().map(|v| v.as_slice()));
    assert_eq!(st.points, raw.len() as u64);
    assert_eq!(st.imu_messages, 0);
    let bytes = std::fs::read(&out).unwrap();
    let mut got: Vec<[f32; 3]> = Vec::new();
    let mut n = 0;
    for m in mcap::MessageStream::new(&bytes).unwrap() {
        let m = m.unwrap();
        assert_eq!(m.channel.topic, rosbag::POINTS_TOPIC);
        let c = rosbag::decode_pointcloud2(&m.data).unwrap();
        assert_eq!(m.log_time, c.stamp_ns);
        got.extend(c.xyz);
        n += 1;
    }
    assert_eq!(n as u64, st.cloud_messages);
    assert!((3..=4).contains(&n), "{n} messages for ~250 ms"); // 100 ms frames
    assert_eq!(got, raw.xyz); // lidar frame, same order
}
