//! Summarise an MCAP bag written by the viewer: topics, message counts, time span, points.
//!   cargo run --example mcap_info -- FILE.mcap
use std::collections::BTreeMap;

fn main() {
    let path = std::env::args().nth(1).expect("usage: mcap_info FILE.mcap");
    let bytes = std::fs::read(&path).expect("read");
    let mut per: BTreeMap<String, (u64, u64, u64, String)> = BTreeMap::new();
    let mut points = 0u64;
    let mut acc_z = Vec::new();
    for m in mcap::MessageStream::new(&bytes).expect("mcap") {
        let m = m.expect("message");
        let schema = m.channel.schema.as_ref().map(|s| s.name.clone()).unwrap_or_default();
        let e = per.entry(m.channel.topic.clone()).or_insert((0, u64::MAX, 0, schema));
        e.0 += 1;
        e.1 = e.1.min(m.log_time);
        e.2 = e.2.max(m.log_time);
        if m.channel.topic == livox_viewer::rosbag::POINTS_TOPIC {
            points += if m.channel.schema.as_ref().is_some_and(|s| s.name.ends_with("CustomMsg")) {
                livox_viewer::rosbag::decode_custom_msg(&m.data).map(|(_, p)| p.len() as u64).unwrap_or(0)
            } else {
                livox_viewer::rosbag::decode_pointcloud2(&m.data).map(|c| c.width as u64).unwrap_or(0)
            };
        } else if let Some((_, _, a)) = livox_viewer::rosbag::decode_imu(&m.data) {
            acc_z.push(a[2]);
        }
    }
    let summary = mcap::Summary::read(&bytes).ok().flatten();
    println!("{path}: {} bytes, indexed: {}", bytes.len(), summary.is_some());
    for (topic, (n, t0, t1, schema)) in per {
        println!("  {topic:14} {schema:30} {n:6} messages, {:.2} s", (t1 - t0) as f64 / 1e9);
    }
    println!("  points: {points}");
    if !acc_z.is_empty() {
        println!("  mean IMU acc z: {:.3} m/s^2", acc_z.iter().sum::<f64>() / acc_z.len() as f64);
    }
}
