//! Read-only check of the extension keys on a real lidar (query 0x0101 only, nothing is set).
//!   cargo run --example ext_query -- [LIDAR_IP] [HOST_IP]
use std::net::Ipv4Addr;
use std::time::Duration;

use livox_viewer::device::ControlClient;
use livox_viewer::protocol as p;

fn main() {
    let mut a = std::env::args().skip(1);
    let lidar: Ipv4Addr = a.next().unwrap_or("192.168.1.3".into()).parse().expect("lidar ip");
    let host: Ipv4Addr = a.next().unwrap_or("192.168.1.5".into()).parse().expect("host ip");
    let c = ControlClient::new(lidar, host).expect("bind").with_timeout(Duration::from_millis(800), 1);
    match c.status() {
        Ok(st) => println!("{} {} fw {}", st.model(), st.sn, st.firmware),
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(1)
        }
    }
    let e = c.query_extended().expect("query");
    println!("install_attitude {:?}", e.install);
    println!("fov_cfg0 {:?}  fov_cfg1 {:?}  fov_en {:?}", e.fov[0], e.fov[1], e.fov_en);
    println!("detect_mode {:?}  time_filter {:?}  imu_cfg {:?}", e.detect_mode, e.time_filter, e.imu_cfg);
    println!("time_sync {:?} offset_ns {:?}", e.time_sync_type.map(p::time_sync_text), e.time_offset_ns);
    println!("diag {:?} levels {:?}  hms {:?}", e.diag, e.diag.map(|d| d.levels()), e.hms);
    println!("missing {:?}", e.missing.iter().map(|k| format!("0x{k:04X}")).collect::<Vec<_>>());
}
