//! F3 end to end without sockets: the simulated room seen by a lidar turning at 30 deg/s,
//! compensated with the gyro rate the simulator reports.

use livox_viewer::deskew::Deskew;
use livox_viewer::protocol::{self as p, ImuSample};
use livox_viewer::sim::Scene;

/// Distance from a point to the nearest face of the simulated room (x -6..6, y -4..5, z -1.2..2.3).
fn wall_distance(q: [f32; 3]) -> f32 {
    let d = [q[0] + 6.0, 6.0 - q[0], q[1] + 4.0, 5.0 - q[1], q[2] + 1.2, 2.3 - q[2]];
    d.iter().map(|v| v.abs()).fold(f32::MAX, f32::min)
}

fn median(mut v: Vec<f32>) -> f32 {
    v.sort_by(f32::total_cmp);
    v[v.len() / 2]
}

#[test]
fn rotating_lidar_is_straightened() {
    let rate_dps = 30.0f32;
    let mut scene = Scene::new(7).with_rotation(rate_dps);
    let mut deskew = Deskew::new();
    let step = p::point_step_s(p::MID360_TIME_INTERVAL, 96);
    let (mut raw, mut fixed) = (Vec::new(), Vec::new());
    // 1.2 s: IMU at 200 Hz, point packets every 0.48 ms
    let mut t_imu = 0.0;
    for k in 0..2500 {
        let t0 = k as f64 * 480e-6;
        while t_imu <= t0 + 0.01 {
            deskew.add_imu(&ImuSample { t: t_imu, gyro: [0.0, 0.0, rate_dps.to_radians()], acc: [0.0, 0.0, 1.0] });
            t_imu += 0.005;
        }
        let pkt = p::build_point_packet(&scene.next_points_at(96, t0, step), 0, (t0 * 1e9) as u64, false);
        let (mut b, _) = p::decode_point_packets([pkt.as_slice()]);
        let keep: Vec<usize> = (0..b.len()).filter(|&i| b.tag[i] == 0).collect(); // no dust
        raw.extend(keep.iter().map(|&i| b.xyz[i]));
        assert!(deskew.apply(&mut b));
        fixed.extend(keep.iter().map(|&i| b.xyz[i]));
    }
    // Without compensation the room is smeared over 36 deg of yaw; with it, points sit on the walls
    // (objects in the room make a small share of points lie off the walls either way).
    let before = median(raw.iter().map(|&q| wall_distance(q)).collect());
    let after = median(fixed.iter().map(|&q| wall_distance(q)).collect());
    assert!(after < 0.02, "after {after}");
    assert!(before > 10.0 * after, "before {before}, after {after}");
}
