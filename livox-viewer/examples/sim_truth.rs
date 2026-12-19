//! Compare a FAST-LIO odometry CSV (tools/slam/odom_log.py: t,x,y,z,yaw_rad) with the
//! simulator's true motion.
//!
//! cargo run --example sim_truth -- ODOM.csv --move circle,1.2,0.5 [--rotate DPS] [--ext X,Y,Z]
//!
//! Odometry stamps are on the lidar clock, which for the simulator is seconds since it
//! started, so they index `Motion::pose` directly. FAST-LIO reports the IMU pose in a frame
//! anchored at its first IMU pose; `--ext` is the lidar position in the IMU frame from the
//! FAST-LIO config (mid360.yaml: -0.011,-0.02344,0.04412). The simulator has no lever arm, so
//! each pose is moved back to the lidar origin before comparing.

use livox_viewer::sim::{Motion, MovePath, MOVE_RAMP_S, MOVE_STILL_S};

fn main() {
    let mut csv = None;
    let mut spec = String::new();
    let mut rotate_dps = 0.0f64;
    let mut ext = [-0.011, -0.02344, 0.04412];
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().expect("value missing");
        match a.as_str() {
            "--move" => spec = val(),
            "--rotate" => rotate_dps = val().parse().expect("--rotate DPS"),
            "--ext" => {
                let v: Vec<f64> = val().split(',').map(|s| s.trim().parse().expect("--ext X,Y,Z")).collect();
                ext = [v[0], v[1], v[2]];
            }
            _ => csv = Some(a),
        }
    }
    let csv = csv.expect("usage: sim_truth ODOM.csv --move circle,R,V|line,A,V [--rotate DPS] [--ext X,Y,Z]");
    let path = MovePath::parse(&spec).unwrap_or_else(|e| panic!("{e}"));
    let motion = Motion { path, rotate_rad_s: rotate_dps.to_radians() };

    let text = std::fs::read_to_string(&csv).expect("read csv");
    let rows: Vec<[f64; 5]> = text
        .lines()
        .skip(1)
        .filter_map(|l| {
            let v: Vec<f64> = l.split(',').filter_map(|s| s.trim().parse().ok()).collect();
            (v.len() == 5).then(|| [v[0], v[1], v[2], v[3], v[4]])
        })
        .collect();
    assert!(!rows.is_empty(), "no rows in {csv}");

    let wrap = |a: f64| (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    let moving_from = MOVE_STILL_S + if path.is_some() { MOVE_RAMP_S } else { 0.0 };
    let (mut se, mut se_moving, mut n_moving, mut max_e, mut se_yaw, mut max_yaw) = (0.0, 0.0, 0usize, 0.0f64, 0.0, 0.0f64);
    let (mut se_h, mut max_h, mut sum_z, mut se_z) = (0.0, 0.0f64, 0.0, 0.0);
    let (mut len_true, mut len_est) = (0.0, 0.0);
    let mut prev: Option<([f64; 3], [f64; 3])> = None;
    let mut last = None;
    for r in &rows {
        let (t, yaw) = (r[0], r[4]);
        // IMU pose in FAST-LIO's frame -> lidar origin in the simulator's world frame.
        let (s, c) = yaw.sin_cos();
        let est = [
            r[1] + c * ext[0] - s * ext[1] - ext[0],
            r[2] + s * ext[0] + c * ext[1] - ext[1],
            r[3] + ext[2] - ext[2],
        ];
        let (truth, yaw_true) = motion.pose(t);
        let e = ((est[0] - truth[0]).powi(2) + (est[1] - truth[1]).powi(2) + (est[2] - truth[2]).powi(2)).sqrt();
        let ey = wrap(yaw - yaw_true);
        let eh = ((est[0] - truth[0]).powi(2) + (est[1] - truth[1]).powi(2)).sqrt();
        let ez = est[2] - truth[2];
        se_h += eh * eh;
        max_h = max_h.max(eh);
        sum_z += ez;
        se_z += ez * ez;
        se += e * e;
        max_e = max_e.max(e);
        se_yaw += ey * ey;
        max_yaw = max_yaw.max(ey.abs());
        if t >= moving_from {
            se_moving += e * e;
            n_moving += 1;
        }
        if let Some((pe, pt)) = prev {
            len_est += (0..3).map(|i| (est[i] - pe[i]).powi(2)).sum::<f64>().sqrt();
            len_true += (0..3).map(|i| (truth[i] - pt[i]).powi(2)).sum::<f64>().sqrt();
        }
        prev = Some((est, truth));
        last = Some((t, est, truth, e, ey));
    }
    let n = rows.len() as f64;
    println!("odometry {} rows, t {:.2}..{:.2} s; motion {:?}, rotate {rotate_dps} deg/s", rows.len(), rows[0][0], rows[rows.len() - 1][0], path);
    println!("path length: true {len_true:.2} m, FAST-LIO {len_est:.2} m");
    println!("position error: RMSE {:.3} m (moving part {:.3} m over {n_moving} rows), max {max_e:.3} m", (se / n).sqrt(), (se_moving / n_moving.max(1) as f64).sqrt());
    let mean_z = sum_z / n;
    println!(
        "  horizontal: RMSE {:.3} m, max {max_h:.3} m; height: mean {mean_z:+.3} m, spread (std) {:.3} m",
        (se_h / n).sqrt(),
        (se_z / n - mean_z * mean_z).max(0.0).sqrt()
    );
    println!("yaw error: RMSE {:.2} deg, max {:.2} deg", (se_yaw / n).sqrt().to_degrees(), max_yaw.to_degrees());
    if let Some((t, est, truth, e, ey)) = last {
        let f = |v: [f64; 3]| format!("({:.3}, {:.3}, {:.3})", v[0], v[1], v[2]);
        println!("last at {t:.2} s: FAST-LIO {} true {} error {e:.3} m, yaw {:.2} deg", f(est), f(truth), ey.to_degrees());
    }
}
