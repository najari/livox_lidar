//! F3: rotation-only motion compensation from the IMU.
//!
//! The gyro is integrated into an orientation (sensor -> world) at every IMU sample; each point
//! is then turned by the orientation at its own time. Roll and pitch are pulled slowly toward
//! the accelerometer's gravity direction, so the world frame is level; yaw starts at 0 and may
//! drift slowly. Translation is not compensated.
//!
//! The Mid-360's IMU axes are parallel to the lidar's (Livox gives only a ~5 cm offset), so the
//! gyro applies to the points as is.

use std::collections::VecDeque;

use crate::protocol::{ImuSample, PointBatch};

/// Unit quaternion (w, x, y, z).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quat(pub [f64; 4]);

impl Quat {
    pub const IDENTITY: Quat = Quat([1.0, 0.0, 0.0, 0.0]);

    pub fn compose(self, o: Quat) -> Quat {
        let [a1, b1, c1, d1] = self.0;
        let [a2, b2, c2, d2] = o.0;
        Quat([
            a1 * a2 - b1 * b2 - c1 * c2 - d1 * d2,
            a1 * b2 + b1 * a2 + c1 * d2 - d1 * c2,
            a1 * c2 - b1 * d2 + c1 * a2 + d1 * b2,
            a1 * d2 + b1 * c2 - c1 * b2 + d1 * a2,
        ])
    }

    /// Rotation by the vector `v` (axis * angle, radians).
    pub fn from_rotvec(v: [f64; 3]) -> Quat {
        let a = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if a < 1e-12 {
            return Quat([1.0, v[0] * 0.5, v[1] * 0.5, v[2] * 0.5]).normalized();
        }
        let s = (a * 0.5).sin() / a;
        Quat([(a * 0.5).cos(), v[0] * s, v[1] * s, v[2] * s])
    }

    pub fn normalized(self) -> Quat {
        let n = self.0.iter().map(|v| v * v).sum::<f64>().sqrt();
        Quat(self.0.map(|v| v / n))
    }

    /// Normalised linear interpolation along the shorter arc; fine for the small steps here.
    pub fn nlerp(self, o: Quat, f: f64) -> Quat {
        let dot: f64 = self.0.iter().zip(o.0).map(|(a, b)| a * b).sum();
        let s = if dot < 0.0 { -1.0 } else { 1.0 };
        Quat([0, 1, 2, 3].map(|i| self.0[i] * (1.0 - f) + s * o.0[i] * f)).normalized()
    }

    pub fn rotate(self, v: [f64; 3]) -> [f64; 3] {
        let m = self.matrix();
        [0, 1, 2].map(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
    }

    pub fn matrix(self) -> [[f64; 3]; 3] {
        let [w, x, y, z] = self.0;
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    }

    /// The rotation taking unit vector `a` onto unit vector `b`.
    pub fn between(a: [f64; 3], b: [f64; 3]) -> Quat {
        let c = cross(a, b);
        let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        if d < -0.999_999 {
            // opposite: any perpendicular axis
            let axis = if a[0].abs() < 0.9 { cross(a, [1.0, 0.0, 0.0]) } else { cross(a, [0.0, 1.0, 0.0]) };
            let n = norm(axis);
            return Quat([0.0, axis[0] / n, axis[1] / n, axis[2] / n]);
        }
        Quat([1.0 + d, c[0], c[1], c[2]]).normalized()
    }

    /// Yaw about world Z, radians (for display).
    pub fn yaw(self) -> f64 {
        let m = self.matrix();
        m[1][0].atan2(m[0][0])
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// How long the gyro is averaged for its bias at the start, seconds.
pub const BIAS_WINDOW_S: f64 = 1.0;
/// The bias is taken only if the sensor stayed this still (rad/s) during that window.
pub const STILL_RAD_S: f64 = 0.05;
/// Points newer than the last IMU sample are extrapolated at most this far (s).
pub const MAX_EXTRAPOLATE_S: f64 = 0.05;
/// Pull of roll/pitch toward gravity, 1/s (time constant ~2 s).
const LEVEL_GAIN: f64 = 0.5;
/// Orientation history kept for looking up point times, seconds.
const HISTORY_S: f64 = 2.0;

pub struct Deskew {
    /// (time, orientation) at each IMU sample, oldest first.
    history: VecDeque<(f64, Quat)>,
    last_gyro: [f64; 3],
    bias: [f64; 3],
    bias_samples: Vec<[f64; 3]>,
    bias_done: bool,
    t_first: Option<f64>,
    pub level: bool,
}

impl Default for Deskew {
    fn default() -> Self {
        Self::new()
    }
}

impl Deskew {
    pub fn new() -> Self {
        Self { history: VecDeque::new(), last_gyro: [0.0; 3], bias: [0.0; 3], bias_samples: Vec::new(), bias_done: false, t_first: None, level: true }
    }

    pub fn reset(&mut self) {
        let level = self.level;
        *self = Self::new();
        self.level = level;
    }

    pub fn ready(&self) -> bool {
        !self.history.is_empty()
    }

    pub fn bias(&self) -> Option<[f64; 3]> {
        self.bias_done.then_some(self.bias)
    }

    pub fn current(&self) -> Option<Quat> {
        self.history.back().map(|h| h.1)
    }

    pub fn add_imu(&mut self, s: &ImuSample) {
        let gyro = s.gyro.map(|v| v as f64);
        let acc = s.acc.map(|v| v as f64);
        let Some(&(t_prev, q_prev)) = self.history.back() else {
            // first sample: level from gravity, yaw 0
            let q = match (self.level, norm(acc)) {
                (true, n) if n > 0.5 => Quat::between(acc.map(|v| v / n), [0.0, 0.0, 1.0]),
                _ => Quat::IDENTITY,
            };
            self.t_first = Some(s.t);
            self.history.push_back((s.t, q));
            self.last_gyro = gyro;
            self.collect_bias(s.t, gyro);
            return;
        };
        let dt = s.t - t_prev;
        if dt <= 0.0 {
            return; // duplicate or out of order
        }
        let mut q = q_prev;
        if dt < 0.1 {
            // midpoint rule, body-frame increment
            let w = [0, 1, 2].map(|i| 0.5 * (gyro[i] + self.last_gyro[i]) - self.bias[i]);
            q = q.compose(Quat::from_rotvec(w.map(|v| v * dt))).normalized();
        } // a longer gap (packet loss, pause): keep the orientation
        let n = norm(acc);
        if self.level && (0.9..1.1).contains(&n) && dt < 0.1 {
            // tilt correction: turn the measured "up" slightly toward world +Z
            let up = q.rotate(acc.map(|v| v / n));
            let c = cross(up, [0.0, 0.0, 1.0]);
            let k = (LEVEL_GAIN * dt).min(1.0);
            q = Quat::from_rotvec(c.map(|v| v * k)).compose(q).normalized();
        }
        self.last_gyro = gyro;
        self.collect_bias(s.t, gyro);
        self.history.push_back((s.t, q));
        while self.history.len() > 2 && s.t - self.history[0].0 > HISTORY_S {
            self.history.pop_front();
        }
    }

    fn collect_bias(&mut self, t: f64, gyro: [f64; 3]) {
        if self.bias_done {
            return;
        }
        let t0 = self.t_first.unwrap_or(t);
        self.bias_samples.push(gyro);
        if t - t0 >= BIAS_WINDOW_S {
            self.bias_done = true;
            let still = self.bias_samples.iter().all(|g| norm(*g) < STILL_RAD_S);
            if still {
                let n = self.bias_samples.len() as f64;
                self.bias = [0, 1, 2].map(|i| self.bias_samples.iter().map(|g| g[i]).sum::<f64>() / n);
            }
            self.bias_samples = Vec::new();
        }
    }

    /// Orientation at time `t`: interpolated inside the history, extrapolated a little past it.
    pub fn orientation_at(&self, t: f64) -> Option<Quat> {
        let (&(t_first, q_first), &(t_last, q_last)) = (self.history.front()?, self.history.back()?);
        if t >= t_last {
            let dt = (t - t_last).min(MAX_EXTRAPOLATE_S);
            let w = [0, 1, 2].map(|i| (self.last_gyro[i] - self.bias[i]) * dt);
            return Some(q_last.compose(Quat::from_rotvec(w)).normalized());
        }
        if t <= t_first {
            return Some(q_first);
        }
        let i = self.history.partition_point(|h| h.0 <= t); // first sample after t
        let (ta, qa) = self.history[i - 1];
        let (tb, qb) = self.history[i];
        Some(qa.nlerp(qb, (t - ta) / (tb - ta)))
    }

    /// Turn every point of `b` into the world frame at its own time. Returns false (and leaves
    /// the batch alone) before the first IMU sample.
    pub fn apply(&self, b: &mut PointBatch) -> bool {
        if !self.ready() {
            return false;
        }
        // Points come ~5 us apart: reuse one matrix per 0.25 ms (< 0.01 deg at 30 deg/s).
        let mut cache: Option<(f64, [[f64; 3]; 3])> = None;
        for (p, &t) in b.xyz.iter_mut().zip(&b.t) {
            let m = match cache {
                Some((tc, m)) if (t - tc).abs() < 2.5e-4 => m,
                _ => {
                    let m = self.orientation_at(t).unwrap().matrix();
                    cache = Some((t, m));
                    m
                }
            };
            let v = p.map(|c| c as f64);
            *p = [0, 1, 2].map(|i| (m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]) as f32);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn imu(t: f64, gz: f32) -> ImuSample {
        ImuSample { t, gyro: [0.0, 0.0, gz], acc: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn quaternion_basics() {
        let q = Quat::from_rotvec([0.0, 0.0, std::f64::consts::FRAC_PI_2]);
        let v = q.rotate([1.0, 0.0, 0.0]);
        assert!(v[0].abs() < 1e-12 && (v[1] - 1.0).abs() < 1e-12);
        let b = Quat::between([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]).rotate([1.0, 0.0, 0.0]);
        assert!((b[2] - 1.0).abs() < 1e-12);
        let h = Quat::IDENTITY.nlerp(q, 0.5).yaw();
        assert!((h - std::f64::consts::FRAC_PI_4).abs() < 1e-9);
    }

    #[test]
    fn constant_yaw_rate_integrates() {
        let rate = 30f64.to_radians();
        let mut d = Deskew::new();
        for i in 0..=200 {
            d.add_imu(&imu(10.0 + i as f64 / 200.0, rate as f32));
        }
        assert!(d.bias().is_some_and(|b| b == [0.0; 3]), "moving start: no bias taken");
        let yaw = d.orientation_at(11.0).unwrap().yaw().to_degrees();
        assert!((yaw - 30.0).abs() < 0.5, "yaw {yaw}");
        let half = d.orientation_at(10.5).unwrap().yaw().to_degrees();
        assert!((half - 15.0).abs() < 0.5, "yaw {half}");
        // 20 ms past the last sample: extrapolated; 1 s past: capped at 50 ms
        let ex = d.orientation_at(11.02).unwrap().yaw().to_degrees();
        assert!((ex - 30.6).abs() < 0.05, "yaw {ex}");
        let capped = d.orientation_at(12.0).unwrap().yaw().to_degrees();
        assert!((capped - 31.5).abs() < 0.05, "yaw {capped}");
        // a point seen straight ahead at t=11 lies 30 deg to the left in the world
        let mut b = PointBatch::default();
        b.push([1.0, 0.0, 0.0], 0, 0, 11.0);
        assert!(d.apply(&mut b));
        let a = (b.xyz[0][1] as f64).atan2(b.xyz[0][0] as f64).to_degrees();
        assert!((a - 30.0).abs() < 0.5, "angle {a}");
    }

    #[test]
    fn still_start_removes_bias() {
        let mut d = Deskew::new();
        for i in 0..=400 {
            d.add_imu(&imu(i as f64 / 200.0, 0.01)); // 0.57 deg/s of pure bias
        }
        assert!(d.bias().is_some_and(|b| (b[2] - 0.01).abs() < 1e-6));
        let y1 = d.orientation_at(1.0).unwrap().yaw();
        let y2 = d.orientation_at(2.0).unwrap().yaw();
        assert!((y2 - y1).abs().to_degrees() < 0.01, "after calibration the bias no longer turns the frame");
    }

    #[test]
    fn tilted_start_is_levelled() {
        let mut d = Deskew::new();
        let s = 20f32.to_radians();
        d.add_imu(&ImuSample { t: 0.0, gyro: [0.0; 3], acc: [s.sin(), 0.0, s.cos()] });
        let up = d.current().unwrap().rotate([s.sin() as f64, 0.0, s.cos() as f64]);
        assert!((up[2] - 1.0).abs() < 1e-6); // acc arrives as f32
    }

    #[test]
    fn no_imu_leaves_points() {
        let d = Deskew::new();
        let mut b = PointBatch::default();
        b.push([1.0, 2.0, 3.0], 0, 0, 1.0);
        assert!(!d.apply(&mut b));
        assert_eq!(b.xyz[0], [1.0, 2.0, 3.0]);
    }
}
