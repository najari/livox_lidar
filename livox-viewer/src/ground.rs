//! F5: ground segmentation. RANSAC for a near-horizontal plane below the sensor, refined by
//! least squares; points close to it get tag bit 7 (0x80), a bit Livox leaves reserved and the
//! noise filter (0x3F) ignores. "Up" is +Z: the lidar frame of an upright Mid-360, the levelled
//! world frame when deskew is on, or the machine frame with the install attitude applied.

use crate::protocol::PointBatch;
use crate::sim::Rng;

/// Viewer-only tag bit marking ground points (never recorded or exported).
pub const GROUND_BIT: u8 = 0x80;

/// n . p + d = 0 with |n| = 1 and n.z > 0, so `d` is the sensor's height above the plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub n: [f32; 3],
    pub d: f32,
}

impl Plane {
    pub fn dist(&self, p: [f32; 3]) -> f32 {
        self.n[0] * p[0] + self.n[1] * p[1] + self.n[2] * p[2] + self.d
    }
    /// Sensor (origin) height above the plane, metres.
    pub fn height(&self) -> f32 {
        self.d
    }
    /// Angle between the plane's normal and +Z, degrees.
    pub fn tilt_deg(&self) -> f32 {
        self.n[2].clamp(-1.0, 1.0).acos().to_degrees()
    }
    /// Plane height under the point (x, y): z on the plane.
    pub fn z_at(&self, x: f32, y: f32) -> f32 {
        -(self.n[0] * x + self.n[1] * y + self.d) / self.n[2]
    }

    fn through(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Option<Plane> {
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let mut n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len < 1e-6 {
            return None;
        }
        if n[2] < 0.0 {
            n = n.map(|v| -v);
        }
        n = n.map(|v| v / len);
        Some(Plane { n, d: -(n[0] * a[0] + n[1] * a[1] + n[2] * a[2]) })
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GroundParams {
    /// Largest angle between the ground normal and +Z.
    pub max_tilt_deg: f32,
    /// Points within this distance of the plane are ground (m).
    pub threshold: f32,
    /// The sensor must be at least this high above the plane (m).
    pub min_height: f32,
    pub iterations: usize,
    /// The lidar cannot see through the ground: a plane with more than this share of the
    /// points clearly below it (2 x threshold) is not the ground but a slice through walls.
    pub max_below_share: f32,
}

impl Default for GroundParams {
    fn default() -> Self {
        Self { max_tilt_deg: 20.0, threshold: 0.12, min_height: 0.1, iterations: 200, max_below_share: 0.05 }
    }
}

/// Fit z = a x + b y + c to `pts` (least squares) and return it as a plane.
fn refine(pts: &[[f32; 3]]) -> Option<Plane> {
    let n = pts.len() as f64;
    if n < 3.0 {
        return None;
    }
    let (mut sx, mut sy, mut sz, mut sxx, mut syy, mut sxy, mut sxz, mut syz) = (0.0f64, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for p in pts {
        let (x, y, z) = (p[0] as f64, p[1] as f64, p[2] as f64);
        sx += x;
        sy += y;
        sz += z;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sxz += x * z;
        syz += y * z;
    }
    // Normal equations [sxx sxy sx; sxy syy sy; sx sy n] [a b c]^T = [sxz syz sz]^T (Cramer's rule).
    let m = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
    let r = [sxz, syz, sz];
    let det3 = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let det = det3(m);
    if det.abs() < 1e-9 {
        return None;
    }
    let col = |k: usize| {
        let mut mk = m;
        for i in 0..3 {
            mk[i][k] = r[i];
        }
        det3(mk) / det
    };
    let (a, b, c) = (col(0), col(1), col(2));
    let len = (a * a + b * b + 1.0).sqrt();
    Some(Plane { n: [(-a / len) as f32, (-b / len) as f32, (1.0 / len) as f32], d: (-c / len) as f32 })
}

/// Ground is mostly open: in 0.4 m cells holding inliers, few should also hold points 0.4-1.5 m
/// above the plane (a ceiling is higher). A plane through the feet of walls fails this, since
/// every one of its cells has wall above it.
fn columns_ok(pl: &Plane, sample: &[[f32; 3]], threshold: f32) -> bool {
    let mut cells: std::collections::HashMap<(i32, i32), (bool, bool)> = std::collections::HashMap::new();
    for p in sample {
        let d = pl.dist(*p);
        let key = ((p[0] / 0.4).floor() as i32, (p[1] / 0.4).floor() as i32);
        if d.abs() < threshold {
            cells.entry(key).or_default().0 = true;
        } else if d > 0.4 && d < 1.5 {
            cells.entry(key).or_default().1 = true;
        }
    }
    let ground = cells.values().filter(|c| c.0).count();
    let covered = cells.values().filter(|c| c.0 && c.1).count();
    ground >= 5 && covered * 10 <= ground * 6
}

/// Find the ground plane in `pts`: the candidate with the most inliers, unless a nearly
/// parallel plane at least 0.3 m lower has half as many (a large table top over the floor).
/// Comparing heights only between parallel planes keeps a slope bridging two floor levels
/// from winning just because it passes lower under the sensor.
pub fn fit_ground(pts: &[[f32; 3]], params: &GroundParams, rng: &mut Rng) -> Option<(Plane, usize)> {
    if pts.len() < 50 {
        return None;
    }
    // Score on at most 4000 points; refine on all inliers.
    let stride = (pts.len() / 4000).max(1);
    let sample: Vec<[f32; 3]> = pts.iter().step_by(stride).copied().collect();
    let cos_max = params.max_tilt_deg.to_radians().cos();
    // Draw the three points from the lowest 30 % (up is +Z within max_tilt): far more of
    // them are ground than in the whole cloud, where the floor may be a fifth of the points.
    let mut low = sample.clone();
    low.sort_by(|a, b| a[2].total_cmp(&b[2]));
    low.truncate((low.len() * 3 / 10).max(3));
    let pick = |rng: &mut Rng| low[(rng.next_u64() % low.len() as u64) as usize];
    let max_below = (params.max_below_share * sample.len() as f32) as usize;
    let below = |pl: &Plane| sample.iter().filter(|p| pl.dist(**p) < -2.0 * params.threshold).count();
    let mut cands: Vec<(Plane, usize)> = Vec::new();
    for _ in 0..params.iterations {
        let Some(pl) = Plane::through(pick(rng), pick(rng), pick(rng)) else { continue };
        if pl.n[2] < cos_max || pl.d < params.min_height {
            continue;
        }
        let inl = sample.iter().filter(|p| pl.dist(**p).abs() < params.threshold).count();
        if inl >= 10 && below(&pl) <= max_below {
            cands.push((pl, inl));
        }
    }
    cands.sort_by_key(|c| std::cmp::Reverse(c.1)); // most inliers first
    let base = *cands.iter().find(|c| columns_ok(&c.0, &sample, params.threshold))?;
    let parallel = |a: &Plane, b: &Plane| a.n[0] * b.n[0] + a.n[1] * b.n[1] + a.n[2] * b.n[2] > 5f32.to_radians().cos();
    let lower = cands
        .iter()
        .filter(|c| c.1 * 2 >= base.1 && parallel(&c.0, &base.0) && c.0.d > base.0.d + 0.3)
        .find(|c| columns_ok(&c.0, &sample, params.threshold))
        .copied();
    let pl = &lower.unwrap_or(base).0;
    let inliers: Vec<[f32; 3]> = pts.iter().filter(|p| pl.dist(**p).abs() < params.threshold).copied().collect();
    let ok = |r: &Plane| r.n[2] >= cos_max && r.d >= params.min_height && below(r) <= max_below && columns_ok(r, &sample, params.threshold);
    let first = refine(&inliers).filter(ok).unwrap_or(*pl);
    // Second pass on a band half as wide: wall feet and kerbs pull the fit less.
    let tight: Vec<[f32; 3]> = pts.iter().filter(|p| first.dist(**p).abs() < 0.5 * params.threshold).copied().collect();
    let refined = refine(&tight).filter(ok).unwrap_or(first);
    let count = pts.iter().filter(|p| refined.dist(**p).abs() < params.threshold).count();
    Some((refined, count))
}

/// Set GROUND_BIT on the points of `b` within `threshold` of `plane` (and clear it elsewhere).
pub fn mark(b: &mut PointBatch, plane: &Plane, threshold: f32) -> usize {
    let mut n = 0;
    for (p, t) in b.xyz.iter().zip(b.tag.iter_mut()) {
        if plane.dist(*p).abs() < threshold {
            *t |= GROUND_BIT;
            n += 1;
        } else {
            *t &= !GROUND_BIT;
        }
    }
    n
}

/// Keeps a thinned sample of recent points and refits the plane now and then.
pub struct GroundTracker {
    pub params: GroundParams,
    pub plane: Option<Plane>,
    /// Inlier share of the last fit (0..1).
    pub inlier_share: f32,
    recent: Vec<[f32; 3]>,
    head: usize,
    every: usize,
    counter: usize,
    rng: Rng,
}

/// Points kept for fitting (~2 s at 100 k valid points/s, one in ten).
const RECENT_MAX: usize = 20_000;

impl Default for GroundTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl GroundTracker {
    pub fn new() -> Self {
        Self { params: GroundParams::default(), plane: None, inlier_share: 0.0, recent: Vec::with_capacity(RECENT_MAX), head: 0, every: 10, counter: 0, rng: Rng::new(42) }
    }

    pub fn reset(&mut self) {
        let params = self.params;
        *self = Self::new();
        self.params = params;
    }

    /// Remember every tenth point of a batch (dust-tagged points skipped).
    pub fn observe(&mut self, b: &PointBatch) {
        for (p, t) in b.xyz.iter().zip(&b.tag) {
            self.counter += 1;
            if !self.counter.is_multiple_of(self.every) || t & 0x3F != 0 {
                continue;
            }
            if self.recent.len() < RECENT_MAX {
                self.recent.push(*p);
            } else {
                self.recent[self.head] = *p;
                self.head = (self.head + 1) % RECENT_MAX;
            }
        }
    }

    /// Fit again on the remembered points. Keeps the old plane when nothing fits.
    pub fn refit(&mut self) -> Option<Plane> {
        if let Some((pl, n)) = fit_ground(&self.recent, &self.params, &mut self.rng) {
            self.plane = Some(pl);
            self.inlier_share = n as f32 / self.recent.len().max(1) as f32;
        }
        self.plane
    }

    pub fn mark(&self, b: &mut PointBatch) -> usize {
        match &self.plane {
            Some(pl) => mark(b, pl, self.params.threshold),
            None => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 m floor 1.2 m below the sensor tilted by `tilt` degrees about X, walls, a table.
    fn scene(tilt: f32) -> Vec<[f32; 3]> {
        let mut rng = Rng::new(9);
        let (s, c) = tilt.to_radians().sin_cos();
        let mut pts = Vec::new();
        for _ in 0..6000 {
            let (x, y) = (rng.uniform() * 10.0 - 5.0, rng.uniform() * 10.0 - 5.0);
            let z = -1.2 + 0.01 * rng.normal();
            pts.push([x, y * c - z * s, y * s + z * c]); // rotate the floor about X
        }
        for _ in 0..6000 {
            // walls at x = +-5
            let (y, z) = (rng.uniform() * 10.0 - 5.0, rng.uniform() * 3.0 - 1.2);
            pts.push([if rng.uniform() < 0.5 { 5.0 } else { -5.0 }, y, z]);
        }
        for _ in 0..3000 {
            // table top 0.75 m above the floor
            pts.push([1.0 + rng.uniform(), 1.0 + rng.uniform(), -0.45]);
        }
        pts
    }

    #[test]
    fn finds_floor_not_walls_or_table() {
        let (pl, n) = fit_ground(&scene(0.0), &GroundParams::default(), &mut Rng::new(1)).unwrap();
        assert!((pl.height() - 1.2).abs() < 0.01, "{pl:?}");
        assert!(pl.tilt_deg() < 0.5);
        assert!((5800..=6300).contains(&n), "{n}"); // the floor, plus the wall feet near it
    }

    #[test]
    fn tilted_floor() {
        let (pl, _) = fit_ground(&scene(8.0), &GroundParams::default(), &mut Rng::new(2)).unwrap();
        assert!((pl.tilt_deg() - 8.0).abs() < 0.3, "{}", pl.tilt_deg());
        assert!((pl.height() - 1.2).abs() < 0.02);
        // 30 degrees is past the 20 degree limit: no ground
        assert!(fit_ground(&scene(30.0), &GroundParams::default(), &mut Rng::new(3)).is_none_or(|(p, _)| p.tilt_deg() <= 20.0));
    }

    #[test]
    fn marking_sets_and_clears_the_bit() {
        let pl = Plane { n: [0.0, 0.0, 1.0], d: 1.2 };
        let mut b = PointBatch::default();
        b.push([3.0, 0.0, -1.15], 10, 0, 0.0);
        b.push([3.0, 0.0, 0.5], 10, GROUND_BIT | 0x04, 0.0);
        assert_eq!(mark(&mut b, &pl, 0.12), 1);
        assert_eq!(b.tag, vec![GROUND_BIT, 0x04]);
        assert!((pl.z_at(10.0, -3.0) + 1.2).abs() < 1e-6);
    }

    #[test]
    fn simulated_room_has_no_visible_floor() {
        // The sensor is 1.2 m up and looks down at most 7 deg: walls within 9.8 m hide the floor.
        // A plane slicing the wall bottoms must not be taken for the ground.
        use crate::protocol as p;
        let mut scene = crate::sim::Scene::new(4);
        let mut tr = GroundTracker::new();
        for k in 0..2000 {
            let pkt = p::build_point_packet(&scene.next_points(96), 0, k * 480_000, false);
            tr.observe(&p::decode_point_packets([pkt.as_slice()]).0);
        }
        assert_eq!(tr.refit(), None);
    }

    #[test]
    fn tracker_marks_floor_only() {
        let pts = scene(0.0);
        let mut tr = GroundTracker::new();
        let mut batches = Vec::new();
        for chunk in pts.chunks(96) {
            let mut b = PointBatch::default();
            for q in chunk {
                b.push(*q, 10, 0, 0.0);
            }
            tr.observe(&b);
            batches.push(b);
        }
        tr.every = 1; // few points here: keep them all
        for b in &batches {
            tr.observe(b);
        }
        let pl = tr.refit().unwrap();
        assert!((pl.height() - 1.2).abs() < 0.02 && pl.tilt_deg() < 0.5, "{pl:?}");
        let (mut floor, mut floor_marked, mut other_marked) = (0, 0, 0);
        for mut b in batches {
            tr.mark(&mut b);
            for (q, t) in b.xyz.iter().zip(&b.tag) {
                let g = t & GROUND_BIT != 0;
                if (q[2] + 1.2).abs() < 0.03 {
                    floor += 1;
                    floor_marked += g as usize;
                } else if q[2] > -1.0 {
                    other_marked += g as usize;
                }
            }
        }
        assert!(floor > 1000 && floor_marked * 100 >= floor * 99, "{floor_marked}/{floor}");
        assert_eq!(other_marked, 0);
    }
}
