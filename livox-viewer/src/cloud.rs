//! Accumulated point cloud in a fixed-size ring buffer.
//!
//! The GPU copy (`gui::render`) mirrors this buffer slot for slot, so only slots written
//! since the last frame are uploaded. Every point keeps its time, so the accumulation
//! window is just a comparison in the shader.

use crate::protocol::PointBatch;

pub const POINTS_PER_SECOND: usize = 200_000; // Mid-360 nominal
pub const MAX_WINDOW_S: f32 = 10.0;
pub const DEFAULT_CAPACITY: usize = (POINTS_PER_SECOND as f32 * MAX_WINDOW_S * 1.25) as usize; // 2.5 M
pub const EMPTY_T: f32 = -1e9;

pub struct PointRing {
    pub capacity: usize,
    pub xyz: Vec<[f32; 3]>,
    /// Seconds relative to `t0`; EMPTY_T marks an unused slot.
    pub t: Vec<f32>,
    pub refl: Vec<u8>,
    pub tag: Vec<u8>,
    pub head: usize,
    pub count: usize,
    pub t0: Option<f64>,
    /// Newest point time, relative to t0.
    pub now: f32,
    pub total: u64,
    /// Bumps on clear(): the GPU copy must re-upload everything.
    pub generation: u64,
}

pub struct Snapshot {
    pub xyz: Vec<[f32; 3]>,
    pub refl: Vec<u8>,
    pub tag: Vec<u8>,
}

/// Same rule as the vertex shader.
#[inline]
pub fn is_visible(now: f32, t: f32, tag: u8, window_s: f32, hide_tagged: bool) -> bool {
    let age = now - t;
    age <= window_s && age >= -0.5 && !(hide_tagged && tag & 0x3F != 0)
}

impl PointRing {
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity,
            xyz: vec![[0.0; 3]; capacity],
            t: vec![EMPTY_T; capacity],
            refl: vec![0; capacity],
            tag: vec![0; capacity],
            head: 0,
            count: 0,
            t0: None,
            now: 0.0,
            total: 0,
            generation: 0,
        }
    }

    pub fn clear(&mut self) {
        self.t.fill(EMPTY_T);
        self.head = 0;
        self.count = 0;
        self.total = 0;
        self.t0 = None;
        self.now = 0.0;
        self.generation += 1;
    }

    /// Write a batch; returns the slot ranges [start, end) that changed.
    pub fn append(&mut self, b: &PointBatch) -> Vec<(usize, usize)> {
        let n_all = b.len();
        if n_all == 0 {
            return vec![];
        }
        let t0 = *self.t0.get_or_insert(b.t[0]);
        let newest = b.t.iter().cloned().fold(f64::MIN, f64::max) - t0;
        if (newest as f32) < self.now - 1.0 {
            // Time went backwards (playback loop or seek): start over instead of mixing timelines.
            self.clear();
            return self.append(b);
        }
        let skip = n_all.saturating_sub(self.capacity); // keep only the newest points
        let n = n_all - skip;
        let mut ranges = Vec::with_capacity(2);
        let start = self.head;
        let first = n.min(self.capacity - start);
        self.write(start, b, skip, skip + first, t0);
        ranges.push((start, start + first));
        if first < n {
            self.write(0, b, skip + first, n_all, t0);
            ranges.push((0, n - first));
        }
        self.head = (start + n) % self.capacity;
        self.count = (self.count + n).min(self.capacity);
        self.total += n as u64;
        self.now = self.now.max(newest as f32);
        ranges
    }

    fn write(&mut self, dst: usize, b: &PointBatch, a: usize, e: usize, t0: f64) {
        let m = e - a;
        self.xyz[dst..dst + m].copy_from_slice(&b.xyz[a..e]);
        self.refl[dst..dst + m].copy_from_slice(&b.refl[a..e]);
        self.tag[dst..dst + m].copy_from_slice(&b.tag[a..e]);
        for (slot, &t) in self.t[dst..dst + m].iter_mut().zip(&b.t[a..e]) {
            *slot = (t - t0) as f32;
        }
    }

    pub fn visible_count(&self, window_s: f32, hide_tagged: bool) -> usize {
        let now = self.now;
        if !hide_tagged {
            let lim = now - window_s;
            return self.t.iter().filter(|&&t| t >= lim && t <= now + 0.5).count();
        }
        (0..self.capacity).filter(|&i| is_visible(now, self.t[i], self.tag[i], window_s, true)).count()
    }

    pub fn snapshot(&self, window_s: f32, hide_tagged: bool) -> Snapshot {
        let mut s = Snapshot { xyz: Vec::new(), refl: Vec::new(), tag: Vec::new() };
        for i in 0..self.capacity {
            if is_visible(self.now, self.t[i], self.tag[i], window_s, hide_tagged) {
                s.xyz.push(self.xyz[i]);
                s.refl.push(self.refl[i]);
                s.tag.push(self.tag[i]);
            }
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn batch(n: usize, t: f64, x0: f32) -> PointBatch {
        let mut b = PointBatch::default();
        for i in 0..n {
            b.push([x0 + i as f32, 0.0, 0.0], 7, 0, t);
        }
        b
    }

    #[test]
    fn wraps_and_overwrites_oldest() {
        let mut r = PointRing::new(10);
        assert_eq!(r.append(&batch(6, 100.0, 0.0)), vec![(0, 6)]);
        assert_eq!(r.append(&batch(6, 100.1, 100.0)), vec![(6, 10), (0, 2)]);
        assert_eq!((r.count, r.head, r.total), (10, 2, 12));
        assert_eq!([r.xyz[0][0], r.xyz[1][0]], [104.0, 105.0]);
        assert_eq!(r.xyz[2..6].iter().map(|p| p[0]).collect::<Vec<_>>(), vec![2.0, 3.0, 4.0, 5.0]);
    }

    #[test]
    fn batch_larger_than_capacity_keeps_newest() {
        let mut r = PointRing::new(5);
        r.append(&batch(8, 1.0, 0.0));
        let mut xs: Vec<f32> = r.xyz.iter().map(|p| p[0]).collect();
        xs.sort_by(f32::total_cmp);
        assert_eq!(xs, vec![3.0, 4.0, 5.0, 6.0, 7.0]);
    }

    #[test]
    fn time_window_and_tag_filter() {
        let mut r = PointRing::new(100);
        r.append(&batch(10, 50.0, 0.0));
        r.append(&batch(10, 51.0, 10.0));
        let mut b = batch(10, 52.0, 20.0);
        for t in &mut b.tag[..4] {
            *t = 0b0100;
        }
        r.append(&b);
        assert_eq!(r.now, 2.0);
        assert_eq!(r.visible_count(0.5, false), 10);
        assert_eq!(r.visible_count(1.5, false), 20);
        assert_eq!(r.visible_count(10.0, false), 30);
        let s = r.snapshot(0.5, true);
        assert_eq!(s.xyz.len(), 6);
        assert_eq!(s.xyz.iter().map(|p| p[0]).fold(f32::MAX, f32::min), 24.0);
        assert_eq!(r.visible_count(0.5, true), 6);
    }

    #[test]
    fn time_going_backwards_restarts() {
        let mut r = PointRing::new(100);
        r.append(&batch(10, 10.0, 0.0));
        r.append(&batch(10, 20.0, 0.0));
        let g = r.generation;
        r.append(&batch(5, 11.0, 0.0));
        assert_eq!(r.generation, g + 1);
        assert_eq!((r.total, r.now), (5, 0.0));
    }
}
