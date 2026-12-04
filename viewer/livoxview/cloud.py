"""Accumulated point cloud kept in a fixed-size ring buffer.

The GPU copy in gui/cloud_view.py mirrors this buffer slot for slot, so only the
slots written since the last frame have to be uploaded.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .protocol import PointBatch

POINTS_PER_SECOND = 200_000      # Mid-360 nominal
MAX_WINDOW_S = 10.0
DEFAULT_CAPACITY = int(POINTS_PER_SECOND * MAX_WINDOW_S * 1.25)  # 2.5 M points


@dataclass
class Snapshot:
    xyz: np.ndarray   # (N, 3) float32, metres
    refl: np.ndarray  # (N,) uint8
    tag: np.ndarray   # (N,) uint8


class PointRing:
    def __init__(self, capacity: int = DEFAULT_CAPACITY):
        self.capacity = int(capacity)
        self.xyz = np.zeros((self.capacity, 3), np.float32)
        self.t = np.full(self.capacity, -1e9, np.float32)  # seconds relative to t0; -1e9 = empty
        self.refl = np.zeros(self.capacity, np.uint8)
        self.tag = np.zeros(self.capacity, np.uint8)
        self.head = 0          # next slot to write
        self.count = 0         # filled slots (<= capacity)
        self.t0: float | None = None
        self.now = 0.0         # newest point time, relative to t0
        self.total = 0         # points ever appended
        self.generation = 0    # bumps on clear(): the GPU copy must re-upload everything

    def clear(self) -> None:
        self.t.fill(-1e9)
        self.head = self.count = self.total = 0
        self.t0 = None
        self.now = 0.0
        self.generation += 1

    def append(self, batch: PointBatch) -> list[tuple[int, int]]:
        """Write a batch; returns the slot ranges [start, end) that changed."""
        n = len(batch)
        if n == 0:
            return []
        if self.t0 is None:
            self.t0 = float(batch.t[0])
        t_rel = (batch.t - self.t0).astype(np.float32)
        newest = float(t_rel.max())
        if newest < self.now - 1.0:
            # Time went backwards (playback loop or seek): start over rather than mix two timelines.
            self.clear()
            return self.append(batch)
        xyz, refl, tag = batch.xyz, batch.refl, batch.tag
        if n > self.capacity:  # keep only the newest points
            xyz, refl, tag, t_rel = xyz[-self.capacity:], refl[-self.capacity:], tag[-self.capacity:], t_rel[-self.capacity:]
            n = self.capacity
        ranges = []
        start = self.head
        first = min(n, self.capacity - start)
        self._write(start, 0, first, xyz, refl, tag, t_rel)
        ranges.append((start, start + first))
        if first < n:
            self._write(0, first, n, xyz, refl, tag, t_rel)
            ranges.append((0, n - first))
        self.head = (start + n) % self.capacity
        self.count = min(self.capacity, self.count + n)
        self.total += n
        self.now = max(self.now, newest)
        return ranges

    def _write(self, dst, a, b, xyz, refl, tag, t_rel):
        m = b - a
        self.xyz[dst:dst + m] = xyz[a:b]
        self.refl[dst:dst + m] = refl[a:b]
        self.tag[dst:dst + m] = tag[a:b]
        self.t[dst:dst + m] = t_rel[a:b]

    def visible_mask(self, window_s: float, hide_tagged: bool = False) -> np.ndarray:
        """Same rule as the vertex shader: age within window."""
        age = self.now - self.t
        mask = (age <= window_s) & (age >= -0.5)
        if hide_tagged:
            mask &= (self.tag & 0x3F) == 0
        return mask

    def snapshot(self, window_s: float, hide_tagged: bool = False) -> Snapshot:
        m = self.visible_mask(window_s, hide_tagged)
        return Snapshot(self.xyz[m].copy(), self.refl[m].copy(), self.tag[m].copy())

    def visible_count(self, window_s: float, hide_tagged: bool = False) -> int:
        if hide_tagged:
            return int(self.visible_mask(window_s, True).sum())
        # one comparison over the ring instead of building the full mask (called several times a second)
        return int(np.count_nonzero(self.t >= np.float32(self.now - window_s)))
