import json

import numpy as np

from livoxview.cloud import PointRing
from livoxview.config import Config
from livoxview.export import read_pcd, read_ply, write_pcd, write_ply
from livoxview.protocol import PointBatch


def batch(n, t, x0=0.0):
    xyz = np.zeros((n, 3), np.float32)
    xyz[:, 0] = np.arange(n, dtype=np.float32) + x0
    return PointBatch(xyz, np.full(n, 7, np.uint8), np.zeros(n, np.uint8), np.full(n, t, np.float64))


def test_ring_wraps_and_overwrites_oldest():
    r = PointRing(capacity=10)
    assert r.append(batch(6, 100.0)) == [(0, 6)]
    assert r.append(batch(6, 100.1, x0=100)) == [(6, 10), (0, 2)]
    assert r.count == 10 and r.head == 2 and r.total == 12
    # slots 0-1 now hold the newest points (x = 104, 105), slots 2-5 the oldest survivors
    np.testing.assert_array_equal(r.xyz[:2, 0], [104, 105])
    np.testing.assert_array_equal(r.xyz[2:6, 0], [2, 3, 4, 5])


def test_batch_larger_than_capacity_keeps_newest():
    r = PointRing(capacity=5)
    r.append(batch(8, 1.0))
    assert sorted(r.xyz[:, 0].tolist()) == [3, 4, 5, 6, 7]


def test_time_window_and_tag_filter():
    r = PointRing(capacity=100)
    r.append(batch(10, 50.0))
    r.append(batch(10, 51.0, x0=10))
    b = batch(10, 52.0, x0=20)
    b.tag[:4] = 0b0100
    r.append(b)
    assert r.now == 2.0  # relative to the first point
    assert r.visible_count(0.5) == 10
    assert r.visible_count(1.5) == 20
    assert r.visible_count(10) == 30
    snap = r.snapshot(0.5, hide_tagged=True)
    assert len(snap.xyz) == 6 and snap.xyz[:, 0].min() == 24
    assert r.visible_count(0.5, hide_tagged=True) == 6


def test_time_going_backwards_restarts():
    r = PointRing(capacity=100)
    r.append(batch(10, 10.0))
    r.append(batch(10, 20.0))
    gen = r.generation
    r.append(batch(5, 11.0))  # e.g. playback looped
    assert r.generation == gen + 1
    assert r.total == 5 and r.now == 0.0


def test_pcd_ply_roundtrip(tmp_path):
    rng = np.random.default_rng(3)
    xyz = rng.normal(size=(1234, 3)).astype(np.float32)
    refl = rng.integers(0, 256, 1234).astype(np.uint8)
    for writer, reader, name in ((write_pcd, read_pcd, "a.pcd"), (write_ply, read_ply, "a.ply")):
        p = tmp_path / name
        assert writer(str(p), xyz, refl) == 1234
        x2, r2 = reader(str(p))
        np.testing.assert_array_equal(x2, xyz)
        np.testing.assert_array_equal(r2, refl)
    head = (tmp_path / "a.pcd").read_bytes()[:200].decode("ascii", "replace")
    assert "POINTS 1234" in head and "DATA binary" in head


def test_config_defaults_and_roundtrip(tmp_path):
    p = tmp_path / "config.json"
    assert Config.load(str(p)) == Config()               # missing
    p.write_text("{not json", encoding="utf-8")
    assert Config.load(str(p)) == Config()               # broken
    p.write_text(json.dumps({"window_s": "3", "lidar_ip": "10.0.0.2", "unknown": 1, "point_size": "x"}),
                 encoding="utf-8")
    c = Config.load(str(p))
    assert c.window_s == 3.0 and c.lidar_ip == "10.0.0.2" and c.point_size == Config().point_size
    c.host_ip = "10.0.0.5"
    c.save(str(p))
    assert Config.load(str(p)).host_ip == "10.0.0.5"
