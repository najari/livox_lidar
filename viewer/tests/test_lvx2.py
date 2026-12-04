import os

import numpy as np
import pytest

from livoxview import protocol as P
from livoxview.lvx2 import Lvx2Device, Lvx2Error, Lvx2Reader, Lvx2Writer
from livoxview.sim import Scene

SAMPLE = os.path.join(os.path.dirname(__file__), "..", "..", "samples", "Indoor_sampledata.lvx2")


@pytest.mark.skipif(not os.path.exists(SAMPLE), reason="official sample not downloaded")
def test_official_indoor_sample():
    with Lvx2Reader(SAMPLE) as r:
        assert r.version == (2, 0, 0, 0)
        assert r.frame_duration_ms == 50
        assert len(r.devices) == 1
        d = r.devices[0]
        assert d.sn == "47MDK9DF710030" and d.device_type == 9 and d.lidar_ip == "192.168.1.44"
        assert r.frame_count == 1534
        f = r.read_frame(0)
        assert len(f.packages) == 104 and {p.dot_num for p in f.packages} == {96}
        b = r.decode_frame(f)
        assert 5000 < len(b) <= 104 * 96
        assert np.abs(b.xyz).max() < 100  # metres, indoor scene
        ts = [p.timestamp for p in f.packages]
        assert 0.040 < (max(ts) - min(ts)) / 1e9 < 0.051
        last = r.read_frame(r.frame_count - 1)
        assert len(last.packages) > 0


def test_rejects_non_lvx2(tmp_path):
    p = tmp_path / "x.lvx2"
    p.write_bytes(b"not a livox file" + b"\x00" * 100)
    with pytest.raises(Lvx2Error):
        Lvx2Reader(str(p))


def _sim_packets(n_packets, t0_ns=1_000_000_000, step_ns=480_000):
    scene = Scene(seed=5)
    pkts = []
    for i in range(n_packets):
        pts = scene.next_points(96)
        pkts.append(P.build_point_packet(pts, P.DT_CART_HIGH, i % 208, t0_ns + i * step_ns, i // 208))
    return pkts


def test_writer_reader_roundtrip(tmp_path):
    pkts = _sim_packets(520)  # 520 x 0.48 ms = ~250 ms -> 5 frames of 50 ms
    pkts.insert(10, P.build_imu_packet((0, 0, 0), (0, 0, 1), 1_000_000_000))  # must be skipped
    path = str(tmp_path / "rec.lvx2")
    dev = Lvx2Device("SIM360000000001", Lvx2Device.id_from_ip("192.168.1.3"))
    w = Lvx2Writer(path, [dev])
    for p in pkts:
        w.add_packet(dev.lidar_id, p)
    w.close()
    assert w.packets_written == 520
    with Lvx2Reader(path) as r:
        assert r.devices[0].sn == "SIM360000000001" and r.devices[0].lidar_ip == "192.168.1.3"
        assert r.frame_count == 5
        frames = [r.read_frame(i) for i in range(r.frame_count)]
        assert [f.index for f in frames] == list(range(5))
        assert sum(len(f.packages) for f in frames) == 520
        got = P.PointBatch.concat([r.decode_frame(f) for f in frames])
    want, _ = P.decode_point_packets([p for p in pkts if P.parse_point_header(p).data_type == 1])
    np.testing.assert_array_equal(got.xyz, want.xyz)
    np.testing.assert_array_equal(got.refl, want.refl)
    np.testing.assert_array_equal(got.tag, want.tag)
    np.testing.assert_allclose(got.t, want.t)


def test_extrinsics_applied(tmp_path):
    pkts = _sim_packets(10)
    path = str(tmp_path / "ext.lvx2")
    dev = Lvx2Device("X", 1, extrinsic_enable=True, rpy_deg=(0, 0, 90), xyz_m=(1.0, 2.0, 3.0))
    w = Lvx2Writer(path, [dev])
    for p in pkts:
        w.add_packet(1, p)
    w.close()
    raw, _ = P.decode_point_packets(pkts)
    with Lvx2Reader(path) as r:
        got = r.decode_frame(r.read_frame(0))
    # yaw 90 deg: (x, y) -> (-y, x), then translate
    np.testing.assert_allclose(got.xyz[:, 0], -raw.xyz[:, 1] + 1.0, atol=1e-4)
    np.testing.assert_allclose(got.xyz[:, 1], raw.xyz[:, 0] + 2.0, atol=1e-4)
    np.testing.assert_allclose(got.xyz[:, 2], raw.xyz[:, 2] + 3.0, atol=1e-4)
