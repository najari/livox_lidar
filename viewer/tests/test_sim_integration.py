"""Talks UDP to the fake lidar on 127.0.0.1 with the real ports, end to end."""
import time

import pytest

from livoxview import protocol as P
from livoxview.device import ControlClient, discover
from livoxview.sim import FakeLidar
from livoxview.source import LiveSource, LoopCounter


@pytest.fixture
def lidar():
    with FakeLidar() as lid:
        yield lid


def test_discovery_and_query(lidar):
    found = discover(0.5, interfaces=["127.0.0.1"], targets=[("127.0.0.1", P.DISCOVERY_PORT)])
    assert [(d.sn, d.ip, d.model) for d in found] == [("SIM360000000001", "127.0.0.1", "Mid-360")]
    with ControlClient("127.0.0.1", host_ip="127.0.0.1") as c:
        st = c.status()
    assert st.sn == "SIM360000000001" and st.firmware == "13.18.0221"
    assert st.point_host.ip == "127.0.0.1" and st.point_host.host_port == 56301
    assert st.work_state_text == "측정 중"


def _receive(seconds):
    src = LiveSource("127.0.0.1", "127.0.0.1", push_bind_ip="127.0.0.1").start()
    batches, imu, status = [], None, None
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(0.05)
        u = src.poll()
        batches += u.batches
        imu = u.imu or imu
        status = u.status or status
    src.stop()
    return src.stats, batches, imu, status


def test_live_stream_rate_push_and_imu(lidar):
    time.sleep(0.2)
    stats, batches, imu, status = _receive(2.2)
    points = sum(len(b) for b in batches)
    # acceptance: the full receive path keeps up with ~2083 packets/s = 200k raw points/s.
    # Valid points are fewer: the simulated room has an open roof and a doorway (no return).
    assert stats.packets / 2.2 > 1900, stats.packets
    assert stats.pkt_rate > 1900, stats.pkt_rate
    assert points > stats.packets * 96 * 0.3, points
    assert stats.lost == 0 and stats.bad_packets == 0
    assert imu is not None and abs(imu.acc[2] - 1.0) < 0.05
    assert status is not None and P.cstr(status[P.KEY_SN]) == "SIM360000000001"


def test_work_mode_stops_and_resumes_points(lidar):
    with ControlClient("127.0.0.1", host_ip="127.0.0.1") as c:
        c.set_work_mode(P.WORK_MODE_IDLE)
        assert c.status().work_state_text == "대기"
        time.sleep(0.1)
        stats, _, _, _ = _receive(0.6)
        assert stats.packets == 0
        c.set_work_mode(P.WORK_MODE_SAMPLING)
        stats, _, _, _ = _receive(0.6)
        assert stats.packets > 500


def test_ip_change_and_reboot(lidar):
    with ControlClient("127.0.0.1", host_ip="127.0.0.1") as c:
        c.set_lidar_ip(P.LidarIpCfg("192.168.1.30", "255.255.255.0", "192.168.1.1"))
        assert c.status().lidar_ip.ip == "127.0.0.1"   # takes effect only after reboot
        c.reboot()
        assert c.status().lidar_ip.ip == "192.168.1.30"
        assert lidar.reboots == 1
        c.set_host_ip("127.0.0.1")
        st = c.status()
        assert st.imu_host.host_port == 56401 and st.state_host.host_port == 56201
        with pytest.raises(Exception, match="설정 실패"):
            c.set_params({P.KEY_SN: b"x" * 16})        # read-only key -> error code from the device


def test_no_answer_raises_quickly():
    t = time.monotonic()
    with ControlClient("127.0.0.1", host_ip="127.0.0.1", timeout=0.2) as c:
        with pytest.raises(Exception, match="응답하지 않습니다"):
            c.query([P.KEY_SN])
    assert time.monotonic() - t < 1.5


def test_port_in_use_is_reported(lidar):
    first = LiveSource("127.0.0.1", "127.0.0.1", push_bind_ip="127.0.0.1")
    try:
        with pytest.raises(Exception, match="다른 프로그램이 쓰고 있습니다"):
            LiveSource("127.0.0.1", "127.0.0.1", push_bind_ip="127.0.0.1")
    finally:
        first.stop()


def test_loss_counter():
    lc = LoopCounter()
    seq = [0, 1, 2, 5, 6, 0, 1, 3, 3]
    assert sum(lc.lost(x) for x in seq) == 2 + 1  # 3,4 missing; 2 missing; frame restart and duplicate ignored
