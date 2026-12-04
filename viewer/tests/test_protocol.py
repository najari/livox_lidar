import struct

import numpy as np
import pytest

from livoxview import protocol as P

# Query ACK captured from the real Mid-360 (SN 47MDLC10020123) on 2026-12-02:
# keys 0x0004-0x0007 and 0x001A.
REAL_QUERY_ACK = bytes.fromhex(
    "00050004000c00c0a80103ffffff00c0a8010105000800ffffffff89db000006000800c0a80105eddb0000"
    "07000800c0a8010551dc00001a00010001")


def test_crc_check_values():
    # Published check values for "123456789"
    assert P.crc16(b"123456789") == 0x29B1          # CRC-16/CCITT-FALSE
    assert P.crc32(b"123456789") == 0xCBF43926      # CRC-32


def test_frame_roundtrip_and_header_layout():
    data = P.encode_query([P.KEY_LIDAR_IPCFG, P.KEY_POINT_HOST])
    pkt = P.build_frame(P.CMD_QUERY_PARAM, data, seq=7)
    assert pkt[0] == 0xAA and len(pkt) == 24 + len(data)
    assert struct.unpack_from("<H", pkt, 2)[0] == len(pkt)
    f = P.parse_frame(pkt)
    assert (f.seq, f.cmd_id, f.cmd_type, f.sender, f.data) == (7, P.CMD_QUERY_PARAM, 0, 0, data)
    assert P.decode_query_request(f.data) == [P.KEY_LIDAR_IPCFG, P.KEY_POINT_HOST]


def test_discovery_request_matches_known_bytes():
    # empty data -> crc32 field is 0; this exact frame got an answer from the real lidar
    pkt = P.build_frame(P.CMD_DISCOVERY, seq=1)
    assert len(pkt) == 24
    assert pkt[20:24] == b"\x00\x00\x00\x00"
    assert P.parse_frame(pkt).cmd_id == 0


def test_corrupt_frames_rejected():
    pkt = bytearray(P.build_frame(P.CMD_QUERY_PARAM, b"\x01\x00\x00\x00\x04\x00", seq=3))
    with pytest.raises(P.ProtocolError):
        P.parse_frame(bytes(pkt[:10]))
    bad = bytearray(pkt)
    bad[0] = 0x55
    with pytest.raises(P.ProtocolError):
        P.parse_frame(bytes(bad))
    bad = bytearray(pkt)
    bad[-1] ^= 0xFF
    with pytest.raises(P.ProtocolError, match="data crc"):
        P.parse_frame(bytes(bad))
    bad = bytearray(pkt)
    bad[5] ^= 0xFF
    with pytest.raises(P.ProtocolError, match="header crc"):
        P.parse_frame(bytes(bad))


def test_real_query_ack_decodes():
    ret, kv = P.decode_query_ack(REAL_QUERY_ACK)
    assert ret == 0
    assert P.LidarIpCfg.decode(kv[P.KEY_LIDAR_IPCFG]) == P.LidarIpCfg("192.168.1.3", "255.255.255.0", "192.168.1.1")
    assert P.HostIpCfg.decode(kv[P.KEY_POINT_HOST]) == P.HostIpCfg("192.168.1.5", 56301, 0)
    assert P.HostIpCfg.decode(kv[P.KEY_IMU_HOST]) == P.HostIpCfg("192.168.1.5", 56401, 0)
    assert P.HostIpCfg.decode(kv[P.KEY_STATE_INFO_HOST]).ip == "255.255.255.255"
    assert kv[P.KEY_WORK_MODE] == b"\x01"


def test_kv_and_typed_values_roundtrip():
    cfg = P.LidarIpCfg("192.168.1.30", "255.255.255.0", "192.168.1.1")
    host = P.HostIpCfg("192.168.1.5", 56301, 56300)
    enc = P.encode_kv({P.KEY_LIDAR_IPCFG: cfg.encode(), P.KEY_POINT_HOST: host.encode()})
    kv = P.decode_push(enc)  # same layout as a set request
    assert P.LidarIpCfg.decode(kv[P.KEY_LIDAR_IPCFG]) == cfg
    assert P.HostIpCfg.decode(kv[P.KEY_POINT_HOST]) == host


def test_discovery_ack_roundtrip():
    info = P.DiscoveryInfo(9, "47MDLC10020123", "192.168.1.3", 56100)
    assert P.decode_discovery_ack(P.encode_discovery_ack(info)) == info
    assert info.model == "Mid-360"


def test_version_string():
    assert P.version_str(bytes([13, 18, 2, 21])) == "13.18.0221"


def _points(n, data_type, seed=0):
    rng = np.random.default_rng(seed)
    arr = np.zeros(n, P.POINT_DTYPES[data_type])
    if data_type == P.DT_CART_HIGH:
        for k in "xyz":
            arr[k] = rng.integers(-20000, 20000, n)
    elif data_type == P.DT_CART_LOW:
        for k in "xyz":
            arr[k] = rng.integers(-2000, 2000, n)
    arr["refl"] = rng.integers(0, 256, n)
    arr["tag"] = rng.integers(0, 4, n)
    return arr


def test_point_packet_size_and_decode_high():
    arr = _points(96, P.DT_CART_HIGH)
    arr[5]["x"] = arr[5]["y"] = arr[5]["z"] = 0  # no-return point
    pkt = P.build_point_packet(arr, P.DT_CART_HIGH, udp_cnt=3, timestamp_ns=1_500_000_000)
    assert len(pkt) == 1380  # 36 + 96 * 14, as measured on the real lidar
    h = P.parse_point_header(pkt)
    assert (h.dot_num, h.udp_cnt, h.data_type, h.timestamp) == (96, 3, 1, 1_500_000_000)
    assert h.crc32 == P.crc32(pkt[28:])
    batch, headers = P.decode_point_packets([pkt])
    assert len(headers) == 1 and len(batch) == 95
    keep = np.ones(96, bool)
    keep[5] = False
    np.testing.assert_allclose(batch.xyz[:, 0], arr["x"][keep] / 1000.0, atol=1e-6)
    np.testing.assert_array_equal(batch.refl, arr["refl"][keep])
    np.testing.assert_array_equal(batch.tag, arr["tag"][keep])
    assert np.all(batch.t == 1.5)


def test_decode_low_and_spherical():
    low = _points(96, P.DT_CART_LOW, 1)
    b, _ = P.decode_point_packets([P.build_point_packet(low, P.DT_CART_LOW, 0, 0)])
    nz = (low["x"] != 0) | (low["y"] != 0) | (low["z"] != 0)
    np.testing.assert_allclose(b.xyz[:, 2], low["z"][nz] / 100.0, atol=1e-6)
    sph = np.zeros(2, P.PT_SPH)
    sph["depth"] = [1000, 2000]
    sph["theta"] = [9000, 0]       # horizontal, straight up
    sph["phi"] = [9000, 0]
    b, _ = P.decode_point_packets([P.build_point_packet(sph, P.DT_SPHERICAL, 0, 0)])
    np.testing.assert_allclose(b.xyz, [[0, 1, 0], [0, 0, 2]], atol=1e-4)


def test_mixed_and_malformed_packets_never_raise():
    good = P.build_point_packet(_points(96, P.DT_CART_HIGH), P.DT_CART_HIGH, 0, 10)
    truncated = good[:500]
    garbage = b"\x00" * 10
    unknown_type = bytearray(good)
    unknown_type[10] = 0x7F
    imu = P.build_imu_packet((0, 0, 0), (0, 0, 1), 5)
    batch, headers = P.decode_point_packets([good, truncated, garbage, bytes(unknown_type), imu, good])
    assert len(headers) == 2
    assert len(batch) == 2 * int(((_points(96, 1)["x"] != 0) | (_points(96, 1)["y"] != 0)
                                  | (_points(96, 1)["z"] != 0)).sum())


def test_imu_packet():
    pkt = P.build_imu_packet((0.1, -0.2, 0.3), (0.01, 0.02, 0.98), 2_000_000_000)
    s = P.decode_imu_packet(pkt)
    assert s.t == 2.0
    np.testing.assert_allclose(s.gyro, (0.1, -0.2, 0.3), rtol=1e-6)
    np.testing.assert_allclose(s.acc, (0.01, 0.02, 0.98), rtol=1e-6)
    assert P.decode_imu_packet(b"short") is None
