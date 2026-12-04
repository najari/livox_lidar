"""Livox SDK2 / Mid-360 wire protocol: command frames, parameter keys, data packets.

Pure functions only (no sockets). Sources: Mid-360 communication protocol
(livox-wiki-en), Livox-SDK2 include/livox_lidar_def.h.
"""
from __future__ import annotations

import socket
import struct
import zlib
from dataclasses import dataclass

import numpy as np

# ---------------------------------------------------------------- ports
DISCOVERY_PORT = 56000
LIDAR_CMD_PORT = 56100
LIDAR_PUSH_PORT = 56200
LIDAR_POINT_PORT = 56300
LIDAR_IMU_PORT = 56400
HOST_CMD_PORT = 56101
HOST_PUSH_PORT = 56201
HOST_POINT_PORT = 56301
HOST_IMU_PORT = 56401

# ---------------------------------------------------------------- command ids
CMD_DISCOVERY = 0x0000
CMD_SET_PARAM = 0x0100
CMD_QUERY_PARAM = 0x0101
CMD_PUSH = 0x0102
CMD_REBOOT = 0x0200

CMD_TYPE_REQ = 0
CMD_TYPE_ACK = 1
SENDER_HOST = 0
SENDER_LIDAR = 1

DEV_TYPES = {9: "Mid-360", 10: "HAP(industrial)", 15: "HAP", 35: "Mid-360S", 40: "Avia 2", 41: "Mid-360L"}

# ---------------------------------------------------------------- parameter keys
KEY_PCL_DATA_TYPE = 0x0000
KEY_PATTERN_MODE = 0x0001
KEY_POINT_SEND_EN = 0x0003
KEY_LIDAR_IPCFG = 0x0004
KEY_STATE_INFO_HOST = 0x0005
KEY_POINT_HOST = 0x0006
KEY_IMU_HOST = 0x0007
KEY_INSTALL_ATTITUDE = 0x0012
KEY_WORK_MODE = 0x001A
KEY_IMU_DATA_EN = 0x001C
KEY_SN = 0x8000
KEY_PRODUCT_INFO = 0x8001
KEY_VERSION_APP = 0x8002
KEY_VERSION_LOADER = 0x8003
KEY_VERSION_HARDWARE = 0x8004
KEY_MAC = 0x8005
KEY_CUR_WORK_STATE = 0x8006
KEY_CORE_TEMP = 0x8007
KEY_POWERUP_CNT = 0x8008

WORK_MODE_SAMPLING = 0x01
WORK_MODE_IDLE = 0x02
WORK_STATES = {
    0x01: "측정 중", 0x02: "대기", 0x03: "절전", 0x04: "오류", 0x05: "자가 점검",
    0x06: "모터 기동", 0x07: "모터 정지", 0x08: "펌웨어 갱신", 0x09: "준비",
}
RET_CODES = {
    0x00: "성공", 0x01: "실패", 0x02: "현재 상태에서 허용되지 않음", 0x03: "범위 밖",
    0x20: "지원하지 않는 설정", 0x21: "재부팅 필요", 0x22: "읽기 전용", 0x23: "길이 오류",
    0x24: "키 개수 불일치",
}

HEADER_LEN = 24
_HDR = struct.Struct("<BBHIHBB6s")  # 18 bytes, crc16 covers these


class ProtocolError(ValueError):
    pass


# ---------------------------------------------------------------- CRC
def _crc16_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
        table.append(crc & 0xFFFF)
    return table


_CRC16_TABLE = _crc16_table()


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0."""
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC16_TABLE[((crc >> 8) ^ b) & 0xFF]
    return crc


def crc32(data: bytes) -> int:
    """Standard reflected CRC-32 (same as zlib)."""
    return zlib.crc32(data) & 0xFFFFFFFF


# ---------------------------------------------------------------- command frames
@dataclass
class Frame:
    seq: int
    cmd_id: int
    cmd_type: int
    sender: int
    data: bytes


def build_frame(cmd_id: int, data: bytes = b"", seq: int = 0,
                cmd_type: int = CMD_TYPE_REQ, sender: int = SENDER_HOST) -> bytes:
    length = HEADER_LEN + len(data)
    if length > 1400:
        raise ProtocolError(f"frame too long: {length}")
    head = _HDR.pack(0xAA, 0, length, seq & 0xFFFFFFFF, cmd_id, cmd_type, sender, b"\x00" * 6)
    head += struct.pack("<H", crc16(head))
    head += struct.pack("<I", crc32(data) if data else 0)
    return head + data


def parse_frame(pkt: bytes, check_crc: bool = True) -> Frame:
    if len(pkt) < HEADER_LEN:
        raise ProtocolError("short frame")
    sof, _ver, length, seq, cmd_id, cmd_type, sender, _ = _HDR.unpack_from(pkt)
    if sof != 0xAA:
        raise ProtocolError("bad sof")
    if length < HEADER_LEN or length > len(pkt):
        raise ProtocolError(f"bad length {length} (packet {len(pkt)})")
    data = bytes(pkt[HEADER_LEN:length])
    if check_crc:
        c16, c32 = struct.unpack_from("<HI", pkt, 18)
        if c16 != crc16(pkt[:18]):
            raise ProtocolError("header crc mismatch")
        if data and c32 != crc32(data):
            raise ProtocolError("data crc mismatch")
    return Frame(seq, cmd_id, cmd_type, sender, data)


# ---------------------------------------------------------------- key/value lists
def encode_kv(items: dict[int, bytes]) -> bytes:
    body = b"".join(struct.pack("<HH", k, len(v)) + v for k, v in items.items())
    return struct.pack("<HH", len(items), 0) + body


def decode_kv_list(data: bytes, offset: int, count: int) -> dict[int, bytes]:
    out: dict[int, bytes] = {}
    for _ in range(count):
        if offset + 4 > len(data):
            raise ProtocolError("truncated key/value list")
        key, ln = struct.unpack_from("<HH", data, offset)
        offset += 4
        if offset + ln > len(data):
            raise ProtocolError("truncated value")
        out[key] = bytes(data[offset:offset + ln])
        offset += ln
    return out


def encode_query(keys: list[int]) -> bytes:
    return struct.pack("<HH", len(keys), 0) + b"".join(struct.pack("<H", k) for k in keys)


def decode_query_request(data: bytes) -> list[int]:
    n = struct.unpack_from("<H", data, 0)[0]
    return [struct.unpack_from("<H", data, 4 + 2 * i)[0] for i in range(n)]


def decode_query_ack(data: bytes) -> tuple[int, dict[int, bytes]]:
    """ACK of 0x0101: ret_code(1) key_num(2) then key/value list."""
    if len(data) < 3:
        raise ProtocolError("short query ack")
    ret = data[0]
    n = struct.unpack_from("<H", data, 1)[0]
    return ret, decode_kv_list(data, 3, n)


def decode_set_ack(data: bytes) -> tuple[int, int]:
    """ACK of 0x0100: ret_code(1) error_key(2)."""
    if len(data) < 1:
        raise ProtocolError("short set ack")
    err_key = struct.unpack_from("<H", data, 1)[0] if len(data) >= 3 else 0
    return data[0], err_key


def decode_push(data: bytes) -> dict[int, bytes]:
    """Payload of 0x0102 push: key_num(2) rsvd(2) then key/value list."""
    n = struct.unpack_from("<H", data, 0)[0]
    return decode_kv_list(data, 4, n)


# ---------------------------------------------------------------- typed values
def ip_bytes(ip: str) -> bytes:
    return socket.inet_aton(ip)


def ip_str(b: bytes) -> str:
    return socket.inet_ntoa(bytes(b[:4]))


@dataclass
class LidarIpCfg:
    ip: str
    mask: str
    gateway: str

    def encode(self) -> bytes:
        return ip_bytes(self.ip) + ip_bytes(self.mask) + ip_bytes(self.gateway)

    @classmethod
    def decode(cls, b: bytes) -> "LidarIpCfg":
        return cls(ip_str(b[0:4]), ip_str(b[4:8]), ip_str(b[8:12]))


@dataclass
class HostIpCfg:
    ip: str
    host_port: int
    lidar_port: int

    def encode(self) -> bytes:
        return ip_bytes(self.ip) + struct.pack("<HH", self.host_port, self.lidar_port)

    @classmethod
    def decode(cls, b: bytes) -> "HostIpCfg":
        hp, lp = struct.unpack_from("<HH", b, 4)
        return cls(ip_str(b[0:4]), hp, lp)


@dataclass
class DiscoveryInfo:
    dev_type: int
    sn: str
    ip: str
    cmd_port: int

    @property
    def model(self) -> str:
        return DEV_TYPES.get(self.dev_type, f"type {self.dev_type}")


def encode_discovery_ack(info: DiscoveryInfo) -> bytes:
    return (bytes([0, info.dev_type]) + info.sn.encode()[:16].ljust(16, b"\x00")
            + ip_bytes(info.ip) + struct.pack("<H", info.cmd_port))


def decode_discovery_ack(data: bytes) -> DiscoveryInfo:
    if len(data) < 24:
        raise ProtocolError("short discovery ack")
    sn = data[2:18].split(b"\x00")[0].decode(errors="replace")
    return DiscoveryInfo(data[1], sn, ip_str(data[18:22]), struct.unpack_from("<H", data, 22)[0])


def cstr(b: bytes) -> str:
    return bytes(b).split(b"\x00")[0].decode(errors="replace")


def version_str(b: bytes) -> str:
    """Firmware version bytes, e.g. b'\\x0d\\x12\\x02\\x15' -> '13.18.0221'."""
    if len(b) < 4:
        return "?"
    return f"{b[0]}.{b[1]:02d}.{b[2]:02d}{b[3]:02d}"


# ---------------------------------------------------------------- point / IMU packets
POINT_HEADER_LEN = 36
POINT_HDR = struct.Struct("<BHHHHBBB12sIQ")

DT_IMU = 0
DT_CART_HIGH = 1
DT_CART_LOW = 2
DT_SPHERICAL = 3

PT_HIGH = np.dtype([("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("refl", "u1"), ("tag", "u1")])
PT_LOW = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("refl", "u1"), ("tag", "u1")])
PT_SPH = np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"), ("refl", "u1"), ("tag", "u1")])
IMU_DT = np.dtype([("gx", "<f4"), ("gy", "<f4"), ("gz", "<f4"), ("ax", "<f4"), ("ay", "<f4"), ("az", "<f4")])
POINT_DTYPES = {DT_IMU: IMU_DT, DT_CART_HIGH: PT_HIGH, DT_CART_LOW: PT_LOW, DT_SPHERICAL: PT_SPH}


@dataclass
class PacketHeader:
    version: int
    length: int
    time_interval: int  # 0.1 us
    dot_num: int
    udp_cnt: int
    frame_cnt: int
    data_type: int
    time_type: int
    crc32: int
    timestamp: int  # ns


def parse_point_header(pkt: bytes) -> PacketHeader:
    if len(pkt) < POINT_HEADER_LEN:
        raise ProtocolError("short data packet")
    v, ln, ti, dn, uc, fc, dt, tt, _r, c, ts = POINT_HDR.unpack_from(pkt)
    return PacketHeader(v, ln, ti, dn, uc, fc, dt, tt, c, ts)


def build_point_packet(points: np.ndarray, data_type: int, udp_cnt: int, timestamp_ns: int,
                       frame_cnt: int = 0, time_type: int = 0, time_interval: int = 0,
                       with_crc: bool = True) -> bytes:
    """Inverse of decode: used by the simulator and tests.

    The CRC-32 covers timestamp + data (bytes 28..end). A real Mid-360 on firmware 13.18.0221
    fills it in IMU packets but sends 0 in point packets, so decoders must not require it.
    """
    body = np.ascontiguousarray(points, dtype=POINT_DTYPES[data_type]).tobytes()
    length = POINT_HEADER_LEN + len(body)
    head = POINT_HDR.pack(0, length, time_interval, len(points), udp_cnt & 0xFFFF, frame_cnt & 0xFF,
                          data_type, time_type, b"\x00" * 12, 0, timestamp_ns)
    if with_crc:
        head = head[:24] + struct.pack("<I", crc32(head[28:] + body)) + head[28:]
    return head + body


@dataclass
class PointBatch:
    """Decoded points from one or more packets, in metres."""
    xyz: np.ndarray      # (N, 3) float32
    refl: np.ndarray     # (N,) uint8
    tag: np.ndarray      # (N,) uint8
    t: np.ndarray        # (N,) float64 seconds (packet timestamp, per point)

    @classmethod
    def empty(cls) -> "PointBatch":
        return cls(np.zeros((0, 3), np.float32), np.zeros(0, np.uint8), np.zeros(0, np.uint8),
                   np.zeros(0, np.float64))

    def __len__(self) -> int:
        return len(self.refl)

    @classmethod
    def concat(cls, batches: list["PointBatch"]) -> "PointBatch":
        batches = [b for b in batches if len(b)]
        if not batches:
            return cls.empty()
        if len(batches) == 1:
            return batches[0]
        return cls(np.concatenate([b.xyz for b in batches]), np.concatenate([b.refl for b in batches]),
                   np.concatenate([b.tag for b in batches]), np.concatenate([b.t for b in batches]))


def points_to_batch(arr: np.ndarray, data_type: int, t: np.ndarray, drop_zero: bool = True) -> PointBatch:
    """Convert a structured point array to metres. Zero points (no return) are dropped."""
    if data_type == DT_SPHERICAL:
        r = arr["depth"].astype(np.float32) * 1e-3
        theta = np.radians(arr["theta"].astype(np.float32) * 0.01)  # zenith
        phi = np.radians(arr["phi"].astype(np.float32) * 0.01)      # azimuth
        xyz = np.empty((len(arr), 3), np.float32)
        st = np.sin(theta)
        xyz[:, 0] = r * st * np.cos(phi)
        xyz[:, 1] = r * st * np.sin(phi)
        xyz[:, 2] = r * np.cos(theta)
        valid = arr["depth"] != 0
    else:
        scale = 1e-3 if data_type == DT_CART_HIGH else 1e-2
        xyz = np.empty((len(arr), 3), np.float32)
        xyz[:, 0] = arr["x"]
        xyz[:, 1] = arr["y"]
        xyz[:, 2] = arr["z"]
        xyz *= scale
        valid = (arr["x"] != 0) | (arr["y"] != 0) | (arr["z"] != 0)
    refl = arr["refl"]
    tag = arr["tag"]
    if drop_zero and not valid.all():
        xyz, refl, tag, t = xyz[valid], refl[valid], tag[valid], t[valid]
    return PointBatch(xyz, np.ascontiguousarray(refl), np.ascontiguousarray(tag), t)


def decode_point_packets(pkts: list[bytes]) -> tuple[PointBatch, list[PacketHeader]]:
    """Decode many point packets at once. Malformed packets are skipped, never raise."""
    groups: dict[int, list[tuple[np.ndarray, float]]] = {}
    headers: list[PacketHeader] = []
    for p in pkts:
        try:
            h = parse_point_header(p)
        except ProtocolError:
            continue
        dt = POINT_DTYPES.get(h.data_type)
        if dt is None or h.data_type == DT_IMU:
            continue
        n = h.dot_num
        if POINT_HEADER_LEN + n * dt.itemsize > len(p):
            continue
        headers.append(h)
        groups.setdefault(h.data_type, []).append((np.frombuffer(p, dt, n, POINT_HEADER_LEN), h.timestamp * 1e-9))
    batches = []
    for data_type, items in groups.items():
        arr = np.concatenate([a for a, _ in items])
        t = np.repeat(np.array([ts for _, ts in items], np.float64), [len(a) for a, _ in items])
        batches.append(points_to_batch(arr, data_type, t))
    return PointBatch.concat(batches), headers


@dataclass
class ImuSample:
    t: float
    gyro: tuple[float, float, float]   # rad/s
    acc: tuple[float, float, float]    # g


def decode_imu_packet(pkt: bytes) -> ImuSample | None:
    try:
        h = parse_point_header(pkt)
    except ProtocolError:
        return None
    if h.data_type != DT_IMU or len(pkt) < POINT_HEADER_LEN + IMU_DT.itemsize:
        return None
    a = np.frombuffer(pkt, IMU_DT, 1, POINT_HEADER_LEN)[0]
    return ImuSample(h.timestamp * 1e-9, (float(a["gx"]), float(a["gy"]), float(a["gz"])),
                     (float(a["ax"]), float(a["ay"]), float(a["az"])))


def build_imu_packet(gyro, acc, timestamp_ns: int, udp_cnt: int = 0) -> bytes:
    arr = np.array([tuple(gyro) + tuple(acc)], IMU_DT)
    return build_point_packet(arr, DT_IMU, udp_cnt, timestamp_ns)
