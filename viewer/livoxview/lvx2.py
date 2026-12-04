"""LVX2 v2.0.0.0 reader and writer (Livox "LVX2 Specifications" v1.0, 2023-06).

Layout: public header (24) | private header (5) | device info (63 x N) | frames.
Frame = header (current offset, next offset, index: 3 x int64) + packages.
Package = 27-byte header + points (14 bytes each for data type 1, 8 for type 2).
"""
from __future__ import annotations

import math
import os
import queue
import socket
import struct
import threading
from dataclasses import dataclass, field

import numpy as np

from . import protocol as P

SIGNATURE = b"livox_tech"
MAGIC = 0xAC0EA767
FRAME_MS = 50

PUB = struct.Struct("<16s4BI")             # 24
PRIV = struct.Struct("<IB")                # 5
DEV = struct.Struct("<16s16sIBBB6f")       # 63
FRAME_HDR = struct.Struct("<qqq")          # 24
PKG = struct.Struct("<BIBBQHBIB4s")        # 27


class Lvx2Error(ValueError):
    pass


@dataclass
class Lvx2Device:
    sn: str
    lidar_id: int
    device_type: int = 9
    lidar_type: int = 0
    hub_sn: bytes = b""
    extrinsic_enable: bool = False
    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)

    @property
    def lidar_ip(self) -> str:
        """The official files store the lidar IP in the LiDAR ID field."""
        return socket.inet_ntoa(struct.pack("<I", self.lidar_id))

    @staticmethod
    def id_from_ip(ip: str) -> int:
        return struct.unpack("<I", socket.inet_aton(ip))[0]

    def rotation(self) -> np.ndarray:
        r, p, y = (math.radians(a) for a in self.rpy_deg)
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        # R = Rz(yaw) * Ry(pitch) * Rx(roll)
        return np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ], np.float32)


@dataclass
class Package:
    lidar_id: int
    time_type: int
    timestamp: int  # ns
    udp_cnt: int
    data_type: int
    frame_cnt: int
    points: bytes   # raw point records

    @property
    def dot_num(self) -> int:
        size = P.POINT_DTYPES[self.data_type].itemsize
        return len(self.points) // size


@dataclass
class Frame:
    index: int
    packages: list[Package] = field(default_factory=list)


class Lvx2Reader:
    def __init__(self, path: str):
        self.path = path
        self.f = open(path, "rb")
        self.size = os.path.getsize(path)
        sig, a, b, c, d, magic = PUB.unpack(self._read(PUB.size))
        if not sig.startswith(SIGNATURE):
            raise Lvx2Error("LVX2 파일이 아닙니다 (서명 불일치)")
        if magic != MAGIC:
            raise Lvx2Error(f"LVX2 매직 코드 불일치: 0x{magic:08X}")
        if a != 2:
            raise Lvx2Error(f"지원하지 않는 LVX 버전 {a}.{b}.{c}.{d}")
        self.version = (a, b, c, d)
        self.frame_duration_ms, n_dev = PRIV.unpack(self._read(PRIV.size))
        self.devices: list[Lvx2Device] = []
        for _ in range(n_dev):
            sn, hub, lid, ltype, dtype, ext, *f6 = DEV.unpack(self._read(DEV.size))
            self.devices.append(Lvx2Device(P.cstr(sn), lid, dtype, ltype, hub, bool(ext),
                                           tuple(f6[0:3]), tuple(f6[3:6])))
        self.data_offset = self.f.tell()
        self._offsets: list[int] | None = None

    def _read(self, n: int) -> bytes:
        b = self.f.read(n)
        if len(b) != n:
            raise Lvx2Error("파일이 중간에 끝났습니다")
        return b

    def close(self) -> None:
        self.f.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def frame_offsets(self) -> list[int]:
        """Offsets of every frame, found by following the next-offset chain (reads 24 B per frame)."""
        if self._offsets is None:
            offs, off = [], self.data_offset
            while off + FRAME_HDR.size <= self.size:
                self.f.seek(off)
                cur, nxt, _idx = FRAME_HDR.unpack(self.f.read(FRAME_HDR.size))
                if cur != off or nxt <= off:
                    break
                offs.append(off)
                off = nxt
            self._offsets = offs
        return self._offsets

    @property
    def frame_count(self) -> int:
        return len(self.frame_offsets())

    @property
    def duration_s(self) -> float:
        return self.frame_count * self.frame_duration_ms / 1000.0

    def read_frame(self, i: int) -> Frame:
        off = self.frame_offsets()[i]
        self.f.seek(off)
        cur, nxt, idx = FRAME_HDR.unpack(self._read(FRAME_HDR.size))
        body = self._read(min(nxt, self.size) - off - FRAME_HDR.size)
        frame, pos = Frame(idx), 0
        while pos + PKG.size <= len(body):
            ver, lid, _lt, tt, ts, uc, dt, ln, fc, _r = PKG.unpack_from(body, pos)
            pos += PKG.size
            if dt not in (P.DT_CART_HIGH, P.DT_CART_LOW) or pos + ln > len(body):
                break
            frame.packages.append(Package(lid, tt, ts, uc, dt, fc, body[pos:pos + ln]))
            pos += ln
        return frame

    def decode_frame(self, frame: Frame) -> P.PointBatch:
        """All points of a frame in metres, extrinsics applied where enabled."""
        by_dev = {d.lidar_id: d for d in self.devices}
        batches = []
        for dt in (P.DT_CART_HIGH, P.DT_CART_LOW):
            for lid in {pk.lidar_id for pk in frame.packages if pk.data_type == dt}:
                pkgs = [pk for pk in frame.packages if pk.data_type == dt and pk.lidar_id == lid]
                arr = np.frombuffer(b"".join(pk.points for pk in pkgs), P.POINT_DTYPES[dt])
                t = np.repeat(np.array([pk.timestamp * 1e-9 for pk in pkgs]), [pk.dot_num for pk in pkgs])
                b = P.points_to_batch(arr, dt, t)
                dev = by_dev.get(lid)
                if dev is not None and dev.extrinsic_enable and len(b):
                    b.xyz = (b.xyz @ dev.rotation().T + np.array(dev.xyz_m, np.float32)).astype(np.float32)
                batches.append(b)
        return P.PointBatch.concat(batches)


class Lvx2Writer:
    """Writes raw Mid-360 point packets as LVX2. Thread-safe `add_packet`; writing happens on its own thread.

    Packets are grouped into 50 ms frames by their own timestamps.
    """

    def __init__(self, path: str, devices: list[Lvx2Device]):
        self.path = path
        self.devices = devices
        self.f = open(path, "wb")
        self.f.write(PUB.pack(SIGNATURE.ljust(16, b"\x00"), 2, 0, 0, 0, MAGIC))
        self.f.write(PRIV.pack(FRAME_MS, len(devices)))
        for d in devices:
            r, p, y = d.rpy_deg
            x, yy, z = d.xyz_m
            self.f.write(DEV.pack(d.sn.encode()[:16].ljust(16, b"\x00"), d.hub_sn[:16].ljust(16, b"\x00"),
                                  d.lidar_id, d.lidar_type, d.device_type, int(d.extrinsic_enable), r, p, y, x, yy, z))
        self.frames_written = 0
        self.packets_written = 0
        self.bytes_written = self.f.tell()
        self._q: queue.Queue = queue.Queue()
        self._pending: list[bytes] = []
        self._frame_start_ns: int | None = None
        self._error: Exception | None = None
        self._thread = threading.Thread(target=self._run, name="lvx2-writer", daemon=True)
        self._thread.start()

    def add_packet(self, lidar_id: int, pkt: bytes) -> None:
        self._q.put((lidar_id, pkt))

    def close(self) -> None:
        self._q.put(None)
        self._thread.join()
        if self._error:
            raise self._error

    def _run(self):
        try:
            while True:
                item = self._q.get()
                if item is None:
                    break
                self._add(*item)
            self._flush_frame()
        except Exception as e:  # surfaced on close()
            self._error = e
        finally:
            self.f.close()

    def _add(self, lidar_id: int, pkt: bytes) -> None:
        try:
            h = P.parse_point_header(pkt)
        except P.ProtocolError:
            return
        if h.data_type not in (P.DT_CART_HIGH, P.DT_CART_LOW):
            return  # LVX2 holds point data only (no IMU)
        size = P.POINT_DTYPES[h.data_type].itemsize
        points = pkt[P.POINT_HEADER_LEN:P.POINT_HEADER_LEN + h.dot_num * size]
        if self._frame_start_ns is None:
            self._frame_start_ns = h.timestamp
        if h.timestamp - self._frame_start_ns >= FRAME_MS * 1_000_000 and self._pending:
            self._flush_frame()
            steps = (h.timestamp - self._frame_start_ns) // (FRAME_MS * 1_000_000)
            self._frame_start_ns += max(1, steps) * FRAME_MS * 1_000_000
        elif h.timestamp < self._frame_start_ns:
            pass  # out-of-order packet: keep it in the current frame
        self._pending.append(PKG.pack(h.version, lidar_id, 8, h.time_type, h.timestamp, h.udp_cnt,
                                      h.data_type, len(points), h.frame_cnt, b"\x00" * 4) + points)
        self.packets_written += 1

    def _flush_frame(self):
        if not self._pending:
            return
        body = b"".join(self._pending)
        cur = self.f.tell()
        nxt = cur + FRAME_HDR.size + len(body)
        self.f.write(FRAME_HDR.pack(cur, nxt, self.frames_written))
        self.f.write(body)
        self.frames_written += 1
        self.bytes_written = nxt
        self._pending = []
