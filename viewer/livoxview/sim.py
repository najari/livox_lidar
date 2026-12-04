"""A fake Mid-360 for tests and demos.

Speaks the same UDP protocol as the real device: discovery (56000), commands (56100),
state push (to host 56201), point cloud (to host 56301, data type 1, 96 points per
packet, ~2083 packets/s) and IMU (to host 56401, 200 Hz). The scene is a furnished
room ray-cast along a low-discrepancy (non-repeating) scan pattern.
"""
from __future__ import annotations

import math
import socket
import struct
import threading
import time

import numpy as np

from . import protocol as P

PACKETS_PER_SECOND = 2083
POINTS_PER_PACKET = 96
ROOM_MIN = np.array([-6.0, -4.0, -1.2], np.float32)   # lidar sits 1.2 m above the floor
ROOM_MAX = np.array([6.0, 5.0, 2.3], np.float32)


def _ray_box_inside(o, d, lo, hi):
    """Exit distance of rays starting inside an axis-aligned box, and the axis hit."""
    with np.errstate(divide="ignore", invalid="ignore"):
        t_hi = np.where(d > 0, (hi - o) / d, np.inf)
        t_lo = np.where(d < 0, (lo - o) / d, np.inf)
    t = np.minimum(t_hi, t_lo)
    axis = np.argmin(t, axis=1)
    return t[np.arange(len(t)), axis], axis, np.take_along_axis(d, axis[:, None], 1)[:, 0] > 0


def _ray_box_enter(o, d, lo, hi):
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (lo - o) / d
        t2 = (hi - o) / d
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0)
    return np.where(hit, tmin, np.inf)


def _ray_sphere(o, d, c, r):
    oc = o - c
    b = (d * oc).sum(1)
    cc = (oc * oc).sum(1) - r * r
    disc = b * b - cc
    t = -b - np.sqrt(np.maximum(disc, 0))
    return np.where((disc >= 0) & (t > 0), t, np.inf)


def _ray_cylinder_z(o, d, cx, cy, r, z0, z1):
    ox, oy = o[:, 0] - cx, o[:, 1] - cy
    a = d[:, 0] ** 2 + d[:, 1] ** 2
    b = ox * d[:, 0] + oy * d[:, 1]
    c = ox * ox + oy * oy - r * r
    disc = b * b - a * c
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (-b - np.sqrt(np.maximum(disc, 0))) / a
    z = o[:, 2] + t * d[:, 2]
    return np.where((disc >= 0) & (t > 0) & (z >= z0) & (z <= z1), t, np.inf)


class Scene:
    """Ray-casts the scan pattern into a room with a table, a pillar and a ball."""

    def __init__(self, seed: int = 1):
        self.k = 0
        self.rng = np.random.default_rng(seed)

    def next_points(self, n: int) -> np.ndarray:
        k = np.arange(self.k, self.k + n, dtype=np.float64)
        self.k += n
        az = 2 * math.pi * ((k * 0.6180339887498949) % 1.0)
        el = np.radians(-7.0 + 59.0 * ((k * 0.7548776662466927) % 1.0))  # Mid-360 FOV: -7..52 deg
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1).astype(np.float32)
        o = np.zeros_like(d)
        t, axis, positive = _ray_box_inside(o, d, ROOM_MIN, ROOM_MAX)
        t_room = t
        refl = np.where(axis == 2, np.where(positive, 20, 35), 60).astype(np.int32)
        objects = [
            (_ray_box_enter(o, d, np.array([2.0, -2.5, -1.2]), np.array([3.2, -1.7, -0.45])), 90),  # table
            (_ray_cylinder_z(o, d, -2.0, 2.0, 0.3, -1.2, 2.3), 120),                               # pillar
            (_ray_sphere(o, d, np.array([-2.5, -1.5, -0.7]), 0.5), 220),                           # retro ball
        ]
        for t_obj, r_obj in objects:
            closer = t_obj < t
            t = np.where(closer, t_obj, t)
            refl = np.where(closer, r_obj, refl)
        # an open doorway in the +x wall and an open roof: no return
        hit = d * t[:, None]
        door = (axis == 0) & positive & (np.abs(hit[:, 1]) < 0.6) & (hit[:, 2] < 0.9)
        door |= (axis == 2) & positive & (t >= t_room)
        xyz = hit + self.rng.normal(0, 0.008, (n, 3)).astype(np.float32)
        refl = np.clip(refl + self.rng.integers(-6, 7, n), 0, 255)
        tag = np.zeros(n, np.uint8)
        noise = self.rng.random(n) < 0.02          # 2 % "dust" points floating in front of the sensor
        xyz[noise] *= self.rng.uniform(0.05, 0.4, (int(noise.sum()), 1)).astype(np.float32)
        tag[noise] = 0b00000100                     # bits 2-3: particle (rain/fog/dust), medium confidence
        out = np.zeros(n, P.PT_HIGH)
        mm = np.round(xyz * 1000).astype(np.int32)
        mm[door] = 0
        out["x"], out["y"], out["z"] = mm[:, 0], mm[:, 1], mm[:, 2]
        out["refl"] = np.where(door, 0, refl).astype(np.uint8)
        out["tag"] = np.where(door, 0, tag)
        return out


class FakeLidar:
    def __init__(self, sn: str = "SIM360000000001", bind_ip: str = "127.0.0.1", host_ip: str = "127.0.0.1",
                 rate_pps: int = PACKETS_PER_SECOND):
        self.sn = sn
        self.bind_ip = bind_ip
        self.rate_pps = rate_pps
        self.lidar_cfg = P.LidarIpCfg(bind_ip, "255.255.255.0", "0.0.0.0")
        self.pending_lidar_cfg: P.LidarIpCfg | None = None
        self.state_host = P.HostIpCfg(host_ip, P.HOST_PUSH_PORT, P.LIDAR_PUSH_PORT)
        self.point_host = P.HostIpCfg(host_ip, P.HOST_POINT_PORT, P.LIDAR_POINT_PORT)
        self.imu_host = P.HostIpCfg(host_ip, P.HOST_IMU_PORT, P.LIDAR_IMU_PORT)
        self.work_mode = P.WORK_MODE_SAMPLING
        self.work_state = 0x01
        self.reboots = 0
        self.packets_sent = 0
        self._paused_until = 0.0
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._t0 = time.perf_counter()
        self.scene = Scene()

    # ------------------------------------------------------------ lifecycle
    def start(self) -> "FakeLidar":
        self._disc = self._udp(P.DISCOVERY_PORT)
        self._cmd = self._udp(P.LIDAR_CMD_PORT)
        self._out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._out.bind((self.bind_ip, 0))
        for target, name in ((self._serve_commands, "sim-cmd"), (self._stream, "sim-stream")):
            th = threading.Thread(target=target, name=name, daemon=True)
            th.start()
            self._threads.append(th)
        return self

    def stop(self) -> None:
        self._stop.set()
        for th in self._threads:
            th.join(timeout=2)
        for s in (self._disc, self._cmd, self._out):
            s.close()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    def _udp(self, port: int) -> socket.socket:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((self.bind_ip, port))
        s.settimeout(0.05)
        return s

    # ------------------------------------------------------------ parameters
    def params(self) -> dict[int, bytes]:
        temp = 4500 + int(300 * math.sin(time.perf_counter() / 30))
        return {
            P.KEY_PCL_DATA_TYPE: bytes([P.DT_CART_HIGH]),
            P.KEY_PATTERN_MODE: bytes([0]),
            P.KEY_LIDAR_IPCFG: self.lidar_cfg.encode(),
            P.KEY_STATE_INFO_HOST: self.state_host.encode(),
            P.KEY_POINT_HOST: self.point_host.encode(),
            P.KEY_IMU_HOST: self.imu_host.encode(),
            P.KEY_WORK_MODE: bytes([self.work_mode]),
            P.KEY_IMU_DATA_EN: bytes([1]),
            P.KEY_SN: self.sn.encode().ljust(16, b"\x00"),
            P.KEY_PRODUCT_INFO: b"DevType:Mid-360 FmType:App FmVer:13180221 Simulated".ljust(64, b"\x00"),
            P.KEY_VERSION_APP: bytes([13, 18, 2, 21]),
            P.KEY_VERSION_LOADER: bytes([13, 18, 0, 1]),
            P.KEY_VERSION_HARDWARE: bytes([0, 0, 0, 0]),
            P.KEY_MAC: bytes([0x02, 0, 0, 0, 0, 0x01]),
            P.KEY_CUR_WORK_STATE: bytes([self.work_state]),
            P.KEY_CORE_TEMP: struct.pack("<i", temp),
            P.KEY_POWERUP_CNT: struct.pack("<I", 1 + self.reboots),
        }

    def _apply(self, kv: dict[int, bytes]) -> tuple[int, int]:
        for key, val in kv.items():
            if key == P.KEY_WORK_MODE:
                if not val or val[0] not in (P.WORK_MODE_SAMPLING, P.WORK_MODE_IDLE):
                    return 0x03, key
                self.work_mode = val[0]
                self.work_state = 0x01 if val[0] == P.WORK_MODE_SAMPLING else 0x02
            elif key == P.KEY_LIDAR_IPCFG:
                if len(val) != 12:
                    return 0x23, key
                self.pending_lidar_cfg = P.LidarIpCfg.decode(val)
            elif key == P.KEY_STATE_INFO_HOST:
                self.state_host = P.HostIpCfg.decode(val)
            elif key == P.KEY_POINT_HOST:
                self.point_host = P.HostIpCfg.decode(val)
            elif key == P.KEY_IMU_HOST:
                self.imu_host = P.HostIpCfg.decode(val)
            elif key >= 0x8000:
                return 0x22, key  # read-only
            else:
                return 0x20, key
        return 0x00, 0

    # ------------------------------------------------------------ command server
    def _serve_commands(self):
        while not self._stop.is_set():
            for s in (self._disc, self._cmd):
                try:
                    pkt, addr = s.recvfrom(2048)
                except (socket.timeout, OSError):
                    continue
                try:
                    f = P.parse_frame(pkt)
                except P.ProtocolError:
                    continue
                if f.cmd_type != P.CMD_TYPE_REQ:
                    continue
                reply = self._handle(s is self._disc, f)
                if reply is not None:
                    try:
                        s.sendto(P.build_frame(f.cmd_id, reply, f.seq, P.CMD_TYPE_ACK, P.SENDER_LIDAR), addr)
                    except OSError:
                        pass

    def _handle(self, discovery: bool, f: P.Frame) -> bytes | None:
        if discovery:
            if f.cmd_id != P.CMD_DISCOVERY:
                return None
            return P.encode_discovery_ack(P.DiscoveryInfo(9, self.sn, self.lidar_cfg.ip, P.LIDAR_CMD_PORT))
        if f.cmd_id == P.CMD_QUERY_PARAM:
            keys = P.decode_query_request(f.data)
            params = self.params()
            kv = {k: params[k] for k in keys if k in params}
            body = b"".join(struct.pack("<HH", k, len(v)) + v for k, v in kv.items())
            return bytes([0]) + struct.pack("<H", len(kv)) + body
        if f.cmd_id == P.CMD_SET_PARAM:
            n = struct.unpack_from("<H", f.data, 0)[0]
            ret, key = self._apply(P.decode_kv_list(f.data, 4, n))
            return bytes([ret]) + struct.pack("<H", key)
        if f.cmd_id == P.CMD_REBOOT:
            delay = struct.unpack_from("<H", f.data, 0)[0] / 1000 if len(f.data) >= 2 else 0
            self._paused_until = time.perf_counter() + delay + 1.0
            self.reboots += 1
            if self.pending_lidar_cfg:
                self.lidar_cfg, self.pending_lidar_cfg = self.pending_lidar_cfg, None
            return bytes([0])
        return None

    # ------------------------------------------------------------ data stream
    def _stream(self):
        sent = 0
        imu_sent = 0
        udp_cnt = 0
        next_push = 0.0
        start = time.perf_counter()
        while not self._stop.is_set():
            now = time.perf_counter()
            elapsed = now - start
            ts = int((now - self._t0) * 1e9)
            if now >= next_push:
                next_push = now + 1.0
                self._send_push()
            running = now >= self._paused_until and self.work_mode == P.WORK_MODE_SAMPLING
            due = int(elapsed * self.rate_pps)
            if not running:
                sent = due  # do not burst when resuming
            n_pk = min(due - sent, 200)
            if n_pk > 0:
                pts = self.scene.next_points(n_pk * POINTS_PER_PACKET)
                dest = (self.point_host.ip, self.point_host.host_port)
                for i in range(n_pk):
                    # Like the real Mid-360 (fw 13.18.0221): udp_cnt is a free-running 16-bit counter,
                    # frame_cnt stays 0 (non-repetitive scan) and the point packet CRC field is left 0.
                    pkt = P.build_point_packet(pts[i * POINTS_PER_PACKET:(i + 1) * POINTS_PER_PACKET], P.DT_CART_HIGH,
                                               udp_cnt, ts - (n_pk - 1 - i) * 480_000, 0,
                                               time_interval=4750, with_crc=False)
                    try:
                        self._out.sendto(pkt, dest)
                    except OSError:
                        pass
                    udp_cnt = (udp_cnt + 1) & 0xFFFF
                sent += n_pk
                self.packets_sent += n_pk
            imu_due = int(elapsed * 200)
            if running and imu_due > imu_sent:
                wob = math.sin(elapsed * 2)
                pkt = P.build_imu_packet((0.002 * wob, -0.001, 0.0005), (0.01 * wob, -0.005, 1.0), ts)
                try:
                    self._out.sendto(pkt, (self.imu_host.ip, self.imu_host.host_port))
                except OSError:
                    pass
            imu_sent = imu_due
            time.sleep(0.004)

    def _send_push(self):
        kv = self.params()
        frame = P.build_frame(P.CMD_PUSH, P.encode_kv(kv), cmd_type=P.CMD_TYPE_REQ, sender=P.SENDER_LIDAR)
        try:
            self._out.sendto(frame, (self.state_host.ip, self.state_host.host_port))
        except OSError:
            pass


def main():  # python -m livoxview.sim : run a fake lidar on 127.0.0.1 until Ctrl+C
    with FakeLidar() as lidar:
        print(f"가상 라이다 {lidar.sn} 실행 중 (127.0.0.1). Ctrl+C로 종료")
        try:
            while True:
                time.sleep(1)
                print(f"\r전송 패킷 {lidar.packets_sent:,}", end="", flush=True)
        except KeyboardInterrupt:
            print()


if __name__ == "__main__":
    main()
