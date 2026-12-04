"""Where points come from: live UDP (real or simulated lidar) or an LVX2 file.

A source runs its own thread and only ever hands data over through `poll()`, which
the GUI thread calls on its timer. Nothing here touches Qt.
"""
from __future__ import annotations

import collections
import errno
import queue
import select
import socket
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from . import protocol as P
from .device import DeviceStatus
from .lvx2 import Lvx2Device, Lvx2Reader, Lvx2Writer


class SourceError(RuntimeError):
    pass


@dataclass
class Stats:
    packets: int = 0
    points: int = 0
    lost: int = 0
    imu_packets: int = 0
    bad_packets: int = 0
    last_point_time: float = 0.0          # time.monotonic() of the last point packet
    pkt_rate: float = 0.0                 # packets/s, 1 s sliding window
    pt_rate: float = 0.0                  # valid points/s
    _hist: collections.deque = field(default_factory=lambda: collections.deque(maxlen=64))

    def tick(self, now: float) -> None:
        self._hist.append((now, self.packets, self.points))
        while len(self._hist) > 2 and now - self._hist[0][0] > 1.0:
            self._hist.popleft()
        t0, p0, n0 = self._hist[0]
        dt = now - t0
        if dt > 0.2:
            self.pkt_rate = (self.packets - p0) / dt
            self.pt_rate = (self.points - n0) / dt


@dataclass
class Update:
    """What one poll() returns."""
    batches: list[P.PointBatch] = field(default_factory=list)
    imu: P.ImuSample | None = None
    status: dict[int, bytes] | None = None
    errors: list[str] = field(default_factory=list)


class Source:
    kind = "base"

    def __init__(self):
        self.stats = Stats()
        self._q: queue.Queue = queue.Queue(maxsize=4096)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest_imu: P.ImuSample | None = None
        self._latest_status: dict[int, bytes] | None = None
        self._errors: list[str] = []
        self._lock = threading.Lock()

    def start(self) -> "Source":
        self._thread = threading.Thread(target=self._run_safe, name=f"source-{self.kind}", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)

    def _run_safe(self):
        try:
            self._run()
        except Exception as e:  # report instead of dying silently
            with self._lock:
                self._errors.append(f"{type(e).__name__}: {e}")

    def _run(self):
        raise NotImplementedError

    def _emit(self, batch: P.PointBatch):
        try:
            self._q.put_nowait(batch)
        except queue.Full:
            pass  # GUI fell far behind; dropping is better than unbounded memory

    def poll(self) -> Update:
        u = Update()
        while True:
            try:
                u.batches.append(self._q.get_nowait())
            except queue.Empty:
                break
        with self._lock:
            u.imu, self._latest_imu = self._latest_imu, None
            u.status, self._latest_status = self._latest_status, None
            u.errors, self._errors = self._errors, []
        self.stats.tick(time.monotonic())
        return u


class LoopCounter:
    """Counts lost packets from udp_cnt.

    On the real Mid-360 udp_cnt is a free-running 16-bit counter (observed 2026-12-02);
    the protocol text says it restarts each frame. Both are handled: a jump backwards is
    a restart, not loss.
    """

    def __init__(self):
        self.prev: int | None = None

    def lost(self, cnt: int) -> int:
        prev, self.prev = self.prev, cnt
        if prev is None:
            return 0
        d = (cnt - prev) & 0xFFFF
        if d == 0 or d > 1000:   # duplicate, or counter restarted for a new frame
            return 0
        return d - 1


class LiveSource(Source):
    """Receives point, IMU and state-push packets over UDP."""

    kind = "live"

    def __init__(self, host_ip: str, lidar_ip: str, push_bind_ip: str = "",
                 point_port: int = P.HOST_POINT_PORT, imu_port: int = P.HOST_IMU_PORT,
                 push_port: int = P.HOST_PUSH_PORT):
        super().__init__()
        self.host_ip = host_ip
        self.lidar_ip = lidar_ip
        self.recorder: Lvx2Writer | None = None
        self.recorder_lidar_id = Lvx2Device.id_from_ip(lidar_ip) if lidar_ip else 0
        self._loss = LoopCounter()
        self._socks: dict[str, socket.socket] = {}
        self._open("point", host_ip, point_port, reuse=False)
        self._open("imu", host_ip, imu_port, reuse=False)
        # State push goes to 255.255.255.255 by default: listen on all addresses, shared.
        self._open("push", push_bind_ip, push_port, reuse=True, optional=True)

    def _open(self, name, ip, port, reuse, optional=False):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if reuse:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            s.bind((ip, port))
        except OSError as e:
            s.close()
            if optional:
                return
            for other in self._socks.values():
                other.close()
            if e.errno in (errno.EADDRINUSE, 10048):
                raise SourceError(
                    f"UDP {port} 포트를 다른 프로그램이 쓰고 있습니다. Livox Viewer 2 같은 다른 뷰어를 닫고 다시 연결하세요.") from e
            if e.errno in (errno.EADDRNOTAVAIL, 10049):
                raise SourceError(
                    f"이 PC에 {ip} 주소가 없습니다. 네트워크 어댑터에 {ip}를 추가하거나 설정의 PC IP를 바꾸세요.") from e
            raise SourceError(f"{ip}:{port} 열기 실패: {e}") from e
        s.setblocking(False)
        self._socks[name] = s

    def stop(self):
        super().stop()
        for s in self._socks.values():
            s.close()

    def _run(self):
        by_sock = {s: name for name, s in self._socks.items()}
        pending: list[bytes] = []
        last_flush = time.monotonic()
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select(list(by_sock), [], [], 0.02)
            except OSError:
                break
            for s in ready:
                name = by_sock[s]
                for _ in range(512):  # drain
                    try:
                        pkt = s.recv(2048)
                    except (BlockingIOError, InterruptedError):
                        break
                    except ConnectionResetError:
                        continue
                    except OSError:
                        break
                    if name == "point":
                        pending.append(pkt)
                    elif name == "imu":
                        imu = P.decode_imu_packet(pkt)
                        if imu:
                            self.stats.imu_packets += 1
                            with self._lock:
                                self._latest_imu = imu
                    else:
                        self._on_push(pkt)
            now = time.monotonic()
            if pending and (len(pending) >= 64 or now - last_flush > 0.02):
                self._flush(pending)
                pending = []
                last_flush = now

    def _flush(self, pkts: list[bytes]):
        batch, headers = P.decode_point_packets(pkts)
        self.stats.bad_packets += len(pkts) - len(headers)
        for h in headers:
            self.stats.lost += self._loss.lost(h.udp_cnt)
        self.stats.packets += len(headers)
        self.stats.points += len(batch)
        self.stats.last_point_time = time.monotonic()
        rec = self.recorder
        if rec is not None:
            for p in pkts:
                rec.add_packet(self.recorder_lidar_id, p)
        self._emit(batch)

    def _on_push(self, pkt: bytes):
        try:
            f = P.parse_frame(pkt)
            if f.cmd_id != P.CMD_PUSH:
                return
            kv = P.decode_push(f.data)
        except (P.ProtocolError, Exception):
            return
        if self.lidar_ip and P.KEY_LIDAR_IPCFG in kv and P.ip_str(kv[P.KEY_LIDAR_IPCFG]) != self.lidar_ip:
            return  # another lidar on the network
        with self._lock:
            self._latest_status = kv


class FileSource(Source):
    """Plays an LVX2 file at its own pace (50 ms frames), with pause, seek, speed and loop."""

    kind = "file"

    def __init__(self, path: str, speed: float = 1.0, loop: bool = True):
        super().__init__()
        self.reader = Lvx2Reader(path)
        self.path = path
        self.frame_count = self.reader.frame_count
        if self.frame_count == 0:
            raise SourceError("재생할 프레임이 없습니다")
        self.speed = speed
        self.loop = loop
        self.paused = False
        self.position = 0           # next frame to play
        self._seek_to: int | None = None
        self.finished = False
        dev = self.reader.devices[0] if self.reader.devices else None
        self.status = DeviceStatus(sn=dev.sn if dev else "", product="LVX2 파일")

    def seek(self, frame: int) -> None:
        self._seek_to = max(0, min(int(frame), self.frame_count - 1))

    def stop(self):
        super().stop()
        self.reader.close()

    def _run(self):
        period = self.reader.frame_duration_ms / 1000.0
        next_t = time.perf_counter()
        while not self._stop.is_set():
            if self._seek_to is not None:
                self.position, self._seek_to = self._seek_to, None
                self.finished = False
            if self.paused or self.finished:
                time.sleep(0.02)
                next_t = time.perf_counter()
                continue
            frame = self.reader.read_frame(self.position)
            batch = self.reader.decode_frame(frame)
            self.stats.packets += len(frame.packages)
            self.stats.points += len(batch)
            self.stats.last_point_time = time.monotonic()
            self._emit(batch)
            self.position += 1
            if self.position >= self.frame_count:
                if self.loop:
                    self.position = 0
                else:
                    self.finished = True
            next_t += period / max(self.speed, 0.01)
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.5:
                next_t = time.perf_counter()  # fell behind: do not try to catch up in a burst
