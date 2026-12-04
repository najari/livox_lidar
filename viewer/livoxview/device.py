"""Talking to a lidar: discovery, parameter query/set, reboot, push parsing."""
from __future__ import annotations

import socket
import struct
import threading
import time
from dataclasses import dataclass, field

from . import protocol as P


class DeviceError(RuntimeError):
    pass


def local_ipv4s() -> list[str]:
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except socket.gaierror:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def discover(timeout: float = 1.5, interfaces: list[str] | None = None,
             targets: list[tuple[str, int]] | None = None) -> list[P.DiscoveryInfo]:
    """Broadcast 0x0000 on every interface and collect ACKs.

    The lidar answers by broadcast, so this also finds lidars on another subnet.
    `targets` overrides the destinations (used with the simulator on 127.0.0.1).
    """
    ifaces = interfaces if interfaces is not None else (local_ipv4s() or ["0.0.0.0"])
    found: dict[str, P.DiscoveryInfo] = {}
    socks = []
    req = P.build_frame(P.CMD_DISCOVERY, seq=1)
    for ip in ifaces:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            s.bind((ip, P.DISCOVERY_PORT))
        except OSError:
            s.bind((ip, 0))  # port taken (e.g. official viewer): replies by broadcast may still reach us
        s.setblocking(False)
        socks.append(s)
        dests = targets or [("255.255.255.255", P.DISCOVERY_PORT), (ip.rsplit(".", 1)[0] + ".255", P.DISCOVERY_PORT)]
        for d in dests:
            try:
                s.sendto(req, d)
            except OSError:
                pass
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        got = False
        for s in socks:
            try:
                pkt, _ = s.recvfrom(2048)
            except (BlockingIOError, OSError):
                continue
            got = True
            try:
                f = P.parse_frame(pkt)
                if f.cmd_id == P.CMD_DISCOVERY and f.cmd_type == P.CMD_TYPE_ACK:
                    info = P.decode_discovery_ack(f.data)
                    found[info.sn] = info
            except P.ProtocolError:
                pass
        if not got:
            time.sleep(0.01)
    for s in socks:
        s.close()
    return list(found.values())


@dataclass
class DeviceStatus:
    """Everything the status panel shows, filled from a push message or a query."""
    sn: str = ""
    product: str = ""
    firmware: str = ""
    lidar_ip: P.LidarIpCfg | None = None
    point_host: P.HostIpCfg | None = None
    imu_host: P.HostIpCfg | None = None
    state_host: P.HostIpCfg | None = None
    work_state: int | None = None
    work_mode: int | None = None
    pcl_data_type: int | None = None
    imu_enabled: bool | None = None
    core_temp_c: float | None = None
    raw: dict[int, bytes] = field(default_factory=dict)

    @property
    def work_state_text(self) -> str:
        if self.work_state is None:
            return "-"
        return P.WORK_STATES.get(self.work_state, f"0x{self.work_state:02X}")

    def update(self, kv: dict[int, bytes]) -> "DeviceStatus":
        self.raw.update(kv)
        g = kv.get
        if (v := g(P.KEY_SN)) is not None:
            self.sn = P.cstr(v)
        if (v := g(P.KEY_PRODUCT_INFO)) is not None:
            self.product = P.cstr(v)
        if (v := g(P.KEY_VERSION_APP)) is not None:
            self.firmware = P.version_str(v)
        if (v := g(P.KEY_LIDAR_IPCFG)) is not None and len(v) >= 12:
            self.lidar_ip = P.LidarIpCfg.decode(v)
        if (v := g(P.KEY_POINT_HOST)) is not None and len(v) >= 8:
            self.point_host = P.HostIpCfg.decode(v)
        if (v := g(P.KEY_IMU_HOST)) is not None and len(v) >= 8:
            self.imu_host = P.HostIpCfg.decode(v)
        if (v := g(P.KEY_STATE_INFO_HOST)) is not None and len(v) >= 8:
            self.state_host = P.HostIpCfg.decode(v)
        if (v := g(P.KEY_CUR_WORK_STATE)) is not None and v:
            self.work_state = v[0]
        if (v := g(P.KEY_WORK_MODE)) is not None and v:
            self.work_mode = v[0]
        if (v := g(P.KEY_PCL_DATA_TYPE)) is not None and v:
            self.pcl_data_type = v[0]
        if (v := g(P.KEY_IMU_DATA_EN)) is not None and v:
            self.imu_enabled = bool(v[0])
        if (v := g(P.KEY_CORE_TEMP)) is not None and len(v) >= 4:
            # SDK2 types this as int32 and documents no unit. A Mid-360 reported 6164;
            # 0.01 degC (61.6 degC core) is the plausible reading. The UI marks it as estimated.
            self.core_temp_c = struct.unpack("<i", v[:4])[0] / 100.0
        return self


STATUS_KEYS = [P.KEY_PCL_DATA_TYPE, P.KEY_LIDAR_IPCFG, P.KEY_STATE_INFO_HOST, P.KEY_POINT_HOST,
               P.KEY_IMU_HOST, P.KEY_WORK_MODE, P.KEY_IMU_DATA_EN, P.KEY_SN, P.KEY_PRODUCT_INFO,
               P.KEY_VERSION_APP, P.KEY_CUR_WORK_STATE, P.KEY_CORE_TEMP]


class ControlClient:
    """Request/response over the command channel (lidar UDP 56100)."""

    def __init__(self, lidar_ip: str, host_ip: str = "", lidar_port: int = P.LIDAR_CMD_PORT,
                 host_port: int = P.HOST_CMD_PORT, timeout: float = 1.0):
        self.addr = (lidar_ip, lidar_port)
        self.timeout = timeout
        self._seq = 100
        self._lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((host_ip, host_port))
        except OSError:
            self.sock.bind((host_ip, 0))
        self.sock.settimeout(0.1)

    def close(self) -> None:
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def request(self, cmd_id: int, data: bytes = b"", retries: int = 2) -> bytes:
        with self._lock:
            for _attempt in range(retries + 1):
                self._seq += 1
                seq = self._seq
                self.sock.sendto(P.build_frame(cmd_id, data, seq=seq), self.addr)
                end = time.monotonic() + self.timeout
                while time.monotonic() < end:
                    try:
                        pkt, _ = self.sock.recvfrom(2048)
                    except socket.timeout:
                        continue
                    except ConnectionResetError:  # Windows: ICMP port unreachable from a previous send
                        continue
                    try:
                        f = P.parse_frame(pkt)
                    except P.ProtocolError:
                        continue
                    if f.cmd_id == cmd_id and f.cmd_type == P.CMD_TYPE_ACK and f.seq == seq:
                        return f.data
        raise DeviceError(f"라이다 {self.addr[0]}가 응답하지 않습니다 (명령 0x{cmd_id:04X})")

    def query(self, keys: list[int]) -> dict[int, bytes]:
        ret, kv = P.decode_query_ack(self.request(P.CMD_QUERY_PARAM, P.encode_query(keys)))
        if ret != 0:
            raise DeviceError(f"조회 실패: {P.RET_CODES.get(ret, ret)}")
        return kv

    def status(self) -> DeviceStatus:
        return DeviceStatus().update(self.query(STATUS_KEYS))

    def set_params(self, items: dict[int, bytes]) -> None:
        ret, err_key = P.decode_set_ack(self.request(P.CMD_SET_PARAM, P.encode_kv(items)))
        if ret != 0:
            raise DeviceError(f"설정 실패: {P.RET_CODES.get(ret, ret)} (키 0x{err_key:04X})")

    def set_work_mode(self, mode: int) -> None:
        self.set_params({P.KEY_WORK_MODE: bytes([mode])})

    def set_lidar_ip(self, cfg: P.LidarIpCfg) -> None:
        """Takes effect after reboot. Caller must have confirmed with the user."""
        self.set_params({P.KEY_LIDAR_IPCFG: cfg.encode()})

    def set_host_ip(self, host_ip: str) -> None:
        """Point cloud / IMU / state push destination."""
        self.set_params({
            P.KEY_STATE_INFO_HOST: P.HostIpCfg(host_ip, P.HOST_PUSH_PORT, P.LIDAR_PUSH_PORT).encode(),
            P.KEY_POINT_HOST: P.HostIpCfg(host_ip, P.HOST_POINT_PORT, P.LIDAR_POINT_PORT).encode(),
            P.KEY_IMU_HOST: P.HostIpCfg(host_ip, P.HOST_IMU_PORT, P.LIDAR_IMU_PORT).encode(),
        })

    def reboot(self, delay_ms: int = 100) -> None:
        data = self.request(P.CMD_REBOOT, struct.pack("<H", delay_ms))
        if data and data[0] != 0:
            raise DeviceError(f"재부팅 실패: {P.RET_CODES.get(data[0], data[0])}")
