"""Livox SDK2 (Mid-360) device discovery / IP configuration tool.

Usage:
  python livox_discover.py                       # discover on all IPv4 interfaces
  python livox_discover.py --set-ip LIDAR_IP --lidar CUR_IP \
        --host HOST_IP [--mask 255.255.255.0] [--gw 192.168.1.1]
                                                 # change lidar IP + host (push) IP, then reboot it
"""
import argparse
import socket
import struct
import time
import zlib

CMD_PORT = 56000


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def build_frame(cmd_id: int, data: bytes = b"", seq: int = 1) -> bytes:
    length = 24 + len(data)
    head = struct.pack("<BBHIHBB6s", 0xAA, 0, length, seq, cmd_id, 0, 0, b"\x00" * 6)
    head += struct.pack("<H", crc16_ccitt(head))
    head += struct.pack("<I", zlib.crc32(data) & 0xFFFFFFFF)
    return head + data


def parse_frame(pkt: bytes):
    if len(pkt) < 24 or pkt[0] != 0xAA:
        return None
    _, _, length, seq, cmd_id, cmd_type, sender = struct.unpack_from("<BBHIHBB", pkt)
    return dict(seq=seq, cmd_id=cmd_id, cmd_type=cmd_type, sender=sender, data=pkt[24:length])


def local_ipv4s():
    ips = set()
    for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
        ips.add(info[4][0])
    return sorted(ip for ip in ips if not ip.startswith("127."))


def discover(timeout=3.0):
    found = {}
    socks = []
    for ip in local_ipv4s():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            s.bind((ip, CMD_PORT))
        except OSError:
            s.bind((ip, 0))
        s.settimeout(0.2)
        socks.append((ip, s))
        for dst in ("255.255.255.255", ip.rsplit(".", 1)[0] + ".255", "192.168.1.255"):
            try:
                s.sendto(build_frame(0x0000), (dst, CMD_PORT))
            except OSError:
                pass
    end = time.time() + timeout
    while time.time() < end:
        for ip, s in socks:
            try:
                pkt, addr = s.recvfrom(2048)
            except (socket.timeout, OSError):
                continue
            f = parse_frame(pkt)
            if not f or f["cmd_id"] != 0x0000 or f["cmd_type"] != 1:
                continue
            d = f["data"]
            if len(d) < 24:
                continue
            ret, dev_type = d[0], d[1]
            sn = d[2:18].split(b"\x00")[0].decode(errors="replace")
            lidar_ip = socket.inet_ntoa(d[18:22])
            port = struct.unpack_from("<H", d, 22)[0]
            found[sn] = dict(sn=sn, dev_type=dev_type, ip=lidar_ip, cmd_port=port,
                             src=addr[0], via=ip)
    for _, s in socks:
        s.close()
    return list(found.values())


def kv(key, value: bytes) -> bytes:
    return struct.pack("<HH", key, len(value)) + value


def set_ip(lidar_cur_ip, new_ip, mask, gw, host_ip):
    ip4 = socket.inet_aton
    items = [
        # 0x0004 lidar_ipcfg: ip, mask, gateway
        kv(0x0004, ip4(new_ip) + ip4(mask) + ip4(gw)),
        # 0x0005 state_info_host_ipcfg, 0x0006 point_cloud, 0x0007 imu  (ip + port + lidar port)
        kv(0x0005, ip4(host_ip) + struct.pack("<HH", 56201, 56200)),
        kv(0x0006, ip4(host_ip) + struct.pack("<HH", 56301, 56300)),
        kv(0x0007, ip4(host_ip) + struct.pack("<HH", 56401, 56400)),
    ]
    data = struct.pack("<HH", len(items), 0) + b"".join(items)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("", CMD_PORT))
    s.settimeout(2)
    s.sendto(build_frame(0x0100, data, seq=2), (lidar_cur_ip, CMD_PORT))
    try:
        pkt, _ = s.recvfrom(2048)
        f = parse_frame(pkt)
        print("set-param ack ret_code =", f["data"][0] if f else "?")
    except socket.timeout:
        print("no ack for set-param")
    # 0x0200 reboot, timeout 100 ms
    s.sendto(build_frame(0x0200, struct.pack("<H", 100), seq=3), (lidar_cur_ip, CMD_PORT))
    print("reboot sent")
    s.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--set-ip")
    ap.add_argument("--lidar")
    ap.add_argument("--host")
    ap.add_argument("--mask", default="255.255.255.0")
    ap.add_argument("--gw", default="192.168.1.1")
    a = ap.parse_args()
    if a.set_ip:
        set_ip(a.lidar, a.set_ip, a.mask, a.gw, a.host)
    else:
        print("local IPv4:", local_ipv4s())
        devs = discover()
        if not devs:
            print("No Livox device found.")
        for d in devs:
            print(d)
