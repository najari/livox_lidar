"""Receive Mid-360 point / IMU / push packets for a short time and report what is in them.

Feasibility probe for a custom viewer: checks the packet format against the published
protocol and measures how fast plain Python + numpy can decode it.

Usage: python livox_probe.py [host_ip] [seconds]
"""
import socket
import struct
import sys
import time
import zlib

import numpy as np

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.5"
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0

HDR = struct.Struct("<BHHHHBBB12sIQ")  # 36 bytes
PT1 = np.dtype([("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("refl", "u1"), ("tag", "u1")])
PT2 = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("refl", "u1"), ("tag", "u1")])
PT3 = np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"), ("refl", "u1"), ("tag", "u1")])
IMU = np.dtype([("gx", "<f4"), ("gy", "<f4"), ("gz", "<f4"), ("ax", "<f4"), ("ay", "<f4"), ("az", "<f4")])
DTYPES = {0: IMU, 1: PT1, 2: PT2, 3: PT3}


def capture(port, secs, broadcast=False):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    try:
        s.bind(("" if broadcast else HOST, port))
    except OSError as e:
        return None, f"bind failed: {e}"
    s.settimeout(0.3)
    pkts, end = [], time.perf_counter() + secs
    while time.perf_counter() < end:
        try:
            pkts.append(s.recv(2048))
        except socket.timeout:
            pass
    s.close()
    return pkts, None


def describe(name, port, broadcast=False):
    pkts, err = capture(port, SECS, broadcast)
    print(f"\n== {name} (UDP {port}) ==")
    if err:
        print(" ", err)
        return None
    print(f"  packets: {len(pkts)} in {SECS:.1f}s  ->  {len(pkts) / SECS:.0f} pkt/s")
    return pkts


pts_pkts = describe("point cloud", 56301)
if pts_pkts:
    sizes = sorted({len(p) for p in pts_pkts})
    ver, length, t_int, dot_num, udp_cnt, frame_cnt, dtype_id, time_type, _, crc, ts = HDR.unpack_from(pts_pkts[0])
    print(f"  packet sizes: {sizes}")
    print(f"  header[0]: version={ver} length={length} time_interval={t_int * 0.1:.1f}us dot_num={dot_num} "
          f"udp_cnt={udp_cnt} frame_cnt={frame_cnt} data_type={dtype_id} time_type={time_type} ts={ts}ns")
    crc_ok = sum(zlib.crc32(p[28:]) & 0xFFFFFFFF == HDR.unpack_from(p)[9] for p in pts_pkts[:200])
    print(f"  crc32 match on first {min(200, len(pts_pkts))} packets: {crc_ok}")
    cnts = np.array([HDR.unpack_from(p)[4] for p in pts_pkts], dtype=np.int64)
    d = np.diff(cnts)
    lost = int(((d != 1) & (d > -1000)).sum())
    print(f"  udp_cnt gaps (possible loss): {lost}   counter wraps/resets: {int((d < -1000).sum())}")
    tss = np.array([HDR.unpack_from(p)[10] for p in pts_pkts], dtype=np.int64)
    print(f"  timestamp step between packets: median {np.median(np.diff(tss)) / 1e3:.1f} us")

    t0 = time.perf_counter()
    dt = DTYPES[dtype_id]
    arr = np.concatenate([np.frombuffer(p, dt, HDR.unpack_from(p)[3], 36) for p in pts_pkts])
    if dtype_id == 1:
        xyz = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(np.float32) * 1e-3
    elif dtype_id == 2:
        xyz = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(np.float32) * 1e-2
    else:
        xyz = None
    dt_parse = time.perf_counter() - t0
    print(f"  decoded points: {len(arr)}  ->  {len(arr) / SECS:.0f} pts/s")
    print(f"  numpy decode time for {SECS:.1f}s of data: {dt_parse * 1e3:.1f} ms "
          f"({dt_parse / SECS * 100:.2f}% of real time)")
    if xyz is not None:
        r = np.linalg.norm(xyz, axis=1)
        valid = r > 0
        print(f"  valid (non-zero) points: {int(valid.sum())} ({valid.mean() * 100:.1f}%)")
        if valid.any():
            v = xyz[valid]
            print(f"  range m: min {r[valid].min():.2f} median {np.median(r[valid]):.2f} max {r[valid].max():.2f}")
            print(f"  x[{v[:, 0].min():.2f},{v[:, 0].max():.2f}] y[{v[:, 1].min():.2f},{v[:, 1].max():.2f}] "
                  f"z[{v[:, 2].min():.2f},{v[:, 2].max():.2f}] m")
        print(f"  reflectivity: min {arr['refl'].min()} median {int(np.median(arr['refl']))} max {arr['refl'].max()}")
        print(f"  tag != 0: {(arr['tag'] != 0).mean() * 100:.2f}% of points")

imu_pkts = describe("IMU", 56401)
if imu_pkts:
    ver, length, t_int, dot_num, udp_cnt, frame_cnt, dtype_id, time_type, _, crc, ts = HDR.unpack_from(imu_pkts[0])
    print(f"  packet sizes: {sorted({len(p) for p in imu_pkts})}  data_type={dtype_id} dot_num={dot_num}")
    imu = np.concatenate([np.frombuffer(p, IMU, 1, 36) for p in imu_pkts])
    acc = np.stack([imu["ax"], imu["ay"], imu["az"]], 1)
    print(f"  mean accel (g): {acc.mean(0).round(3).tolist()}  |a|={np.linalg.norm(acc.mean(0)):.3f}")
    print(f"  mean gyro (rad/s): {np.stack([imu['gx'], imu['gy'], imu['gz']], 1).mean(0).round(4).tolist()}")

push_pkts = describe("state push (broadcast)", 56201, broadcast=True)
if push_pkts:
    p = push_pkts[0]
    sof, ver, length, seq, cmd_id, cmd_type, sender = struct.unpack_from("<BBHIHBB", p)
    print(f"  frame: sof=0x{sof:02X} length={length} cmd_id=0x{cmd_id:04X} cmd_type={cmd_type} sender={sender}")
    data = p[24:length]
    key_num = struct.unpack_from("<H", data, 0)[0]
    off, keys = 4, []
    for _ in range(key_num):
        if off + 4 > len(data):
            break
        k, ln = struct.unpack_from("<HH", data, off)
        keys.append((k, data[off + 4:off + 4 + ln]))
        off += 4 + ln
    print(f"  keys pushed: {len(keys)} -> " + " ".join(f"0x{k:04X}" for k, _ in keys))
    kv = dict(keys)
    if 0x8001 in kv:
        print("  product_info:", kv[0x8001].split(b"\x00")[0].decode(errors="replace"))
    if 0x8002 in kv:
        print("  firmware (app) version:", ".".join(str(b) for b in kv[0x8002]))
    if 0x8004 in kv:
        print("  hardware version:", ".".join(str(b) for b in kv[0x8004]))
    if 0x8006 in kv:
        print("  cur_work_state:", kv[0x8006][0])
    if 0x8007 in kv:
        print("  core_temp raw:", struct.unpack("<i", kv[0x8007])[0])
    if 0x0014 in kv:
        print("  frame_rate key:", kv[0x0014][0])
    if 0x0000 in kv:
        print("  pcl_data_type:", kv[0x0000][0])
    if 0x0001 in kv:
        print("  pattern_mode:", kv[0x0001][0])
    if 0x001C in kv:
        print("  imu_data_en:", kv[0x001C][0])
