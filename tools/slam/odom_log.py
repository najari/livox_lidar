"""Collect FAST-LIO /Odometry until no message arrives for `idle` seconds; write CSV and a summary.
Usage: odom_log.py OUT.csv [idle_s]"""
import csv
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry

out = sys.argv[1]
idle = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
rclpy.init()
node = rclpy.create_node("odom_log")
rows = []


def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, yaw, time.time()))


node.create_subscription(Odometry, "/Odometry", cb, 100)
start = time.time()
while True:
    rclpy.spin_once(node, timeout_sec=0.2)
    last = rows[-1][5] if rows else start
    if time.time() - last > idle and (rows or time.time() - start > 60):
        break
rclpy.shutdown()

with open(out, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t", "x", "y", "z", "yaw_rad"])
    w.writerows(r[:5] for r in rows)
if not rows:
    print("no /Odometry received")
    sys.exit(1)
# unwrap yaw to get the total turn
total, prev = 0.0, rows[0][4]
for r in rows[1:]:
    d = (r[4] - prev + math.pi) % (2 * math.pi) - math.pi
    total += d
    prev = r[4]
drift = max(math.dist(r[1:4], rows[0][1:4]) for r in rows)
span = rows[-1][0] - rows[0][0]
print(f"odometry messages {len(rows)} over {span:.2f} s")
print(f"total yaw turned {math.degrees(total):.1f} deg (rate {math.degrees(total) / max(span, 1e-9):.2f} deg/s)")
print(f"max position drift from start {drift:.3f} m; final position {tuple(round(v, 3) for v in rows[-1][1:4])}")
