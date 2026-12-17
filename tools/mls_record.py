#!/usr/bin/env python3
"""Line-sensor recorder (read-only, 2026-12-17, manuals/mls-ghost-track/).
One JSON line per MLS reading, with the wheel counts.
Usage: python3 tools/mls_record.py OUT.jsonl SECONDS (ROS env as in tools/mls_check.sh)."""
import json
import os
import sys
import time

import rclpy
from amr_interfaces.msg import LineTrack, WheelStates
from rclpy.qos import qos_profile_sensor_data

out = open(os.path.expanduser(sys.argv[1]), "w")
rclpy.init()
n = rclpy.create_node("mls_record_ro")
w = {"l": None, "r": None, "per": None}
def on_w(m):
    if m.counts_valid:
        w.update(l=int(m.left_counts), r=int(m.right_counts), per=float(m.counts_per_wheel_rev))
def on_t(m):
    out.write(json.dumps({"t": time.time(), "nlcp": int(m.nlcp),
                          "tr": [int(p) for p, v in zip(m.lcp_mm, m.valid, strict=False) if v],
                          "lvl": int(m.track_level), "cl": w["l"], "cr": w["r"], "per": w["per"]}) + "\n")
n.create_subscription(LineTrack, "/amr/line_track", on_t, qos_profile_sensor_data)
n.create_subscription(WheelStates, "/wheel_states", on_w, qos_profile_sensor_data)
end = time.time() + float(sys.argv[2])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
out.close()
