#!/bin/bash
# Line-sensor check (2026-12-17, manuals/mls-ghost-track/): reads the line sensor for 5 s and says ONE track or DOUBLE.
# Read-only: it only listens to /amr/line_track. Also appends the result to ~/mls_check.log.
cd ~/agv_can || exit 1
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source amr_ws/install/setup.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=10 CYCLONEDDS_URI=file://$PWD/amr_ws/src/amr_bringup/config/cyclonedds-local.xml
P=$(pgrep -f cmd_mux_kinematics_node | head -1)
[ -n "$P" ] && export $(tr '\0' '\n' </proc/$P/environ | grep '^RMW')
label="${1:-check}"
# The sensor's own reading at the last service start (drive_node logs it after the MLS reset).
start=$(grep -aE 'MLS track at start' ~/.amr/logs/base.log 2>/dev/null | tail -1 | sed -E 's/\x1b\[[0-9;]*m//g; s/.*\[([0-9]+)\.[0-9]+\].*\(SDO\): (.*)/\1|\2/')
if [ -n "$start" ]; then
  echo "$(date -d @${start%%|*} +%H:%M:%S)  at start:      $(echo ${start#*|} | tr -s ' ')" | tee -a ~/mls_check.log
fi
python3 - "$label" <<'PY'
import sys, time, rclpy
from amr_interfaces.msg import LineTrack
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = rclpy.create_node("mls_check_ro")
seen, pol = [], {}
def on_track(m):
    seen.append([int(p) for p, v in zip(m.lcp_mm, m.valid) if v])
    if any(m.valid):
        p = str(m.polarity) or "?"
        pol[p] = pol.get(p, 0) + 1
n.create_subscription(LineTrack, "/amr/line_track", on_track, qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 5.0:
    rclpy.spin_once(n, timeout_sec=0.1)
rclpy.shutdown()
if not seen:
    out = "NO DATA: the service is not up yet (wait, then run again)"
else:
    two = [s for s in seen if len(s) >= 2 and max(s) - min(s) >= 12]
    none = sum(1 for s in seen if not s)
    last = seen[-1]
    if none > len(seen) / 2:
        out = f"NO TAPE under the sensor ({len(seen)} readings)"
    elif len(two) > len(seen) / 2:
        gap = sorted(max(s) - min(s) for s in two)[len(two) // 2]
        out = f"DOUBLE: two tracks {gap} mm apart in {len(two)}/{len(seen)} readings, last {last}"
    else:
        out = f"ONE TRACK: {len(seen) - len(two)}/{len(seen)} readings, last {last} mm"
if pol:
    out += "; polarity " + ", ".join(f"{k} {v}" for k, v in sorted(pol.items(), key=lambda kv: -kv[1]))
    if any(k != "north" for k in pol):
        out += "  <-- NOT NORTH: all site tape is north"
line = f"{time.strftime('%H:%M:%S')}  {sys.argv[1]:<14} {out}"
print(line)
open(__import__('os').path.expanduser('~/mls_check.log'), 'a').write(line + "\n")
PY
