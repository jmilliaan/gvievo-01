"""rear_field_node: /rear/scan + /odom_raw -> /amr/rear/field (rear-lidar-brief, 2026-12-22).

Motion authority: none. rear.field_reaction is "warn": it reports, and no mux, line job, executor or
supervisor subscribes. The decisions are in amr_base.rear_fields. Respawning, not required.
"""

from __future__ import annotations

import math
import os
import time

from agv_core import alarms
from agv_core import config as vehicle_config
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from amr_base import rear_fields as rf
from amr_base.lean_node import LeanNode, run
from amr_base.qos import RELIABLE_1, SENSOR_DATA
from amr_interfaces.msg import Event, PanelState, RearFieldState

PANEL_FRESH_S = 0.5  # /amr/panel_state_ui is 10 Hz
STARTUP_S = 10.0  # the driver connects after this node starts: no alarm for that


class RearFieldNode(LeanNode):
    def __init__(self) -> None:
        super().__init__("rear_field_node", start_parameter_services=False)
        p = rf.Params.from_profile(vehicle_config)
        path = os.path.join(get_package_share_directory("amr_base"), "config", "rear_scan_fields.json")
        self.fields = rf.RearFields(rf.Fields.load(path, p.straight_name), p)
        self._auto_t = None
        self._t0 = time.monotonic()
        self._last = None
        self._warned = self._silent = False
        self.create_subscription(LaserScan, "/rear/scan", self._on_scan, SENSOR_DATA)
        self.create_subscription(Odometry, "/odom_raw", self._on_odom, SENSOR_DATA)
        self.create_subscription(PanelState, "/amr/panel_state_ui", self._on_panel, RELIABLE_1)
        self._pub = self.create_publisher(RearFieldState, "/amr/rear/field", RELIABLE_1)
        self._pub_event = self.create_publisher(Event, "/amr/events", 50)
        self.create_steady_timer(0.1, self._tick)

    def _on_scan(self, m: LaserScan) -> None:
        self.fields.scan(time.monotonic(), m.ranges, m.angle_min, m.angle_increment, m.range_min)

    def _on_odom(self, m: Odometry) -> None:
        self.fields.odom(time.monotonic(), m.twist.twist.linear.x, m.twist.twist.angular.z)

    def _on_panel(self, m: PanelState) -> None:
        self._auto_t = time.monotonic() if m.valid and m.mode_auto else None

    def _event(self, code: str, text: str) -> None:
        self._pub_event.publish(self.build_event("rear_field_node", alarms.level(code), code, text))

    def _tick(self) -> None:
        now = time.monotonic()
        auto = self._auto_t is not None and now - self._auto_t <= PANEL_FRESH_S
        r = self.fields.read(now, auto)
        h = self.fields.hitch
        m = RearFieldState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.field_case, m.occupied, m.data_ok, m.warning = r.case, r.occupied, r.data_ok, r.warning
        m.hitch_min_deg, m.hitch_max_deg = math.degrees(h.lo), math.degrees(h.hi)
        m.beams, m.nearest_m, m.nearest_agv_deg = min(r.beams, 65535), r.nearest_m, r.nearest_agv_deg
        m.detail = r.detail
        self._pub.publish(m)
        if r.warning and not self._warned:
            self._event("REAR_FIELD_OCCUPIED",
                        f"{rf.CASE_NAMES[r.case]} field: {r.beams} beams, nearest {r.nearest_m:.2f} m at "
                        f"{r.nearest_agv_deg:.0f} deg (90 left, 180 back, 270 right), hitch "
                        f"{m.hitch_min_deg:.0f}..{m.hitch_max_deg:.0f} deg, {h.v:.2f} m/s")
        self._warned = r.warning
        silent = not r.data_ok and now - self._t0 > STARTUP_S
        # With rear.source "scanner" trolley_node already reports the same loss.
        if silent and not self._silent and vehicle_config.REAR_SOURCE == "monitor":
            self._event("REAR_SCANNER_SILENT", f"rear field: {r.detail}")
        self._silent = silent
        if (r.case, r.occupied, r.data_ok) != self._last:
            self._last = (r.case, r.occupied, r.data_ok)
            self.get_logger().debug(f"case {rf.CASE_NAMES[r.case]} occupied {r.occupied} {r.detail}")


def main() -> None:
    run(RearFieldNode)


if __name__ == "__main__":
    main()
