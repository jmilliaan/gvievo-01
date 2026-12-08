"""fake_base_node (spec §8): replaces drive node + odometry source in sim.

Subscribes /cmd_wheel_vel, publishes /wheel_states (100 Hz, SensorData),
/drives/status (10 Hz, always operational - the simulated drive owner) and
/sim/ground_truth (nav_msgs/Odometry, frame map->base_footprint). Zeroes the wheels
if no command arrives within cmd_timeout_s, mirroring the drive-node watchdog
(spec test 6), and - like drive_node - applies the supervisor lease gate when
`require_supervisor` is set (unified plan §4.3 item 7). Wheel ramp defaults to
the profile's 6083h auto ramp (D-1).

Fault hooks (H-P3-2, WP-T2; amr_sim.fault_hooks), std_srvs/SetBool on the node:
    ~/mute             drives silent: no /wheel_states, no /drives/status
    ~/freeze           /wheel_states frozen (positions and counts stop, stamps move on)
    ~/fault            DriveStatus in Fault, link fault, not operational
    ~/wheels_invalid   WheelStates left_valid/right_valid false
    ~/drive_silent     what drive_node reports when the right drive stops answering: link fault,
                       right side "stale", fault_code DRIVE_SILENT (WP-T3, 2026-11-16)
plus the script parameters (start_delay_s, drop_after_s, freeze_after_s, dropout_at_s, dropout_s).
"""

import math
import time

from agv_core import config, kinematics
from agv_core.drivers.canbus.cia402 import decode_state
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool

from amr_base import diff_drive, drive_state, gating
from amr_base.diff_drive import Geometry, profile_geometry
from amr_base.lean_node import LeanNode, UiThrottle, run
from amr_base.qos import RELIABLE_1, SENSOR_DATA
from amr_interfaces.msg import ControlLease, DriveStatus, WheelStates, WheelVelocities
from amr_interfaces.srv import SetPose2D
from amr_sim import fault_hooks as fh
from amr_sim.wheel_model import WheelModel

# The states drive_node publishes, decoded from real statuswords (remote, voltage enabled):
# a "(simulated)" suffix made drive_state.torque_off() read an enabled sim as torque off
# (2026-11-16, test_drive_state_strings).
SIM_ENABLED = decode_state(0x0237)  # "Operation enabled"
SIM_FAULT = decode_state(0x0218)  # "FAULT"


class FakeBase(LeanNode):
    def __init__(self) -> None:
        super().__init__("fake_base")
        self.declare_parameter("wheel_radius_m", profile_geometry().wheel_radius_m)
        self.declare_parameter("track_width_m", profile_geometry().track_width_m)
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("cmd_timeout_s", 0.2)  # = drive_node's watchdog (H-P3-2; was 0.25)
        self.declare_parameter("wheel_accel_rad_s2", config.ACCEL_RPM_S * config.WHEEL_RAD_S_PER_MOTOR_RPM)
        self.declare_parameter("slip_noise_std", 0.0)
        self.declare_parameter("seed", 0)
        self.declare_parameter("truth_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("require_supervisor", False)
        self.declare_parameter("lease_timeout_s", 0.3)
        for name in fh.SCRIPT_PARAMS:
            self.declare_parameter(name, 0.0)

        p = self.get_parameter
        self.model = WheelModel(
            geom=Geometry(p("wheel_radius_m").value, p("track_width_m").value),
            wheel_accel_rad_s2=p("wheel_accel_rad_s2").value,
            cmd_timeout_s=p("cmd_timeout_s").value,
            slip_noise_std=p("slip_noise_std").value,
            seed=p("seed").value,
        )
        self.truth_frame = p("truth_frame").value
        self.base_frame = p("base_frame").value
        self.dt = 1.0 / p("rate_hz").value
        self._last_t: float | None = None
        self._was_timed_out = True
        script = fh.script_from(lambda n: self.get_parameter(n).value)
        self._hk_wheels, self._hk_status = fh.Hooks(script), fh.Hooks(script)
        self._fault = False
        self._wheels_invalid = False
        self._drive_silent = False
        self._t0 = time.monotonic()

        self._gate = gating.Params(
            require_supervisor=bool(self.get_parameter("require_supervisor").value),
            lease_timeout_s=float(self.get_parameter("lease_timeout_s").value),
        )
        self._lease: gating.Lease | None = None
        self._gate_reason: str | None = None
        self._pub_wheels = self.create_publisher(WheelStates, "/wheel_states", SENSOR_DATA)
        # the 5 Hz display copy drive_node publishes beside it (web Home speed tile)
        self._pub_wheels_ui = self.create_publisher(WheelStates, "/wheel_states_ui", SENSOR_DATA)
        self._wheels_ui = UiThrottle()
        self._pub_truth = self.create_publisher(Odometry, "/sim/ground_truth", SENSOR_DATA)
        self._pub_status = self.create_publisher(DriveStatus, "/drives/status", RELIABLE_1)
        self.create_subscription(WheelVelocities, "/cmd_wheel_vel", self._on_cmd, RELIABLE_1)
        self.create_subscription(ControlLease, "/amr/control_lease", self._on_lease, RELIABLE_1)
        self.create_timer(0.1, self._publish_status)
        self.create_service(SetPose2D, "/sim/set_pose", self._on_set_pose)
        self.create_service(SetBool, "~/mute", self._hook(fh.MUTE))
        self.create_service(SetBool, "~/freeze", self._hook(fh.FREEZE))
        self.create_service(SetBool, "~/fault", self._flag("_fault"))
        self.create_service(SetBool, "~/wheels_invalid", self._flag("_wheels_invalid"))
        self.create_service(SetBool, "~/drive_silent", self._flag("_drive_silent"))
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f"r={self.model.geom.wheel_radius_m} track={self.model.geom.track_width_m} "
            f"accel={self.model.wheel_accel_rad_s2:.2f} rad/s² slip={self.model.slip_noise_std} "
            f"watchdog={self.model.cmd_timeout_s}s"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _hook(self, name: str):
        def srv(req, res):
            # mute silences both streams; freeze only the wheels (the status has no counters)
            hooks = (self._hk_wheels, self._hk_status) if name == fh.MUTE else (self._hk_wheels,)
            for h in hooks:
                res.message = h.set(name, req.data)
            res.success = True
            self.get_logger().warn(f"sim fault: {res.message}")
            return res
        return srv

    def _flag(self, attr: str):
        def srv(req, res):
            setattr(self, attr, bool(req.data))
            res.success, res.message = True, f"{attr.strip('_')} {'on' if req.data else 'off'}"
            self.get_logger().warn(f"sim fault: {res.message}")
            return res
        return srv

    def _on_set_pose(self, req: SetPose2D.Request, res: SetPose2D.Response):
        self.model.teleport(req.x_m, req.y_m, req.yaw_rad)
        res.ok = True
        res.message = (
            f"ground truth moved to ({req.x_m:.2f}, {req.y_m:.2f}, {math.degrees(req.yaw_rad):.1f} deg)"
        )
        self.get_logger().warn("teleport: " + res.message)
        return res

    def _on_lease(self, msg: ControlLease) -> None:
        if gating.lease_stale(self._lease, msg.instance, int(msg.generation), int(msg.seq)):
            return
        self._lease = gating.Lease(
            time.monotonic(), msg.instance, int(msg.generation), int(msg.seq), int(msg.allowed)
        )

    def _on_cmd(self, msg: WheelVelocities) -> None:
        reason = gating.drive_gate(time.monotonic(), self._lease, int(msg.generation), self._gate)
        if reason != self._gate_reason:
            self._gate_reason = reason
            if reason is not None:
                self.get_logger().warn(f"setpoint gated to zero: {reason}")
        if reason is not None:
            self.model.command(0.0, 0.0, self._now())
            return
        self.model.command(msg.left_rad_s, msg.right_rad_s, self._now())

    def _publish_status(self) -> None:
        m = DriveStatus()
        m.left_state = m.right_state = SIM_ENABLED
        m.operational = True
        if self._fault:
            m.left_state = m.right_state = SIM_FAULT
            m.operational, m.link_state = False, drive_state.LINK_FAULT
        if self._drive_silent:
            # canopen.decide() -> DRIVE_SILENT; fault_code only where amr_interfaces has it (WP-B4)
            m.right_state = drive_state.STALE
            m.operational, m.link_state = False, drive_state.LINK_FAULT
            if hasattr(m, "fault_code"):
                m.fault_code, m.fault_detail = "DRIVE_SILENT", "right: no heartbeat (simulated)"
        m = self._hk_status.out(time.monotonic() - self._t0, m)
        if m is None:
            return
        m.header.stamp = self.get_clock().now().to_msg()
        self._pub_status.publish(m)

    def _tick(self) -> None:
        t = self._now()
        dt = self.dt if self._last_t is None else min(t - self._last_t, 5 * self.dt)
        self._last_t = t
        self.model.step(t, dt)
        if self.model.timed_out != self._was_timed_out:
            self._was_timed_out = self.model.timed_out
            if self.model.timed_out:
                self.get_logger().info("command watchdog: wheels zeroed")
        stamp = self.get_clock().now().to_msg()

        w = WheelStates()
        w.header.stamp = stamp
        w.left_pos_rad = self.model.pos_l
        w.right_pos_rad = self.model.pos_r
        w.left_vel_rad_s = self.model.actual_l
        w.right_vel_rad_s = self.model.actual_r
        w.left_valid = w.right_valid = True
        # emulated raw 6064h counters (vehicle-terms radians -> driver-terms counts)
        cpr = 1080000.0
        sl = -1.0 if config.INVERT_LEFT else 1.0
        sr = -1.0 if config.INVERT_RIGHT else 1.0
        w.left_counts = kinematics.to_int32(round(sl * self.model.pos_l / (2 * math.pi) * cpr))
        w.right_counts = kinematics.to_int32(round(sr * self.model.pos_r / (2 * math.pi) * cpr))
        w.counts_valid = True
        w.counts_per_wheel_rev = cpr
        if hasattr(w, "left_torque_pct"):  # no drives here: the run logs read "unknown", not 0
            w.left_motor_rpm = w.right_motor_rpm = math.nan
            w.left_torque_pct = w.right_torque_pct = math.nan
        if self._wheels_invalid:
            w.left_valid = w.right_valid = False
        w = self._hk_wheels.out(time.monotonic() - self._t0, w)
        if w is not None:
            w.header.stamp = stamp
            self._pub_wheels.publish(w)
            if self._wheels_ui.due(time.monotonic()):
                self._pub_wheels_ui.publish(w)

        s = self.model.truth
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.truth_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = s.x
        o.pose.pose.position.y = s.y
        o.pose.pose.orientation.z = math.sin(s.th / 2.0)
        o.pose.pose.orientation.w = math.cos(s.th / 2.0)
        o.twist.twist.linear.x, o.twist.twist.angular.z = diff_drive.forward(
            self.model.geom, self.model.actual_l, self.model.actual_r
        )
        self._pub_truth.publish(o)


def main(args=None) -> None:
    run(FakeBase, args)


if __name__ == "__main__":
    main()
