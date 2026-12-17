"""drive_node (T9 + T10): the ONE owner of can0 - both BLV-R drives and the MLS gyro.

    /cmd_wheel_vel  (WheelVelocities, mux, 50 Hz)  ->  RPDO1 to both drives
    TPDO1/TPDO2 from both drives                   ->  /wheel_states  (WheelStates)
    MLS 2034h:3 (TPDO or SDO poll)                 ->  /imu/data (bias removed, agv_core.gyro)
                                                       /imu/data_raw only with subscribers
    6064h counts (+ 606Ch)                         ->  /odom_raw  (nav_msgs/Odometry, wheel_odom)
    MLS TPDO1 track (or SDO poll, read-only)       ->  /amr/line_track (LineTrack)
    MLS TPDO1 marker code (profile mls.*)          ->  /amr/line_marker (MarkerEvent)
    MLS event flag -> 2080h cause, 2070h temp      ->  /amr/events MLS_FIELD_WEAK / MLS_TEMP
    CiA-402 state, alarms, liveness                ->  /drives/status (DriveStatus, 10 Hz)
    drives, bus, MLS track and gyro link health    ->  /amr/device_health (DeviceHealth, 2 Hz + edges)

    /amr/commissioning_pp (PpMove, held 50 Hz)     ->  profile-position blind move
    /drives/pp_status (PpStatus)                   <-  its state and last result; only with a
                                                       subscriber: 10 Hz during a move, 4 Hz idle

Services (std_srvs/Trigger): /drives/arm, /drives/disarm, /drives/ack_fault, /imu/recalibrate.

Gyro and odometry (unified plan WP-C5, WP-C10, 2026-11-16): what imu_bias_node and
diff_drive_odom_node did on the vehicle is done here, on the bus thread, from the same samples -
one process and two topic hops fewer. /imu/data keeps "nothing until calibrated" and the
plausibility check (gyro_check, withholding OFF by default until the gyro_sign VERIFY);
/odom_raw keeps its frames (odom -> base_footprint) and the EKF reads it unchanged. A staleness gap
in the wheel feedback is bridged (H-P2-2), and a wheel whose 6064h counts disagree with its 606Ch
velocity is reported invalid (DRIVE_FEEDBACK_IMPLAUSIBLE).

Drive power (2026-10-08). The link and the power stage are separate levels:
STANDBY (CANopen up, TPDOs flowing, power stage off) whenever the link is wanted,
ARMED (Operation enabled) only while amr_base.arm_policy wants power - under MANUAL
while the Manual Arm input (DI08) is high, under AUTO while the line or the
trackless run asks for it (LineState / RunState.drive_power). /drives/arm and
/drives/disarm set the LINK (standby or fully disarmed), not the power.

Profile position (amr_base/pp.py) is LOCKED by the profile (pp.enabled false)
until the decision to run it on this motor is recorded (pp.vendor_ref). While a pp move is active the
bus thread sends the pp controller's controlwords instead of /cmd_wheel_vel, and
halts on its own authority check (lease with COMMISSIONING and the move's
generation, a fresh MANUAL panel - required even without require_supervisor), on
a stale hold, a following error or the time limit.

One bus thread does everything on the wire, in this order every tick:
service requests, arm policy, setpoint, PC heartbeat, IMU poll, feedback
publish, then pumps the bus for the rest of the period (TPDOs, EMCY and
heartbeats are decoded inside that pump). rclpy spins on the main thread.

Independent command watchdog: a /cmd_wheel_vel older than cmd_timeout_s is a
zero setpoint. Independent supervisor gate (unified plan §4.3 item 7): with
`require_supervisor` a fresh ControlLease whose generation matches the wheel
command's is needed for any nonzero setpoint - so a mux that keeps publishing
after its own control-plane subscription stalled cannot move the vehicle.
Independent PC-loss response on the drive side: see
amr_base.canopen (1016h). Never runs beside another can0 owner (ownerlock)
and refuses to start if the bus cannot be opened.
"""

from __future__ import annotations

import math
import queue
import threading
import time

import rclpy
from agv_core import (
    alarms,  # noqa: E402
    canmon,  # noqa: E402
    config,
    ownerlock,  # noqa: E402
)
from agv_core.drivers.canbus import read_mls  # noqa: E402
from agv_core.drivers.canbus.sdo import open_bus  # noqa: E402
from agv_core.gyro import GyroFilter
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from amr_base import arm_policy, canopen, drive_state, gating, health_pub, panel_io, pp, sto_rearm, wheel_odom
from amr_base.diff_drive import Geometry, forward, profile_geometry
from amr_base.lean_node import LeanNode, UiThrottle, run
from amr_base.marker_events import MarkerDetector
from amr_base.mls_imu import ImuSample, MlsImu
from amr_base.mls_track import (
    ERROR,
    WARN,
    MlsTrack,
    RateLimit,
    TrackSample,
    check_polarity,
    lock_polarity,
    reset_mls,
)

# /amr/line_marker (mls-marker-plan 5.4): every marker is a message, none may be dropped
# behind a newer one, and a replayed old one must never look new (EVENT_STREAM).
from amr_base.qos import EVENT_STREAM as MARKER_QOS
from amr_base.qos import LATCHED, RELIABLE_1, SENSOR_DATA
from amr_interfaces.msg import (
    ControlLease,
    DriveStatus,
    Event,
    LineState,
    LineTrack,
    MarkerEvent,
    PanelState,
    PpMove,
    PpStatus,
    RunState,
    WheelStates,
    WheelVelocities,
)

BIG = 1e6


# Profile mls.* -> what the sensor must hold for markers to be trusted; the bench
# tool's own table, so the check and set-markers cannot drift.
marker_expectation = read_mls.marker_expectation


FIELD_EVENT_MIN_S = 2.0  # MLS_FIELD_WEAK: at most one operator event this often (mls-diagnostics-plan M1)
PP_STATUS_IDLE_S = 0.25  # /drives/pp_status between moves (C#21); commissioning's freshness is 0.5 s
PP_STATUS_BUSY_S = 0.1  # ... while a move is held or running

def _sysfs_count(path: str) -> str:
    """A kernel counter as text, "" when unreadable (slcan without a netdev, a dev box)."""
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return ""


class DriveNode(LeanNode):
    def __init__(self) -> None:
        super().__init__("drive_node", start_parameter_services=False)  # WP-C11: nobody sets params live
        dp = self.declare_parameter
        # The loop period, driver timeout, IMU/monitor switches and MLS variant come from
        # the profile directly (config.*): no ROS param shadows them.
        dp("cmd_timeout_s", config.FRESH_CMD_S)
        dp("feedback_hz", config.DRIVE_FEEDBACK_HZ)  # TPDO event timer (profile freshness block)
        dp("auto_arm", True)  # bring the link up (STANDBY) at start; power follows arm_policy
        dp("power_panel_timeout_s", 1.0)  # arm_policy: a panel image older than this = no power
        dp("power_ask_timeout_s", 2.5)  # arm_policy: a LineState/RunState request older than this
        dp("arm_retry_s", 2.0)
        dp("pc_node_id", 100)
        dp("pc_heartbeat_ms", config.PC_HEARTBEAT_MS)
        dp("pc_loss_ms", config.PC_LOSS_MS)  # 1016h on the drives; 0 (bench only) disables it
        dp("ramp", "auto")  # profile drivers.ramp.<name>
        dp("imu_poll_hz", 50.0)
        dp("imu_stamp_every", 5)  # H-P1-7: a frozen stamp is seen within 6 polls
        dp("gyro_sign", 1.0)  # VERIFY on the vehicle: CCW spin must read positive
        dp("gyro_var", 1e-6)  # (rad/s)^2; measured sigma 0.029 deg/s and LSB 0.061 deg/s
        dp("imu_frame", "imu_frame")
        # imu_bias_node's parameters, moved here (WP-C5); same defaults.
        dp("gyro_window_s", 2.0)
        dp("gyro_settle_s", 0.3)
        dp("gyro_still_wheel_rad_s", 0.01)
        dp("gyro_wheel_timeout_s", 0.2)
        # withhold /imu/data while the gyro disagrees with the wheels: OFF until the gyro_sign
        # VERIFY (lead, 2026-11-16; agv_core.gyro). The check runs and logs either way.
        dp("gyro_check", False)
        # diff_drive_odom_node's parameters, moved here (WP-C10); same defaults.
        dp("wheel_radius_m", profile_geometry().wheel_radius_m)
        dp("track_width_m", profile_geometry().track_width_m)
        dp("odom_frame", "odom")
        dp("base_frame", "base_footprint")
        dp("twist_cov_vx", 1e-3)
        dp("twist_cov_vyaw", 1e-3)
        dp("pose_cov_base", 1e-3)
        dp("pose_cov_per_m", 1e-3)
        # S-odom-twist-from-606c (WP-T4): "counts" (as before) | "606c". Stays "counts" until the
        # 606Ch lag is measured against the 6064h derivative on a logged run.
        dp("odom_twist_source", "counts")
        # H-P2-2: a wheel whose 6064h travel disagrees with its 606Ch velocity is reported invalid.
        dp("feedback_check", True)
        # MLS track reading (line-follow plan §1.1), read-only: tpdo | sdo | auto | off.
        # auto listens for TPDO1 and polls by SDO (monitor rate) while none arrive.
        dp("mls_track_mode", "auto")
        dp("mls_track_sdo_hz", 10.0)
        dp("require_supervisor", False)  # production: True (unified plan §4.2)
        dp("lease_timeout_s", 0.3)
        # Diagnostic monitoring (unified plan §7.1): ONE bounded SDO read per slot on the
        # bus thread, below command/feedback/heartbeat work, slower while moving.
        dp("monitor_period_still_s", 0.25)
        dp("monitor_period_moving_s", 1.0)
        dp("pp_hold_timeout_s", 0.2)  # a pp move halts this long after its last hold
        dp("pp_panel_timeout_s", 0.2)
        p = self.get_parameter
        self.period = config.LOOP_PERIOD_S
        self.cmd_timeout = p("cmd_timeout_s").value
        self.feedback_ms = max(1, int(round(1000.0 / p("feedback_hz").value)))
        self.driver_timeout = config.DRIVER_TIMEOUT_S
        self.want_link = bool(p("auto_arm").value)
        self._power_params = arm_policy.Params(
            panel_timeout_s=float(p("power_panel_timeout_s").value),
            ask_timeout_s=float(p("power_ask_timeout_s").value),
        )
        self._power: tuple[bool, str] = (False, "starting")
        self._power_panel: arm_policy.Panel | None = None
        self._asks: dict[str, arm_policy.Ask] = {}
        self.arm_retry = p("arm_retry_s").value
        self.pc_node = int(p("pc_node_id").value)
        self.pc_hb_s = p("pc_heartbeat_ms").value / 1000.0
        self.pc_loss_ms = int(p("pc_loss_ms").value)
        self.ramp = config.RAMP[p("ramp").value]
        self.imu_enabled = bool(config.IMU_ENABLED)
        self.imu_frame = p("imu_frame").value
        self.gyro_var = p("gyro_var").value
        self._gyro = GyroFilter(
            window_s=float(p("gyro_window_s").value),
            settle_s=float(p("gyro_settle_s").value),
            wheel_timeout_s=float(p("gyro_wheel_timeout_s").value),
            withhold=bool(p("gyro_check").value),
            max_bias=math.radians(config.IMU_MAX_BIAS_DEG_S),  # profile imu.max_bias_deg_s
        )
        self._still_eps = float(p("gyro_still_wheel_rad_s").value)
        self._geom = Geometry(float(p("wheel_radius_m").value), float(p("track_width_m").value))
        self._odom = wheel_odom.WheelOdom(self._geom, str(p("odom_twist_source").value))
        self._feedback_check = bool(p("feedback_check").value)
        self.odom_frame, self.base_frame = p("odom_frame").value, p("base_frame").value
        self._pose_cov = (float(p("pose_cov_base").value), float(p("pose_cov_per_m").value))
        # Built once (C#21), copied into each message.
        self._imu_orient_cov = [-1.0] + [0.0] * 8
        self._imu_wz_cov = [BIG, 0.0, 0.0, 0.0, BIG, 0.0, 0.0, 0.0, self.gyro_var]
        self._twist_cov = wheel_odom.diag6(
            float(p("twist_cov_vx").value), BIG, BIG, BIG, BIG, float(p("twist_cov_vyaw").value)
        )
        self._subs = {"raw": 0, "pp": 0}  # subscriber counts, refreshed by the 1 Hz slot (bus thread)
        self._pp_key = None
        self._t_pp = 0.0
        self._positions: dict = {}
        self._checks: dict = {}

        self.nodes = dict(config.NODES)
        self._lock = threading.Lock()
        self._cmd: tuple[float, float, float] | None = None  # (t_mono, wl, wr)
        self._cmd_gen = 0
        self._bad_cmds = 0
        self._lease: gating.Lease | None = None
        self._gate = gating.Params(
            require_supervisor=bool(p("require_supervisor").value),
            lease_timeout_s=float(p("lease_timeout_s").value),
        )
        self._gate_reason: str | None = None
        self._mon = canmon.MonitorPoller(config.NODES) if config.MONITOR_ENABLED else None
        self._mon_power = canmon.MonitorPoller(config.NODES, canmon.POWER_OBJECTS)
        # TPDO3 live on every drive: the power round reads only the energy counter (supply-tpdo3-plan)
        self._mon_energy = canmon.MonitorPoller(config.NODES, canmon.ENERGY_OBJECTS)
        if self._mon is not None:
            self._mon_power.values = self._mon.values  # one set of readings, three cursors
            self._mon_energy.values = self._mon.values
        self._supply_seen: dict[int, tuple[float, int]] = {}  # node -> (t, frames) at the last diag
        self._supply_hz: dict[int, float] = {}
        self._mon_power_turn = False
        # Shutdown to a standby drive left in Switch on disabled after an E-stop Reset (E5, sto_rearm)
        self._rearm = sto_rearm.StoRearm()
        self._mon_periods = (
            float(p("monitor_period_still_s").value),
            float(p("monitor_period_moving_s").value),
        )
        self._bus_stats = {"sdo_timeouts": 0, "monitor_reads": 0}
        self._event_seq = 0
        self._operational = False
        self._edges: dict[str, tuple[str, int, str]] = {}  # slot -> (code, level, detail)
        self._field_events = RateLimit(FIELD_EVENT_MIN_S)
        self._requests: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._status_snapshot: dict = {"state": "starting", "reason": "", "mode": "off"}
        self._pp = pp.Controller(
            hold_timeout_s=float(p("pp_hold_timeout_s").value),
            feedback_timeout_s=2.5 * self.feedback_ms / 1000.0,
            stop_confirm_s=canopen.DriveLink.STOP_CONFIRM_S,
        )
        self._pp_panel_timeout = float(p("pp_panel_timeout_s").value)
        self._pp_req: pp.Request | None = None
        self._pp_bad = ""  # why the last PpMove was not accepted as a request
        self._track: MlsTrack | None = None  # built on the bus thread
        # /amr/line_track is best-effort, so a dropped sample is invisible
        # without this. Touched only on the bus thread, the sole publisher.
        self._track_seq = 0

        self._pub_wheels = self.create_publisher(WheelStates, "/wheel_states", SENSOR_DATA)
        # 5 Hz copy for displays, as /amr/line_track_ui. Nothing in control reads it.
        self._pub_wheels_ui = self.create_publisher(WheelStates, "/wheel_states_ui", SENSOR_DATA)
        self._wheels_ui = UiThrottle()  # /wheel_states_ui, the Home speed tile
        self._pub_status = self.create_publisher(DriveStatus, "/drives/status", RELIABLE_1)
        self._pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 5)
        self._pub_event = self.create_publisher(Event, "/amr/events", 50)
        self._pub_imu = self.create_publisher(Imu, "/imu/data_raw", SENSOR_DATA)  # only with subscribers
        self._pub_imu_data = self.create_publisher(Imu, "/imu/data", SENSOR_DATA)
        self._pub_odom = self.create_publisher(Odometry, "/odom_raw", SENSOR_DATA)
        self._pub_pp = self.create_publisher(PpStatus, "/drives/pp_status", RELIABLE_1)
        self._pub_track = self.create_publisher(LineTrack, "/amr/line_track", SENSOR_DATA)
        # A 5 Hz copy for displays (CPU, 2026-10-02): the web shows it at 2 Hz and was
        # deserialising all 100 samples a second in Python. Control stays on the full topic.
        self._pub_track_ui = self.create_publisher(LineTrack, "/amr/line_track_ui", SENSOR_DATA)
        self._track_ui = UiThrottle()  # /amr/line_track_ui
        # Device health (unified plan WP-H1): the link to each device on this bus, reporting only.
        self._health = health_pub.Outbox(self, send=self._safe_publish)
        self._health_t0 = time.monotonic()
        self._imu_t: float | None = None  # receive time of the last gyro sample (bus thread)
        # Marker codes (mls-marker-plan): events made on the bus thread, a 1 Hz status heartbeat.
        self._pub_marker = self.create_publisher(MarkerEvent, "/amr/line_marker", MARKER_QOS)
        self._markers = MarkerDetector(config.MLS_MARKER_CODES)
        self._marker_gen_seen = 0
        self.create_timer(1.0, self._marker_heartbeat)
        self.create_subscription(PpMove, "/amr/commissioning_pp", self._on_pp, RELIABLE_1)
        self.create_subscription(PanelState, "/amr/panel_state", self._on_panel, 10)
        self.create_subscription(LineState, "/amr/line_state", lambda m: self._on_ask("line", m), LATCHED)
        self.create_subscription(RunState, "/amr/run_state", lambda m: self._on_ask("run", m), LATCHED)
        self.create_subscription(WheelVelocities, "/cmd_wheel_vel", self._on_cmd, RELIABLE_1)
        self.create_subscription(ControlLease, "/amr/control_lease", self._on_lease, RELIABLE_1)
        self.create_service(Trigger, "/drives/arm", lambda q, r: self._request("arm", r))
        self.create_service(Trigger, "/drives/disarm", lambda q, r: self._request("disarm", r))
        self.create_service(Trigger, "/drives/ack_fault", lambda q, r: self._request("ack", r))
        self.create_service(Trigger, "/imu/recalibrate", lambda q, r: self._request("recalibrate", r))

        self._thread = threading.Thread(target=self._run, name="can", daemon=True)
        self._thread.start()
        # A dead bus thread must take the process down, not leave a node that
        # answers services and publishes nothing.
        self.create_timer(0.5, self._check_bus_thread)

    def _check_bus_thread(self) -> None:
        if not self._thread.is_alive() and not self._stop.is_set():
            self.get_logger().fatal(f"bus thread ended: {self._status_snapshot}")
            raise SystemExit(1)

    # ---- rclpy thread ----

    def _on_lease(self, msg: ControlLease) -> None:
        with self._lock:
            if gating.lease_stale(self._lease, msg.instance, int(msg.generation), int(msg.seq)):
                return
            self._lease = gating.Lease(
                time.monotonic(), msg.instance, int(msg.generation), int(msg.seq), int(msg.allowed)
            )

    def _on_cmd(self, msg: WheelVelocities) -> None:
        wl, wr = float(msg.left_rad_s), float(msg.right_rad_s)
        ok = math.isfinite(wl) and math.isfinite(wr)
        with self._lock:
            # R03: a nonfinite command REPLACES the last one with nothing (zero at
            # the next tick); keeping the previous nonzero target would let a bad
            # sample extend motion until the watchdog.
            self._cmd = (time.monotonic(), wl, wr) if ok else None
            self._cmd_gen = int(msg.generation)
            if not ok:
                self._bad_cmds += 1
        if not ok:
            self.get_logger().warn(
                f"/cmd_wheel_vel not finite ({wl}, {wr}): setpoint zero", throttle_duration_sec=1.0
            )

    def _on_panel(self, msg: PanelState) -> None:
        t = time.monotonic()
        with self._lock:
            # emergency (emergency-suite plan Part B): 0 on a PanelState built before the field
            self._power_panel = arm_policy.Panel(
                t, bool(msg.valid), bool(msg.mode_auto), bool(msg.manual_arm),
                int(getattr(msg, "emergency", 0)),
            )

    def _on_ask(self, source: str, msg) -> None:
        """A layer's drive_power, timed by its own stamp: a latched message from a layer that
        has since died arrives fresh but is not (arm_policy.Ask)."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp if stamp > 0 else BIG
        with self._lock:
            self._asks[source] = arm_policy.Ask(source, time.monotonic() - age, bool(msg.drive_power))

    def _on_pp(self, msg: PpMove) -> None:
        """Every hold replaces the last. A malformed one counts as no hold at all."""
        try:
            spec = pp.MoveSpec(
                pp.WheelMove(
                    int(msg.left_delta_counts),
                    int(msg.left_velocity_rpm),
                    int(msg.left_accel_rpm_s),
                    int(msg.left_decel_rpm_s),
                ),
                pp.WheelMove(
                    int(msg.right_delta_counts),
                    int(msg.right_velocity_rpm),
                    int(msg.right_accel_rpm_s),
                    int(msg.right_decel_rpm_s),
                ),
                float(msg.duration_s),
            )
            req = pp.Request(str(msg.run_id), int(msg.generation), bool(msg.hold), spec, time.monotonic())
            bad = ""
        except (TypeError, ValueError) as e:
            req, bad = None, f"malformed PpMove: {e}"
        with self._lock:
            self._pp_req, self._pp_bad = req, bad

    def _request(self, what: str, res):
        done = threading.Event()
        box: dict = {}
        self._requests.put((what, done, box))
        if not done.wait(15.0):
            res.success, res.message = False, f"{what}: bus thread did not answer"
            return res
        res.success, res.message = box.get("ok", False), box.get("msg", "")
        return res

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=8.0)

    # ---- bus thread ----

    def _log(self, s: str) -> None:
        self.get_logger().info(s)

    def _run(self) -> None:
        try:
            self._can_lock = ownerlock.acquire("can", "drive_node")  # before any bus I/O (plan §9.2)
        except ownerlock.OwnerBusy as e:
            self.get_logger().error(f"refusing can0: {e}")
            self._status_snapshot = {"state": "no bus", "reason": str(e), "mode": "off"}
            return
        try:
            raw, how = open_bus(config.CAN_BITRATE, config.CAN_CHANNEL, config.CAN_ADAPTER_SERIAL)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"CAN bus unavailable: {e} (another CAN owner running?)")
            self._status_snapshot = {"state": "no bus", "reason": str(e), "mode": "off"}
            return
        router = canopen.Router(raw)
        link = canopen.DriveLink(router, self.nodes, self.ramp, log=self._log)
        link.supply_pdo_ms = int(config.CAN_SUPPLY_PDO_MS)  # TPDO3 supply V/A, 0 = off (prepare())
        if self.pc_loss_ms:  # heartbeat kept alive inside blocking arm/disarm sequences too
            link.pc_node, link.pc_heartbeat_s = self.pc_node, self.pc_hb_s
        self._log(f"bus up on {how} at {config.CAN_BITRATE // 1000} kbps, profile {config.PROFILE_NAME}")
        link.enable_heartbeat(config.CAN_HEARTBEAT_MS)
        # Polarity lock first (profile mls.polarity_lock, 2026-12-17): a written lock takes effect from
        # the reset below, which then runs whatever reset_at_start says.
        locked = bool(config.MLS_POLARITY_LOCK) and lock_polarity(link, config.SENSOR_NODE, self._log)
        if config.MLS_RESET_AT_START or locked:
            reset_mls(link, config.SENSOR_NODE, self._log)
        if config.MLS_POLARITY_LOCK:
            check_polarity(link, config.SENSOR_NODE, self._log)
        imu = None
        if self.imu_enabled:
            imu = MlsImu(
                link,
                config.SENSOR_NODE,
                self._publish_imu,
                sign=self.get_parameter("gyro_sign").value,
                poll_hz=self.get_parameter("imu_poll_hz").value,
                stamp_every=self.get_parameter("imu_stamp_every").value,
                log=self._log,
            )
            imu.start()
            # polled between the SDOs of blocking arm/engage/release sequences too
            link.idle_hook = lambda: imu.poll(time.monotonic())
        track = MlsTrack(
            link,
            config.SENSOR_NODE,
            self._publish_track,
            mode=str(self.get_parameter("mls_track_mode").value),
            sdo_hz=float(self.get_parameter("mls_track_sdo_hz").value),
            expected_variant=int(config.MLS_VARIANT),  # 2006h:01 as commissioned (profile mls.variant)
            markers=marker_expectation(config.MLS_POLARITY_LOCK, config.MLS_TEACH_LOCK),
            on_event=self._on_mls_event,
            event_clear=config.MLS_EVENT_CLEAR,
            # WP-E8: TPDO1 holes count only while the vehicle may be moving (powered and commanded,
            # or a wheel reports speed); a stationary sensor may send on change only.
            moving=lambda: link.state == canopen.ARMED and (
                link.applied not in (None, (0, 0)) or any(t.rpm for t in link.telemetry.values())
            ),
            log=self._log,
        )
        try:
            track.start()
        except Exception as e:  # noqa: BLE001 - a sensor problem must not keep the drives down
            self.get_logger().error(f"MLS track reading unavailable: {e!r}")
            track.mode = "off"
        self._track = track
        if not self.pc_loss_ms:
            self.get_logger().warn("pc_loss_ms=0: the drives have NO independent response to losing this PC")

        try:
            self._loop(link, router, imu)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"bus thread error: {e!r}")
            self._status_snapshot = {"state": "bus error", "reason": repr(e), "mode": "off"}
        finally:
            try:
                link.disarm()
            except Exception:  # noqa: BLE001
                pass
            try:
                router.shutdown()
            except Exception:  # noqa: BLE001
                pass
            self._log("bus closed, drives de-energised")

    def _loop(self, link, router, imu) -> None:
        retry_at = 0.0
        # prepare and the owed cleanup back off when they keep failing; engage does not: a
        # drive held in Switch on disabled arms the moment the cabinet Reset is pressed.
        link_backoff = arm_policy.RetryBackoff(self.arm_retry)
        self._tx = tx = canopen.TxHealth()
        self._loop_max_s, self._loop_overruns = 0.0, 0
        self._mls_errors, mls_failing = 0, False
        t_tick = t_status = t_mon = t_diag = 0.0
        t_wheels = None
        last_pub = {n: (None, None) for n in self.nodes}
        # H-P2-2: staleness gaps bridged up to the motor's rating; 6064h checked against 606Ch.
        positions = {n: canopen.WheelPosition(max_rpm=config.MOTOR_MAX_RPM) for n in self.nodes}
        max_wheel = config.MOTOR_MAX_RPM * config.WHEEL_RAD_S_PER_MOTOR_RPM
        self._positions = positions
        self._checks = ({n: wheel_odom.FeedbackCheck(max_wheel) for n in self.nodes}
                        if self._feedback_check else {})
        max_age = 2.5 * self.feedback_ms / 1000.0
        while not self._stop.is_set() and rclpy.ok():
            t0 = time.perf_counter()
            now = time.monotonic()
            self._serve_requests(link)
            self._sto_rearm(link, now, max_age)

            # Link/power policy: the pure tables decide, this thread acts. Silent = no
            # frames at all, OR a required TPDO stopped while heartbeats and SDO
            # replies still arrive (R07) - in STANDBY too, where the counts still flow.
            silent = []
            if link.state in (canopen.ARMED, canopen.STANDBY):
                silent = sorted(
                    set(link.silent_nodes(now, self.driver_timeout))
                    | set(link.missing_feedback(now, self.driver_timeout))
                )
            self._update_power()
            d = canopen.decide(
                link.state,
                self.want_link,
                self._power[0],
                now,
                retry_at,
                silent,
                link.dropped_out(),
                link.faulted_nodes(),
                link.cleanup_owed,
                link.rebooted_nodes() if link.state in (canopen.ARMED, canopen.STANDBY) else [],
            )
            if d.action == "prepare":
                try:
                    link.prepare(
                        self.feedback_ms,
                        self.pc_node if self.pc_loss_ms else None,
                        self.pc_loss_ms,
                        config.GEAR_RATIO,
                        config.INVERT_LEFT,
                        config.INVERT_RIGHT,
                    )
                    retry_at = link_backoff.next_at(time.monotonic(), True)
                    self._log("drives in standby (linked, power stage off)")
                    self._edge("arm", None)
                except Exception as e:  # noqa: BLE001 - a condition, retried
                    retry_at = link_backoff.next_at(time.monotonic(), False)
                    self.get_logger().warn(
                        f"cannot link the drives: {e} - retrying in {retry_at - time.monotonic():.0f} s"
                    )
                    self._edge("arm", ("DRIVE_FAULT", 2, f"{e}"))
            elif d.action == "engage":
                try:
                    link.engage()
                    self._log(f"drives powered (targets zero): {self._power[1]}")
                    self._edge("arm", None)
                except Exception as e:  # noqa: BLE001 - a condition, retried
                    self.get_logger().warn(
                        f"cannot power the drives: {e} - retrying in {self.arm_retry:.0f} s"
                    )
                    # "Switch on disabled" on every node is the safety chain holding STO,
                    # not a broken drive: the operator's answer is the cabinet's Reset
                    # button (2026-09-22). Edge-triggered - engaging retries every 2 s.
                    self._edge("arm", ("SAFETY_RESET_NEEDED", 1, f"{e}")
                               if drive_state.SWITCH_ON_DISABLED in str(e) else ("DRIVE_FAULT", 2, f"{e}"))
                retry_at = time.monotonic() + self.arm_retry
            elif d.action == "release":
                if link.release():
                    self._log(f"drives in standby (power off): {d.reason}; {self._power[1]}")
                else:
                    self.get_logger().error(f"FAULT: {link.fault_reason}")
                    self._edge("fault", ("DRIVE_FAULT", 2, link.fault_reason or "power-off incomplete"))
                retry_at = time.monotonic() + self.arm_retry
            elif d.action == "disarm":
                self.get_logger().warn(f"disarming: {d.reason}")
                ok = link.disarm()
                if not ok:
                    self.get_logger().error(f"disarm incomplete: {'; '.join(link.cleanup_failures)}")
                retry_at = link_backoff.next_at(time.monotonic(), ok)
            elif d.action == "cleanup":
                # Q02: an owed teardown is retried on the arm backoff; arming waits for it.
                ok = link.disarm(force=True)
                if ok:
                    self._log("owed drive cleanup completed")
                else:
                    self.get_logger().error(f"drive cleanup still owed: {'; '.join(link.cleanup_failures)}")
                retry_at = link_backoff.next_at(time.monotonic(), ok)
            elif d.action == "fault":
                self.get_logger().error(f"FAULT: {d.reason}")
                link.fault(d.reason, d.code)  # the code is decide()'s (WP-B4), not read from the text
                self._edge("fault", (d.code or "DRIVE_FAULT", 2, d.reason))
            if link.state == canopen.FAULT:
                link.fault_tick(now, max_age)
                # R04 fallback: a stop we could not deliver or confirm must not be
                # covered by a heartbeat that says this controller is healthy.
                # Withholding it lets the drives' own 1016h reaction (8130h,
                # quick stop; needs a power cycle) take over.
                if link.stop_unconfirmed and link.pc_guard_set and not link.heartbeat_withheld:
                    link.heartbeat_withheld = True
                    self.get_logger().error(
                        f"fault stop unconfirmed ({'; '.join(link.stop_unconfirmed)}): "
                        "withholding the PC heartbeat so the drives trip 1016h"
                    )
                    self._edge("stop", ("DRIVE_STOP_UNCONFIRMED", 2, "; ".join(link.stop_unconfirmed)))

            # Setpoint at rate_hz; the command watchdog is independent of the mux.
            if self._pp.active and link.state != canopen.ARMED:
                # The drives were lost under a pp move (fault/disarm). Their stop frames
                # already carry Halt (DriveLink.in_pp); record it and stand down.
                self._pp.abandon(f"drives {link.state} {link.fault_reason or ''}".strip(), now)
                self.event(2, "PP_ABANDONED", self._pp.last.reason)
            # A full TX queue costs this tick's frames, not the bus thread (WP-B2): counted,
            # never retried, and faulted once it outlasts the driver timeout. A bus that is
            # GONE (ENODEV, ENETDOWN) still ends the thread, as before.
            try:
                if now - t_tick >= self.period and link.state == canopen.ARMED:
                    t_tick = now
                    if not self._pp_step(link, time.monotonic()):
                        link.send_target(*self._target(time.monotonic(), link.scale))
                link.keepalive(strict=True)  # the PC heartbeat, when pc_loss_ms set link.pc_node
                tx.ok()
            except canopen.CanOperationError as e:
                if not canopen.transient_tx_error(e):
                    raise
                tx.fail(now, e)
            if tx.failing_for(now) > self.driver_timeout and link.state in (canopen.ARMED, canopen.STANDBY):
                why = f"CAN TX failed for {tx.failing_for(now):.1f} s ({tx.last_error})"
                self.get_logger().error(f"FAULT: {why}")
                link.fault(why, "CAN_TX_FAILED")
                self._edge("fault", ("CAN_TX_FAILED", 2, why))
                tx.ok()

            # This iteration's sensor slot: ONE MLS SDO between the IMU poll (link.idle_hook) and
            # the track reader, whoever takes the token first (WP-B1 d).
            link.idle()
            if self._track is not None:
                try:
                    self._track.poll(now)
                    mls_failing = False
                except Exception as e:  # noqa: BLE001 - the line sensor must not take the drives down
                    self._mls_errors += 1
                    if not mls_failing:
                        self.get_logger().error(f"MLS track poll failed: {e!r} (counted: mls_errors)")
                    mls_failing = True

            # Feedback: a WheelStates per complete new pair - a new TPDO1 AND a new
            # TPDO2 from both drives, not just one member changing (R07). Once
            # started, a missing pair still publishes every max_age, marked invalid,
            # so consumers see the loss rather than silence.
            is_new = {
                n: link.telemetry[n].t_status not in (None, last_pub[n][0])
                and link.telemetry[n].t_position not in (None, last_pub[n][1])
                for n in self.nodes
            }
            if all(is_new.values()) or (t_wheels is not None and now - t_wheels >= max_age):
                t_wheels = now
                for n in self.nodes:
                    last_pub[n] = (link.telemetry[n].t_status, link.telemetry[n].t_position)
                self._publish_wheels(link, now, max_age, is_new, positions)

            if now - t_status >= 0.1:
                t_status = now
                self._supply_to_monitor(link, now)
                self._publish_status(link, imu)
                if self._pp_due(link, now):
                    self._publish_pp(link, now)
                self._publish_health(link, imu, now)

            if self._mon is not None and link.state != canopen.DISARMED:
                moving = link.applied is not None and link.applied != (0, 0)
                # Moving: one supply-current/energy read halfway between two sweep reads, so the
                # sweep keeps its rate and no two reads share an iteration.
                if now - t_mon >= (self._mon_periods[1] / 2 if moving else self._mon_periods[0]):
                    t_mon = now
                    self._mon_power_turn = moving and not self._mon_power_turn
                    pdo_all = bool(link.supply_pdo_nodes) and link.supply_pdo_nodes == set(self.nodes)
                    power = self._mon_energy if pdo_all else self._mon_power
                    self._monitor_slot(link, power if self._mon_power_turn else self._mon)
            if now - t_diag >= 1.0:
                t_diag = now
                self._count_subscribers()
                self._publish_diagnostics(link, imu)

            spent = time.perf_counter() - t0
            # Report-only (unified plan WP-B1 e): how long the loop's own work took, and how
            # often it outran the command timeout - the in-service answer to "does a blocking
            # sensor read stall the setpoints?". Nothing acts on it.
            self._loop_max_s = max(self._loop_max_s, spent)
            if spent > self.cmd_timeout:
                self._loop_overruns += 1
            router.pump(max(0.001, self.period - spent))

    def _sto_rearm(self, link, now: float, max_age: float) -> None:
        """Emergency-suite plan Part B E5 (2026-11-16): after the Reset (PanelState.emergency
        RESETTING), Shutdown to a standby drive still in Switch on disabled, through the guarded
        write prepare() uses. Without it a drive that was in standby when the E-stop was pressed
        stays there, and the emergency ends RESET_FAILED until a service restart (amr_base/sto_rearm).
        Shutdown powers nothing; a failed write is logged and retried on the next period."""
        with self._lock:
            pp_ = self._power_panel
        emg = pp_.emergency if pp_ is not None and pp_.valid and 0.0 <= now - pp_.t_recv <= 1.0 else 0
        if emg != sto_rearm.emergency.RESETTING:
            self._rearm.due(now, emg, link.state, {})  # ends the episode; sends nothing
            return
        states = {n: link.reported_state(n, link.feedback_fresh(n, now, max_age)[0]) for n in self.nodes}
        for nid in self._rearm.due(now, emg, link.state, states):
            try:
                link.write(nid, 0x6040, 0, canopen.CW_SHUTDOWN, 2, "Shutdown (after the E-stop Reset)")
                self._log(f"node {nid}: Shutdown after the E-stop Reset (Switch on disabled in standby)")
            except Exception as e:  # noqa: BLE001 - logged, retried on the next period
                self.get_logger().warn(f"node {nid}: Shutdown after the E-stop Reset failed: {e}")

    def _serve_requests(self, link) -> None:
        while True:
            try:
                what, done, box = self._requests.get_nowait()
            except queue.Empty:
                return
            try:
                if what == "arm":
                    self.want_link = True
                    box["ok"] = True
                    box["msg"] = f"link requested; power follows the panel ({self._power[1]})"
                elif what == "disarm":
                    self.want_link = False
                    box["ok"], box["msg"] = self._disarm_result(link, "disarmed")
                elif what == "recalibrate":
                    box["ok"], box["msg"] = True, self._gyro.recalibrate()
                    self._gyro_logs()
                elif what == "ack":
                    if link.state != canopen.FAULT:
                        box["ok"], box["msg"] = False, f"no fault latched (state {link.state})"
                    else:
                        reason = link.fault_reason
                        box["ok"], box["msg"] = self._disarm_result(
                            link, f"fault acknowledged ({reason}); relinking if wanted"
                        )
            finally:
                done.set()

    @staticmethod
    def _disarm_result(link, ok_msg: str) -> tuple[bool, str]:
        """Truthful service result (review Q02): a teardown that did not finish is not
        "disarmed"; the loop keeps retrying it and will not arm until it is done."""
        if link.disarm():
            return True, ok_msg
        return False, "disarm incomplete, cleanup owed and retrying: " + "; ".join(link.cleanup_failures)

    def _update_power(self) -> None:
        # `now` AFTER the read, not the loop's tick time. A panel message taken between the two has
        # a receive time later than the tick, arm_policy reads a time from the future as stale, and
        # one tick of "not wanted" powered the drives down under a running vehicle (2026-11-06,
        # three times in a morning; the panel was fine).
        with self._lock:
            panel, asks = self._power_panel, tuple(self._asks.values())
        now = time.monotonic()
        power = arm_policy.want_power(now, panel, asks, self._power_params)
        if power != self._power:
            self._log(f"drive power {'wanted' if power[0] else 'not wanted'}: {power[1]}")
            self._power = power

    def _target(self, now: float, scale: canopen.WheelScale) -> tuple[int, int]:
        # `now` is sampled by the caller immediately before this call (review Q03): the
        # loop's tick timestamp predates request servicing and blocking SDO work, and a
        # command that expired during that work must not be transmitted.
        with self._lock:
            cmd, gen, lease = self._cmd, self._cmd_gen, self._lease
        reason = gating.drive_gate(now, lease, gen, self._gate)
        if reason != self._gate_reason:
            self._gate_reason = reason
            if reason is not None:
                self.get_logger().warn(f"setpoint gated to zero: {reason}")
        if reason is not None:
            return 0, 0
        return canopen.target_rpm(cmd, now, self.cmd_timeout, scale, config.MOTOR_MAX_RPM)

    # ---- profile position ----

    def _pp_gate(self, link, now: float, generation: int) -> str | None:
        with self._lock:
            lease, panel = self._lease, self._power_panel
        why = pp.authority_gate(
            now,
            enabled=bool(config.PP_ENABLED),
            lease=lease,
            move_generation=generation,
            panel=panel,
            lease_timeout_s=self._gate.lease_timeout_s,
            panel_timeout_s=self._pp_panel_timeout,
        )
        if why:
            return why
        if link.faulted_nodes():
            return f"drive fault on node(s) {link.faulted_nodes()}"
        return None

    def _pp_max_counts(self, link) -> int:
        """blind_run.max_distance_m of wheel travel, in counts (0 = scale unknown: refuse)."""
        cpr = link.scale.counts_per_wheel_rev if link.scale else None
        if not cpr:
            return 0
        return int(cpr * config.BLIND_MAX_DISTANCE_M / (math.pi * config.WHEEL_DIA_M))

    def _pp_step(self, link, now: float) -> bool:
        """One pp tick. -> True when pp owns this tick's RPDO (no velocity setpoint)."""
        with self._lock:
            req = self._pp_req
        if req is None and not self._pp.active:
            return False
        tl, tr = link.telemetry[config.LEFT], link.telemetry[config.RIGHT]
        gen = req.generation if req is not None else -1
        out = self._pp.tick(
            pp.Tick(
                now,
                req,
                self._pp_gate(link, now, gen),
                pp.Feedback(tl.statusword, tl.rpm, tl.t_status),
                pp.Feedback(tr.statusword, tr.rpm, tr.t_status),
            )
        )
        if out.action == "enter":
            why = pp.validate_move(
                out.spec,
                max_rpm=config.PP_MAX_SPEED_MPS * config.RPM_PER_MPS,
                max_counts=self._pp_max_counts(link),
                max_accel_rpm_s=float(config.BLIND_ACCEL_RPM_S),
            )
            targets = None
            if why is None:
                try:
                    targets = link.pp_enter(
                        out.spec, config.PP_EXPECT, config.PP_EXPECT_OBJECTS, 2.5 * self.feedback_ms / 1000.0
                    )
                except (RuntimeError, ValueError) as e:
                    why = str(e)
            self._pp.entered(why is None, why or "", targets, time.monotonic())
            if why:
                self.get_logger().warn(f"pp move {self._pp.run_id} refused: {why}")
                self.event(1, "PP_REFUSED", why)
                return False
            # Audit R02: re-read authority NOW - setup blocked for several SDO transactions.
            with self._lock:
                latest = self._pp_req
            t = time.monotonic()
            veto = self._pp.veto_start(latest, self._pp_gate(link, t, self._pp.generation), t)
            if veto is not None:
                self.get_logger().warn(f"pp move {self._pp.run_id} not started: {veto.reason}")
                self.event(1, "PP_VETOED", f"{self._pp.run_id}: {veto.reason}")
                link.send_controlwords(*veto.controlwords)
                return True
            self._log(f"pp move {self._pp.run_id} started: targets {targets}")
            self.event(0, "PP_START", f"{self._pp.run_id} targets {targets}")
            link.send_controlwords(pp.CW_START, pp.CW_START)
            return True
        if out.action == "cw":
            link.send_controlwords(*out.controlwords)
            return True
        if out.action == "exit":
            try:
                link.pp_exit()
                self._pp.exited(True, "", time.monotonic())
            except RuntimeError as e:
                self._pp.exited(False, str(e), time.monotonic())
                link.fault(f"pp: return to pv failed ({e})")
            r = self._pp.last
            level = 0 if r.outcome == pp.DONE else 1 if r.outcome == pp.HALTED else 2
            self._log(f"pp move {r.run_id} {r.outcome}: {r.reason}")
            self.event(level, f"PP_{r.outcome.upper()}", f"{r.run_id}: {r.reason}")
            return True
        if out.action == "fault":
            link.fault(out.reason)
            # A halt nobody can confirm at rest: let the drives' own 1016h take over.
            if link.pc_guard_set:
                link.heartbeat_withheld = True
            self.get_logger().error(out.reason)
            self.event(2, "PP_FAULTED", out.reason)
            return True
        return self._pp.active

    def _pp_availability(self, link) -> tuple[bool, str]:
        if not config.PP_ENABLED:
            return False, "pp locked in the profile (pp.enabled false)"
        unset = sorted(k for k, v in config.PP_EXPECT.items() if v is None)
        if unset:
            return False, f"pp.expect not configured: {', '.join(unset)}"
        if link.state != canopen.ARMED:
            return False, f"drives {link.state}"
        if self._pp.active:
            return False, f"a pp move is {self._pp.state}"
        return True, ""

    def _count_subscribers(self) -> None:
        """/imu/data_raw and /drives/pp_status are published only with a subscriber (C#11, C#21):
        counted once a second here, not per publish."""
        for key, pub in (("raw", self._pub_imu), ("pp", self._pub_pp)):
            try:
                self._subs[key] = pub.get_subscription_count()
            except Exception:  # noqa: BLE001 - shutting down; _safe_publish stops the thread
                self._subs[key] = 0

    def _pp_due(self, link, now: float) -> bool:
        """PpStatus on demand (C#20/C#21): nothing without a subscriber (commissioning_node is the
        only one); 10 Hz while a move is held or running, 4 Hz otherwise, and at once on a change."""
        if not self._subs.get("pp"):
            return False
        with self._lock:
            req = self._pp_req
        busy = self._pp.active or (req is not None and req.hold)
        key = (self._pp.state, self._pp.run_id, self._pp_availability(link), self._pp_bad,
               self._pp.last.outcome if self._pp.last else "")
        if key != self._pp_key or now - self._t_pp >= (PP_STATUS_BUSY_S if busy else PP_STATUS_IDLE_S) - 1e-3:
            self._pp_key, self._t_pp = key, now
            return True
        return False

    def _publish_pp(self, link, now: float) -> None:
        m = PpStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.available, why = self._pp_availability(link)
        last = self._pp.last
        m.reason = why or (last.reason if last else "") or self._pp_bad
        m.state, m.run_id = self._pp.state, self._pp.run_id
        m.outcome = last.outcome if last and last.run_id == self._pp.run_id and not self._pp.active else ""
        if self._pp.targets:
            m.left_target, m.right_target = (int(t) for t in self._pp.targets)
        tl, tr = link.telemetry[config.LEFT], link.telemetry[config.RIGHT]
        m.left_actual, m.right_actual = int(tl.position or 0), int(tr.position or 0)
        m.left_target_reached = bool((tl.statusword or 0) & pp.SW_TARGET_REACHED)
        m.right_target_reached = bool((tr.statusword or 0) & pp.SW_TARGET_REACHED)
        m.left_following_error = bool((tl.statusword or 0) & pp.SW_FOLLOWING_ERROR)
        m.right_following_error = bool((tr.statusword or 0) & pp.SW_FOLLOWING_ERROR)
        m.started_age_s = (now - self._pp.t_start) if (self._pp.active and self._pp.t_start) else -1.0
        self._safe_publish(self._pub_pp, m)

    def _safe_publish(self, pub, msg) -> None:
        # SIGINT invalidates the context while this thread is mid-iteration;
        # a publish then raises RCLError. Stop quietly rather than log an error. The flag is
        # the cached shutdown state (C#21): the loop checks rclpy.ok() once per iteration.
        if self._stop.is_set():
            return
        try:
            pub.publish(msg)
        except Exception:  # noqa: BLE001
            self._stop.set()

    def _publish_wheels(self, link, now: float, max_age: float, is_new: dict, positions: dict) -> None:
        m = WheelStates()
        m.header.stamp = self.get_clock().now().to_msg()
        scale = link.scale
        # Continuous positions from wrap-safe count deltas (R06), see canopen.wheel_feedback.
        fb = canopen.wheel_feedback(
            link, now, max_age, ((config.LEFT, True), (config.RIGHT, False)), is_new, positions,
            self._checks,
        )
        m.left_pos_rad, m.left_vel_rad_s, m.left_valid = fb[config.LEFT]
        m.right_pos_rad, m.right_vel_rad_s, m.right_valid = fb[config.RIGHT]
        self._feedback_edge()
        tl, tr = link.telemetry[config.LEFT], link.telemetry[config.RIGHT]
        if tl.position is not None and tr.position is not None:
            m.left_counts, m.right_counts = int(tl.position), int(tr.position)
            m.counts_valid = bool(m.left_valid and m.right_valid)
        m.counts_per_wheel_rev = float(scale.counts_per_wheel_rev or 0.0) if scale else 0.0
        if hasattr(m, "left_torque_pct"):  # until amr_interfaces is rebuilt with the fields
            eff = canopen.drive_effort(link, now, max_age, (config.LEFT, config.RIGHT))
            m.left_motor_rpm, m.left_torque_pct = eff[config.LEFT]
            m.right_motor_rpm, m.right_torque_pct = eff[config.RIGHT]
        self._safe_publish(self._pub_wheels, m)
        if self._wheels_ui.due(now):
            self._safe_publish(self._pub_wheels_ui, m)
        # DriveStatus.turning (WP-C7, 2026-11-16): the motion lamp's rule, which panel_node applied to
        # /wheel_states before; from the same feedback, so a stale or invalid wheel never lights it.
        self._turning = panel_io.wheels_turning(m.left_valid, m.left_vel_rad_s, m.right_valid, m.right_vel_rad_s)
        valid = bool(m.left_valid and m.right_valid)
        wl, wr = m.left_vel_rad_s, m.right_vel_rad_s
        # The gyro's stillness and yaw-rate reference, as imu_bias_node took them from /wheel_states.
        self._gyro.wheels(now, drive_state.still(wl, wr, self._still_eps, inclusive=False, valid=valid),
                          forward(self._geom, wl, wr)[1] if valid else None)
        pl, pr = positions[config.LEFT], positions[config.RIGHT]
        twist = self._odom.update(valid and pl.joined and pr.joined, pl.step, pr.step, pl.step_dt, wl, wr)
        if twist is not None:
            self._publish_odom(m.header.stamp, *twist)

    def _publish_odom(self, stamp, v: float, wz: float) -> None:
        """/odom_raw as diff_drive_odom_node published it (frames, covariances), stamped with the
        WheelStates it came from. No TF: the EKF owns odom -> base_footprint."""
        s = self._odom.state
        pc = self._pose_cov[0] + self._pose_cov[1] * s.distance
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = s.x
        o.pose.pose.position.y = s.y
        o.pose.pose.orientation.z = math.sin(s.th / 2.0)
        o.pose.pose.orientation.w = math.cos(s.th / 2.0)
        o.pose.covariance = wheel_odom.diag6(pc, pc, BIG, BIG, BIG, pc)
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = wz
        o.twist.covariance = self._twist_cov
        self._safe_publish(self._pub_odom, o)

    def _feedback_edge(self) -> None:
        """DRIVE_FEEDBACK_IMPLAUSIBLE (H-P2-2): one event when a wheel's check trips, one when it
        clears. The wheel is reported invalid meanwhile; the link itself is not faulted."""
        bad = [f"node {n} ({config.NODES.get(n, n)}): {c.reason}"
               for n, c in sorted(self._checks.items()) if c.implausible]
        self._edge("feedback", ("DRIVE_FEEDBACK_IMPLAUSIBLE", 1, "; ".join(bad)) if bad else None)

    def _publish_status(self, link, imu) -> None:
        m = DriveStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        tl, tr = link.telemetry[config.LEFT], link.telemetry[config.RIGHT]
        m.left_statusword, m.right_statusword = tl.statusword or 0, tr.statusword or 0
        m.left_error_code = (tl.alarm or {}).get("code", tl.error_register or 0) & 0xFFFF
        m.right_error_code = (tr.alarm or {}).get("code", tr.error_register or 0) & 0xFFFF
        # Cached statuswords are not evidence: operational also needs fresh TPDO1
        # and TPDO2 from both drives (R07), and a node whose TPDO1 stopped reports "stale",
        # not the last state it sent - a cached "Operation enabled" kept LINE running on a
        # drive that had gone silent (unified plan WP-A4).
        now, max_age = time.monotonic(), 2.5 * self.feedback_ms / 1000.0
        status_fresh = {n: link.feedback_fresh(n, now, max_age)[0] for n in (config.LEFT, config.RIGHT)}
        m.left_state = link.reported_state(config.LEFT, status_fresh[config.LEFT])
        m.right_state = link.reported_state(config.RIGHT, status_fresh[config.RIGHT])
        fresh = all(all(link.feedback_fresh(n, now, max_age)) for n in (config.LEFT, config.RIGHT))
        m.operational = bool(
            link.state == canopen.ARMED and fresh and tl.operation_enabled and tr.operation_enabled
        )
        m.link_state = link.state
        m.power_wanted, m.power_reason = bool(self._power[0]), self._power[1]
        if hasattr(m, "fault_code"):  # amr_interfaces not rebuilt yet: publish without them
            m.fault_code, m.fault_detail = link.reported_fault()
        if hasattr(m, "turning"):  # WP-C7: the motion lamp's source (panel_node), set in _publish_wheels
            m.turning = bool(getattr(self, "_turning", False))
        if hasattr(m, "left_bus_v"):  # WP-P7: the monitor's latest 40A4h reading, NaN = not read
            m.left_bus_v, m.right_bus_v = (self._mon_value(n, "bus_v") for n in (config.LEFT, config.RIGHT))
        if hasattr(m, "left_cur_a"):  # 2026-12-10: needs the rebuilt amr_interfaces
            for side, n in (("left", config.LEFT), ("right", config.RIGHT)):
                setattr(m, f"{side}_cur_a", self._mon_value(n, "cur_a"))
                setattr(m, f"{side}_energy_wh", self._mon_value(n, "energy_wh"))
        self._safe_publish(self._pub_status, m)
        # Latched CANopen alarms and the operational edge, as operator events. Both are
        # edge-guarded by _edge, so this 10 Hz path emits only on a change.
        alarmed = [
            f"node {n} {(t.alarm or {}).get('hex', '')} {(t.alarm or {}).get('name', '')}".strip()
            for n, t in sorted(link.telemetry.items())
            if t.alarm
        ]
        self._edge("alarm", ("DRIVE_ALARM", 2, "; ".join(alarmed)) if alarmed else None)
        if m.operational != self._operational:
            self._operational = bool(m.operational)
            self.event(0, "MODE_CHANGE", "drives are powered" if m.operational else "drives are not powered")
        snap = {"state": link.state, "reason": link.fault_reason or "", "mode": imu.mode if imu else "off"}
        if snap != self._status_snapshot:
            self._status_snapshot = snap
            why = f" ({snap['reason']})" if snap["reason"] else ""
            self._log(f"drives {snap['state']}{why}, imu {snap['mode']}")

    def _supply_to_monitor(self, link, now: float) -> None:
        """Fresh TPDO3 supply V/A into the monitor store (10 Hz, before DriveStatus), so every
        reader of bus_v / cur_a gets the PDO value while it flows and the SDO one otherwise."""
        if self._mon is None or not link.supply_pdo_nodes:
            return
        for nid in link.supply_pdo_nodes:
            canmon.store_supply(self._mon, nid, *link.supply(nid, now))

    def _supply_rate(self, link, nid: int, now: float) -> float | None:
        """TPDO3 frames/s since the last diagnostics call (1 Hz), None on the first call."""
        frames = link.telemetry[nid].supply_frames
        prev = self._supply_seen.get(nid)
        self._supply_seen[nid] = (now, frames)
        if prev is None or now <= prev[0]:
            return None
        self._supply_hz[nid] = (frames - prev[1]) / (now - prev[0])
        return self._supply_hz[nid]

    def _mon_value(self, nid: int, key: str) -> float:
        """The monitor's latest reading of one object for a drive, NaN when not read (monitor off, no answer)."""
        vals = self._mon.values.get(nid) if self._mon is not None else None
        v = ((vals or {}).get(key) or {}).get("value")
        return float("nan") if v is None else float(v)

    def _publish_health(self, link, imu, now: float) -> None:
        """DeviceHealth rows for this bus (WP-H1): edges at once, else 2 Hz. The rows are built
        inside health_pub.Outbox.publish, which never raises: a reporting bug must not end the bus
        thread. Reporting only; the link and power decisions above are unchanged."""
        up_s = now - self._health_t0
        # STALE after four TPDO periods, not the 2.5 that `operational` uses: a report must not
        # flap on the jitter that the motion check is right to be strict about.
        stale = 4.0 * self.feedback_ms / 1000.0
        self._health.publish(now, lambda: [
            *health_pub.drive_rows(now, up_s, link, (config.LEFT, config.RIGHT), self.want_link,
                                   stale, self.driver_timeout),
            health_pub.bus_row(now, up_s, link, getattr(self, "_tx", None), self.driver_timeout,
                               self._bus_stats["sdo_timeouts"]),
            health_pub.track_row(now, up_s, self._track),
            health_pub.gyro_row(now, up_s, imu, self.imu_enabled, self._imu_t),
        ])

    def _monitor_slot(self, link, poller) -> None:
        """One object, one node, one SDO round trip (~2-4 ms); see canmon.MonitorPoller.step."""
        # idle=False: the loop already opened this iteration's sensor slot (WP-B1 d).
        poller.step(lambda nid, idx: link.read(nid, idx, 0, timeout=0.05, idle=False))
        pollers = (self._mon, self._mon_power, self._mon_energy)
        self._bus_stats["monitor_reads"] = sum(p_.reads for p_ in pollers)
        self._bus_stats["sdo_timeouts"] = sum(p_.timeouts for p_ in pollers)

    def _edge(self, slot: str, what: tuple[str, int, str] | None) -> None:
        """Emit an operator event only when `slot` CHANGES (edges, never per tick). `what` is
        (code, level, detail); None means the slot cleared, which emits a cleared event if
        something was standing."""
        prev = self._edges.get(slot)
        if what is None:
            if prev is not None:
                self._edges.pop(slot, None)
                self.event(0, prev[0], f"cleared: {alarms.get(prev[0]).title.lower()}")
            return
        if prev is not None and prev[0] == what[0] and prev[2] == what[2]:
            return
        self._edges[slot] = what
        self.event(what[1], what[0], f"{alarms.get(what[0]).title}: {what[2]}")

    def event(self, level: int, code: str, text: str) -> None:
        self._safe_publish(self._pub_event, self.build_event("drive_node", level, code, text))

    def _publish_diagnostics(self, link, imu) -> None:
        """Owner-published snapshot (unified plan §7.1): drive states, alarms, the
        monitored analogue values with warn/trip applied from the profile, bus
        counters and IMU acquisition. GET requests on the web read this; they
        never cause bus traffic."""
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        mon = self._mon.snapshot(config.MONITOR_THRESHOLDS)["nodes"] if self._mon is not None else {}
        # WP-P7 (H-P2-6): the drives' bus voltage as an edge-guarded supply event (1 Hz here)
        self._edge("supply", canmon.supply_event(mon) if self._mon is not None else None)
        for nid, label in config.NODES.items():
            t = link.telemetry[nid]
            st = DiagnosticStatus()
            st.name = f"drive/{label}"
            st.hardware_id = f"node {nid}"
            worst = DiagnosticStatus.OK
            kv = [
                KeyValue(key="state", value=t.state),
                KeyValue(key="statusword", value=f"0x{(t.statusword or 0):04X}"),
                KeyValue(key="error_register", value=f"0x{(t.error_register or 0):02X}"),
                KeyValue(key="rpm", value=str(t.rpm if t.rpm is not None else "")),
                KeyValue(key="position_counts", value=str(t.position if t.position is not None else "")),
                KeyValue(key="nmt", value=t.nmt or ""),
                KeyValue(
                    key="tpdo1_age_s",
                    value="" if t.t_status is None else f"{time.monotonic() - t.t_status:.3f}",
                ),
                KeyValue(
                    key="tpdo2_age_s",
                    value="" if t.t_position is None else f"{time.monotonic() - t.t_position:.3f}",
                ),
            ]
            # WP-B4: the drive's alarm history as the last preflight read it (into the report zip)
            hist = link.preflight_history.get(nid)
            kv += [
                KeyValue(key="alarm_history_603F",
                         value="" if hist is None else canopen.alarm_code_text(hist.get("603F"))),
                KeyValue(key="error_history_1003",
                         value="" if hist is None else canopen.errors_text(hist.get("1003"))),
                KeyValue(key="boot_up_age_s",
                         value="" if t.t_boot is None else f"{time.monotonic() - t.t_boot:.1f}"),
            ]
            # TPDO3 supply V/A (supply-tpdo3-plan.md): age and rate. A rate over twice the period's
            # means the inhibit time is not holding and the bus is flooding: WARN, report only.
            if link.supply_pdo_ms:
                hz = self._supply_rate(link, nid, time.monotonic())
                want = 1000.0 / link.supply_pdo_ms
                kv += [
                    KeyValue(key="tpdo3", value="on" if nid in link.supply_pdo_nodes else "refused"),
                    KeyValue(key="tpdo3_age_s",
                             value="" if t.t_supply is None else f"{time.monotonic() - t.t_supply:.3f}"),
                    KeyValue(key="tpdo3_hz", value="" if hz is None else f"{hz:.1f}"),
                    KeyValue(key="tpdo3_rejected", value=str(t.supply_rejected)),
                ]
                if hz is not None and hz > 2.0 * want and worst == DiagnosticStatus.OK:
                    worst = DiagnosticStatus.WARN
            if t.alarm:
                kv.append(
                    # decode_emcy's key is 'name' ('text' never existed: H-P0-5 item 5)
                    KeyValue(key="alarm", value=f"0x{t.alarm.get('code', 0):04X} {t.alarm.get('name', '')}")
                )
                worst = DiagnosticStatus.ERROR
            for key, v in (mon.get(str(nid)) or {}).items():
                val = "" if v.get("value") is None else f"{v['value']}"
                kv.append(KeyValue(key=f"{key} [{v.get('unit', '')}]", value=val))
                lvl = v.get("state")
                if lvl == "trip":
                    worst = DiagnosticStatus.ERROR
                elif lvl == "warn" and worst == DiagnosticStatus.OK:
                    worst = DiagnosticStatus.WARN
            # H-P2-2 (WP-P8): staleness gaps bridged, rebaselines, and the 6064h/606Ch verdict
            wp, chk = self._positions.get(nid), self._checks.get(nid)
            kv += [
                KeyValue(key="odom_gaps_bridged", value=str(wp.gaps if wp else 0)),
                KeyValue(key="odom_rebaselines", value=str(wp.rebaselines if wp else 0)),
                KeyValue(key="feedback_check", value="off" if chk is None
                         else (f"implausible: {chk.reason}" if chk.implausible else "ok")),
                KeyValue(key="feedback_trips", value=str(chk.trips if chk else 0)),
            ]
            if chk is not None and chk.implausible and worst == DiagnosticStatus.OK:
                worst = DiagnosticStatus.WARN
            st.level = worst
            st.message = t.state if not t.alarm else "alarm"
            st.values = kv
            arr.status.append(st)
        bus = DiagnosticStatus(name="can/bus", hardware_id=config.CAN_CHANNEL, level=DiagnosticStatus.OK)
        bus.message = f"{link.state}"
        bus.values = [
            KeyValue(key="link_state", value=link.state),
            KeyValue(key="power_wanted", value=str(self._power[0])),
            KeyValue(key="power_reason", value=self._power[1]),
            KeyValue(key="fault_reason", value=link.fault_reason or ""),
            KeyValue(key="fault_code", value=link.reported_fault()[0]),
            KeyValue(key="monitor_reads", value=str(self._bus_stats["monitor_reads"])),
            KeyValue(key="sdo_timeouts", value=str(self._bus_stats["sdo_timeouts"])),
            KeyValue(key="require_supervisor", value=str(self._gate.require_supervisor)),
            KeyValue(key="feedback_hz", value=f"{1000.0 / self.feedback_ms:.0f}"),
            KeyValue(key="supply_pdo_ms", value=str(link.supply_pdo_ms)),
            KeyValue(key="pc_loss_ms", value=str(self.pc_loss_ms)),
            KeyValue(key="setpoint_gate", value=self._gate_reason or "open"),
            KeyValue(key="nonfinite_cmds", value=str(self._bad_cmds)),
            KeyValue(key="stop_unconfirmed", value="; ".join(link.stop_unconfirmed)),
            KeyValue(key="heartbeat_withheld", value=str(link.heartbeat_withheld)),
            # WP-B2: what the bus thread absorbed instead of dying
            KeyValue(key="tx_errors", value=str(getattr(getattr(self, "_tx", None), "errors", 0))),
            KeyValue(key="last_tx_error", value=getattr(getattr(self, "_tx", None), "last_error", "")),
            KeyValue(key="error_frames", value=str(link.router.error_frames)),
            KeyValue(key="decode_errors", value=str(sum(link.router.decode_errors.values()))),
            KeyValue(key="idle_errors", value=str(link.idle_errors)),
            KeyValue(key="last_idle_error", value=link.last_idle_error),
            KeyValue(key="mls_errors", value=str(getattr(self, "_mls_errors", 0))),
            KeyValue(key="loop_max_ms", value=f"{1000.0 * getattr(self, '_loop_max_s', 0.0):.1f}"),
            KeyValue(key="loop_overruns", value=str(getattr(self, "_loop_overruns", 0))),
            # WP-B1 d: MLS SDOs deferred to the next slot (IMU and track both wanted one), and
            # the most any slot carried (1 is the bound).
            KeyValue(key="sensor_sdo_deferred", value=str(link.sensor_token.refusals)),
            KeyValue(key="sensor_sdo_max_per_slot", value=str(link.sensor_token.max_reads)),
            KeyValue(key="tx_dropped",
                     value=_sysfs_count(f"/sys/class/net/{config.CAN_CHANNEL}/statistics/tx_dropped")),
            KeyValue(key="cleanup_failures", value="; ".join(link.cleanup_failures)),
            KeyValue(key="pp_state", value=self._pp.state),
            KeyValue(key="pp_in_mode", value=str(link.in_pp)),
            KeyValue(
                key="pp_last",
                value=f"{self._pp.last.run_id} {self._pp.last.outcome}: {self._pp.last.reason}"
                if self._pp.last
                else "",
            ),
        ]
        arr.status.append(bus)
        if imu is not None:
            im = DiagnosticStatus(name="imu/mls", hardware_id="node 10", level=DiagnosticStatus.OK)
            im.message = imu.mode
            im.values = [
                KeyValue(key="mode", value=imu.mode),
                KeyValue(key="samples", value=str(imu.samples)),
                KeyValue(key="misses", value=str(imu.misses)),
                KeyValue(key="backoffs", value=str(imu.backoffs)),  # WP-B1 d: 3 of the last 10
                KeyValue(key="rejected", value=str(imu.rejected)),
                KeyValue(key="last_reject", value=imu.last_reject),
                KeyValue(key="restarts", value=str(imu.restarts)),
                KeyValue(key="gyro_sign", value=str(self.get_parameter("gyro_sign").value)),
                # WP-E7: a repeated sensor stamp (no SDO sample published until it advances)
                KeyValue(key="frozen", value=str(bool(getattr(imu, "frozen", False)))),
                KeyValue(key="frozen_events", value=str(imu.tracker.frozen_events)),
                KeyValue(key="frozen_drops", value=str(getattr(imu, "frozen_drops", 0))),
                # WP-C5: the bias and plausibility chain that was imu_bias_node
                KeyValue(key="bias_deg_s", value="" if self._gyro.est.bias is None
                         else f"{self._gyro.est.bias * 57.2958:+.4f}"),
                KeyValue(key="bias_windows", value=str(self._gyro.est.windows)),
                KeyValue(key="bias_rejected", value=str(self._gyro.est.rejected)),
                KeyValue(key="nonfinite", value=str(self._gyro.est.nonfinite)),
                KeyValue(key="gyro_check", value="withholds" if self._gyro.withhold else "logs only"),
                KeyValue(key="suspect", value=self._gyro.check.reason if self._gyro.suspect else ""),
                KeyValue(key="withheld", value=str(self._gyro.withheld)),
            ]
            if link.sensor_paused:  # H-P1-7: no IMU SDO while a fault stop is owed
                im.level, im.message = DiagnosticStatus.WARN, "paused: drive fault"
            elif getattr(imu, "frozen", False):
                im.level, im.message = DiagnosticStatus.WARN, f"{imu.mode}: sensor stamp frozen"
            elif self._gyro.est.bias is None:
                im.message = f"{imu.mode}: not calibrated (/imu/data waits for the vehicle to stand still)"
            arr.status.append(im)
        if self._track is None:
            self._safe_publish(self._pub_diag, arr)
            return
        temp = self._track.temp
        if temp is not None and temp["temp_c"] is not None:
            detail = f"{temp['temp_c']} degC, the sensor's range {temp['lo_c']}..{temp['hi_c']} degC"
            self._edge("temperature", ("MLS_TEMP", 1, detail) if temp["out"] else None)
        level, message, kv = self._track.diagnostic(time.monotonic())
        tr = DiagnosticStatus(name="mls/track", hardware_id=f"node {config.SENSOR_NODE}")
        levels = {ERROR: DiagnosticStatus.ERROR, WARN: DiagnosticStatus.WARN}
        tr.level = levels.get(level, DiagnosticStatus.OK)
        tr.message = message
        kv += [
            ("marker_events", str(self._markers.seq)),
            ("marker_generation", str(self._markers.generation)),
            ("marker_rejects", str(self._markers.rejects)),
            ("marker_aborts", str(self._markers.aborts)),
        ]
        tr.values = [KeyValue(key=k, value=v) for k, v in kv]
        arr.status.append(tr)
        self._safe_publish(self._pub_diag, arr)

    def _on_mls_event(self, ev: dict) -> None:
        """Bus thread: a magnetic-field event under a track (mls_track, E5 gate passed).
        History only (plan E1): one INFO event, never a standing alarm, never motion."""
        held = self._field_events.allow(ev["t_mono"])
        if held is None:
            return
        where = "LCP2 --" if ev["lcp2_mm"] is None else f"LCP2 {ev['lcp2_mm']:+d} mm"
        more = f"; +{held} more since the last report" if held else ""
        text = f"{ev['field_text']} ({where}, track level {ev['track_level']}/7{more})"
        self.event(0, "MLS_FIELD_WEAK", text)

    def _publish_track(self, s: TrackSample) -> None:
        r = s.reading
        m = LineTrack()
        m.stamp = self.get_clock().now().to_msg()
        # stamp is publish time; t_mono is when the frame was DECODED. In SDO
        # mode those differ by up to a poll period, and a consumer looking only
        # at stamp cannot tell. The follower gates on this, so it is computed
        # here rather than inferred downstream.
        m.sample_age_s = max(0.0, time.monotonic() - s.t_mono)
        self._track_seq = (self._track_seq + 1) & 0xFFFFFFFF
        m.seq = self._track_seq
        m.lcp_mm = [max(-32768, min(32767, int(p))) for p in s.lcp_mm]
        m.valid = [(i + 1) in r["valid"] for i in range(3)]
        m.nlcp = int(r["nlcp"])
        m.nlcp_label = r["nlcp_label"]
        st = r["status"]
        m.line_good, m.track_level, m.polarity = st["line_good"], int(st["track_level"]), st["polarity"]
        m.event_flag = st["event_flag"]
        m.marker, m.marker_intro = int(r["marker"]["code"]), r["marker"]["intro"]
        m.source = s.source
        self._safe_publish(self._pub_track, m)
        self._marker_sample(s)
        now = time.monotonic()
        if self._track_ui.due(now):
            self._safe_publish(self._pub_track_ui, m)

    def _marker_sample(self, s: TrackSample) -> None:
        """Bus thread, every decoded MLS sample: the detector, and one message per marker."""
        track = getattr(self, "_track", None)
        if track is None:
            return  # still inside start(): its snapshot sample predates any check
        if track.start_count != self._marker_gen_seen:
            self._marker_gen_seen = track.start_count
            self._markers.new_generation()
        ev = self._markers.feed(s.t_mono, s.reading, s.source, track.markers_ok)
        if ev is None:
            return
        m = self._marker_msg(track, heartbeat=False)
        m.seq, m.code, m.raw, m.direction = ev.seq, ev.code, ev.raw, ev.direction
        m.lcp2_mm = max(-32768, min(32767, ev.lcp2_mm))
        m.nlcp, m.line_good = ev.nlcp, ev.line_good
        self._safe_publish(self._pub_marker, m)

    def _marker_msg(self, track, heartbeat: bool) -> MarkerEvent:
        m = MarkerEvent()
        m.stamp = self.get_clock().now().to_msg()
        m.heartbeat = heartbeat
        m.generation = self._markers.generation
        m.seq = self._markers.seq
        m.markers_ok = bool(track is not None and track.markers_ok)
        m.status = track.marker_status_text() if track is not None else "no sensor"
        m.rejects, m.aborts = self._markers.rejects, self._markers.aborts
        if hasattr(m, "gaps"):  # amr_interfaces not rebuilt yet: publish without it (WP-E8)
            m.gaps = int(track.tpdo_gaps) if track is not None else 0
        return m

    def _marker_heartbeat(self) -> None:
        """1 Hz: the marker stream's status, so "no marker passed" differs from "no stream".
        Executor thread; reads counters the bus thread writes (ints, a stale read is harmless)."""
        self._safe_publish(self._pub_marker, self._marker_msg(getattr(self, "_track", None), heartbeat=True))

    def _imu_msg(self, stamp, wz: float) -> Imu:
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = self.imu_frame
        m.orientation_covariance = self._imu_orient_cov
        m.angular_velocity.z = wz
        m.angular_velocity_covariance = self._imu_wz_cov
        m.linear_acceleration_covariance = self._imu_orient_cov
        return m

    def _publish_imu(self, s: ImuSample) -> None:
        """Bus thread, every accepted gyro sample: /imu/data with the bias removed (WP-C5, was
        imu_bias_node), /imu/data_raw only while something subscribes to it."""
        self._imu_t = s.t_mono
        stamp = self.get_clock().now().to_msg()
        if self._subs.get("raw"):
            self._safe_publish(self._pub_imu, self._imu_msg(stamp, s.wz_rad_s))
        wz = self._gyro.sample(s.t_mono, s.wz_rad_s)
        if self._gyro.logs:
            self._gyro_logs()
        if wz is not None:
            self._safe_publish(self._pub_imu_data, self._imu_msg(stamp, wz))

    def _gyro_logs(self) -> None:
        log = self.get_logger()
        for level, text in self._gyro.drain():
            {"error": log.error, "warn": log.warn}.get(level, log.info)(text)


def main(args=None) -> None:
    run(DriveNode, args, before_destroy=lambda n: n.stop())  # disarms on the bus thread first


if __name__ == "__main__":
    main()
