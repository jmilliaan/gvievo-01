"""CANopen side of the drive node (T9): PDO layout, unit scaling, the CiA-402
arm/disarm sequence and the drive-side response to losing the PC.

No rclpy here. Everything that touches the bus goes through an injected
`bus` (python-can) so the sequences can be asserted without hardware, and every
write goes through drivers/canbus/guard.py, the same deny-list canworker used.
The SDO helpers, RPDO1 packing and the CiA-402 constants are the repo's own
(agv_core.drivers.canbus).

Units (spec §3.2, reconciliation D-1/D-2): 60FFh and 606Ch are signed MOTOR
r/min; 6064h is motor-side encoder counts (608Fh counts per 6091h-geared
revolution). ROS speaks WHEEL rad/s. The gearbox ratio and the profile's
invert flags are applied exactly once, here.

PDO layout (spec §3.2: statusword + velocity + position do not fit one frame):

    RPDO1  0x200+n  6040h controlword u16 | 60FFh target velocity i32   (PC -> drive, 50 Hz)
    TPDO1  0x180+n  6041h statusword  u16 | 606Ch velocity actual i32   (drive -> PC, event timer)
    TPDO2  0x280+n  6064h position    i32 | 1001h error register u8 | 6077h torque actual i16
                                                                        (drive -> PC, event timer)
    TPDO3  0x380+n  40A4h supply V    i16 | 409Bh supply current i32     (profile can.supply_pdo_ms)

TPDO3 (2026-12-17, supply-tpdo3-plan.md) is diagnostics only; its layout lives in
agv_core.drivers.canbus.supply_pdo. can.supply_pdo_ms 0 disables it at every prepare(). Its
setup is NON-FATAL: a drive that refuses the mapping still arms, and its supply values then come
from the slow SDO monitor as before.

6077h (2026-12-03) is a read-only diagnostic in 0.1 % of rated torque, for the trip
log. It rides TPDO2 (7 of 8 bytes) rather than a TPDO3 of its own: same frame count,
+16 bits per drive per period on a 125 kbit/s bus. Nothing gates or decides on it.

TPDOs are transmission type 255 with an event timer, so the drive pushes them
at a fixed period whether or not the value changed, and an inhibit time equal
to that period so a changing value cannot push them faster.

PC-loss response (spec §3.3): the drive is told to CONSUME a heartbeat that
this process produces (1016h = PC node id + timeout). If the PC dies, the
drive raises 8130h (heartbeat error) and applies its fault reaction (605Eh,
default 2 = quick-stop ramp), independent of anything on the PC. Clearing that
alarm is an operator act (40C0h is on the deny-list), which is the intended
behaviour: a vehicle that stopped because its controller died is not restarted
by the controller coming back.
"""

from __future__ import annotations

import errno
import math
import struct
import time
from dataclasses import dataclass, field

import can
from agv_core import kinematics  # noqa: E402
from agv_core.drivers.canbus import (
    guard,  # repo module
    rpdo,  # noqa: E402
    supply_pdo,
)
from agv_core.drivers.canbus.alarms import decode_emcy, decode_nmt  # noqa: E402
from agv_core.drivers.canbus.cia301 import (  # noqa: E402
    COB_DISABLED,
    HEARTBEAT_COB_BASE,
    TPDO1_COB_BASE,
    TPDO1_COMM,
    TPDO1_MAP,
    TPDO2_COB_BASE,
    TPDO2_COMM,
    TPDO2_MAP,
    TPDO3_COB_BASE,
    TRANSMISSION_ASYNC,
)
from agv_core.drivers.canbus.cia301 import NMT_STATE_OPERATIONAL as NMT_OPERATIONAL  # noqa: E402
from agv_core.drivers.canbus.cia402 import (  # noqa: E402
    CW_DISABLE_VOLTAGE,
    CW_OPERATION_ENABLED,
    CW_SHUTDOWN,
    ENABLE_SEQUENCE,
    MODE_PV,
    SW_FAULT,
    SW_SPEED_IS_ZERO,
    decode_state,
    is_operation_enabled,
    preflight_report,
)
from agv_core.drivers.canbus.sdo import sdo_read, sdo_write, u32  # noqa: E402

from amr_base import drive_state, pp
from amr_base.diff_drive import RAD_S_PER_RPM, WheelScale  # noqa: F401 - re-exported

# ---------------------------------------------------------------- PDO layout

MAP_STATUSWORD = (0x6041 << 16) | 0x0010
MAP_VELOCITY_ACTUAL = (0x606C << 16) | 0x0020
MAP_POSITION_ACTUAL = (0x6064 << 16) | 0x0020
MAP_ERROR_REGISTER = (0x1001 << 16) | 0x0008
MAP_TORQUE_ACTUAL = (0x6077 << 16) | 0x0010

TPDO1_ENTRIES = (MAP_STATUSWORD, MAP_VELOCITY_ACTUAL)
# Recovery if a drive refuses 6077h (the link then does not arm): drop MAP_TORQUE_ACTUAL here.
# decode_tpdo2 still reads the 5-byte frame, and the logs show torque as null.
TPDO2_ENTRIES = (MAP_POSITION_ACTUAL, MAP_ERROR_REGISTER, MAP_TORQUE_ACTUAL)

_TPDO1 = struct.Struct("<Hi")  # statusword, velocity r/min
_TPDO2 = struct.Struct("<iB")  # position counts, error register
_TORQUE = struct.Struct("<h")  # 6077h after them, 0.1 % of rated


def tpdo_configuration_steps(node: int, period_ms: int) -> list[tuple[int, int, int, int, str]]:
    """The SDO writes that put statusword+velocity on TPDO1 and position+error+torque on TPDO2.

    Same disable → remap → enable ordering rpdo.configuration_steps uses (BLV-R
    manual §4.7.1). Returned as data so it can be checked against the deny-list
    and asserted in tests before a frame is sent.
    """
    if not 1 <= period_ms <= 65535:
        raise ValueError(f"TPDO event timer {period_ms} ms out of range 1..65535")
    steps = []
    for comm, mapping, cob_base, entries, label in (
        (TPDO1_COMM, TPDO1_MAP, TPDO1_COB_BASE, TPDO1_ENTRIES, "TPDO1"),
        (TPDO2_COMM, TPDO2_MAP, TPDO2_COB_BASE, TPDO2_ENTRIES, "TPDO2"),
    ):
        cob = cob_base + node
        steps.append((comm, 1, COB_DISABLED | cob, 4, f"disable {label} before remapping"))
        steps.append((mapping, 0, 0, 1, f"{label}: clear the mapping entry count"))
        for i, entry in enumerate(entries, start=1):
            steps.append((mapping, i, entry, 4, f"{label}: map {entry >> 16:04X}h ({entry & 0xFF} bit)"))
        steps.append((mapping, 0, len(entries), 1, f"{label}: {len(entries)} mapped objects"))
        steps.append((comm, 2, TRANSMISSION_ASYNC, 1, f"{label}: transmission type 255 (event)"))
        # Inhibit = period: type 255 also transmits on every VALUE CHANGE, and a
        # servo-locked position counter dithering by one count fired TPDO2 on
        # every drive cycle (~1200 f/s measured 2026-09-16, 3x the budget).
        steps.append((comm, 3, period_ms * 10, 2, f"{label}: inhibit time {period_ms} ms"))
        steps.append((comm, 5, period_ms, 2, f"{label}: event timer {period_ms} ms"))
        steps.append((comm, 1, cob, 4, f"enable {label} on 0x{cob:03X}"))
    rpdo.check_steps(steps)
    return steps


def decode_tpdo1(data: bytes) -> tuple[int, int]:
    """TPDO1 payload -> (statusword, velocity actual r/min)."""
    if len(data) < _TPDO1.size:
        raise ValueError(f"TPDO1 payload is {_TPDO1.size} bytes, got {len(data)}")
    return _TPDO1.unpack_from(bytes(data), 0)


def decode_tpdo2(data: bytes) -> tuple[int, int, int | None]:
    """TPDO2 payload -> (position actual counts, error register, torque 0.1 % or None).

    A 5-byte frame (the mapping before 6077h) gives torque None: odometry never waits on it."""
    data = bytes(data)
    if len(data) < _TPDO2.size:
        raise ValueError(f"TPDO2 payload is {_TPDO2.size} bytes, got {len(data)}")
    pos, err = _TPDO2.unpack_from(data, 0)
    torque = _TORQUE.unpack_from(data, _TPDO2.size)[0] if len(data) >= _TPDO2.size + _TORQUE.size else None
    return pos, err, torque


def heartbeat_consumer_value(producer_node: int, timeout_ms: int) -> int:
    """1016h:01 = producer node id in bits 16..23, timeout in ms in bits 0..15."""
    if not 1 <= producer_node <= 127:
        raise ValueError(f"producer node id {producer_node} not in 1..127")
    if not 0 <= timeout_ms <= 0xFFFF:
        raise ValueError(f"consumer heartbeat {timeout_ms} ms out of range")
    return (producer_node << 16) | timeout_ms


def pc_heartbeat_message(pc_node: int) -> can.Message:
    """The heartbeat this process produces so the drives can miss it."""
    return can.Message(
        arbitration_id=HEARTBEAT_COB_BASE + pc_node, data=[NMT_OPERATIONAL], is_extended_id=False
    )


def unwrap_i32(prev: int, new: int) -> int:
    """Signed delta between two INT32 counter readings, wrap-safe."""
    return kinematics.counts_delta(new, prev)


class WheelPosition:
    """Continuous wheel angle from the wrapping INT32 6064h counter (R06).

    Absolute counts / scale would turn the signed 32-bit rollover (about 2 000
    wheel turns at 1 080 000 counts per turn) into kilometres of travel. This
    accumulates wrap-safe count deltas instead, and only between two VALID
    samples under the same arm epoch and scale: an invalid sample, a re-arm or
    a scale change drops the baseline, and the next valid sample becomes the new
    one without moving the output. A discontinuity costs at most the motion
    since the last valid sample; it never shows up as displacement.

    Staleness bridge (H-P2-2, unified plan WP-P8, 2026-11-16): with `max_rpm` set, a sample
    invalid ONLY because it was late (`stale_only`: link up, scale known, no fault) keeps the
    baseline, and the next valid sample adds the whole gap's delta - if the epoch and scale are
    the same, the gap is under `max_gap_s`, and |delta| <= max_rpm * gap * counts per motor rev
    / 60 * MARGIN (no faster than the motor can turn). Otherwise it is a rebaseline, as before.
    `gaps` counts bridged gaps, `rebaselines` the valid samples that started a new baseline after
    one existed. `step` / `step_dt` are what the last update added and over how long (the
    odometry integrates them, drive_node's wheel_odom); `joined` says it added anything at all.
    """

    MARGIN = 1.2

    def __init__(self, max_rpm: float | None = None, max_gap_s: float = 0.5) -> None:
        self.rad = 0.0
        self.max_rpm, self.max_gap_s = max_rpm, max_gap_s
        self.gaps = 0
        self.rebaselines = 0
        self.joined = False
        self.step = 0.0
        self.step_dt: float | None = None
        self._raw: int | None = None
        self._key = None
        self._t: float | None = None  # time of the last valid sample
        self._held = False  # stale samples since it: bridge or rebaseline at the next valid one
        self._had = False  # a baseline existed once

    def update(self, raw: int | None, valid: bool, scale: WheelScale | None, left: bool, epoch: int,
               t: float | None = None, stale_only: bool = False) -> float:
        self.joined, self.step, self.step_dt = False, 0.0, None
        if not valid or raw is None or scale is None or not scale.counts_per_wheel_rev:
            if stale_only and self.max_rpm and self._raw is not None and t is not None:
                self._held = True  # late, not wrong: keep the baseline
            else:
                self._raw, self._held = None, False
            return self.rad
        key = (epoch, scale)
        if self._raw is not None and key == self._key:
            d = unwrap_i32(self._raw, raw)
            ok = True
            if self._held:
                gap = None if (t is None or self._t is None) else t - self._t
                cpm = scale.counts_per_wheel_rev / scale.gear_ratio  # counts per motor rev
                ok = gap is not None and 0.0 <= gap < self.max_gap_s \
                    and abs(d) <= self.max_rpm * gap * cpm / 60.0 * self.MARGIN
                if ok:
                    self.gaps += 1
            if ok:
                self.step = scale.wheel_rad(d, left)
                self.rad += self.step
                self.joined = True
                self.step_dt = None if (t is None or self._t is None) else t - self._t
            else:
                self.rebaselines += 1
        elif self._had:
            self.rebaselines += 1
        self._raw, self._key, self._t, self._held, self._had = raw, key, t, False, True
        return self.rad


# ---------------------------------------------------------------- scaling

def counts_per_wheel_rev(read, nodes, gear_ratio: float) -> float | None:
    """Port of canworker._read_encoder_scale: 608Fh counts per motor rev × gear.

    `read(node, index, sub)` returns an unsigned int or None. Refuses (None)
    when the two drives disagree or 6091h shows a gear the profile does not,
    because a position scale guessed wrong is odometry that is wrong by 30×.
    """
    scales = set()
    for nid in nodes:
        inc, revs = read(nid, 0x608F, 1), read(nid, 0x608F, 2)
        gm, gs = read(nid, 0x6091, 1), read(nid, 0x6091, 2)
        if not (inc and revs and gm and gs):
            return None
        drive_gear = gm / gs
        if not (abs(drive_gear - 1.0) < 1e-9 or abs(drive_gear - gear_ratio) < 1e-9):
            return None
        scales.add(inc / revs * gear_ratio)
    return scales.pop() if len(scales) == 1 else None


# ---------------------------------------------------------------- TX health

# A full TX queue (slcan/USB backlog) or a busy socket: the frame was not sent, the bus is
# still there. Anything else - ENODEV (adapter unplugged), ENETDOWN - is the bus gone.
TRANSIENT_TX_ERRNOS = (errno.ENOBUFS, errno.EAGAIN)
CanOperationError = can.CanOperationError  # for callers that do not import python-can


def transient_tx_error(e: BaseException) -> bool:
    return isinstance(e, can.CanOperationError) and getattr(e, "error_code", None) in TRANSIENT_TX_ERRNOS


class TxHealth:
    """Transient CAN TX failures on the bus thread (unified plan WP-B2). Pure, clock-fed.

    One failed send is counted, never retried: a dropped setpoint is replaced by the next
    tick's, and the PC heartbeat is never back-filled - if sends keep failing, the drives'
    1016h still trips, which is the point of it. Failures lasting longer than the driver
    timeout fault the link (CAN_TX_FAILED) once; a tick whose sends all went out clears it.
    """

    def __init__(self) -> None:
        self.errors = 0
        self.last_error = ""
        self.since: float | None = None

    def fail(self, now: float, e: BaseException) -> None:
        self.errors += 1
        self.last_error = str(e)
        if self.since is None:
            self.since = now

    def ok(self) -> None:
        self.since = None

    def failing_for(self, now: float) -> float:
        return 0.0 if self.since is None else now - self.since


# ---------------------------------------------------------------- sensor slots


class SensorToken:
    """One line-sensor (MLS) SDO per bus slot, shared by MlsTrack and MlsImu (unified plan WP-B1 d).

    A slot is one bus-loop iteration, or one drive SDO inside a blocking drive sequence:
    DriveLink.idle() opens it. take(who) hands out the slot's one token. A reader refused in the
    last slot goes first in this one, so two readers both polling by SDO take turns instead of
    one starving the other. A refusal is not a miss: the reader tries again next slot. Pure.
    """

    def __init__(self) -> None:
        self._taken = None
        self._first = None  # refused in the last slot: has this one first
        self._refused = None
        self.slots = 0
        self.refusals = 0
        self.reads = 0  # sensor SDOs issued in this slot
        self.max_reads = 0  # the most any slot carried: 1 is the bound

    def new_slot(self) -> None:
        self.slots += 1
        self._first, self._refused, self._taken, self.reads = self._refused, None, None, 0

    def take(self, who: str) -> bool:
        if self._taken is None and self._first in (None, who):
            self._taken = who
            return True
        self.refusals += 1
        if self._refused is None:
            self._refused = who
        return False

    def spent(self) -> None:
        self.reads += 1
        self.max_reads = max(self.max_reads, self.reads)


# ---------------------------------------------------------------- router


class Router:
    """Bus wrapper that hands UNSOLICITED frames to decoders before the SDO
    helpers can discard them (the canworker.TpdoTap shape).

    sdo_read/sdo_write drain and filter on 0x580+node, so any pushed frame not
    routed here is lost while a transfer is in flight. Handlers run on the bus
    thread and must never raise; an exception is swallowed so an SDO transfer
    in progress is not broken by a decoder bug.

    Error and remote (RTR) frames are dropped before routing and counted, and a route
    is keyed by (COB-ID, extended): python-can can hand up an error frame whose id is
    0x081/0x082, which would otherwise reach nodes 1 and 2's EMCY decoders, and an
    extended 29-bit frame must never alias an 11-bit CANopen COB-ID (unified plan WP-B6).
    """

    def __init__(self, bus):
        self._bus = bus
        self._route: dict[tuple[int, bool], callable] = {}
        self.error_frames = 0
        self.remote_frames = 0
        self.decode_errors: dict[int, int] = {}  # per COB-ID: a decoder raised (WP-B2)

    def add(self, cob_id: int, handler, extended: bool = False) -> None:
        self._route[(cob_id, bool(extended))] = handler

    def send(self, msg) -> None:
        self._bus.send(msg)

    def recv(self, timeout=None):
        deadline = None if timeout is None else time.perf_counter() + timeout
        while True:
            remaining = None if deadline is None else max(0.0, deadline - time.perf_counter())
            m = self._bus.recv(timeout=remaining)
            if m is None:
                return None
            if getattr(m, "is_error_frame", False) or getattr(m, "is_remote_frame", False):
                if getattr(m, "is_error_frame", False):
                    self.error_frames += 1
                else:
                    self.remote_frames += 1
                if deadline is not None and time.perf_counter() >= deadline:
                    return None
                continue
            h = self._route.get((m.arbitration_id, bool(getattr(m, "is_extended_id", False))))
            if h is None:
                return m
            try:
                h(m)
            except Exception:  # noqa: BLE001 - see class docstring; counted, not raised
                self.decode_errors[m.arbitration_id] = self.decode_errors.get(m.arbitration_id, 0) + 1
            if deadline is not None and time.perf_counter() >= deadline:
                return None

    def pump(self, seconds: float) -> None:
        """Route everything that arrives for `seconds`; SDO replies to nobody are dropped."""
        end = time.perf_counter() + seconds
        while True:
            left = end - time.perf_counter()
            if left <= 0:
                return
            if self.recv(timeout=left) is None:
                return

    def shutdown(self) -> None:
        self._bus.shutdown()


# ---------------------------------------------------------------- drive link

DISARMED, STANDBY, ARMED, FAULT = "disarmed", "standby", "armed", "fault"
BOOT_UP = 0x00  # the NMT boot-up frame's one data byte (CiA 301; BLV-R manual 4.3)
HISTORY_ENTRIES = 10  # 1003h holds up to ten on the BLV-R


def alarm_code_text(code: int | None) -> str:
    """A 16-bit CANopen error code (603Fh, a 1003h entry, an EMCY) -> "FF81h Network bus error"."""
    if code is None:
        return "unread"
    if code == 0:
        return "none"
    return f"{code:04X}h {decode_emcy(struct.pack('<H', code & 0xFFFF))['name']}"


def history_text(h: dict | None) -> str:
    """One drive's alarm history as preflight() read it (WP-B4): 603Fh, the newest entry of
    the drive's NON-volatile history (it survives the power cycle that cleared it), and 1003h,
    the volatile CiA 301 list (newest first, gone at power-off)."""
    if h is None:
        return "alarm history not read"
    last, errors = alarm_code_text(h.get("603F")), errors_text(h.get("1003"))
    return f"last alarm 603Fh {last}; error history 1003h {errors}"


def errors_text(errors: list | None) -> str:
    """1003h entries (u32: the low word is the error code, the high word unused) -> text."""
    if errors is None:
        return "unread"
    return ", ".join(alarm_code_text(e & 0xFFFF) for e in errors) or "empty"


@dataclass
class DriveTelemetry:
    statusword: int | None = None
    rpm: int | None = None
    position: int | None = None
    error_register: int | None = None
    torque: int | None = None  # 6077h, 0.1 % of rated; None on a frame without it
    supply_v: float | None = None  # TPDO3 40A4h, volts; None = no TPDO3 yet
    supply_a: float | None = None  # TPDO3 409Bh, amps; below 0 = into the battery bus
    t_supply: float | None = None  # monotonic receive time of the last TPDO3
    supply_frames: int = 0  # TPDO3 frames received (the rate check in diagnostics)
    supply_rejected: int = 0  # TPDO3 frames too short to decode
    t_status: float | None = None  # monotonic receive time of the last TPDO1
    t_position: float | None = None  # ... TPDO2
    t_alive: float | None = None  # any frame or SDO reply from this node
    nmt: str | None = None
    alarm: dict | None = None
    t_boot: float | None = None  # monotonic time of the last boot-up frame (0x700+n, data 0x00)

    @property
    def state(self) -> str:
        return "-" if self.statusword is None else decode_state(self.statusword)

    @property
    def operation_enabled(self) -> bool | None:
        if self.statusword is None:
            return None
        return is_operation_enabled(self.statusword)

    @property
    def faulted(self) -> bool:
        return bool(self.statusword is not None and self.statusword & SW_FAULT) or bool(self.error_register)


@dataclass
class DriveLink:
    """Owns the two BLV-R drives over one Router. Blocking, bus-thread only.

    State: DISARMED (drives de-energised and pre-operational, or not yet touched),
    STANDBY (NMT operational, PDOs mapped, 1016h set, power stage OFF: the TPDOs
    keep flowing so wheel counts stay measured, and no RPDO is sent - it carries
    controlword 0x0F, which would enable a drive), ARMED (both in Operation
    enabled, RPDO1 live), FAULT (a drive faulted or fell silent while linked;
    cleared only by disarm()).

        prepare()  DISARMED -> STANDBY   NMT, PDO mapping, 1016h, pv, scale
        engage()   STANDBY  -> ARMED     Shutdown / Switch on / Enable operation
        release()  ARMED    -> STANDBY   zero, wait for standstill, Shutdown
        disarm()   any      -> DISARMED  the full teardown, as before
        arm()      prepare() + engage(), for the bench and the tests

    Every transition that can fail part-way rolls back to a known state:
    prepare() de-energises BOTH drives on any error, engage() puts both back in
    Shutdown, and a release() that cannot finish latches FAULT.
    """

    router: Router
    nodes: dict[int, str]
    ramp: dict  # {"accel": rpm/s, "decel": rpm/s}
    log: callable = print
    state: str = DISARMED
    preflight_statusword: dict = field(default_factory=dict)  # node -> as last read by preflight()
    # node -> {"603F": code, "1003": [entries]} as last read by preflight() (WP-B4); None = unread
    preflight_history: dict = field(default_factory=dict)
    preflight_faulted: list = field(default_factory=list)  # nodes preflight found in fault
    fault_reason: str | None = None
    fault_code: str | None = None  # the catalogue code of the latched FAULT (decide's, WP-B4)
    telemetry: dict[int, DriveTelemetry] = field(default_factory=dict)
    scale: WheelScale | None = None
    applied: tuple[int, int] | None = None
    pc_guard_nodes: set = field(default_factory=set)  # 1016h written on these; cleared on disarm
    heartbeat_ms: int = 0  # 1017h last asked for (enable_heartbeat); prepare() writes it again
    # TPDO3 supply V/A period (profile can.supply_pdo_ms); 0 = off, disabled at every prepare().
    supply_pdo_ms: int = 0
    supply_pdo_nodes: set = field(default_factory=set)  # nodes whose TPDO3 setup succeeded
    idle_errors: int = 0  # the idle hook (IMU poll) raised; counted, never re-raised (WP-B2)
    last_idle_error: str = ""
    # PC heartbeat kept alive INSIDE blocking arm/disarm transactions (R05): the
    # loop cannot produce it while an SDO sequence or the speed-zero wait runs.
    pc_node: int | None = None
    pc_heartbeat_s: float = 0.1
    heartbeat_withheld: bool = False  # R04 fallback: let the drives' 1016h trip
    # Bus-thread work kept running between the SDOs of a blocking sequence, like the PC
    # heartbeat (2026-10-09: the MLS IMU poll; a 0.35 s engage starved it and localisation
    # went LOST at Start). Runs from read()/write() only - never from _raw_write, so it
    # never sits in front of a stop or teardown write - and not in FAULT while a stop is owed
    # (sensor_paused). Must not block long.
    idle_hook: callable = None
    _in_idle: bool = False
    sensor_token: SensorToken = field(default_factory=SensorToken)  # WP-B1 d, opened by idle()
    cleanup_owed: bool = False  # arm touched the drives; a disarm has not fully undone it
    cleanup_failures: list = field(default_factory=list)
    arm_epoch: int = 0  # bumped by every prepare; WheelPosition rebaselines on it
    # A power stage may be on: set before the first enable write, cleared once Shutdown is
    # acknowledged. A zero RPDO carries 0x0F, so it is sent only while this is set.
    energised: bool = False
    t_armed: float | None = None
    # R04: nodes a fault-stop zero has not reached yet, and the retry/confirm budget.
    stop_pending: set = field(default_factory=set)
    stop_unconfirmed: list = field(default_factory=list)
    t_fault: float | None = None
    _stop_tries: int = 0
    _t_hb: float = 0.0
    # The drives may be in pp (6060h = 1). In pp, statusword bit 12 is "set-point
    # acknowledge", NOT "speed is zero", and an RPDO without Halt lets a halted move
    # RESUME towards its target - so every stop frame and standstill test differs.
    in_pp: bool = False

    STOP_RETRIES = 5  # extra loop ticks a failed zero send is retried
    STOP_CONFIRM_S = 3.0  # decel 3200 rpm/s from 4000 r/min is 1.25 s

    @property
    def pc_guard_set(self) -> bool:
        return bool(self.pc_guard_nodes)

    @property
    def sensor_paused(self) -> bool:
        """The idle hook (the IMU poll) is held off in FAULT while a fault-stop zero is still
        owed or its standstill is unconfirmed (H-P1-7, WP-E7, 2026-11-16): nothing but the stop
        work on the bus then. It resumes in FAULT once both are empty (was: never in FAULT, so a
        drive fault also took the gyro, and with it the EKF's yaw rate, until the Recover)."""
        return self.state == FAULT and bool(self.stop_pending or self.stop_unconfirmed)

    @property
    def stop_controlword(self) -> int:
        """What a zero/stop RPDO carries: Halt while in pp (a plain 0x0F would let a
        halted pp move continue), plain Operation enabled in pv."""
        return pp.CW_HALTED if self.in_pp else CW_OPERATION_ENABLED

    def _standstill_status(self, t: DriveTelemetry) -> bool:
        """Positive standstill from a TPDO1: 606Ch = 0 in pp, the speed-zero bit in pv."""
        if self.in_pp:
            return t.rpm == 0
        return bool(t.statusword & SW_SPEED_IS_ZERO)

    def _standstill_sdo(self, nid: int) -> bool | None:
        """True at standstill, False still turning, None no answer (a dead node)."""
        if self.in_pp:
            v = self.read(nid, 0x606C, timeout=0.2)
            return None if v is None else v == 0
        sw = self.read(nid, 0x6041, timeout=0.2)
        return None if sw is None else bool(sw & SW_SPEED_IS_ZERO)

    def __post_init__(self):
        for nid in self.nodes:
            self.telemetry[nid] = DriveTelemetry()
            self.router.add(TPDO1_COB_BASE + nid, self._make_tpdo1(nid))
            self.router.add(TPDO2_COB_BASE + nid, self._make_tpdo2(nid))
            self.router.add(TPDO3_COB_BASE + nid, self._make_tpdo3(nid))
            self.router.add(0x080 + nid, self._make_emcy(nid))
            self.router.add(HEARTBEAT_COB_BASE + nid, self._make_heartbeat(nid))

    # -- pushed frames (bus thread, inside recv) --

    def _make_tpdo1(self, nid):
        def on(m):
            sw, rpm = decode_tpdo1(m.data)
            t = self.telemetry[nid]
            t.statusword, t.rpm = sw & 0xFFFF, rpm
            t.t_status = t.t_alive = time.monotonic()

        return on

    def _make_tpdo2(self, nid):
        def on(m):
            pos, err, torque = decode_tpdo2(m.data)
            t = self.telemetry[nid]
            t.position, t.error_register, t.torque = pos, err, torque
            t.t_position = t.t_alive = time.monotonic()

        return on

    def _make_tpdo3(self, nid):
        def on(m):
            t = self.telemetry[nid]
            try:
                t.supply_v, t.supply_a = supply_pdo.decode(m.data)
            except ValueError:
                t.supply_rejected += 1
                return
            t.supply_frames += 1
            t.t_supply = t.t_alive = time.monotonic()

        return on

    def _make_emcy(self, nid):
        def on(m):
            a = decode_emcy(bytes(m.data))
            t = self.telemetry[nid]
            t.t_alive = time.monotonic()
            t.alarm = None if a["cleared"] else a
            label = self.nodes[nid]
            if a["cleared"]:
                self.log(f"node {nid} ({label}) alarms cleared")
            else:
                self.log(f"node {nid} ({label}) ALARM {a['hex']} - {a['name']}: {a['note']}")

        return on

    def _make_heartbeat(self, nid):
        def on(m):
            t = self.telemetry[nid]
            t.t_alive = time.monotonic()
            t.nmt = decode_nmt(m.data[0] if m.data else 0)
            if m.data and m.data[0] == BOOT_UP:
                # A drive that rebooted lost everything prepare() wrote, the 1016h guard
                # included (S-blvr-bootup-reboot-detect, WP-B4); decide() faults on it.
                t.t_boot = t.t_alive
                self.log(f"node {nid} ({self.nodes[nid]}) boot-up frame: the drive rebooted")

        return on

    # -- SDO (blocking) --

    def keepalive(self, strict: bool = False) -> None:
        """PC heartbeat if one is due. Same thread as every other frame, so no second CAN owner.

        The one cadence for the heartbeat (_t_hb), whether it is sent from the bus loop or
        from inside a blocking sequence. strict=True is the loop's call and re-raises a send
        error, so a dead bus ends the loop; inside a sequence the caller's own write reports it.
        """
        if self.pc_node is None or self.heartbeat_withheld:
            return
        if time.monotonic() - self._t_hb >= self.pc_heartbeat_s:
            try:
                self.send_pc_heartbeat(self.pc_node)
            except Exception:  # noqa: BLE001 - the caller's own write will report the bus
                if strict:
                    raise

    def idle(self) -> None:
        """Open a sensor slot (one MLS SDO token, WP-B1 d), then run idle_hook in it - unless
        already inside it (a drive read() from the hook comes back through here). The bus loop
        calls this once per iteration; read()/write() once per drive SDO of a blocking sequence."""
        if self._in_idle:
            return
        self.sensor_token.new_slot()
        if self.idle_hook is None or self.sensor_paused:
            return
        self._in_idle = True
        try:
            self.idle_hook()
        except Exception as e:  # noqa: BLE001 - a sensor poll must not break a drive sequence
            self.idle_errors += 1
            self.last_idle_error = repr(e)
        finally:
            self._in_idle = False

    def read(self, node, index, sub=0, timeout=0.4, idle=True):
        """A drive read. idle=False for a read from the bus loop itself (the monitor slot): the
        loop already opened this iteration's sensor slot, and a second would double it."""
        self.keepalive()
        if idle:
            self.idle()
        st, val, _, _ = sdo_read(self.router, node, index, sub, timeout=timeout, collision_window=0.0)
        if st:
            self._alive(node)
            return u32(val)
        return None

    SENSOR_TIMEOUT_S = 0.05  # the most one MLS SDO may hold the bus thread (WP-B1 a)

    def take_sensor(self, who: str) -> bool:
        """This slot's one sensor SDO, if nobody has it (SensorToken). False: try next slot."""
        return self.sensor_token.take(who)

    def read_sensor(self, node, index, sub=0, timeout=SENSOR_TIMEOUT_S):
        """A line-sensor (MLS) read from the bus loop (WP-B1 a): at most SENSOR_TIMEOUT_S, and no
        idle() - so no nested IMU poll and no new slot. The caller takes the token first."""
        self.keepalive()
        self.sensor_token.spent()
        timeout = min(max(timeout, 0.001), self.SENSOR_TIMEOUT_S)
        st, val, _, _ = sdo_read(self.router, node, index, sub, timeout=timeout, collision_window=0.0)
        if st:
            self._alive(node)
            return u32(val)
        return None

    def _alive(self, node):
        t = self.telemetry.get(node)  # the MLS (node 10) is read through here too
        if t is not None:
            t.t_alive = time.monotonic()

    def write(self, node, index, sub, value, size, what):
        guard.check(index, value, sub)
        self.keepalive()
        self.idle()
        ok, detail = sdo_write(self.router, node, index, sub, value, size)
        if not ok:
            raise RuntimeError(f"node {node}: {what} ({index:04X}h) failed: {detail}")
        self._alive(node)

    def write_sensor(self, node, index, sub, value, size, timeout=0.05):
        """A line-sensor (MLS) write: guard.check_sensor's list, never the drives'.
        Short timeout, because it runs on the bus thread between drive cycles.
        Returns (ok, detail); a refused object raises ForbiddenWrite before the bus.
        Like read_sensor: no idle(), at most SENSOR_TIMEOUT_S, the caller holds the token."""
        guard.check_sensor(index, sub)
        self.keepalive()
        self.sensor_token.spent()
        timeout = min(max(timeout, 0.001), self.SENSOR_TIMEOUT_S)
        ok, detail = sdo_write(self.router, node, index, sub, value, size, timeout=timeout)
        if ok:
            self._alive(node)
        return ok, detail

    def nmt(self, command, node=0):
        self.router.send(can.Message(arbitration_id=0x000, data=[command, node], is_extended_id=False))
        self.router.pump(0.05)

    def nmt_nowait(self, command, node):
        """NMT to ONE node, without nmt()'s 50 ms pump (WP-B1 c): the MLS Start from the bus loop.
        Its effect shows in the TPDO stream; nothing waits for it. Never a broadcast."""
        if not 1 <= node <= 127:
            raise ValueError(f"nmt_nowait needs one node id, not {node}")
        self.router.send(can.Message(arbitration_id=0x000, data=[command, node], is_extended_id=False))

    # -- configuration --

    def enable_heartbeat(self, ms: int) -> None:
        """Drive PRODUCER heartbeat (1017h): what tells a dead drive from an idle one.
        Remembered, and written again by every prepare(): a drive that rebooted since bus-up
        has its default (0 = off) back (WP-B3)."""
        self.heartbeat_ms = ms
        if not ms:
            return
        for nid in self.nodes:
            try:
                self.write(nid, 0x1017, 0, ms, 2, "producer heartbeat time")
            except Exception as e:  # noqa: BLE001
                self.log(f"node {nid} refused a heartbeat interval ({e}); liveness falls back to TPDOs")

    def set_pc_loss_guard(self, pc_node: int, timeout_ms: int) -> None:
        """Drive CONSUMER heartbeat (1016h): the drive's own response to losing us."""
        for nid in self.nodes:
            self.write(
                nid, 0x1016, 1, heartbeat_consumer_value(pc_node, timeout_ms), 4, "consumer heartbeat time"
            )
            # Per node, as soon as its write lands: a failure on the second node
            # must still leave the first one tracked for the rollback (R05).
            self.pc_guard_nodes.add(nid)

    def clear_pc_loss_guard(self) -> list[int]:
        """Retire 1016h on a DELIBERATE exit, while our heartbeat is still fresh.

        The guard exists for the PC dying, not for the PC leaving. Left set, the
        drives fault with 8130h half a second after a clean shutdown - which
        looks identical to a crash, cannot be cleared over CAN (40C0h is
        deny-listed) and needs a drive power cycle. Found 2026-09-16: both drives
        in FAULT after drive_node exited, and agv_controller could not arm.

        Returns the nodes still carrying the guard; they stay tracked, so a
        later disarm or exit tries again.
        """
        failed = []
        for nid in [n for n in self.nodes if n in self.pc_guard_nodes]:
            try:
                self.write(nid, 0x1016, 1, 0, 4, "consumer heartbeat time = 0")
                self.pc_guard_nodes.discard(nid)
            except Exception as e:  # noqa: BLE001 - de-energising still proceeds
                self.log(f"node {nid}: could not clear 1016h ({e}); it will fault when we stop")
                failed.append(nid)
        return failed

    def configure_pdos(self, feedback_period_ms: int) -> None:
        """RPDO1 (setpoint) and TPDO1/2 (feedback). Pre-operational only (CiA 301)."""
        for nid in self.nodes:
            rpdo.configure(self.router, nid, self._sdo_write_tuple)
            for index, sub, value, size, what in tpdo_configuration_steps(nid, feedback_period_ms):
                self.write(nid, index, sub, value, size, what)

    def configure_supply_pdo(self) -> None:
        """TPDO3 (supply V/A) at supply_pdo_ms, or disabled when 0. Pre-operational only.

        NON-FATAL, like enable_heartbeat: a diagnostic must not stop the vehicle arming. A node
        that refuses any step gets the disable step (best effort) and stays on the SDO monitor.
        Disabling when off matters: the mapping survives until a power cycle, so a drive mapped by
        an earlier run or a bench trial would keep sending."""
        self.supply_pdo_nodes = set()
        for nid in self.nodes:
            steps = (supply_pdo.configuration_steps(nid, self.supply_pdo_ms) if self.supply_pdo_ms
                     else supply_pdo.disable_steps(nid))
            try:
                for index, sub, value, size, what in steps:
                    self.write(nid, index, sub, value, size, what)
            except Exception as e:  # noqa: BLE001 - diagnostics only, never fails the arm
                self.log(f"node {nid}: TPDO3 supply {'setup' if self.supply_pdo_ms else 'disable'} "
                         f"refused ({e}); supply values stay on the SDO monitor")
                if self.supply_pdo_ms:
                    try:
                        for index, sub, value, size, what in supply_pdo.disable_steps(nid):
                            self.write(nid, index, sub, value, size, what)
                    except Exception as e2:  # noqa: BLE001
                        self.log(f"node {nid}: TPDO3 disable after the refusal failed too ({e2})")
                continue
            if self.supply_pdo_ms:
                self.supply_pdo_nodes.add(nid)
        if self.supply_pdo_ms:
            on = sorted(self.supply_pdo_nodes)
            self.log(f"TPDO3 supply V/A every {self.supply_pdo_ms} ms on nodes {on}")

    def supply(self, nid: int, now: float) -> tuple[float, float]:
        """(volts, amps) from TPDO3 when its last frame is at most four periods old, else NaNs."""
        t = self.telemetry[nid]
        if (not self.supply_pdo_ms or t.t_supply is None or t.supply_v is None
                or not 0.0 <= now - t.t_supply <= 4.0 * self.supply_pdo_ms / 1000.0):
            return math.nan, math.nan
        return t.supply_v, t.supply_a

    def _sdo_write_tuple(self, bus, node, index, sub, value, size):
        try:
            self.write(node, index, sub, value, size, "RPDO1 setup")
        except Exception as e:  # noqa: BLE001
            return False, str(e)
        return True, ""

    # -- state machine --

    def preflight(self) -> tuple[bool, list[str]]:
        """preflight_report, plus each answering drive's alarm history (603Fh, 1003h) into the
        report and preflight_history (WP-B4): the cause of the stop that needed the power cycle
        is still readable after it. Reads only."""
        self.preflight_statusword, self.preflight_history, self.preflight_faulted = {}, {}, []
        answered, err = set(), {}

        def read_sdo(node, index, sub):
            reply = sdo_read(self.router, node, index, sub)
            if reply[0] is not None:
                answered.add(node)
            return reply

        def read(node, index):
            value = self.read(node, index)
            if index == 0x6041 and value is not None:
                self.preflight_statusword[node] = value
            if index == 0x1001 and value is not None:
                err[node] = value
            return value

        ok, lines = preflight_report(read_sdo, read, self.nodes)
        for nid, label in self.nodes.items():
            if (self.preflight_statusword.get(nid, 0) & SW_FAULT) or err.get(nid):
                self.preflight_faulted.append(nid)
            if nid in answered:
                self.preflight_history[nid] = self._read_history(nid)
                lines.append(f"node {nid} ({label}): {history_text(self.preflight_history[nid])}")
        return ok, lines

    def _read_history(self, nid: int) -> dict:
        """603Fh:00 and 1003h:00..n. An empty 1003h answers :01 with an abort: no entry."""
        count = self.read(nid, 0x1003, 0)
        errors = None
        if count is not None:
            entries = (self.read(nid, 0x1003, i) for i in range(1, min(count, HISTORY_ENTRIES) + 1))
            errors = [v for v in entries if v is not None]
        return {"603F": self.read(nid, 0x603F, 0), "1003": errors}

    def reported_state(self, node: int, fresh: bool) -> str:
        """The state to report for a node. Never linked, so no feedback yet: what preflight read, so a
        fault found before linking is seen. Reporting only: nothing here decides to arm."""
        t = self.telemetry[node]
        if t.statusword is None:
            sw = self.preflight_statusword.get(node)
            return t.state if sw is None else decode_state(sw)
        return t.state if fresh else drive_state.STALE

    def reported_fault(self) -> tuple[str, str]:
        """(fault_code, fault_detail) for DriveStatus (WP-B4). Reporting only.

        In FAULT: decide()'s catalogue code and reason. Not linked, but the last preflight found a
        drive in fault (the usual state after a PC crash: 8130h on both): DRIVE_FAULT. Otherwise
        ("", ""). The detail is side-labelled: each drive's latched EMCY and its alarm history
        as preflight read it at the last link-up."""
        if self.state == FAULT:
            code, why, nodes = self.fault_code or "DRIVE_FAULT", self.fault_reason or "", list(self.nodes)
        elif self.state == DISARMED and self.preflight_faulted:
            code, why, nodes = "DRIVE_FAULT", "a drive is in fault at link-up", self.preflight_faulted
        else:
            return "", ""
        parts = [why] if why else []
        for nid in nodes:
            t, label = self.telemetry[nid], self.nodes[nid]
            emcy = f"EMCY {t.alarm.get('hex', '')} {t.alarm.get('name', '')}; " if t.alarm else ""
            parts.append(f"{label}: {emcy}{history_text(self.preflight_history.get(nid))}")
        return code, "; ".join(parts)

    def rebooted_nodes(self) -> list[int]:
        """Drives that sent a boot-up frame since the link came up (t_armed): they lost the PDO
        mapping, 1016h and the pv setup. Meaningful in STANDBY/ARMED only."""
        if self.t_armed is None:
            return []
        return [n for n, t in self.telemetry.items() if t.t_boot is not None and t.t_boot > self.t_armed]

    def prepare(
        self,
        feedback_period_ms: int,
        pc_node: int | None,
        pc_loss_ms: int,
        gear_ratio: float,
        invert_left: bool,
        invert_right: bool,
    ) -> list[str]:
        """DISARMED -> STANDBY: the link without power. Raises, and rolls back, on any failure.

        Everything after preflight (the first write to a drive) is inside the
        rollback: NMT, PDO mapping, each node's 1016h, the pv setup and the scale
        reads (R05). A failure anywhere de-energises both drives and retires
        whichever guards were already written.

        Ends with Shutdown (0x06) on both drives: Ready to switch on, power stage
        off. A drive held by STO stays in Switch on disabled, which is what the
        operator's screen should then say (SAFETY_RESET_NEEDED); it is not an error
        here, because standby needs no power.
        """
        ok, report = self.preflight()
        if not ok:
            raise RuntimeError("preflight failed: " + "; ".join(report))
        # A clean preflight (1001h = 0, no fault statusword) after a power cycle is the proof
        # that a latched EMCY is gone: forget it, or the DRIVE_ALARM row outlives the fault
        # it named (unified plan WP-B4).
        for nid in self.nodes:
            t = self.telemetry[nid]
            t.alarm, t.statusword, t.error_register = None, None, None
        self.arm_epoch += 1
        self.cleanup_owed = True
        self._reset_stop()
        try:
            # PDO mapping and NMT error control belong in PRE-OPERATIONAL. Per
            # drive, not broadcast: a broadcast (node 0) also silenced the MLS
            # on node 10, whose TPDO1 only flows in Operational (2026-09-21).
            for nid in self.nodes:
                self.nmt(0x80, nid)
            self.configure_pdos(feedback_period_ms)
            self.configure_supply_pdo()  # non-fatal: a refusal is logged per node
            if pc_node is not None and pc_loss_ms:
                self.set_pc_loss_guard(pc_node, pc_loss_ms)
            self.enable_heartbeat(self.heartbeat_ms)  # non-fatal: a refusal is logged per node
            for nid in self.nodes:
                self.nmt(0x01, nid)
            for nid in self.nodes:
                self.write(nid, 0x6060, 0, MODE_PV, 1, "modes of operation = pv")
                self.write(nid, 0x6083, 0, int(self.ramp["accel"]), 4, "profile acceleration")
                self.write(nid, 0x6084, 0, int(self.ramp["decel"]), 4, "profile deceleration")
                self.write(nid, 0x60FF, 0, 0, 4, "target velocity = 0")
                self.write(nid, 0x6040, 0, CW_SHUTDOWN, 2, "Shutdown (standby)")
            cprev = counts_per_wheel_rev(lambda n, i, s: self.read(n, i, s), tuple(self.nodes), gear_ratio)
        except BaseException:
            self.disarm(force=True)
            raise
        self.scale = WheelScale(gear_ratio, invert_left, invert_right, cprev)
        if cprev is None:
            self.log("encoder scale (608Fh/6091h) unreadable or inconsistent - wheel positions invalid")
        else:
            self.log(f"encoder scale {cprev:.0f} counts per wheel turn")
        self.applied = None
        self.in_pp = False  # 6060h = pv on both drives
        self.t_armed = time.monotonic()  # feedback is expected from here on (missing_feedback)
        self.state, self.fault_reason, self.fault_code = STANDBY, None, None
        return report

    def engage(self) -> None:
        """STANDBY -> ARMED: power both drives at a zero target. Raises on failure, with
        both drives put back in Shutdown (still STANDBY): the caller retries on a backoff."""
        if self.state != STANDBY:
            raise RuntimeError(f"engage from {self.state}, not standby")
        self.energised = True
        try:
            self._enable_sequence()
        except BaseException:
            if not self._controlwords_raw((CW_SHUTDOWN,)):
                self.energised = False
            raise
        self.applied = None
        self.in_pp = False
        self.state = ARMED

    def release(self) -> bool:
        """ARMED -> STANDBY: zero, wait for standstill, Shutdown. Never raises.

        Returns True when both drives took Shutdown. Anything short of that latches
        FAULT with the reason: a drive that may still be enabled is not standby, and
        the ack that clears it runs the full disarm, which retries the teardown.
        """
        if self.state != ARMED:
            return self.state == STANDBY
        failed = []
        if self.in_pp:
            try:
                self.pp_exit()
            except Exception as e:  # noqa: BLE001
                failed.append(f"return to pv ({e})")
        failed += [f"node {n}: zero RPDO" for n in self._send_zero_each()]
        failed += self._zero_target_raw()
        failed += [f"node {n}: not at standstill after 4 s" for n in self._wait_standstill(4.0)]
        failed += self._controlwords_raw((CW_SHUTDOWN,))
        self.applied = None
        if failed:
            # fault() semantics, not just the state (WP-B4): the stop clock starts, the zero is
            # retried by fault_tick, and an unconfirmed stop withholds the PC heartbeat (R04).
            self.fault("power-off incomplete: " + "; ".join(failed))
            self.log(self.fault_reason)
            return False
        self.state, self.energised = STANDBY, False
        return True

    def _wait_standstill(self, seconds: float) -> list[int]:
        """Wait up to `seconds` for each drive to report standstill. Returns the nodes still
        turning at the end.

        A node whose read times out is dropped at once - it cannot answer, and waiting the
        full time on it held a one-drive loss for 4 s per teardown step. A node that ANSWERS
        "still turning" is waited on for the whole time: a Shutdown while it turns would let
        it coast (unified plan WP-B3)."""
        end = time.monotonic() + seconds
        waiting = set(self.nodes)
        while waiting and time.monotonic() < end:
            for nid in sorted(waiting):
                try:
                    still = self._standstill_sdo(nid)
                except Exception:  # noqa: BLE001 - a broken read is no answer
                    still = None
                if still is None or still:
                    waiting.discard(nid)
            if waiting:
                self.router.pump(0.05)
        return sorted(waiting)

    def _enable_sequence(self) -> None:
        for nid in self.nodes:
            # 60FFh may hold whatever the last RPDO carried before the release.
            self.write(nid, 0x60FF, 0, 0, 4, "target velocity = 0")
            for cw, name in ENABLE_SEQUENCE:
                self.write(nid, 0x6040, 0, cw, 2, name)
                self.router.pump(0.05)
            sw = self.read(nid, 0x6041) or 0
            if not is_operation_enabled(sw):
                raise RuntimeError(
                    f"node {nid} did not reach Operation enabled (statusword 0x{sw:04X}, {decode_state(sw)})"
                )

    def disarm(self, force: bool = False) -> bool:
        """Zero, wait for the ramp, de-energise, Pre-operational. Never raises.

        Returns True when every cleanup write was acknowledged. Anything short of
        that leaves `cleanup_owed` set (and `cleanup_failures` saying what), so a
        later disarm or the exit path runs the teardown again instead of taking
        the software DISARMED state as proof the hardware is (R05).
        """
        was = self.state
        self.state, self.applied = DISARMED, None
        if was == DISARMED and not force and not self.cleanup_owed:
            return True
        failed = []
        # A zero RPDO before anything blocking, so a teardown interrupted during
        # the SDO writes below still leaves the drives commanding zero. Only
        # when they were ours and enabled: the RPDO carries controlword 0x0F,
        # which must not ENABLE a drive a rollback caught half-switched-on, nor
        # one that faulted in STANDBY (Ready to switch on + 0x0F is an enable).
        if self.energised and was in (ARMED, FAULT):
            failed += [f"node {n}: zero RPDO" for n in self._send_zero_each()]
        # Retire 1016h next, BEFORE the speed-zero wait. The review (R05) asks for
        # stop/de-energise first; the measured order is the other way round
        # (2026-09-16, 6515799): with the guard still set, both drives raised
        # 8130h during/after a clean exit and needed a power cycle. The heartbeat
        # keep-alive inside write()/read() now covers the wait too, but that is
        # not yet bench-proven, so the proven order stays.
        failed += [f"node {n}: 1016h" for n in self.clear_pc_loss_guard()]
        failed += self._zero_target_raw()
        self._wait_standstill(4.0)
        failed += self._controlwords_raw((CW_SHUTDOWN, CW_DISABLE_VOLTAGE))
        try:
            for nid in self.nodes:
                self.nmt(0x80, nid)
        except Exception as e:  # noqa: BLE001
            failed.append(f"NMT pre-operational ({e})")
        self.fault_reason = None if was != FAULT else self.fault_reason
        self.cleanup_owed, self.cleanup_failures = bool(failed), failed
        if not failed:
            self.energised = False
        self._reset_stop()
        if failed:
            self.log(f"disarm incomplete, will retry on the next disarm: {'; '.join(failed)}")
        return not failed

    # The power-off path (disarm, release, a failed engage): raising there would leave a
    # drive energised, so these two write around write()'s exception - 60FFh and 6040h
    # only, nothing on guard.FORBIDDEN (tests/test_canmon.py pins the two call sites).

    def _zero_target_raw(self) -> list[str]:
        """60FFh = 0 on every drive; returns the failures."""
        failed = []
        for nid in self.nodes:
            ok, detail = self._raw_write(nid, 0x60FF, 0, 0, 4)
            if not ok:
                failed.append(f"node {nid}: 60FFh=0 ({detail})")
        return failed

    def _controlwords_raw(self, cws) -> list[str]:
        """Each controlword in turn on every drive (per drive, in order); returns the failures."""
        failed = []
        for nid in self.nodes:
            for cw in cws:
                ok, detail = self._raw_write(nid, 0x6040, 0, cw, 2)
                if not ok:
                    failed.append(f"node {nid}: 6040h=0x{cw:04X} ({detail})")
        return failed

    def _raw_write(self, nid, index, sub, value, size) -> tuple[bool, str]:
        """The teardown's write (60FFh = 0, 6040h shutdown/disable): no idle(), no raise -
        but through guard.py like every other SDO write (unified plan WP-B3). A refusal
        comes back as a failure, never an exception, so the teardown carries on."""
        try:
            guard.check(index, value, sub)
        except guard.ForbiddenWrite as e:
            return False, f"refused by guard: {e}"
        self.keepalive()
        try:
            ok, detail = sdo_write(self.router, nid, index, sub, value, size)
        except Exception as e:  # noqa: BLE001
            return False, str(e)
        if ok:
            self._alive(nid)
        return ok, detail

    def fault(self, reason: str, code: str = "DRIVE_FAULT") -> None:
        """Latch a fault: setpoint zero now, no ramp. Drives stay energised (servo lock).
        `code` is the catalogue code DriveStatus reports for it (decide()'s, WP-B4).

        The zero goes to each drive independently; one failed send does not skip
        the other (R04). Nodes it did not reach are retried by fault_tick().
        """
        if self.state == ARMED:
            self.stop_pending = set(self._send_zero_each())
            self.t_fault = time.monotonic()
            self._stop_tries = 0
        self.state, self.fault_reason, self.fault_code = FAULT, reason, code

    def fault_tick(self, now: float, max_age: float) -> None:
        """Once per loop in FAULT: bounded zero retries, then measured standstill.

        Unconfirmed = a zero that could not be sent after STOP_RETRIES, or, once
        STOP_CONFIRM_S has passed, a drive without POSITIVE standstill evidence: a
        fresh statusword from after the fault with speed-zero. A drive whose status
        is missing or stale is unconfirmed too (review Q01): a silent TPDO stream
        does not mean the drive cannot hear our heartbeat, and a successful socket
        send proves nothing about reception. Unconfirmed makes the node withhold
        the PC heartbeat so every drive's own 1016h trips (the documented fallback).
        """
        if self.state != FAULT or self.t_fault is None:
            return
        if self.stop_pending and self._stop_tries < self.STOP_RETRIES:
            self._stop_tries += 1
            self.stop_pending = set(self._send_zero_each(self.stop_pending))
        unconfirmed = []
        if self.stop_pending and self._stop_tries >= self.STOP_RETRIES:
            unconfirmed += [f"node {n}: zero not delivered" for n in sorted(self.stop_pending)]
        if now - self.t_fault >= self.STOP_CONFIRM_S:
            for n in self.nodes:
                t = self.telemetry.get(n)
                if t is None or t.t_status is None or t.t_status < self.t_fault:
                    unconfirmed.append(f"node {n}: no status since the fault")
                elif now - t.t_status >= max_age:
                    unconfirmed.append(f"node {n}: status stale ({now - t.t_status:.1f} s)")
                elif not self._standstill_status(t):
                    unconfirmed.append(f"node {n}: still turning ({t.rpm} r/min)")
        if unconfirmed != self.stop_unconfirmed:
            self.stop_unconfirmed = unconfirmed
            if unconfirmed:
                self.log(f"fault stop UNCONFIRMED: {'; '.join(unconfirmed)}")

    def _reset_stop(self) -> None:
        self.stop_pending, self.stop_unconfirmed, self.t_fault, self._stop_tries = set(), [], None, 0
        self.heartbeat_withheld = False

    def _send_zero_each(self, nodes=None) -> list[int]:
        """Zero RPDO1 to each node on its own; returns the nodes whose send raised."""
        failed = []
        for nid in self.nodes if nodes is None else [n for n in self.nodes if n in nodes]:
            try:
                rpdo.send(self.router, nid, self.stop_controlword, 0)
            except Exception as e:  # noqa: BLE001
                self.log(f"node {nid}: zero setpoint send failed ({e})")
                failed.append(nid)
        if not failed:
            self.applied = (0, 0)
        return failed

    def send_target(self, left_rpm: int, right_rpm: int) -> None:
        """RPDO1 to both drives. A queue append; nothing is waited for."""
        target = (int(round(left_rpm)), int(round(right_rpm)))
        for nid, rpm in zip(self.nodes, target, strict=True):
            rpdo.send(self.router, nid, CW_OPERATION_ENABLED, rpm)
        self.applied = target

    def send_pc_heartbeat(self, pc_node: int) -> None:
        self._t_hb = time.monotonic()
        self.router.send(pc_heartbeat_message(pc_node))

    # -- profile position (pp) blind moves: amr_base/pp.py decides, these act --
    #
    # Entered only from ARMED, at rest, after the pp safety configuration read back
    # from both drives matches the profile. Nothing here writes that configuration
    # (6072h/6065h/6067h/605Dh/605Eh/6085h are not on guard.ALLOWED). Every failure
    # after the first mode write puts the drives back in pv before it is reported.

    MODE_READBACK_TRIES = 10

    def _mode_readback(self, nid: int, want: int) -> None:
        for _ in range(self.MODE_READBACK_TRIES):
            got = self.read(nid, 0x6061)
            if got is not None and (got & 0xFF) == want:
                return
            self.router.pump(0.02)
        raise RuntimeError(f"node {nid}: 6061h did not read mode {want}")

    def at_rest(self, now: float, max_age: float) -> str | None:
        """None when both drives report zero speed on fresh feedback, else why not."""
        for nid, label in self.nodes.items():
            t = self.telemetry[nid]
            if t.t_status is None or now - t.t_status > max_age:
                return f"{label} feedback stale"
            if t.rpm != 0:
                return f"{label} turning ({t.rpm} r/min)"
            if t.position is None or t.t_position is None or now - t.t_position > max_age:
                return f"{label} position stale"
        return None

    def pp_enter(self, spec: pp.MoveSpec, expect: dict, objects: dict, max_age: float) -> tuple[int, int]:
        """Blocking. Verify, switch both drives to pp, write the set-points. -> absolute targets.

        Raises RuntimeError with the reason. Moves nothing by itself: motion starts
        with the new-set-point edge the controller sends on the next ticks.
        """
        if self.state != ARMED:
            raise RuntimeError(f"drives not armed ({self.state})")
        if self.faulted_nodes():
            raise RuntimeError(f"drive fault on node(s) {self.faulted_nodes()}")
        why = self.at_rest(time.monotonic(), max_age)
        if why:
            raise RuntimeError(f"not at rest: {why}")
        problems = pp.verify_config(lambda n, i: self.read(n, i), self.nodes, expect, objects)
        if problems:
            raise RuntimeError("pp configuration check failed: " + "; ".join(problems))
        actual = tuple(self.telemetry[n].position for n in self.nodes)
        targets = pp.absolute_targets(actual, spec)  # raises ValueError before anything is written
        self.in_pp = True  # from the first mode write on, stop frames carry Halt
        try:
            for nid in self.nodes:
                self.write(nid, 0x6060, 0, pp.MODE_PP, 1, "modes of operation = pp")
            for nid in self.nodes:
                self._mode_readback(nid, pp.MODE_PP)
            for (nid, label), wheel, target in zip(self.nodes.items(), spec.wheels(), targets, strict=True):
                if not wheel.moves:
                    continue  # stays in pp at rest: the position loop holds it where it is
                self.write(nid, 0x6081, 0, wheel.velocity_rpm, 4, f"{label} profile velocity")
                self.write(nid, 0x6083, 0, wheel.accel_rpm_s, 4, f"{label} profile acceleration")
                self.write(nid, 0x6084, 0, wheel.decel_rpm_s, 4, f"{label} profile deceleration")
                self.write(nid, 0x607A, 0, target, 4, f"{label} target position")
        except Exception as e:
            try:
                self.pp_exit()
            except Exception as e2:  # noqa: BLE001
                raise RuntimeError(f"{e}; and the return to pv failed: {e2}") from e
            raise RuntimeError(str(e)) from e
        self.applied = None
        return targets

    def send_controlwords(self, cw_left: int, cw_right: int) -> None:
        """pp ticks: RPDO1 carries only the controlword; the velocity field is zero."""
        for nid, cw in zip(self.nodes, (cw_left, cw_right), strict=True):
            rpdo.send(self.router, nid, cw, 0)

    def pp_exit(self) -> None:
        """Blocking. Both drives back to pv at zero, with the pv ramps restored. Raises on failure.

        Halt stays asserted until pv is confirmed and 60FFh is zero: clearing it while
        still in pp would let a halted move carry on to its target.
        """
        errors = []
        for nid in self.nodes:
            try:
                rpdo.send(self.router, nid, pp.CW_HALTED, 0)
                self.write(nid, 0x6060, 0, pp.MODE_PV, 1, "modes of operation = pv")
                self._mode_readback(nid, pp.MODE_PV)
                self.write(nid, 0x60FF, 0, 0, 4, "target velocity = 0")
                self.write(nid, 0x6083, 0, int(self.ramp["accel"]), 4, "profile acceleration")
                self.write(nid, 0x6084, 0, int(self.ramp["decel"]), 4, "profile deceleration")
            except Exception as e:  # noqa: BLE001 - try the other drive too, then report both
                errors.append(f"node {nid}: {e}")
        if errors:
            raise RuntimeError("; ".join(errors))
        self.in_pp = False
        self.applied = (0, 0)

    # -- checks --

    def silent_nodes(self, now: float, timeout_s: float) -> list[int]:
        return [n for n, t in self.telemetry.items() if t.t_alive is None or now - t.t_alive > timeout_s]

    def feedback_fresh(self, nid: int, now: float, max_age: float) -> tuple[bool, bool]:
        """(status fresh, position fresh): TPDO1 and TPDO2 each on their own (R07).

        Heartbeats, EMCY and SDO replies refresh t_alive, never these.
        """
        t = self.telemetry[nid]
        return (
            t.t_status is not None and now - t.t_status < max_age,
            t.t_position is not None and now - t.t_position < max_age,
        )

    def missing_feedback(self, now: float, timeout_s: float) -> list[int]:
        """Armed drives whose TPDO1 or TPDO2 stopped, even if they still answer
        heartbeats/SDOs. Counted from the arm, so frames from before it do not count."""
        since = self.t_armed if self.t_armed is not None else now
        out = []
        for n, t in self.telemetry.items():
            ts = max(t.t_status or 0.0, since)
            tp = max(t.t_position or 0.0, since)
            if now - ts > timeout_s or now - tp > timeout_s:
                out.append(n)
        return out

    def dropped_out(self) -> list[int]:
        """Drives that left Operation enabled while we believe they are armed."""
        return [n for n, t in self.telemetry.items() if t.operation_enabled is False]

    def faulted_nodes(self) -> list[int]:
        return [n for n, t in self.telemetry.items() if t.faulted or t.alarm is not None]


def wheel_feedback(
    link: DriveLink, now: float, max_age: float, wheels, is_new: dict, positions: dict, checks=None
) -> dict:
    """Per wheel (pos_rad, vel_rad_s, valid) for one WheelStates (R06/R07).

    `wheels` is ((node, left), ...); `is_new[node]` says both TPDO1 and TPDO2
    arrived since the last publish; `positions[node]` is that wheel's
    WheelPosition. Valid needs a fresh statusword AND a fresh position, each on
    its own clock, a new sample of both, a known scale, no fault, and the link up
    (ARMED, or STANDBY: the counts are measured with the power stage off too).

    H-P2-2 (WP-P8): a sample that is invalid only for being late is `stale_only` to the
    WheelPosition (bridged if short and plausible). `checks[node]`, when given, is that wheel's
    wheel_odom.FeedbackCheck (6064h delta against 606Ch): it sees every measured step, and while
    it holds the wheel implausible the wheel is reported invalid - the position keeps counting
    underneath, so the check can clear on evidence.
    """
    out = {}
    scale = link.scale
    for n, left in wheels:
        t = link.telemetry[n]
        status_ok, position_ok = link.feedback_fresh(n, now, max_age)
        link_ok = bool(
            t.position is not None
            and scale is not None
            and scale.counts_per_wheel_rev
            and not t.faulted
            and link.state in (ARMED, STANDBY)
        )
        fresh = bool(status_ok and position_ok and is_new.get(n))
        valid = fresh and link_ok
        p = positions[n]
        pos = p.update(t.position, valid, scale, left, link.arm_epoch, t=now,
                       stale_only=link_ok and not fresh)
        vel = scale.wheel_rad_s(t.rpm, left) if (scale and status_ok and t.rpm is not None) else 0.0
        chk = (checks or {}).get(n)
        if chk is not None:
            chk.update(now, p.step if p.joined else None, p.step_dt, vel, link.state == ARMED)
            valid = valid and not chk.implausible
        out[n] = (pos, vel, valid)
    return out


def drive_effort(link: DriveLink, now: float, max_age: float, nodes) -> dict:
    """{node: (motor r/min, torque % of rated)} measured, in DRIVER terms, for the logs.

    rpm is 606Ch (TPDO1's age), torque 6077h / 10 (TPDO2's age). Either is NaN when its
    frame is older than max_age or never carried it: a diagnostic never holds a value."""
    out = {}
    for n in nodes:
        t = link.telemetry.get(n)
        status_ok, position_ok = link.feedback_fresh(n, now, max_age) if t is not None else (False, False)
        rpm = float(t.rpm) if status_ok and t.rpm is not None else math.nan
        tq = t.torque / 10.0 if position_ok and t.torque is not None else math.nan
        out[n] = (rpm, tq)
    return out


def target_rpm(cmd, now: float, timeout_s: float, scale: WheelScale, max_rpm: float) -> tuple[int, int]:
    """The setpoint for this tick. `cmd` is (t_recv, left_rad_s, right_rad_s) or None.

    The drive node's OWN command watchdog (spec §3.5): a command older than
    timeout_s is a zero setpoint regardless of what the mux last said, and the
    result is clamped to the motor's rating per wheel.
    """
    # A negative age (the caller's clock behind the receipt time) is not "fresh": it is a
    # clock error, and the safe setpoint for a clock error is zero (review Q03).
    if cmd is None or not (0.0 <= now - cmd[0] <= timeout_s):
        return 0, 0
    # R03: max/min would turn NaN into full scale. Anything nonfinite - the
    # command, the scaled result (1e308 x gear) or the limit - is zero.
    if not (math.isfinite(max_rpm) and max_rpm >= 0.0):
        return 0, 0
    left, right = scale.motor_rpm(cmd[1], left=True), scale.motor_rpm(cmd[2], left=False)
    if not (math.isfinite(left) and math.isfinite(right)):
        return 0, 0
    left = max(-max_rpm, min(max_rpm, left))
    right = max(-max_rpm, min(max_rpm, right))
    return int(round(left)), int(round(right))


@dataclass(frozen=True)
class ArmDecision:
    action: str  # "none" | "prepare" | "engage" | "release" | "fault" | "disarm" | "cleanup"
    reason: str = ""
    code: str = ""  # for "fault": the catalogue code (agv_core/alarms.py) DriveStatus reports


def decide(
    state: str,
    want_link: bool,
    want_power: bool,
    now: float,
    retry_at: float,
    silent: list,
    dropped: list,
    faulted: list,
    cleanup_owed: bool = False,
    rebooted: list = (),
) -> ArmDecision:
    """The link/power/fault policy as a pure function, so it can be tabled in a test.

    `want_link` is the node's own (the /drives/arm and /drives/disarm services);
    `want_power` is amr_base.arm_policy's answer for this tick.

    - DISARMED with cleanup owed (a disarm left a drive energised, guarded or
      in the wrong NMT state): retry the teardown on the backoff, wanted or not,
      and never link over it (review Q02) - the software state is not proof.
    - link not wanted: disarm if anything is up.
    - DISARMED and wanted: prepare (-> STANDBY), subject to the retry backoff.
    - STANDBY / ARMED: a rebooted, silent or alarmed drive is a FAULT (latched; the
      setpoint goes to zero at once when armed). FAULT is left only by an explicit
      ack/disarm - a vehicle that stopped itself is not restarted by the thing
      that stopped it. `rebooted` (a boot-up frame since link-up, WP-B4) comes
      first: such a drive is also silent for a while, and the reboot is the cause.
    - ARMED and power no longer wanted: release (-> STANDBY).
    - ARMED but a drive left Operation enabled (the safety chain took it to
      ETO): release, and let the backoff engage again with a ZERO target while
      power is still wanted. Engaging moves nothing: motion needs the panel, the
      lease, the permit and a fresh command upstream.
    - STANDBY and power wanted: engage, subject to the retry backoff.
    - FAULT: stay there.
    """
    if state == DISARMED and cleanup_owed:
        return ArmDecision("cleanup" if now >= retry_at else "none", "cleanup owed")
    if not want_link:
        return ArmDecision("disarm" if state != DISARMED else "none", "not wanted")
    if state == DISARMED:
        why = "backoff" if now < retry_at else "wanted"
        return ArmDecision("prepare" if now >= retry_at else "none", why)
    if state == FAULT:
        return ArmDecision("none", "fault latched")
    if rebooted:
        # Its own catalogue row since 2026-11-16 (was DRIVE_FAULT with the cause in the reason).
        return ArmDecision("fault", f"drive rebooted: {list(rebooted)} (its 1016h guard is gone "
                                    "until the next link-up)", code="DRIVE_REBOOTED")
    if silent:
        return ArmDecision("fault", f"drive silent: {silent}", code="DRIVE_SILENT")
    if faulted:
        return ArmDecision("fault", f"drive fault: {faulted}", code="DRIVE_FAULT")
    if state == ARMED:
        if not want_power:
            return ArmDecision("release", "power not wanted")
        if dropped:
            return ArmDecision("release", f"drive left Operation enabled (ETO?): {dropped}")
        return ArmDecision("none", "armed")
    if want_power:
        why = "backoff" if now < retry_at else "power wanted"
        return ArmDecision("engage" if now >= retry_at else "none", why)
    return ArmDecision("none", "standby")
