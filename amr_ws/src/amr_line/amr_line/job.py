"""Line-follow authority and state machine. No ROS, no clock, no I/O.

The same split `amr_base/commissioning.py` uses, and for the same reason: the
decisions here are the ones worth testing, and a test that needs a ROS graph
does not get run. The node marshals messages, stamps freshness and owns the
clock; this file decides whether the vehicle may move and hands back a wheel
command. Everything it knows arrives in a frozen `Inputs`.

STATE VALUES ARE ON THE WIRE. They are LineState.msg's constants, and
readiness.py holds `_line_active_locked` as `line_state in (1, 2, 3)` - ARMED,
RUNNING, HOLD. mode_fsm refuses to leave LINE while that is true. Renumbering
these silently breaks the guard that stops a layer swap under a moving
vehicle, so the constants are asserted against the message in the node.

ARMED IS THE PRE-MOVE WARNING (2026-10-08). The drives are no longer powered
while idle. Every move that follows an operator's Start - a run from IDLE/DONE,
a station departure, a resume from a hold that waited for Start - and, with station
calling on (manuals/station-call-plan.md section 3), the one move that follows an
accepted station order at HOME, first enters ARMED: wants_power() asks drive_node for power,
the panel sounds the alarm horn,
and the job goes RUNNING only once premove_s has passed AND the drives report
torque. A prerequisite lapsing (debounced like the rest; a violated field at
once) cancels back to where the Start came from, as does premove_timeout_s
without torque ("drives did not power up"). Holds that resume by themselves
keep their power and do not repeat the warning: nobody pressed anything.

WHAT HOLDS THE VEHICLE, and how each resumes. Only `field` resumes by itself
(and `estop` behind auto_resume_estop): amr_base.hold_policy.AUTO_CAUSES, the
owner's decision of 2026-10-25, shared with the executor. Every other hold waits
for a physical Start once its cause is gone, then the pre-move warning.

  field       protective field violated (/output_paths): resumes by itself once
              the field is proven clear; if the field state goes unknown while
              held, it becomes a `prereq` hold
  estop       the E-stop: PanelState.emergency not NORMAL on a fresh, valid panel image
              (DI09 = Flexi Soft Q3, emergency-suite plan Part B E5). Only while the panel
              cannot say (stale, invalid) is it still guessed from drive torque gone with
              the field clear. Needs a physical Start once NORMAL; never by itself
              (auto_resume_estop true is refused at startup). See EMERGENCY below
  chain       drive torque gone with the field clear while the panel says NORMAL: not the
              E-stop - a rear OSSD or another safety input (station-call O8, unified plan
              WP-Y1 note). Waits for a physical Start; becomes `field` if the field shows
              violated within FIELD_RACE_S (reported late), `estop` if DI09 drops
  panel       the I/O island reported its panel image invalid while ARMED,
              RUNNING or in a powered hold: held at once, not debounced
  drives      wheel feedback or drive report went stale while running: stops
              at once
  track       no usable tape reading: the ENGINE owns the grace distance, so
              this hold is only for a reading that never arrives at all
  rate        samples are fresh but too slow, or the MLS fell back to SDO.
              sensor_timeout_s cannot see this - see track.TrackReader
  drive_fault drive_node's link went FAULT (or let go of the drives under a running
              vehicle): held at once; power-cycle the drives, Recover, then Start. A let-go
              with a drive in Switch on disabled and no fault code is the safety chain's STO,
              not a drive fault: it is held on the safety cause instead (estop / chain / field,
              _safety_cause), also when the statusword lands within DRIVE_STO_RACE_S after the
              hold, so the Reset that STO needs keeps the trip (2026-12-03, AGV-2 I1/I2 stops)
  sensor      no MLS sample for SENSOR_TIMEOUT_S while running: a comms fault,
              never the end of the tape. On a marker run the resume names the
              wheel travel driven blind (blind_m)
  prereq      any other prerequisite (panel stale, lease, drive report, field
              state unknown) failed for prereq_grace_s while running
  markers     a marker run (mission marker_run) lost its MLS marker stream, or marker
              events, while driving: the home stop may have been driven past. Needs a
              physical Start once the stream is back (2026-10-18)
  station     parked at a stop: a physical Start, then the pre-move warning
  position    a trip (the position engine, amr_line.site_run): no locator on this trip's route,
              or a mid-line U-turn too uncertain to pivot without the operator's look. Held BEFORE
              the point; a physical Start goes on (tracked plan 4, 2026-11-06)
  rear_field  rear.field_check "stop": the rear lidar's software field is occupied or its data is missing.
              Goes on by itself once clear for auto_resume_clear_s, through the pre-move warning (owner
              2026-12-22): the field that caused the stop and the active one, which can change while it
              stands. In standby meanwhile. An E-stop makes it `estop`, which waits for Start. A trolley
              wheel resting in the field never clears: the way on is MANUAL, then Start
  payload     a trip at its U-turn with a release not recorded: no pivot with a trolley
              attached. The "Released" confirmation on Run → Calls, then a physical Start
  trolley     station calling on: a trip about to pivot with the rear lidar reading a trolley, or
              unknown. Moved clear, then a physical Start, which checks it again
  authority   lease, generation or panel selector changed under the run.
              Never auto-resumes: something above this layer took control.
              An explicit act - the selector leaving AUTO on a valid panel,
              LEASE_LINE withdrawn from a fresh lease, the lease replaced -
              ends the run at once (FAULT, Reset to clear), as the executor's
              manual takeover does. A MISSING signal (stale panel, stale
              lease) is a comms question and goes through the debounce

The asymmetry between debounced and immediate is deliberate and copied from
the executor: a prerequisite must fail CONTINUOUSLY for prereq_grace_s before
it faults, so one dropped frame never latches, but anything that means the
vehicle is moving without proper feedback stops on the first tick. Delaying a
stop is the wrong direction.

STATION ORDERS (manuals/station-call-plan.md). With `calling` on, and only then, an accepted order
leaves HOME with no Start: `_order_start` is the only new way into ARMED, has one call site (in
`tick`, under IDLE/DONE, pinned by test_the_order_entry_has_one_call_site) and always passes "start".
A request lives for one tick and a refused one stores nothing, as a refused press does. It cannot
resume a hold, leave any other stop or pause anything. This adds a reason to move and no protection:
protection stays with the scanner OSSD, FX3 and STO chain. With `calling` off nothing here is reached,
and the rear lidar is never read.

EMERGENCY (emergency-suite plan Part B E5, owner O-3 2026-11-16). An E-stop never ends a run: RUNNING
holds as `estop`, the pre-move warning is cancelled back to where its Start came from (no hold from
IDLE/DONE; an order's warning ends DEPARTURE_CANCELLED), and a field, chain or panel hold is relabelled
`estop` so it cannot resume by itself. Station, payload, trolley, position, device and authority holds
keep their own story (they wait for Start anyway; a station stop stays `station`, station-call plan's
E-stop row). Every Start and order is refused at once while it is not NORMAL (a prerequisite). The
Reset the operator presses after releasing the E-stop does NOT abort a run held as `estop` (O-3,
overriding station-call O13 for that case only); a Reset outside IDLE in any other state still aborts.
After NORMAL, Start: the warning, then the run goes on where it stopped, at NORMAL speed (a real E-stop
drops HIGH, as before).

NO-TROLLEY RUN (station.no_trolley_run, owner's decision 2026-11-06, no rear scanner fitted): an unknown
rear state no longer blocks an order, a hand trip or a pivot, and the stops need no trolley for Start. A
sensor that does report a trolley at HOME or at a pivot, or a violated rear field, still refuses. Every
other check is unchanged. With calling on, nothing sees the trolleys at HOME, so the payload holds the bay
(owner 2026-11-17, manuals/home-start-confirm-plan.md): after a trip's arrival and at service start,
NOT_READY carries TROLLEY_NOT_CONFIRMED until a physical START at HOME, parked and with nothing waiting,
confirms the trolleys are off. That press only confirms (and restarts SETTLING); it never moves.
"""
import dataclasses
import math

from agv_core import canmon, config

from amr_base import hold_policy, wire
from amr_line import end_combo, marker_reader, order

# LineState.msg, and not free to change - see the module docstring.
IDLE, ARMED, RUNNING, HOLD, DONE, FAULT = 0, 1, 2, 3, 4, 5

STATE_NAMES = wire.LINE_NAMES

# Which holds clear themselves is amr_base.hold_policy.AUTO_CAUSES, shared with the
# executor: only the protective field (owner decision 2026-10-25, unified plan WP-A2).
# Holds that keep HIGH for the resume (2026-10-09): the protective field (a
# person stepped in).
_PARK_CAUSES = ("field",)
# An "estop" hold parks HIGH too, and decides at the resume (2026-10-23, operator:
# a protective stop must not reset HIGH). A protective trip removes torque through the
# FX3, and the drive report can arrive before /output_paths shows the field: the tick then
# sees torque off with the field still clear and calls it an E-stop. A field violation
# reported within FIELD_RACE_S of such a hold proves it was the protective field, and the
# resume restores HIGH; otherwise it was a real E-stop and the resume departs NORMAL.
# Only the speed is decided here: the hold keeps its E-stop terms (a physical Start).
# A `chain` hold (the panel says NORMAL) parks HIGH the same way: the field reported late turns it
# into a `field` hold, which restores HIGH; otherwise its resume departs NORMAL (E5, 2026-11-16).
_PARKS_HIGH = _PARK_CAUSES + ("estop", "chain")
FIELD_RACE_S = 0.5
# A rear_field hold blocked this long tells the operator to look and names MANUAL as the way on.
REAR_STUCK_S = 30.0
# A drive_fault hold taken from a link STANDBY becomes the safety cause when a drive shows Switch on
# disabled within this (the statusword can land one DriveStatus after the link flip, 2026-12-03).
DRIVE_STO_RACE_S = 0.5
# Holds an emergency relabels `estop` (E5): the ones on the safety chain's terms, the field's above
# all (it would resume by itself). The others keep their story and wait for Start anyway.
_EMERGENCY_RELABELS = ("field", "chain", "panel", "authority", "rear_field")
_SAFETY_CAUSES = (*hold_policy.SAFETY_CAUSES, "chain")
_HOLD_TEXT = {"authority": "authority lost: {why}",
              "chain": "safety stop (safety circuit, not the E-stop): {why}",
              "operator": "stopped by Reset: {why}",
              "manual": "MANUAL during the trip: {why}",
              "off_tape": "off the tape: {why}"}
# TRIP RECOVERY (manuals/trip-recovery-plan.md, owner 2026-12-09, D1-D3). A trip under way survives
# what used to end it: a Reset (hold `operator`), the selector leaving AUTO (hold `manual`, or the hold
# it was in, with a MANUAL spell), the lease withdrawn (hold `authority`), the tape lost (hold
# `off_tape`). Each waits for a physical Start and the warning. Reset held END_HOLD_S, or
# End trip on the Run page, ends it (end_trip).
#
# After a MANUAL spell the position is trusted only for a short jog: wheel travel (either way) within
# MANUAL_TRUST_M and a net turn within MANUAL_TRUST_DEG. Otherwise "position needed": the map gives the
# place back in AUTO and a Start takes it (map_position, 2026-12-22), or I am at, or End trip. The yaw is integrated only while the wheels move, so a gyro bias at rest
# adds nothing.
MANUAL_TRUST_M = 2.0
MANUAL_TRUST_DEG = 30.0
# More wheel travel or turn than this while the encoder counts were out: the last map position is old.
COUNTS_GAP_MAX_M = 0.05
COUNTS_GAP_MAX_DEG = 3.0
# Holds that keep their own story through a MANUAL spell: their Start does something of its own
# (a station departure, a zone gate, a pivot check) or the cause still stands (the E-stop). Any
# other hold becomes `manual`.
_KEEP_ON_MANUAL = ("station", "traffic", "payload", "trolley", "estop", "position")
# Holds that need the operator to say where the AGV is (relocate) before a Start (plan R3, R5).
NEEDS_POSITION = "position needed"
ESTOP_ACTIVE = "E-stop active: release it and press Reset first"


def bus_volts(v):
    """One DriveStatus bus_v reading as supply_v wants it: None unless a finite voltage above 0
    (NaN = not read; 0 = a publisher that does not set the field)."""
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return v if v == v and 0.0 < v < float("inf") else None


def auto_resume_estop_refusal(value) -> str:
    """Why line_follow_node refuses to start with this auto_resume_estop, or "" (emergency plan §4:
    with the DI09 signal an E-stop hold resumes only on a physical Start)."""
    if value:
        return ("auto_resume_estop:=true is refused (emergency-suite plan §4): an E-stop hold "
                "resumes only on a physical Start; set it false")
    return ""
# Holds a drive-link FAULT relabels (WP-A4): their own story stops mattering once the drives
# need a power cycle. Station, marker, position and payload holds keep theirs: a Start
# from them meets the fault in the pre-move check anyway.
_DRIVE_FAULT_OVERRIDES = ("field", "estop", "chain", "panel", "drives", "track", "rate", "sensor", "prereq",
                          "rear_field")
# Kink pivot (see _kink_begin): ticks without tape before a corner is called (a one-tick
# flicker at the sensor's edge is not one), and the least angle worth searching after a
# hold took the rest of kink_max_deg.
KINK_GONE_TICKS = 2
KINK_MIN_LEFT_DEG = 10.0
# The kink pivot stops inside kink_stop_mm, not centred: settle only long enough for the
# wheels to come to rest, then the follower steers the rest.
KINK_SETTLE_S = 0.3
# Right after a U-turn the tape may drop out near the centre (2026-10-24 14:08: gone 0.94 s
# after "U-turn complete" at the MRU end, track level 3, then seen again at rest at -56 mm).
# Within this much travel after the pivot, ANY loss is handled like a kink: stop, re-read,
# pivot toward the side it was last seen if it is not in view, FAULT if it is not found -
# never the silent end of the run.
POST_UTURN_M = 1.0
# Rolling corner: the follower's speed falls at this share of the drive's deceleration. The
# inner wheel slews at the full rate, so the difference between the wheels (the yaw) builds
# at the rest: at the full rate both wheels fall together and the yaw never comes.
SHED_FRACTION = 0.5


@dataclasses.dataclass(frozen=True)
class Inputs:
    """One tick's worth of the world. Booleans are already ANDed with
    freshness by the node, so nothing here has to know what time it is."""

    now: float
    dt: float

    # sensor
    sensor: dict                     # the engine's track dict
    sensor_age_s: float | None       # decode-to-now, not publish-to-now; None = never decoded
    track_ok: bool                   # usable: fresh, fast enough, tpdo
    track_cause: str                 # "" when track_ok

    # authority
    panel_valid: bool
    panel_auto: bool                 # LINE lives on the AUTO side of gating
    start_edge: bool
    start_edge_t: float | None
    reset_edge: bool
    lease_allowed: int               # ControlLease.allowed bitmask
    lease_line: int                  # ControlLease.LINE bit
    authority: tuple[str, int] | None  # (instance, generation)

    # safety chain
    torque_off: bool
    field_clear: bool | None       # None = no fresh /output_paths: UNKNOWN, not clear
    drives_fresh: bool
    # A FRESH panel image that says valid=False: the I/O island itself reports it cannot
    # read the panel. Unlike a stale image (debounced through panel_valid), this holds at
    # once (WP-A2). Defaulted so callers that predate it are unchanged.
    panel_link_lost: bool = False
    # DriveStatus.link_state ("" = unknown: no check) and .operational (None = unknown).
    # A link FAULT holds at once whatever the cached statuswords say (WP-A4).
    drive_link: str = ""
    drives_operational: bool | None = None
    # A fresh DriveStatus with a drive in Switch on disabled and no fault_code: the safety chain
    # took the torque (drive_state.safety_off). With the link in standby that is a safety stop,
    # not a drive fault (2026-12-03). Defaulted: callers that predate it read False.
    drives_sto: bool = False

    # mission engine (2026-10-02). Defaults keep plain line following, and every
    # caller that predates the engine, unchanged.
    counts: tuple | None = None      # (left, right) 6064h from /wheel_states, driver terms
    counts_per_rev: float = 0.0      # /wheel_states counts_per_wheel_rev; 0 = unknown
    wheels_still: bool = False       # both wheels below the stillness threshold, fresh
    wheels_commanded: bool = False   # the mux has a wheel command out, from any source (a jog too)
    # tracked-speed-plan-1 (2026-10-08). None = not fresh. HIGH needs both: the curve
    # guard's inputs. yaw from the gyro (odometry when the gyro is stale), v from odometry.
    yaw_rate: float | None = None    # rad/s, vehicle frame
    v_meas: float | None = None      # m/s, wheel odometry
    # The curve guard's own yaw rate (H-P1-7, WP-E7): the larger of the gyro's and the wheels', so a
    # frozen or low gyro only drops HIGH earlier. None = use yaw_rate (callers that predate it). The
    # U-turn keeps yaw_rate: its gyro check is there to catch the wheels slipping.
    curve_yaw_rate: float | None = None
    warning_scale: float = 1.0       # the mux's applied warning-field factor (/amr/mux_state)
    # MLS markers (mls-marker-plan, 2026-10-09): the /amr/line_marker snapshot, or None.
    # Logged in every state; the mission's high-zone codes set the speed while RUNNING
    # (TapeRun.markers). No marker changes the job's state.
    markers: dict | None = None
    # The tape locator (tracked plan 4): TapeRuntime.loc_state(), or None. Only a trip acts on
    # it; a Start of a trip needs it at HOME and healthy.
    loc: dict | None = None
    # Station calling (station plan P2). Read only with `calling` on; never trusted for safety.
    trolley: str = "unknown"          # "absent" | "present" | "unknown"; the node maps stale to unknown
    rear_clear: bool | None = None    # None = unknown, as field_clear
    loc_ready: bool = False           # TapeRuntime.ready; read for orders only
    # rear.field_check "stop" only: False = occupied or no data. None = the check does not act.
    rear_field_ok: bool | None = None
    rear_field_why: str = ""
    rear_field: int | None = None     # the active field (RearField.field)
    rear_field_busy: tuple = ()       # every field that is occupied, active or not
    # The panel's emergency (PanelState.emergency, emergency-suite plan Part B E5): 0 NORMAL, 1..4 not
    # (amr_base/emergency.py). None = the panel cannot say (no fresh image, or valid=False): the stop
    # is then classified from torque as before. Defaulted so callers that predate it are unchanged.
    emergency: int | None = None
    # The drives' bus voltage, (left, right) from DriveStatus (None = not read), WP-P7: a new run is
    # refused at or below monitor.bus_v_trip_low (canmon.supply_refusal). () = no reading.
    supply_v: tuple = ()


class FollowJob:
    """Arm, run, hold, stop. Owns the engine; the node owns the messages."""

    def __init__(self, follower, *, prereq_grace_s=0.5, auto_resume_clear_s=2.0,
                 auto_resume_estop=False, premove_s=0.0, premove_timeout_s=8.0,
                 calling=False, no_trolley_run=False, settle_s=5.0, holdoff_s=15.0, order_torque_wait_s=4.0):
        self.f = follower
        self.prereq_grace_s = float(prereq_grace_s)
        self.auto_resume_clear_s = float(auto_resume_clear_s)
        self.auto_resume_estop = bool(auto_resume_estop)
        # The pre-move warning (timing.auto_start_delay_s) and how long it waits for torque.
        self.premove_s = max(0.0, float(premove_s))
        self.premove_timeout_s = max(self.premove_s, float(premove_timeout_s))
        # The mission the next run uses (agv_core.mission.load output), or None for
        # plain line following. Set only while IDLE - see set_mission().
        self.mission = None
        self.result = ""            # how the last run ended at Home, for the operator
        # The guided page's speed toggle (2026-10-24): kept across runs, NORMAL again at every
        # mission load and node start. Each fresh TapeRun takes it over (_new_tape).
        self.high_select = False
        self.tape = None
        # Marker codes read by the MLS: counted and logged in every state; this tick's new
        # ones go to the speed zone while RUNNING, and are dropped in any other state.
        self.markers = marker_reader.MarkerReader()
        self._marker_new: list = []
        self.markers_ok = False
        self._marker_log = []
        # The position engine (tracked plan 4). Off (None) unless the node configures it
        # (tape_loc.live): then a site mission is a job, its trips form from machine calls.
        self._site_cfg = None       # {"params", "compile"}: locator limits, trip -> TripRoute
        self.site = None            # the parsed site mission while it is the job
        self.calls = None           # trip.CallQueue
        self._rear_stop, self._rear_since = None, 0.0  # the field behind a rear_field hold, and since when
        self.payload = None         # trip.Payload: "trolleys off at HOME", survives trips
        self.trip = None            # the trip being driven
        self.trip_route = None
        self.trip_new = None        # a route the node must seed the locator on, once
        self.trip_note = ""         # how the last trip ended
        # Station calling (station plan 4.2). All of it stays empty with calling False.
        self.calling = bool(calling)
        self.no_trolley_run = self.calling and bool(no_trolley_run)
        self.holdoff_s = float(holdoff_s)
        self.order_torque_wait_s = max(self.premove_s, float(order_torque_wait_s))
        self.order = None           # order.OrderRun: the current or last accepted order
        self._order_req = None      # one request, for one tick. Read only in _order_take
        self._cancel_req = None     # (order id, action id, end the trip), for one tick
        self._settle = order.Settle(settle_s)
        self._holdoff_until = 0.0
        self._torque_latched = False
        self._home_base = None      # encoder counts at At home / at rest after arrival
        self._home_pending = False  # arrived: the baseline is taken once the wheels are at rest
        self._now = None
        self._counts_now = None
        self._i = None              # the latest Inputs, for hooks that get none
        self._not_ready = []
        self.refusal = {"seq": 0, "type": "", "order_id": "", "reason": ""}
        self.start_refused = None   # (node, reason) until the next press
        self.cancel_result = {"seq": 0, "action_id": "", "status": "", "error": ""}
        self.station_events = []    # (code, text) for the node
        # RELEASE zones (contract v1.6 section 13). zones: the ZoneClient (node, with calling on); it
        # outlives every trip and the layer (its file). _zones_fn: the map revision's zone polygons.
        self.zones = None
        self._zones_fn = None
        self._zones_seen = (None, False)    # (when, any zone drawn): the polygon check, cached
        self._zone_lost = ""                # requestId revoked while inside: stop, until Reset (13.7)
        # The node sets these once, so no reset may clear them.
        self.map_fix = None         # TapeRuntime.map_fix, map_take: the place from the map (None = I am
        self.map_take = None        # at only)
        self.map_blind = None       # TapeRuntime.pose_blind: moved unseen, so the last pose is old
        self.reset()

    # -- lifecycle ---------------------------------------------------------
    def reset(self):
        self.state = IDLE
        self.hold_cause = ""
        self._hold_since = None     # first tick of the current hold
        self._drive_fault_standby = False  # this drive_fault hold came from a link STANDBY
        self._hold_note = ""
        self._estop_was_field = False  # this "estop" hold saw the field within FIELD_RACE_S
        self.reason = ""
        self.accepted_t = None      # when the Start that began this run was accepted
        self.refused = None         # why the last Start was refused, until the node reports it
        self._binding = None        # (instance, generation) the run belongs to
        self._loc = None            # the latest tape-locator snapshot (Inputs.loc), for at_home()
        self._prereq = hold_policy.Debounce()
        self._auto_since = None
        self._resume_pending = False
        # The engine has no run odometer - _track_gap_m is distance since the
        # tape was last seen, which is a different question. Integrated here.
        self.followed_m = 0.0
        self._resume_at = None
        self._premove = None        # {"kind", "since", "back"} while ARMED
        self.diag = {}
        self._counts_ref = None     # encoder counts at the last tick, for wheel travel
        self._counts_last = None    # the last counts there were, kept through a gap
        self.step_m = None          # wheel travel this tick, None when counts are unavailable
        # Wheel travel with the line sensor silent, or on a marker run with the marker stream
        # down, the decel into the hold included (WP-A3). Survives a HOLD; a new run and a
        # Start that has shown it to the operator clear it.
        self.blind_m = 0.0
        self.kink = None            # the kink pivot in progress, see _kink_begin()
        self.kinks = 0              # kink pivots this run
        from amr_line.corner import CornerTurn  # noqa: PLC0415  (profile-dependent)
        self.corner = CornerTurn()  # the rolling corner, see _corner_shape()
        self.corners = 0            # rolling corners this run
        self._edge_gone = 0         # ticks the tape has been gone after leaving at the edge
        self.ended_at_end = False   # DONE "track lost": the guide page may force the U-turn there
        self._post_uturn_m = None   # travel since the last U-turn, while under POST_UTURN_M
        self.continue_armed = False  # guide page: the next Start continues this run (same phase)
        self._end_gone = 0          # ticks the tape has been gone with a U-turn read pending
        self._manual = None         # a MANUAL spell during a held trip: {"travel", "yaw_deg", "unknown"}
        self._need_pos = ""         # why this held trip needs its position (map, I am at) before a Start
        self._map_asked = None      # (time, S) of a first Start on a place that needs a second one
        self._moved_by_hand = False  # the resume after a MANUAL spell or I am at: the PID starts afresh
        if self.trip is not None:
            self._trip_abort("reset")
        if getattr(self, "zones", None) is not None:
            self.zones.operator_reset()     # ZONE_RELEASE_LOST ends here (13.7)
        self._zone_lost = ""
        self.tape = self._new_tape()
        self.f.reset()

    def _new_tape(self):
        """A fresh mission state for one run: stage, latches and cursor start over."""
        from amr_line.tape_run import TapeRun  # noqa: PLC0415  (profile-dependent)

        if self.site is not None:
            if self.trip is None:
                return TapeRun(None)            # between trips: nothing to act on
            from amr_line.site_run import SiteRun  # noqa: PLC0415
            order_id = self.order.order_id if self._order_active() else ""
            return SiteRun(self.site, self.trip, self.trip_route, self._site_cfg["params"],
                           zones=self.zones if self.calling else None, order_id=order_id)
        t = TapeRun(self.mission)
        if t.high_select is not None:
            t.high_select = self.high_select
        return t

    def order_branch(self, side):
        """The engineer's branch order (guided mission). Returns (ok, message). Chooses a tape
        at the next fork only; it never starts, resumes or speeds anything."""
        if self.tape is None:
            return False, "no mission loaded"
        return self.tape.order(side)

    def force_u_turn(self, on):
        """The guide page's fallback: the next tape end is the U-turn. Returns (ok, message).
        Running: it changes what the tape end means. DONE at the tape end on the way out: the
        NEXT physical Start pivots there instead of starting a new run. It never starts,
        resumes or speeds anything by itself."""
        if self.tape is None:
            return False, "no mission loaded"
        if self.tape.guided and self.tape.g_uturn:
            # guided.uturn (no marker_run): the approach starts at once, so only in a run
            if on and self.state not in (RUNNING, HOLD):
                return False, "no run: the U-turn at tape end only while running"
            return self.tape.force_u_turn(on)
        if not (self.tape.guided and self.tape.mrun):
            return self.tape.force_u_turn(on)       # refused there, with the reason
        if self.state == DONE:
            if not self.ended_at_end:
                return False, "the run is over: a forced U-turn only while running or at the tape end"
            ok, msg = self.tape.force_u_turn(on)
            if ok and on:
                msg = (f"U-turn armed at the tape end: press the physical Start (AUTO) to pivot "
                       f"{self.tape.mrun['direction']} here and drive back")
            return ok, msg
        if self.state not in (RUNNING, HOLD):
            return False, "no run: a forced U-turn only while running or at the tape end"
        return self.tape.force_u_turn(on)

    def continue_on_start(self, on):
        """Guide page: a guided run that ended "track lost" (a U-turn that left the AGV off
        the tape, a lost tape) continues on the NEXT physical Start from where the engineer
        put it back on the tape - same phase and distances - instead of a new run from
        "out" (2026-10-24 13:43: a new run from the MRU end took the home strip for the
        U-turn). Returns (ok, message). It never starts anything by itself."""
        if self.tape is None or not (self.tape.guided and self.tape.mrun):
            return False, "continue only in a guided marker mission"
        if self.state != DONE or not self.ended_at_end:
            return False, "nothing to continue: only after the run ended \"track lost\""
        self.continue_armed = bool(on)
        if not on:
            return True, "continue cancelled: the next Start begins a new run"
        return True, (f"continue armed ({self.tape.mrun_phase} phase): put the AGV on the tape facing "
                      f"the way to go, then press the physical Start (AUTO)")

    def select_speed(self, high):
        """The guided page's speed toggle. Returns (ok, message). HIGH only lets the marker
        pair grant HIGH; it never starts, resumes or speeds anything by itself."""
        if self.tape is None:
            return False, "no mission loaded"
        ok, msg = self.tape.select_speed(high)
        if ok:
            self.high_select = bool(high)
        return ok, msg

    # -- trips (tracked plan 4): calls, the payload, the position engine ---------------------
    def configure_site(self, params, compile_trip, zones_fn=None):
        """Let a site mission be the job (tape_loc.live). compile_trip(trip) -> TripRoute or a
        RouteError; params: the locator limits (tape_locator.Params); zones_fn() -> the map revision's
        RELEASE zones {id: polygon} (contract v1.6 section 13), read to refuse orders without one."""
        self._site_cfg = {"params": params, "compile": compile_trip}
        self._zones_fn = zones_fn
        from amr_line import trip as tripmod  # noqa: PLC0415
        if self.payload is None:
            self.payload = tripmod.Payload()

    def trip_call(self, machine, now):
        """A call from Run → Calls. With station calling on, every call comes from the station buttons
        (one queue, owner 2026-11-13): no new call is taken here, MRU or BTU. A call already waiting is
        never removed by that: it stays until served or cancelled by a person, and station orders keep
        refusing with LOCAL_TRIP while it waits."""
        if self.calls is None:
            return False, "no site mission is the job: calls are taken only while it is"
        if self.calling:
            return False, "station calling is on: calls come from the station buttons"
        return self.calls.call(machine, now)

    def trip_cancel(self, machine):
        if self.calls is None:
            return False, "no site mission is the job"
        if self.calls.cancel(machine):
            if self.calling:
                self._settle.restart(self._now)     # it can clear LOCAL_TRIP
            return True, f"{machine}'s call cancelled"
        return False, f"{machine} is not waiting" + (" (it is on the trip being driven: Clear stops it)"
                                                     if self.trip and machine in self.trip.machines else "")

    def confirm_released(self):
        """Run → Calls: every trolley of this trip is off (the HOLD payload before the U-turn).
        It records; the vehicle moves only on the physical Start."""
        if self.calling:
            return False, "the rear lidar decides"
        if self.trip is None:
            return False, "no trip is being driven"
        self.trip.confirm_released()
        return True, "releases confirmed: press the physical Start to pivot"

    def confirm_off(self):
        """Run → Calls: the trolleys are off at HOME; the next trip may leave the bay."""
        if self.calling:
            return False, ("press the physical START at HOME" if self.no_trolley_run
                           else "the rear lidar decides")
        if self.payload is None:
            return False, "no site mission is the job"
        if self.trip is not None:
            return False, "a trip is being driven: confirm at HOME once it has ended"
        self.payload.confirm_off()
        self._zones_trolleys_off()
        return True, "trolleys off at HOME confirmed: the next trip may leave"

    def trip_status(self):
        """For Run → Calls and LineState: (trip, next, queue, payload)."""
        if self.calls is None:
            return {"trip": "", "trip_next": "", "trip_queue": "", "trip_payload": ""}
        q = " ".join(m for m, _t in self.calls.pending)
        g = self.calls.ready_group()
        nxt = self.tape.next_event() if hasattr(self.tape, "next_event") else ""
        if g is not None and self.trip is None:
            nxt = f"{g} trip formed: press Start at {self.site['HOME']}"
        ok, why = self.payload.may_leave()
        if self.calling:
            why = self._leave_check(self._i) if self._i is not None else "rear lidar: no reading yet"
            if not why and self._home_confirm_needed():
                why = f"{self.payload.why}: unhitch the trolleys, then press START at {self.site['HOME']}"
            ok = not why
        return {"trip": self.trip.describe() if self.trip else self.trip_note,
                "trip_next": nxt, "trip_queue": q, "trip_payload": "" if ok else why}

    def serve_status(self):
        """The machine operator's view (manuals/home-hmi-plan.md), for LineState: display only."""
        out = {"trip_machines": "", "serve_machines": "", "serve_work": "", "serve_stopped": False,
               "serve_uturn": ""}
        if self.trip is None:
            if (self._home_confirm_needed() and self.state in (IDLE, DONE) and self._i is not None
                    and self.parked_at_home(self._i)):
                out.update(serve_work="home", serve_stopped=True)
            return out
        out["trip_machines"] = " ".join(self.trip.machines)
        if not hasattr(self.tape, "serving"):
            return out
        sid, at, turn = self.tape.serving()
        stopped = at and self.state in (HOLD, ARMED)
        row = next((p for p in self.trip.plan if p["id"] == sid), None)
        if row is None:
            return out
        work = row["work"]
        out.update(serve_machines=" ".join(mc for mc, _kind in work), serve_stopped=stopped,
                   serve_work=work[0][1] if work else row["role"],
                   serve_uturn="" if at and not stopped else turn)
        return out

    def idle_for_position(self):
        """Nothing is running that a position check could disturb (position_confirm)."""
        return self.state in (IDLE, DONE) and self.trip is None and not self._order_active()

    def parked_at_home(self, i: Inputs):
        """The locator says HOME, and no wheel has moved since At home or arrival. Calling only: the job
        keeps the wheel baseline then."""
        return bool(self.calling and self.site is not None and self._site_at_home(i.loc)[0]
                    and not self._home_moved(i))

    def _site_at_home(self, loc):
        """(at HOME, why not) from the locator, for a trip's Start."""
        from amr_line import site_run  # noqa: PLC0415
        p = self._site_cfg["params"]
        if not loc or not loc.get("started"):
            return False, f"the tape locator is not running: press At home at {self.site['HOME']}"
        if loc.get("lost"):
            return False, f"localization LOST ({loc['lost']}): At home at {self.site['HOME']}"
        off = loc.get("home_offset")
        if off is None or abs(off) > site_run.HOME_START_M:
            far = f" ({off:+.2f} m from it)" if off is not None else ""
            return False, f"not at {self.site['HOME']}{far}: a trip starts there"
        if loc["sigma"] > p.sigma_junction_m:
            return False, f"position uncertain at {self.site['HOME']} (sigma {loc['sigma']:.3f} m)"
        return True, ""

    def _trip_check(self, i: Inputs):
        """What a trip's Start needs: the trolleys off (confirmed by hand, or the rear lidar with
        calling on), a formed trip, the AGV at HOME. Runs every tick of the warning too."""
        if self.calling:
            why = self._leave_check(i)
            if why:
                return why
        elif self.trip is None:
            ok, why = self.payload.may_leave()
            if not ok:
                return why
        if self.trip is None and self.calls.ready_group() is None:
            need = self.site["TRIP_CALLS"]
            return f"no trip formed: {need} call{'s' if need > 1 else ''} of one group needed"
        ok, why = self._site_at_home(i.loc)
        if ok and self._order_in_warning() and self._home_moved(i):
            return f"the AGV moved since At home at {self.site['HOME']}"
        return "" if ok else why

    def _trip_take(self):
        """Form the trip and compile its route. "" or why not (the calls are put back)."""
        trip = self.calls.take()
        try:
            route = self._site_cfg["compile"](trip)
        except ValueError as e:         # tape_graph.RouteError / GraphError
            self.calls.restore(trip)
            return f"trip {trip.describe()} cannot be driven: {e}"
        self.trip, self.trip_route, self.trip_new = trip, route, route
        self.trip_note = ""
        return ""

    def _trip_abort(self, why):
        trip, self.trip = self.trip, None
        if self.zones is not None:
            self.zones.drop_unused()        # REQUESTED holds nothing; a grant stays (advisor 4)
        done = ", ".join(sorted(trip.served)) or "nothing"
        self.trip_note = f"trip {trip.describe()} ABORTED ({why}); served: {done}"
        if self.tape is not None:
            self.tape.events.append(("warn", self.trip_note + f" - bring the AGV to {self.site['HOME']}"))
        if self._order_active():
            self._order_abort(why)

    def set_mission(self, mission):
        """Choose the job for the next run. Refused unless IDLE or DONE: a run's
        latches belong to the job it started with."""
        out = self._set_mission(mission)
        if self.calling and out[0]:
            self._settle.restart(self._now)     # it can make the site mission the job again
        return out

    def _set_mission(self, mission):
        if self.state not in (IDLE, DONE):
            return False, f"cannot change the job while {STATE_NAMES[self.state]}: clear first"
        if mission is not None and str(mission.get("SCHEMA", "")).startswith("site"):
            return self._set_site(mission)
        self.site = self.calls = None
        self.mission = mission
        self.result = ""
        self.high_select = False
        self.tape = self._new_tape()
        name = mission["MISSION_NAME"] if mission else "none"
        if not mission or name == "empty":
            return True, "plain line following"
        return True, f"mission {name}"

    def _set_site(self, site):
        if self._site_cfg is None:
            return False, (f"{site['MISSION_NAME']} drives trips only with tape_loc.live: true "
                           f"(the position engine is off - it shadows)")
        from amr_line import trip as tripmod  # noqa: PLC0415
        self.mission, self.result = None, ""
        self.site = site
        self.calls = tripmod.CallQueue(site)
        self.high_select = False
        self.tape = self._new_tape()
        return True, (f"site mission {site['MISSION_NAME']}: trips form from machine calls "
                      f"({site['TRIP_CALLS']} a trip), Start at {site['HOME']}")

    def at_home(self):
        """(at_home, why_not). Only a site mission knows Home: it answers with the trip's own
        predicate (_site_at_home, what a Start checks). (False, "") otherwise."""
        if self.site is not None:
            return self._site_at_home(self._loc)
        return False, ""

    def _source_check(self, i: Inputs):
        """The mission's position source: a marker run's MLS markers."""
        if self.tape is not None and self.tape.needs_markers and not (i.markers or {}).get("ok", False):
            return "MLS markers down (the run's U-turn and home stop are markers)"
        return ""

    def _job_check(self, i: Inputs):
        """What a Start from IDLE/DONE needs beyond the vehicle prerequisites.

        A run may start anywhere on the line (operator, 2026-10-09: demo runs of the speed
        zones, stopped by a person).
        """
        why = canmon.supply_refusal(i.supply_v, config.MON_BUS_V_TRIP_LOW)
        if why:
            return why
        src = self._source_check(i)
        if src:
            return src
        if self.site is not None:
            return self._trip_check(i)
        return ""

    def _home_confirm_needed(self):
        """Station calling with no rear lidar, and the trolleys not yet confirmed off at HOME."""
        return bool(self.calling and self.no_trolley_run and self.payload is not None
                    and not self.payload.may_leave()[0])

    def _home_confirm(self, i: Inputs):
        """A physical START while _home_confirm_needed(): the trolleys are off, nothing else. It never
        arms or moves; it restarts SETTLING so the operator can step away before an order comes."""
        why = ("a trip is being driven" if self.trip is not None
               else "a station order is active" if self._order_active()
               else "a call is waiting" if self.calls is not None and self.calls.pending
               else "" if self.parked_at_home(i)
               else f"not parked at {self.site['HOME']}: press At home there first")
        if why:
            self.reason = f"Start refused: {why}"
            self.refused = why
            return 0.0, 0.0
        self.payload.confirm_off()
        self._zones_trolleys_off()
        self._settle.restart(self._now)
        self.reason = f"at {self.site['HOME']}: trolleys off confirmed (START); ready for a station call"
        self.station_events.append(("HOME_TROLLEYS_CONFIRMED",
                                    f"trolleys off at {self.site['HOME']} confirmed by START"))
        return 0.0, 0.0

    def _start(self, i: Inputs):
        """The physical Start from IDLE or DONE: check, then the pre-move warning.

        The press itself is the operator's intent; there is no software arm in
        front of it. (A station order takes its own path: _order_start.) A refused press
        is dropped, not remembered: the node hands
        each edge to exactly one tick, so a Start pressed while the field was
        blocked cannot run the vehicle later when the field clears. Torque is not
        a prerequisite: the drives are powered BY this Start (ARMED).
        """
        pre = self._prerequisite(i, torque=False) or self._job_check(i)
        if pre:
            self.reason = f"Start refused: {pre}"
            self.refused = pre      # the node turns this into one operator event
            return 0.0, 0.0
        if self.site is not None:
            why = self._trip_take()
            if why:
                self.reason = f"Start refused: {why}"
                self.refused = why
                return 0.0, 0.0
        self._binding = i.authority
        at_end = self.state == DONE and self.ended_at_end and self.tape is not None
        kind = ("uturn" if at_end and self.tape.uturn_forced
                else "continue" if at_end and self.continue_armed else "start")
        return self._begin_premove(i, kind)

    def _depart(self, i: Inputs):
        """A run from IDLE/DONE begins: fresh engine, fresh mission state."""
        self.result = ""
        self.ended_at_end = self.continue_armed = False
        self.f.reset()
        self.tape = self._new_tape()
        self.followed_m = 0.0
        self.blind_m = 0.0
        self.accepted_t = i.now
        if self._order_active():
            self.order.departed = True
        self.hold_cause = ""
        self._prereq.reset()
        self._auto_since = None
        self._resume_pending = False
        self._resume_at = None
        self.state = RUNNING
        self.reason = "running"
        self.tape.depart(i.now)
        if self.tape.fault:
            return self._tape_fault()
        return 0.0, 0.0

    # -- the pre-move warning (ARMED) --------------------------------------
    def wants_power(self):
        """What LineState.drive_power asks of drive_node's power policy (amr_base.arm_policy):
        the pre-move warning, a run, and holds that resume by themselves. Idle, DONE, FAULT
        and holds that wait for a physical Start leave the drives in standby."""
        return self.state in (ARMED, RUNNING) or self.auto_resume()

    def _begin_premove(self, i: Inputs, kind):
        """kind: start (IDLE/DONE), resume (a hold that waited for Start), station."""
        self._premove = {"kind": kind, "since": i.now, "back": (self.state, self.hold_cause, self.reason)}
        self.state = ARMED
        self._prereq.reset()
        return self._premove_tick(i)

    def _premove_cancel(self, why):
        back_state, back_cause, _ = self._premove["back"]
        kind = self._premove["kind"]
        self._premove = None
        self._prereq.reset()
        self.state, self.hold_cause = back_state, back_cause
        if kind in ("start", "uturn", "continue"):
            self._binding = None
        if kind == "start" and self._order_in_warning():
            self.trip = self.trip_route = None  # never entered the queue: nothing to restore
            self._order_cancelled(self._order_cause(), why)
        elif kind == "start" and self.trip is not None:
            self.calls.restore(self.trip)       # not driven: the calls wait again
            self.trip = self.trip_route = None
        if self.calling and kind == "station":
            self._start_refuse(order.WARNING_CANCELLED)
        self.reason = f"Start cancelled: {why}"
        self.refused = why
        return 0.0, 0.0

    def _premove_tick(self, i: Inputs):
        """ARMED: alarm horn on (panel), power asked for; go once the warning has run AND the
        drives have torque. Nothing moves here: the node publishes no command while ARMED."""
        pm = self._premove
        kind = pm["kind"]
        if kind != "start":
            # Held state carries on as in HOLD.
            self.tape.scan(i.now, False, self.f)
            self.tape.marker_lost = None
            if self.tape.fault:
                self._premove = None
                return self._tape_fault()
            self.tape.steer(i.sensor, self.f.followed_mm, held=True)  # junctions frozen
            if self.hold_cause == "station" or self.hold_cause in _PARKS_HIGH:
                self.tape.parked(self.step_m)
        pre = self._prerequisite(i, torque=False) or (
            self._job_check(i) if kind == "start" else self._source_check(i))
        if self.calling and kind == "station" and not pre:
            pre = self._start_lock_text(self._start_interlock(i))
        if i.field_clear is False or (self.calling and kind == "start" and i.rear_clear is False):
            return self._premove_cancel(pre)
        if pm["back"][1] == "rear_field" and self._rear_blocked(i):
            return self._premove_cancel(self._rear_blocked(i))   # occupied again during its own warning
        if self._prereq_held(i.now, pre):
            return self._premove_cancel(pre)
        waited = i.now - pm["since"]
        powered = not i.torque_off and i.drives_fresh
        if not pre and hold_policy.premove_ready(waited, self.premove_s, i.drives_fresh, i.torque_off):
            z = self._zone_block(i) if kind in ("station", "resume") else None
            if z is not None:
                return self._traffic_back(z)
            return self._premove_go(i)
        # An order waits less than a physical Start: an E-stop released later must not let a stale
        # warning move. The latch means an E-stop that stays pressed gets one horn cycle only.
        order_wait = kind == "start" and self._order_in_warning()
        limit = self.order_torque_wait_s if order_wait else self.premove_timeout_s
        if waited >= limit:
            if order_wait:
                self._torque_latched = True
            return self._premove_cancel(hold_policy.premove_timeout_text(
                limit, "safety chain open? release the E-stop and press Reset"))
        left = max(0.0, self.premove_s - waited)
        self.reason = (f"Start: warning, moving in {left:.1f} s" if powered or left > 0
                       else "Start: waiting for the drives to power up")
        return 0.0, 0.0

    def _premove_go(self, i: Inputs):
        kind = self._premove["kind"]
        back_cause = self._premove["back"][1]
        self._premove = None
        self._prereq.reset()
        if kind == "start":
            return self._depart(i)
        if kind == "continue":
            # The run that ended "track lost" goes on where the engineer put the AGV back on
            # the tape: same phase (out/back), same distances, so home is still home.
            self.ended_at_end = self.continue_armed = False
            self.state, self.hold_cause = RUNNING, ""
            self.f.reset()
            self.tape.continue_run()
            self.reason = f"continued on Start ({self.tape.mrun_phase or 'run'})"
            return 0.0, 0.0
        if kind == "uturn":
            # The run that ended at the tape end goes on: same mission state, the forced
            # U-turn from standstill (spin, reacquire, back), then the way home.
            self.ended_at_end = False
            self.state, self.hold_cause = RUNNING, ""
            self.f.reset()
            if not self.tape.turn_here():
                return self._uturn_fault("the forced U-turn was no longer armed")
            self.f.hard_stop()
            self.reason = "U-turn on Start at the tape end"
            return 0.0, 0.0
        self.state = RUNNING
        if kind == "station":
            where = (self.tape.stop or {}).get("where", "station")
            tag = (self.tape.stop or {}).get("tag")
            self.hold_cause = ""
            if self._order_active():
                self.order.left(tag)
            self.tape.depart(i.now, resumed_tag=tag)
            if self.tape.fault:
                return self._tape_fault()
            self.reason = f"departed {where}"
            return 0.0, 0.0
        self._resume_speed(back_cause)
        if self._moved_by_hand or back_cause in ("off_tape", "operator", "manual"):
            # The PID history and any corner search describe where it was, not where it stands now.
            self.f.reset()
            self.kink = None
            self._edge_gone = self._end_gone = 0
            self._moved_by_hand = False
        self.hold_cause = ""
        self.reason = "resumed on Start"
        return 0.0, 0.0

    def clear(self, why="cleared"):
        """Disarm. The node zeroes the command immediately on this. With calling on it is refused
        in FAULT: going to IDLE with no Reset would release a waiting order with only the horn."""
        if self.calling:
            if self.state == FAULT:
                return False
            self._settle.restart(self._now)
        moving = self.state in (RUNNING, HOLD)
        self.state = IDLE
        self._premove = None
        self._manual = None
        self._need_pos = ""
        self.hold_cause = ""
        self.accepted_t = None
        self._binding = None
        self._prereq.reset()
        self._auto_since = None
        self._resume_pending = False
        self._resume_at = None
        self.followed_m = 0.0
        self.f.hard_stop()
        if self.trip is not None:
            self._trip_abort(why)
        self.tape = self._new_tape()
        self.reason = why
        return moving

    # -- trip recovery (manuals/trip-recovery-plan.md, owner 2026-12-09) --------------------------
    def _trip_under_way(self):
        """A trip that has left HOME and not ended: RUNNING, held, or in the warning of a Start that
        continues it (a Start from HOME that is still in its warning has driven nothing)."""
        if self.trip is None:
            return False
        if self.state == ARMED:
            return self._premove is not None and self._premove["kind"] != "start"
        return self.state in (RUNNING, HOLD)

    def end_trip(self, why):
        """End the trip on purpose (D2): Reset held END_HOLD_S (AUTO or MANUAL), or End trip on the Run page.
        The order ends TRIP_ABORTED, the station holds Z1 as for any early end. (ok, message)."""
        if not self._trip_under_way():
            return False, "no trip under way"
        self.clear(why=f"ended by the operator ({why})")
        self.reason = f"trip ended ({why}): bring the AGV to {self.site['HOME']}"
        return True, self.reason

    def _reset_keeps_trip(self, req):
        """D1: a Reset during a trip stops it and holds; it never ends the trip. RUNNING holds
        `operator`, a warning is cancelled back to its hold, a hold stays what it was."""
        self._order_refuse_in_state(req)
        if self.state == ARMED:
            self._premove_cancel("Reset")
        elif self.state == RUNNING:
            self._hold("operator", "Reset pressed")
        note = (f"Reset seen: Start continues the trip; Reset held {end_combo.END_HOLD_S:g} s "
                "(or End trip on Run) ends it")
        if not self._hold_note:
            self._hold_note = note
        self.reason = f"held ({self.hold_cause}): {note}"
        if self.tape is not None:
            self.tape.events.append(("info", f"Reset during the trip: held ({self.hold_cause}), "
                                             f"the trip goes on"))
        return 0.0, 0.0

    @staticmethod
    def _tape_seen(i):
        return bool((i.sensor or {}).get("has_track"))

    @staticmethod
    def _selector_left(i):
        return bool(i.panel_valid and not i.panel_auto)

    def _authority_lost(self, i, why):
        """The selector left AUTO, or LEASE_LINE was withdrawn on a fresh lease. Returns the tick's
        command, or None to carry on through the tick."""
        if self._selector_left(i):
            if self._manual is not None:
                return None                     # already held for the spell
            if self._trip_under_way():
                return self._to_manual(why)
            self._hold("authority", why)        # a plain run: as before, Reset to clear
            self.state = FAULT
            return 0.0, 0.0
        # LEASE_LINE withdrawn (R3/R8): the supervisor holds authority back (an emergency, a stalled
        # executor). Never the end of the run: the lease is a prerequisite of every Start.
        if i.emergency:
            return None                         # the E-stop below holds it as `estop`
        if self.state == HOLD:
            return None
        if self.state == ARMED:
            return self._premove_cancel(why)
        self._hold("authority", why)
        return 0.0, 0.0

    def _new_spell(self, S=None):
        """S: where the trip stood when the spell began, None when it did not know."""
        self._map_asked = None
        return {"travel": 0.0, "yaw_deg": 0.0, "unknown": "", "S": S, "gap": None}

    def _to_manual(self, why):
        """D3: the selector left AUTO during a trip. RUNNING holds `manual`; a hold keeps its story if
        its Start does something of its own, else it becomes `manual`. The spell is tracked from here."""
        if self.state == ARMED:
            self._premove_cancel(why)
        if self.state == RUNNING:
            self._hold("manual", why)
        elif self.state == HOLD and self.hold_cause not in _KEEP_ON_MANUAL:
            if self.tape is not None:
                self.tape.drop_high("hold (manual)")
            self.hold_cause = "manual"
            self._hold_since = self._auto_since = None
        known = not self._need_pos and not (self._loc or {}).get("lost")
        self._manual = self._new_spell(getattr(self.tape, "S", None) if known else None)
        if self._counts_ref is None:
            self._manual["gap"] = self._counts_last     # the counts were already missing at this tick
        self.reason = f"held ({self.hold_cause}): MANUAL: jog as needed, then AUTO and Start"
        if self.tape is not None:
            self.tape.events.append(("warn", f"selector left AUTO during the trip: held ({self.hold_cause}); "
                                             f"the trip goes on after AUTO and Start"))
        return 0.0, 0.0

    def _manual_track(self, i):
        """Wheel travel (either way) and the net turn of a MANUAL spell. The turn counts only while the
        wheels move, so a gyro bias at rest adds nothing."""
        m = self._manual
        moving = not i.wheels_still
        if self.step_m is None:
            if moving and not m["unknown"]:
                m["unknown"] = "no encoder counts while the AGV was moved"
            self._manual_gap(i, m)
            return
        m["travel"] += abs(self.step_m)
        if moving:
            if i.yaw_rate is None:
                if not m["unknown"] and self.step_m > 0.0:
                    m["unknown"] = "no yaw rate while the AGV was moved"
            else:
                m["yaw_deg"] += math.degrees(i.yaw_rate * i.dt)

    def _manual_gap(self, i, m):
        """The counts are out, or back: travel in between was seen by neither the locator nor AMCL, so the
        last map position is old."""
        from amr_line import uturn  # noqa: PLC0415

        if i.counts is None or not i.counts_per_rev:
            m["gap"] = m["gap"] or self._counts_last
            return
        gap, m["gap"] = m["gap"], None
        if gap is None or self.map_blind is None:
            return
        if uturn.unsigned_travel_m(i.counts, gap, i.counts_per_rev) > COUNTS_GAP_MAX_M \
                or abs(uturn.pivot_deg(gap, i.counts, i.counts_per_rev, "ccw")) > COUNTS_GAP_MAX_DEG:
            self.map_blind()

    def _manual_why(self):
        """Why the position after the spell cannot be trusted, or ""."""
        m = self._manual
        if m is None:
            return ""
        if m["unknown"]:
            return m["unknown"]
        if m["travel"] > MANUAL_TRUST_M:
            return f"moved {m['travel']:.1f} m by hand (over {MANUAL_TRUST_M:g} m)"
        if abs(m["yaw_deg"]) > MANUAL_TRUST_DEG:
            return f"turned {m['yaw_deg']:+.0f} deg by hand (over {MANUAL_TRUST_DEG:g} deg)"
        return ""

    def _recover_tick(self, i, pre):
        """A held trip after a MANUAL spell, or one that needs I am at: no Start until the position is
        trusted and the selector is back in AUTO. The Start then goes to the hold's own handling."""
        cause = self.hold_cause
        why = self._manual_why()
        if why and not self._need_pos:
            self._need_pos = why
            if self.tape is not None:
                self.tape.events.append(("warn", f"{NEEDS_POSITION}: {why}"))
        if self._need_pos:
            by_map = self.map_fix is not None and self._manual is not None
            if by_map and i.panel_valid and i.panel_auto:
                return self._map_tick(i, pre)
            how = ("in MANUAL put the AGV back on the trip's tape, then AUTO: the map finds the place; or I am "
                   "at on Run" if self.map_fix is not None else
                   "in MANUAL put the AGV on the tape at a stop or junction of the trip, then I am at on Run")
            self.reason = (f"held ({cause}): {NEEDS_POSITION} ({self._need_pos}): {how}; or end the trip "
                           f"(hold Reset {end_combo.END_HOLD_S:g} s)")
            return 0.0, 0.0
        if self._selector_left(i):
            self.reason = f"held ({cause}): MANUAL: jog as needed, then AUTO and Start"
            return 0.0, 0.0
        p = self._prerequisite(i, torque=False) or (
            "" if self._tape_seen(i) else "the tape is not under the sensor")
        if i.start_edge and not p:
            m, self._manual = self._manual, None
            self._moved_by_hand = True
            if m is not None and self.tape is not None:
                self.tape.events.append(("info", f"back in AUTO after MANUAL ({m['travel']:.2f} m, "
                                                 f"{m['yaw_deg']:+.0f} deg): Start continues the trip"))
            return self._hold_tick(i, pre)
        self.reason = (f"held ({cause}): back in AUTO: press Start to continue the trip"
                       + (f" ({p})" if p else ""))
        return 0.0, 0.0

    def _map_choice(self, i):
        """(map_position.Choice, Fix): the place the map gives this trip, against what the trip has done."""
        from amr_line import map_position as mp  # noqa: PLC0415

        t = self.tape
        fix = self.map_fix(t.route.ident)
        return mp.choose(fix, t.route, self.trip, reached=t.attach_reached(), back=t.phase == "back",
                         zones=t.rz, granted=t.zone_granted, trolley=i.trolley,
                         tracks=(i.sensor or {}).get("tracks")), fix

    def _map_tick(self, i, pre):
        """Back in AUTO with the position lost (owner, 2026-12-22): the map gives the place and a Start takes
        it, then the warning as for any Start. A place that is not sure needs a second Start."""
        from amr_line import map_position as mp  # noqa: PLC0415

        cause, m = self.hold_cause, self._manual
        pick, fix = self._map_choice(i)
        end = f"or end the trip (hold Reset {end_combo.END_HOLD_S:g} s)"
        if pick.kind == "no":
            self._map_asked = None
            self.reason = (f"held ({cause}): {NEEDS_POSITION}: {pick.text}. MANUAL to move it, or I am at on "
                           f"Run; {end}")
            return 0.0, 0.0
        p = self._prerequisite(i, torque=False) or ("" if self._tape_seen(i) else "the tape is not under the "
                                                    "sensor")
        if not p and (i.counts is None or not i.counts_per_rev or m["gap"] is not None):
            p = "no encoder counts yet"         # the map position may be from before the gap
        p = p or ("" if i.wheels_still else "the wheels move")
        press = i.start_edge and not p
        if pick.kind == "end":
            if press:
                self.end_trip(f"Start at {self.site['HOME']}, the trip half done")
                return 0.0, 0.0
            self.reason = f"held ({cause}): the map has the AGV at {pick.text}" + (f" ({p})" if p else "")
            return 0.0, 0.0
        doubt = "" if fix.sure else fix.note
        if not doubt and (m["S"] is None or abs(pick.S - m["S"]) > m["travel"] + mp.PLAUSIBLE_M):
            doubt = ("the trip did not know its place before" if m["S"] is None else
                     f"{abs(pick.S - m['S']):.1f} m from where it was held, moved {m['travel']:.1f} m by hand")
        asked = self._map_asked
        if asked is not None and (i.now - asked[0] > mp.CONFIRM_S or abs(asked[1] - pick.S) > mp.LATERAL_M):
            asked = self._map_asked = None
        if press and doubt and asked is None:
            self._map_asked = asked = (i.now, pick.S)
            press = False
        if not press:
            ask = ("check the place, then press Start again to continue" if asked is not None else
                   "press Start twice to continue" if doubt else "press Start to continue the trip")
            self.reason = (f"held ({cause}): the map has the AGV at {pick.text}: {ask}; {end}"
                           + (f" ({doubt})" if doubt else "") + (f" ({p})" if p else ""))
            return 0.0, 0.0
        sigma = mp.SIGMA_SURE_M if not doubt else mp.SIGMA_UNSURE_M
        ok, why = self.map_take(pick.S, self.tape.route.ident, sigma)
        if not ok:
            self.reason = f"held ({cause}): {NEEDS_POSITION}: {why}"
            return 0.0, 0.0
        # The warning reads this until the next tick: the restarted locator, not the old one's latches.
        self.tape.locate(dict(i.loc or {}, started=True, route=self.tape.route.ident, S=pick.S, sigma=sigma,
                              lost="", amcl_out="", wrong_branch="", wrong_node=""), 0.0)
        self.relocated({"id": pick.text, "S": pick.S}, by="map position", note=doubt)
        self._manual = self._map_asked = None
        return self._hold_tick(i, pre)

    def _relocate_hold(self, why):
        """Phase 2 (R3): a trip fault that left the position unknown holds `relocate` until I am at."""
        if self.tape is not None and self.tape.uturn_req is not None:
            self.tape.abort_u_turn()
        if self.tape is not None:
            self.tape.fault = None
        self.kink = None
        self._hold("relocate", why)
        self.kink = None
        self._need_pos = why
        self.reason = f"held (relocate): {NEEDS_POSITION}: {why}"
        return 0.0, 0.0

    def relocate_targets(self):
        """[{"id", "S", "kind"}]: where I am at may put a held trip, in route order ([] without one)."""
        if self.trip is None or not hasattr(self.tape, "relocate_targets"):
            return []
        return self.tape.relocate_targets()

    def relocate_check(self, label):
        """(ok, why, target) for I am at <label>: a held trip, the selector in MANUAL on a fresh panel,
        wheels still, the tape under the sensor, a point of this trip's route."""
        i = self._i
        if not self._trip_under_way() or self.state != HOLD:
            return False, "I am at: only while a trip is held", None
        if i is None or not self._selector_left(i):
            return False, "I am at: turn the selector to MANUAL first (a person at the AGV)", None
        if not i.wheels_still:
            return False, "I am at: the wheels are moving", None
        if not (i.sensor or {}).get("has_track"):
            return False, "I am at: the tape is not under the sensor", None
        target = next((t for t in self.relocate_targets() if t["id"] == label), None)
        if target is None:
            names = ", ".join(t["id"] for t in self.relocate_targets())
            return False, f"I am at: {label!r} is not on this trip's route ({names})", None
        return True, "", target

    def relocated(self, target, note="", by="I am at"):
        """The node moved the locator to target["S"]: the trip goes on from there. Nothing is served
        (a stop it stands at is met again, and its Start serves it); the spell starts again."""
        t = self.tape
        if t.uturn_req is not None:
            t.abort_u_turn()
        t.reseat(target["S"])
        self.kink = None
        self.corner.cancel()
        self._post_uturn_m = None
        self._edge_gone = self._end_gone = 0
        self._need_pos = ""
        self._manual = self._new_spell(target["S"])
        self._moved_by_hand = True
        if self.hold_cause != "estop":
            self.hold_cause = "manual"
        self._hold_note = f"relocated at {target['id']}" + (f" ({note})" if note else "")
        self.reason = f"held ({self.hold_cause}): at {target['id']}: AUTO, then Start continues the trip"
        t.events.append(("info", f"{by} {target['id']}: S {target['S']:.2f} m"
                                 + (f"; {note}" if note else "")))

    # -- the checks --------------------------------------------------------
    def _prerequisite(self, i: Inputs, torque=True):
        """Why the vehicle may not move right now, or "" if it may. torque=False for a
        Start: the drives are in standby until the Start itself asks for power."""
        if not i.panel_valid:
            return "panel state is stale"
        if i.emergency:
            return ESTOP_ACTIVE
        if not i.panel_auto:
            return "selector is not in AUTO"
        if i.authority is None:
            return "no fresh control lease"
        if not (i.lease_allowed & i.lease_line):
            return "LEASE_LINE not granted by the supervisor"
        if not i.drives_fresh:
            return "no fresh drive report"
        if i.drive_link == "fault":
            return "drive link FAULT: power-cycle the drives, wait for boot, then Recover"
        if torque and i.torque_off:
            return "drive torque is off"
        if i.field_clear is None:
            return "protective field state unknown (no fresh /output_paths)"
        if not i.field_clear:
            return "protective field is violated"
        if not i.track_ok:
            return {"rate": "tape samples too slow for control (see line_min_track_hz)",
                    "track": "no usable tape reading"}.get(i.track_cause, "tape reading unusable")
        return ""

    def _prereq_cause(self, i: Inputs):
        """The hold cause for a debounced prerequisite failure: the tape's own cause only
        when the tape check is the one failing, else "prereq" (WP-A2: a stale panel used to
        be labelled "track" whenever the track happened to be bad as well)."""
        if not i.track_cause:
            return "prereq"
        rest = self._prerequisite(dataclasses.replace(i, track_ok=True, track_cause=""))
        return "prereq" if rest else i.track_cause

    def _resume_speed(self, cause):
        """The speed a hold resumes at: HIGH as arrived after a parking hold (field, an
        "estop" that was the field reported late), NORMAL after a real E-stop or a
        safety-circuit (`chain`) stop."""
        if cause in _PARK_CAUSES or (cause == "estop" and self._estop_was_field):
            self.tape.resume_high()
        elif cause in ("estop", "chain"):
            self.tape.drop_high("resumed after an E-stop / safety-chain stop")

    @staticmethod
    def _sto_standby(i: Inputs):
        """drive_node let go (link standby, not FAULT) because the safety chain holds a drive in STO."""
        return i.drive_link == "standby" and bool(i.drives_sto)

    def _safety_cause(self, i: Inputs):
        """Which safety story a torque loss belongs to. The E-stop when the panel says so (E5);
        the field when it is proven violated; with the panel saying NORMAL, the safety circuit
        (`chain`, not the E-stop); only when the panel cannot say, the old guess: unknown field
        evidence cannot prove a stop was only the field, so it is an E-stop. Every one but the
        field waits for a human."""
        if i.emergency:
            return "estop"
        if i.field_clear is False:
            return "field"
        return "chain" if i.emergency is not None else "estop"

    def _estop_held(self):
        """A run on the E-stop's terms: held `estop`, or in the warning of a Start from that hold."""
        if self.state == HOLD:
            return self.hold_cause == "estop"
        return self.state == ARMED and self._premove is not None and self._premove["back"][1] == "estop"

    def _emergency(self, i: Inputs):
        """The panel says E-stop (E5): RUNNING holds, the warning is cancelled, a hold that is on the
        safety chain's terms becomes `estop`. Returns the tick's command, or None to carry on."""
        if self.state == ARMED:
            out = self._premove_cancel(ESTOP_ACTIVE)
            if self.state == HOLD and self.hold_cause in _EMERGENCY_RELABELS:
                self._hold("estop", "emergency stop")
            return out
        if self.state == RUNNING or (self.state == HOLD and self.hold_cause in _EMERGENCY_RELABELS):
            self._hold("estop", "emergency stop")
            return 0.0, 0.0
        return None

    def _taken_over(self, i: Inputs):
        """An explicit withdrawal of authority, or "". Not debounced: a
        selector flick to MANUAL and back inside the grace window must not
        leave the run entitled to resume the moment the mux re-opens."""
        if i.panel_valid and not i.panel_auto:
            return "manual takeover: selector left AUTO"
        if i.authority is not None and not (i.lease_allowed & i.lease_line):
            return "LEASE_LINE withdrawn by the supervisor"
        return ""

    def _auto_causes(self):
        return hold_policy.auto_causes(self.auto_resume_estop)

    def _prereq_held(self, now, pre):
        """True once a prerequisite has failed CONTINUOUSLY for the grace.

        Any passing tick clears the timer, so one dropped frame never latches.
        What is debounced is "something is wrong", not one message: the reason
        may change while the timer runs.
        """
        return self._prereq.held(now, pre, self.prereq_grace_s)

    def _hold(self, cause, why):
        self.state = HOLD
        self.hold_cause = cause
        self._premove = None
        self.reason = hold_policy.hold_text(cause, why, _HOLD_TEXT)
        self._auto_since = None
        self._resume_at = None
        self.f.hard_stop()
        if self.diag:
            self.diag = dict(self.diag, v_base=0.0)     # hard_stop zeroed it: say so
        self._hold_since = None
        self._hold_note = ""  # kept in the waiting reason of a hold for a person
        self._estop_was_field = False
        self._drive_fault_standby = False  # set by the caller for a drive_fault from STANDBY
        # A station stop parked HIGH (TapeRun._begin_stop); a protective-field
        # hold parks it (operator, 2026-10-09: back to HIGH after it), and so does
        # an "estop" hold until the resume knows
        # whether it was the field (see _PARKS_HIGH); any other hold forgets it. Warning
        # fields never reach here: the mux scales the command and HIGH carries on
        # through them.
        if self.tape is not None and cause in _PARKS_HIGH:
            self.tape.park_high(f"hold ({cause})")
        elif self.tape is not None and cause != "station":
            self.tape.drop_high(f"hold ({cause})")
        if self.corner.active and self.kink is None:
            # Stopped mid-turn, the coast may carry the tape out of view: the resume must not
            # read that as the tape's end. It is a search from rest, toward the same side.
            self.kink = {"direction": self.corner.direction, "at_mm": self.corner.at_mm, "turn": None,
                         "done_deg": self.corner.deg}
            self.kinks += 1
        self.corner.cancel()
        if self.kink is not None and self.kink["turn"] is not None:
            # A kink pivot is a search, not a measured turn: after the hold it starts again
            # from rest, toward the same side, with what is left of kink_max_deg.
            self.kink["done_deg"] += max(0.0, self.kink["turn"].angle_deg)
            self.kink["turn"] = None
        # A hold does not end the U-turn (owner 2026-11-16, O-3 extended: it was a FAULT under
        # the gy-demo rule). The approach and the stop at the tape end start again; a pivot under
        # way continues after the hold as a fresh turn from rest with what is left of its gates
        # (tape_run.hold_u_turn, uturn.resume), the tape still deciding where it ends. A resume
        # that cannot be trusted (no counts, turned while held, no angle left) FAULTs then.
        # "trolley" holds before the spin starts and "station" never meets a U-turn: unchanged.
        if cause not in ("station", "trolley") and self.tape is not None and self.tape.uturn_req is not None:
            self.tape.hold_u_turn()
            self.reason += "; the U-turn continues from where it stopped"

    # -- the tick ----------------------------------------------------------
    def tick(self, i: Inputs):
        """Returns (left_rpm, right_rpm). Zero unless actually following."""
        self._i = i
        self._loc = i.loc
        self._markers_tick(i.markers)
        self.step_m = self._wheel_travel(i)
        if self._manual is not None:
            self._manual_track(i)
        if hasattr(self.tape, "position_needed"):
            # The trip engine lets no RELEASE zone go on a position the job doubts (2026-12-17, AGV-1).
            self.tape.position_needed = self._need_pos or self._manual_why()
        if self.state in (RUNNING, HOLD) and self._blind(i):
            self.blind_m += abs(self.step_m or 0.0)
        req = self._order_take()
        if self.calling:
            self._order_head(i)
        # Reset ends a run too: on the jacked-up vehicle (2026-09-21) Reset
        # did nothing while RUNNING and the wheels kept turning until the
        # follower was cleared by service. The node zeroes the command on
        # the falling edge out of RUNNING.
        # Reset wins over a Start seen in the same tick.
        # Owner O-3 (2026-11-16): the Reset after an E-stop (release, Reset, Start) does not end a
        # run held as `estop`: it cancels a warning back to the hold and moves nothing. Any other
        # Reset outside IDLE still aborts (station-call O13 otherwise unchanged).
        if i.reset_edge and self._estop_held():
            self._order_refuse_in_state(req)
            if self.state == ARMED:
                self._premove_cancel("Reset")
            self.reason = "held (estop): Reset seen; press Start to continue"
            return 0.0, 0.0
        if i.reset_edge and self.state == IDLE and self._zone_lost:
            # The trip was ended (station, Run page) while stopped on a revoked zone: 13.7 keeps the
            # REVOKED entry until an operator Reset, and this is it.
            self.zones.operator_reset()
            self._zone_lost = ""
        # D1 (owner 2026-12-09): a Reset during a trip never ends it. Contract 13.7 keeps one case: in a
        # `traffic` hold (REJECTED, ZONE_RELEASE_LOST) the operator Reset still ends the trip.
        traffic_hold = self.state == HOLD and self.hold_cause == "traffic"
        if i.reset_edge and self._trip_under_way() and not traffic_hold:
            return self._reset_keeps_trip(req)
        if i.reset_edge and self.state != IDLE:
            self._order_refuse(req, order.DEPARTURE_REFUSED, order.PREREQUISITE)
            self.reset()
            self.reason = "reset"
            return 0.0, 0.0

        # FAULT needs Reset first; IDLE and DONE start on the physical Start. A person at the panel
        # wins over an order in the same tick: the press is handled, the station sends again.
        if self.state in (IDLE, DONE):
            if i.start_edge:
                self._order_refuse(req, order.DEPARTURE_REFUSED, order.PREREQUISITE)
                if self._home_confirm_needed():
                    return self._home_confirm(i)
                return self._start(i)
            if req is not None:
                return self._order_start(i, req)
            if self.state == IDLE:
                # Live, not latched: what a Start pressed now would meet.
                pre = self._prerequisite(i, torque=False) or self._job_check(i)
                self.reason = f"not ready: {pre}" if pre else "ready: press the physical Start under AUTO"
                if self._home_confirm_needed():
                    self.reason = (f"{self.payload.why}: unhitch the trolleys, then press START at "
                                   f"{self.site['HOME']}")
            return 0.0, 0.0
        self._order_refuse_in_state(req)
        if self.state == FAULT:
            if self.trip is not None:
                self._trip_abort(self.reason)
            return 0.0, 0.0

        # Authority is re-checked every tick and never debounced: if the lease
        # or the generation moved, something above this layer took control and
        # this run is not entitled to the wheels any more.
        # A stale lease (authority None) is not a replaced one: it goes through the prerequisite
        # debounce ("no fresh control lease"), as the docstring always said (trip-recovery R3).
        if self._binding is not None and i.authority is not None and i.authority != self._binding:
            self._hold("authority", "the control lease was replaced")
            self.state = FAULT
            return 0.0, 0.0
        taken = self._taken_over(i)
        if taken:
            out = self._authority_lost(i, taken)
            if out is not None:
                return out
        if self._zone_lost and self.state in (RUNNING, ARMED, HOLD) and self.hold_cause != "traffic":
            # ZONE_RELEASE_LOST (13.7): the station revoked a zone this AGV is inside. Stop now.
            self._premove = None
            self._hold("traffic", f"the station revoked zone grant {self._zone_lost} while inside: "
                                  f"stopped; Reset ends the trip")
            return 0.0, 0.0

        # The E-stop, known from DI09 (E5): never the end of the run.
        if i.emergency:
            out = self._emergency(i)
            if out is not None:
                return out

        # The I/O island says it cannot read the panel: selector, Start and the E-stop state
        # are unknown. Not debounced, and never a powered hold (WP-A2).
        if i.panel_link_lost:
            why = "the I/O island reported the panel image invalid"
            if self.state == ARMED:
                return self._premove_cancel(why)
            if self.state == RUNNING or (self.state == HOLD and self.hold_cause in self._auto_causes()):
                self._hold("panel", why)
                return 0.0, 0.0

        # drive_node gave the link up (FAULT), or let go of it under a running vehicle.
        # Immediate and never a powered hold: the cached statuswords may still say
        # "Operation enabled" (WP-A4).
        link_down = i.drive_link == "fault" or (
            self.state == RUNNING and i.drive_link not in ("", "armed"))
        if link_down and self.hold_cause != "drive_fault":
            why = f"drive link {i.drive_link}"
            if self.state == ARMED:
                return self._premove_cancel(why)
            if self.state == RUNNING and self._sto_standby(i):
                # The safety chain took the torque and drive_node let go (2026-12-03): the
                # safety story, as the torque check below would tell it, so its Reset keeps the run.
                self._hold(self._safety_cause(i), "drive torque removed (safety circuit STO)")
                return 0.0, 0.0
            if self.state == RUNNING or (self.state == HOLD and self.hold_cause in _DRIVE_FAULT_OVERRIDES):
                self._hold("drive_fault", why)
                self._drive_fault_standby = i.drive_link == "standby"
                return 0.0, 0.0

        if self.state == ARMED:
            return self._premove_tick(i)

        pre = self._prerequisite(i)

        # An immediate stop for anything meaning the vehicle may be moving
        # without the feedback or the torque to do it safely.
        if self.state == RUNNING:
            if i.torque_off or i.field_clear is False:
                self._hold(self._safety_cause(i), "drive torque removed")
                return 0.0, 0.0
            if not i.drives_fresh:
                self._hold("drives", "wheel feedback stopped while running")
                return 0.0, 0.0
            if i.rear_field_ok is False:
                self._hold("rear_field", i.rear_field_why)
                self._rear_stop, self._rear_since = i.rear_field, i.now
                return 0.0, 0.0

        if self.state == HOLD:
            if hasattr(self.tape, "locate"):
                # Held too, a trip reads the locator as it is now: after I am at its LOST latch is gone.
                self.tape.locate(i.loc, 0.0)
            self.tape.scan(i.now, False, self.f)
            self.tape.marker_lost = None
            if self.tape.fault and self._need_pos and self._manual is not None:
                # The locator keeps its wrong branch until it restarts. Held for its position already:
                # the map (or I am at) gives a new place, and that restarts it.
                self.tape.fault = None
            if self.tape.fault:
                return self._tape_fault()
            # A hold never moves the junction state (2026-12-03): frozen until the run drives again.
            self.tape.steer(i.sensor, self.f.followed_mm, held=True)
            if self.hold_cause == "station" or self.hold_cause in _PARKS_HIGH:
                self.tape.parked(self.step_m)
            return self._hold_tick(i, pre)

        if self.state == RUNNING:
            if self._prereq_held(i.now, pre):
                self._hold(self._prereq_cause(i), pre)
                return 0.0, 0.0
            return self._run(i)

        return 0.0, 0.0

    def _hold_tick(self, i: Inputs, pre):
        """Wait for the cause to clear, then resume - or wait for a human."""
        if self._manual is not None or self._need_pos:
            return self._recover_tick(i, pre)
        if self._hold_since is None:
            self._hold_since = i.now
        late_field = i.field_clear is False and i.now - self._hold_since <= FIELD_RACE_S
        if self.hold_cause == "estop" and late_field and i.emergency is None:
            # Only the stale-panel guess races (E5): the protective field, reported late, HIGH comes
            # back. With the panel an `estop` hold is the E-stop, whatever the field does.
            self._estop_was_field = True
        if (self.hold_cause == "drive_fault" and self._drive_fault_standby
                and i.now - self._hold_since <= DRIVE_STO_RACE_S and self._sto_standby(i)):
            # The let-go was reported a DriveStatus before the STO statusword: the safety chain
            # after all, not a drive fault (2026-12-03). A link FAULT never comes here.
            self._hold(self._safety_cause(i), "drive torque removed (safety circuit STO)")
            return 0.0, 0.0
        if self.hold_cause == "chain" and late_field:
            # The panel said NORMAL and the field shows up late: it was the field after all.
            self._hold("field", "drive torque removed (protective field, reported late)")
            return 0.0, 0.0
        # A torque loss arriving DURING a hold for some other reason takes the
        # safety cause (executor rule): a hold for stale feedback must not
        # auto-resume through an E-stop that happened while it waited. A hold
        # already on the field's or the E-stop's terms keeps them. Only holds that
        # keep their power can lose torque: the others are in standby on purpose.
        powered_hold = self.hold_cause in self._auto_causes()
        if self.hold_cause not in _SAFETY_CAUSES and powered_hold and (
                i.torque_off or i.field_clear is False):
            self._hold(self._safety_cause(i), "drive torque removed while held")
            return 0.0, 0.0
        if powered_hold and i.field_clear is None:
            # A hold that would resume by itself needs the field PROVEN clear. With no fresh
            # /output_paths that cannot happen, so it becomes a hold for a person (WP-A2).
            self._hold("prereq", "protective field state unknown while held")
            return 0.0, 0.0

        if self.hold_cause == "traffic":
            return self._traffic_tick(i)
        if self.hold_cause == "rear_field":
            return self._rear_field_tick(i)

        if self.hold_cause == "station":
            # Parked in standby a field trip stops nothing. It does not cost the parked
            # HIGH either (operator, 2026-10-23: a protective stop never resets HIGH, as
            # after a protective-field hold while running): the departure is as arrived.
            return self._station_tick(i, pre)

        if self.hold_cause not in self._auto_causes():
            # estop (by default) and authority: a physical Start, not a timer.
            # The drives are in standby here, so torque comes with the Start.
            pre = self._prerequisite(i, torque=False) or self._source_check(i)
            if not pre and self.hold_cause in ("off_tape", "manual") and not self._tape_seen(i):
                pre = "the tape is not under the sensor"
            if i.emergency:
                # refused at once, no warning (emergency plan §4): the hold says what to do
                self.reason = f"held ({self.hold_cause}): {ESTOP_ACTIVE}, then press Start"
                return 0.0, 0.0
            note = self._blind_note()
            if i.start_edge and not pre:
                if note:
                    self._marker_log.append(("warn", f"resumed: {note}"))
                self.blind_m = 0.0
                return self._begin_premove(i, "resume")
            extra = "; ".join(x for x in (self._hold_note, note) if x)
            self.reason = (f"held ({self.hold_cause}): press Start when clear"
                           + (f"; {extra}" if extra else ""))
            return 0.0, 0.0

        if pre:
            self._auto_since = None
            self.reason = f"held ({self.hold_cause}): {pre}"
            return 0.0, 0.0
        if self._auto_since is None:
            self._auto_since = i.now
        if i.now - self._auto_since >= self.auto_resume_clear_s:
            self._resume_speed(self.hold_cause)
            self.state = RUNNING
            self.hold_cause = ""
            self._auto_since = None
            self.reason = "resumed: the cause cleared and stayed clear"
        else:
            self.reason = f"held ({self.hold_cause}): clear, resuming shortly"
        return 0.0, 0.0

    # -- RELEASE zones (contract v1.6 section 13) --------------------------------------------
    def _zone_block(self, i: Inputs, ask_at=None):
        """The RELEASE zone right ahead that may not be entered now, or None. ask_at: a stop whose
        departure asks for the zones it leads into (13.2, "the first START at ATT")."""
        t = self.tape
        if not hasattr(t, "zone_ahead"):
            return None
        if ask_at:
            t.zone_ask_at(ask_at)
        from amr_line.trip_route import GATE_MARGIN_M  # noqa: PLC0415
        return t.zone_ahead(i.now, GATE_MARGIN_M + 1.5)

    def _traffic_back(self, z):
        """The grant or the link went while the warning ran: back to the traffic hold (advisor 5)."""
        self._premove = None
        self.state, self.hold_cause = HOLD, "traffic"
        self.reason = f"held (traffic): {self.tape.zone_why(z)}"
        self.f.hard_stop()
        return 0.0, 0.0

    def _rear_blocked(self, i: Inputs):
        """Why a rear_field hold may not go on, or "". The field that caused the stop counts although another
        is active by now: the turning field does not see who stands in the straight one's side lobe."""
        if i.rear_field_ok is False:
            return i.rear_field_why
        return "the rear field that stopped it is still occupied" if self._rear_stop in i.rear_field_busy else ""

    def _rear_field_tick(self, i: Inputs):
        """HOLD rear_field: clear for auto_resume_clear_s, then the warning and on, with no Start (owner,
        2026-12-22)."""
        blocked = self._rear_blocked(i)
        why = blocked or self._prerequisite(i, torque=False) or self._source_check(i)
        if why:
            self._auto_since = None
            if blocked and i.now - self._rear_since >= REAR_STUCK_S:
                why += "; look beside and behind the AGV. If a trolley wheel is in the way, drive on in MANUAL"
            self.reason = f"held (rear_field): {why}"
            return 0.0, 0.0
        if self._auto_since is None:
            self._auto_since = i.now
        if i.now - self._auto_since >= self.auto_resume_clear_s:
            self._auto_since = None
            return self._begin_premove(i, "resume")
        self.reason = "held (rear_field): clear, resuming shortly"
        return 0.0, 0.0

    def _traffic_tick(self, i: Inputs):
        """HOLD traffic: waiting before a RELEASE zone. Granted (and the link up): the warning, then go,
        with no Start (owner, 2026-11-24). From a stop (ATT) that departure is the stop's own."""
        if self._zone_lost:
            self.reason = (f"held (traffic): zone grant {self._zone_lost} revoked while inside; press "
                           f"Reset (it ends the trip), then bring the AGV clear by hand")
            return 0.0, 0.0
        z = self._zone_block(i)
        if z is not None:
            self.reason = f"held (traffic): {self.tape.zone_why(z)}"
            return 0.0, 0.0
        st = self.tape.stop or {}
        if st.get("role") == "traffic":
            self.tape.stop = None           # the gate stop is done: drive on through the zone
        if st.get("role") == "station":
            return self._begin_premove(i, "station")    # ATT: its own departure (order.left at the go)
        return self._begin_premove(i, "resume")

    def _zones_trolleys_off(self):
        if self.zones is not None:
            for rid in self.zones.release_home_bound():
                self.station_events.append(("ZONE_RELEASED", f"zone released, trolleys off at HOME ({rid})"))

    def _zones_present(self, now):
        """Any RELEASE zone drawn on the map revision (cached 2 s: it reads a file)."""
        when, present = self._zones_seen
        if self._zones_fn is None:
            return False
        if when is None or now is None or now - when > 2.0:
            try:
                present = bool(self._zones_fn())
            except Exception:  # noqa: BLE001 - an unreadable zone file is a missing zone: fail closed
                present = False
            self._zones_seen = (now, present)
        return present

    def zone_link(self, now):
        """The bridge's heartbeat while its MQTT link is up (13.6: entering needs a live link)."""
        if self.zones is None:
            return False, "no zones: station calling is off"
        self.zones.link_seen(now)
        return True, "link"

    def zone_response(self, request_id, grant_type):
        """A response from the station on `responses` (13.3, 13.7), handed on by the bridge."""
        from amr_line import zones as zmod  # noqa: PLC0415
        if self.zones is None:
            return False, "no zones: station calling is off"
        t = self.tape
        where = t.zone_where(request_id) if (self.trip is not None and hasattr(t, "zone_where")) else "none"
        act = self.zones.on_response(request_id, grant_type, where)
        if act == zmod.REREQUEST and hasattr(t, "zone_rerequest"):
            t.zone_rerequest(request_id)
        elif act == zmod.STOP_LOST:
            self._zone_lost = request_id
        return True, act

    def release_zone(self):
        """Run → Calls "release zone" (13.6, any operator): a zone still held from before a restart, or a
        home-bound grant, once the AGV and its trolleys are clear of it. Never during a trip."""
        if self.zones is None:
            return False, "station calling is off: there are no zones"
        if self.trip is not None:
            return False, "a trip is being driven: its zones are released as it goes"
        done = self.zones.operator_release()
        if not done:
            return False, "no zone is held"
        if self.calling:
            self._settle.restart(self._now)
        if self._zone_lost in done:
            self._zone_lost = ""
        for rid in done:
            self.station_events.append(("ZONE_RELEASED", f"zone released by the operator ({rid})"))
        return True, f"released {', '.join(done)}: make sure the AGV and its trolleys are clear of it"

    def _station_tick(self, i: Inputs, pre):
        """Parked at a station: Start, then the pre-move warning, then go on.

        The warning is the same one every start takes, because a station is exactly
        where somebody is likely to be standing. The drives are in standby while
        parked, so torque is not asked for until the Start.
        """
        where = (self.tape.stop or {}).get("where", "station")
        pre = self._prerequisite(i, torque=False) or self._source_check(i)
        lock = self._start_interlock(i) if self.calling else ""
        if i.start_edge and not pre and not lock:
            z = self._zone_block(i, ask_at=(self.tape.stop or {}).get("tag"))
            if z is not None:
                # The Start is remembered as this hold: once granted, the warning, then go (13.6).
                self.hold_cause, self._hold_since = "traffic", i.now
                self.reason = f"held (traffic): {self.tape.zone_why(z)}; it goes on by itself, after " \
                              f"the warning, once granted"
                self.tape.events.append(("info", self.reason))
                return 0.0, 0.0
            return self._begin_premove(i, "station")
        if i.start_edge and self.calling:
            self._start_refuse(lock if not pre else order.PREREQUISITE)
        pre = pre or self._start_lock_text(lock)
        self.reason = f"at {where}: press Start to go on" + (f" ({pre})" if pre else "")
        return 0.0, 0.0

    def _arrive_home(self):
        """The run is over: the next run is a new job."""
        self.result = self.tape.result()
        if self.trip is not None:
            # The trolleys come off at HOME by hand: the next trip waits for that confirmation.
            self.payload.trip_ended()
            if self.zones is not None:
                self.zones.drop_unused()    # a home-bound grant stays until the trolleys are off
            self.trip_note = self.result
            self.trip = None
            if self._order_active():
                self.order.reached_home()
            if self.calling:
                self._settle.restart(self._now)
                self._home_base, self._home_pending = None, True
        where = self.tape.stop["where"]
        self.state = DONE
        self.hold_cause = ""
        self.reason = f"at {where}: {self.result}"
        if self._home_confirm_needed():
            self.reason += " - unhitch the trolleys, then press START"
        self.f.hard_stop()
        self.tape.events.append(("warn" if "MISSED" in self.result or "NOT" in self.result else "info",
                                 f"run ended at {where}: {self.result}"))
        return 0.0, 0.0

    def _wheel_travel(self, i: Inputs):
        """Metres the wheels moved since the last tick (mean |left|, |right|), or None.

        Every distance the speed engine and the U-turn count is this, not commanded
        speed: a warning-field hold slows the vehicle in the mux, where the follower
        cannot see it, and a commanded-speed distance would run out undriven.
        """

        from amr_line import uturn  # noqa: PLC0415

        counts, ref = i.counts, self._counts_ref
        self._counts_ref = tuple(counts) if counts is not None else None
        if counts is not None and i.counts_per_rev:
            self._counts_last = tuple(counts)
        if counts is None or ref is None or not i.counts_per_rev:
            return None
        return uturn.unsigned_travel_m(counts, ref, i.counts_per_rev)

    def _speed_inputs(self, i: Inputs):
        """Take HIGH away when its supports are gone; run the curve guard."""
        from agv_core import config as vehicle  # noqa: PLC0415

        t = self.tape
        if (t.speed.state != "normal" or t.high) and self.step_m is None:
            t.drop_high("wheel travel unavailable (no encoder counts)")
        if self.step_m is None:
            t.parked(None)
        yaw = i.yaw_rate if i.curve_yaw_rate is None else i.curve_yaw_rate
        if t.high and (yaw is None or i.v_meas is None):
            t.drop_high("curve guard inputs stale (gyro and odometry)")
        above = (self.diag or {}).get("v_base", 0.0) > vehicle.AUTO_RPM + 1.0
        trip = t.guard.update(t.speed.high or above, yaw, i.v_meas,
                              (self.diag or {}).get("e_mm"), self.step_m or 0.0)
        if trip:
            t.drop_high(trip, urgent=True)

    def _tape_fault(self):
        if self.trip is not None:
            return self._relocate_hold(self.tape.fault)
        self.state = FAULT
        self.hold_cause = ""
        self.reason = self.tape.fault
        self.f.hard_stop()
        return 0.0, 0.0

    def _uturn_fault(self, why):
        self.tape.abort_u_turn()
        if self.trip is not None:
            return self._relocate_hold(f"U-turn: {why}")
        self.state = FAULT
        self.hold_cause = ""
        self.reason = f"U-turn: {why}; align the AGV on the tape, Reset, then Start"
        self.f.hard_stop()
        return 0.0, 0.0

    def _off_tape(self, why):
        """R3: a trip off its tape holds `off_tape`; back on the tape (MANUAL if needed), Start."""
        self._hold("off_tape", why)
        self.kink = None
        self._hold_note = "put it back on the tape (MANUAL if needed), then AUTO and Start"
        return 0.0, 0.0

    def _uturn_tick(self, i: Inputs):
        """Slow to the creep, stop the moment the tape is gone, pivot until the tape
        is back and centred (encoders gate the angle), settle, resume."""
        from agv_core import config as vehicle  # noqa: PLC0415
        from agv_core import kinematics  # noqa: PLC0415

        from amr_line import uturn  # noqa: PLC0415
        from amr_line.tape_run import approach_rate, u_turn_error  # noqa: PLC0415

        t = self.tape
        req = t.uturn_req
        if i.sensor_age_s is None or i.sensor_age_s > vehicle.SENSOR_TIMEOUT_S:
            # A silent sensor is a comms fault, never the end of the tape.
            return self._uturn_fault("sensor silent during the U-turn")
        if req["phase"] == "resume":
            # A pivot stopped by a hold (owner 2026-11-16): continue it from rest, once still.
            self.f.hard_stop()
            self.diag = dict(self.diag or {}, v_base=0.0)
            if not i.wheels_still:
                return 0.0, 0.0
            if self.calling and self._pivot_trolley(i) != "absent":
                self._hold("trolley", f"a trolley is {i.trolley} before the U-turn continues; "
                                      f"move it clear, then press Start")
                return 0.0, 0.0
            why = t.resume_u_turn(i.counts, i.counts_per_rev)
            if why:
                return self._uturn_fault(why)
            return 0.0, 0.0
        if t.uturn is None:
            choice, _high = t.steer(i.sensor, self.f.followed_mm)
            approach = req["phase"] == "approach"
            creep = req["approach_mps"] * vehicle.RPM_PER_MPS
            if approach and req["decel_rpm_s"] is None:
                # Solved once from the speed at the tag (begin_measured_stop's rule):
                # a constant rate that reaches the creep at decel_m.
                v = (self.diag or {}).get("v_base", 0.0)
                req["decel_rpm_s"] = approach_rate(v, creep, req["decel_m"]) or 0.0
            left, right, diag = self.f.update(i.sensor, i.sensor_age_s, i.dt, approach, choice, False,
                                              cruise_rpm=creep, urgent_rate=req["decel_rpm_s"] or None,
                                              travel_m=self.step_m)
            self.diag = diag
            v_now, _ = kinematics.wheels_to_body(left, right)
            self.followed_m += abs(v_now) * i.dt
            if approach and self._kink_begin(diag):
                req["gone"] = 0     # the tape left at the edge: a corner, not the tape end
                return 0.0, 0.0
            if approach:
                # Wheel travel: a warning-field hold at the tape end must not use up
                # max_approach_m. Commanded travel only when the counts are missing.
                travel = self.step_m if self.step_m is not None else abs(v_now) * i.dt
                why = t.approach(i.sensor, diag["has_track"], travel)
                if why:
                    return self._uturn_fault(why)
                if req["phase"] == "stopping":
                    # The tape is gone: zero now. The mux brings the wheels down at
                    # the drive's deceleration (~5 mm from 0.1 m/s).
                    self.f.hard_stop()
                    self.diag = dict(diag, v_base=0.0)
                    return 0.0, 0.0
            elif diag["v_base"] == 0 and i.wheels_still:
                if self.calling and self._pivot_trolley(i) != "absent":
                    # The last look before the pivot: lead_m ago is too old at a tape end.
                    self._hold("trolley", f"a trolley is {i.trolley} before the U-turn; "
                                          f"move it clear, then press Start")
                    return 0.0, 0.0
                why = t.begin_spin(i.counts, i.counts_per_rev)
                if why:
                    return self._uturn_fault(why)
            return left, right
        if i.counts is None:
            return self._uturn_fault("encoder counts unavailable")
        e_mm, level = u_turn_error(i.sensor)
        # The spin's time budget stands still while a warning field holds it.
        left, right = t.uturn.update(i.counts, e_mm, level, i.dt, paused=i.warning_scale < 1.0,
                                     yaw_rate=i.yaw_rate)
        if t.uturn.phase == uturn.FAILED:
            return self._uturn_fault(t.uturn.reason)
        if t.uturn.phase == uturn.DONE:
            t.finish_u_turn()
            # The PID history describes the tape as it was before the pivot.
            self.f.reset()
            self._post_uturn_m = 0.0
            return 0.0, 0.0
        return left, right

    # -- the kink pivot ------------------------------------------------------
    # 2026-10-23: the HOME complex tape is grooved into the floor with corners and no
    # radius (deflections up to ~50 deg). The follower holds ~40 deg at 0.3 m/s; past
    # that the tape slides off the sensor's edge (run 2026-10-23 16:02: -2 -> -114 mm
    # in 0.2 m, 24 deg of yaw, "track lost"). A tape END leaves the sensor near the
    # centre; a CORNER leaves it at the edge. So: tape gone for KINK_GONE_TICKS with
    # the last reading >= kink_edge_mm off centre -> stop, pivot toward that side
    # until the tape is within +/-kink_stop_mm (the U-turn spin, encoder-gated to
    # kink_max_deg), resume. The sensor is only 0.1 m ahead of the axle: centring
    # over-rotates into the corner, so the pivot stops short and the follower finishes.
    # Not a U-turn to tape localization: signed wheel travel does not grow in a
    # pivot, and the node feeds the fork detectors #LCP 0 meanwhile (pivoting).

    @property
    def pivoting(self):
        """A kink pivot is turning the vehicle (tape localization ignores #LCP)."""
        return self.kink is not None or self.corner.active

    def _corner_shape(self, i: Inputs, diag, left, right, stopping):
        """The rolling corner (amr_line.corner): replaces the follower's wheels while it turns."""
        from agv_core import kinematics  # noqa: PLC0415

        c = self.corner
        e_mm = diag.get("e_mm")
        if stopping or diag.get("state") not in ("run", "coast"):
            c.cancel()
            return left, right
        if not c.active:
            nlcp = (i.sensor or {}).get("nlcp")
            if not c.watch(e_mm, diag.get("guard"), nlcp, diag["v_base"], diag["dt"]):
                return left, right
            self.corners += 1
            side = "right" if c.direction == "cw" else "left"
            self.tape.events.append(("info", f"corner: tape at {c.at_mm:+.0f} mm and leaving - "
                                             f"rolling {side}"))
        elif not c.turn(e_mm, diag["dt"], i.warning_scale):
            if c.result == "angle limit" and e_mm is None:
                from agv_core import config as vehicle  # noqa: PLC0415
                return self._kink_fault(f"tape not found within {vehicle.KINK_MAX_DEG:.0f} deg")
            self.tape.events.append(("info", f"corner: {c.result} after {c.deg:.0f} deg, {c.s:.1f} s"))
            return left, right
        omega = c.yaw_rad_s()
        return kinematics.body_to_wheels(kinematics.rpm_to_mps(c.speed_rpm(diag["v_base"])), omega)

    def _kink_begin(self, diag):
        """The tape just left at the sensor's edge: stop and arm the pivot. True if so."""
        from agv_core import config as vehicle  # noqa: PLC0415

        if vehicle.KINK_MAX_DEG <= 0 or diag.get("state") == "sensor_lost":
            self._edge_gone = 0
            return False
        last = diag.get("e_used")
        after_turn = self._post_uturn_m is not None
        if diag.get("has_track") or last is None or (abs(last) < vehicle.KINK_EDGE_MM and not after_turn):
            self._edge_gone = 0
            return False
        self._edge_gone += 1
        if self._edge_gone < KINK_GONE_TICKS:
            return False
        self._edge_gone = 0
        e = -last if vehicle.INVERT_ERROR else last     # the follower's sign, as u_turn_error
        direction = "cw" if e > 0 else "ccw"
        self.kink = {"direction": direction, "at_mm": last, "turn": None, "done_deg": 0.0}
        self.kinks += 1
        self.f.hard_stop()
        self.diag = dict(diag, v_base=0.0)
        side = "right" if direction == "cw" else "left"
        if abs(last) < vehicle.KINK_EDGE_MM:
            self.tape.events.append(("warn", f"the tape vanished at {last:+.0f} mm "
                                             f"{self._post_uturn_m:.2f} m after the U-turn - stopping "
                                             f"to find it (pivot {side} if it is not in view)"))
        else:
            self.tape.events.append(("info", f"kink: the tape left the sensor at {last:+.0f} mm - "
                                             f"stopping to pivot {side} onto it"))
        return True

    def _tape_end_tick(self, t, diag, stopping):
        """A U-turn strip read still inside the junction guard, and the tape ends (gone near
        the centre for TAPE_GONE_TICKS, as the approach counts it): pivot here."""
        from amr_line.tape_run import TAPE_GONE_TICKS  # noqa: PLC0415
        if stopping or diag.get("has_track") or diag.get("state") == "sensor_lost":
            self._end_gone = 0
            return False
        self._end_gone += 1
        if self._end_gone < TAPE_GONE_TICKS or not t.tape_ended():
            return False
        self._end_gone = 0
        self.f.hard_stop()
        self.diag = dict(diag, v_base=0.0)
        return True

    def _kink_fault(self, why):
        self.kink = None
        if self.trip is not None:
            return self._off_tape(f"kink: {why}")
        self.state = FAULT
        self.hold_cause = ""
        self.reason = f"kink: {why}; align the AGV on the tape, Reset, then Start"
        self.f.hard_stop()
        return 0.0, 0.0

    def _kink_tick(self, i: Inputs):
        """Stopped at a corner: pivot toward the side the tape left by, centre, resume."""
        from agv_core import config as vehicle  # noqa: PLC0415

        from amr_line import uturn  # noqa: PLC0415
        from amr_line.tape_run import u_turn_error  # noqa: PLC0415

        k = self.kink
        if i.sensor_age_s is None or i.sensor_age_s > vehicle.SENSOR_TIMEOUT_S:
            return self._kink_fault("sensor silent during the pivot")
        if k["turn"] is None:
            if not i.wheels_still:
                self.f.hard_stop()
                return 0.0, 0.0
            if i.counts is None or not i.counts_per_rev:
                return self._kink_fault("encoder counts unavailable for the pivot")
            left_deg = vehicle.KINK_MAX_DEG - k["done_deg"]
            if left_deg < KINK_MIN_LEFT_DEG:
                return self._kink_fault(f"tape not found within {vehicle.KINK_MAX_DEG:.0f} deg")
            k["turn"] = uturn.UTurn(k["direction"], i.counts_per_rev, i.counts, None,
                                    min_deg=0.0, max_deg=left_deg, lost=True, what="kink pivot",
                                    band_mm=vehicle.KINK_STOP_MM, settle_s=KINK_SETTLE_S)
        e_mm, level = u_turn_error(i.sensor)
        left, right = k["turn"].update(i.counts, e_mm, level, i.dt, paused=i.warning_scale < 1.0)
        if k["turn"].phase == uturn.FAILED:
            return self._kink_fault(k["turn"].reason)
        if k["turn"].phase == uturn.DONE:
            angle = k["done_deg"] + k["turn"].angle_deg
            self.kink = None
            self.f.reset()      # the PID history describes the tape before the corner
            e_now, _level = u_turn_error(i.sensor)
            at = "" if e_now is None else f", tape at {e_now:+.0f} mm"
            self.tape.events.append(("info", f"kink: pivoted {k['direction']} {angle:.0f} deg{at} - "
                                             f"resuming"))
            return 0.0, 0.0
        return left, right

    def _run(self, i: Inputs):
        """One engine tick: branch order, speed zone, stops, U-turn."""
        t = self.tape
        if self.calling and hasattr(t, "trolley"):
            t.trolley = self._pivot_trolley(i)  # SiteRun's pivot guard
        driving = self.kink is None     # a kink pivot starts no stop and no U-turn
        t.locate(i.loc, (self.diag or {}).get("v_base", 0.0))
        t.scan(i.now, driving, self.f)
        if t.fault:
            return self._tape_fault()
        if t.hold_req is not None:
            # The position engine asks for the operator's Start: held BEFORE the point.
            cause, why = t.hold_req
            t.hold_req = None
            self._hold(cause, f"{why}; press Start to re-check")
            return 0.0, 0.0
        t.markers(self._marker_new, self.markers_ok, driving, self.f)
        if t.fault:
            return self._tape_fault()
        if t.marker_lost:
            # Immediate: every metre driven blind is a marker not read.
            self._hold("markers", t.marker_lost + "; press Start once the markers are back")
            return 0.0, 0.0
        if self.kink is not None:
            return self._kink_tick(i)
        if t.uturn_req is not None:
            return self._uturn_tick(i)
        if self._sensor_silent(i):
            # A silent sensor is a comms fault, not the end of the tape: the engine would call
            # it "sensor_lost" and end the run DONE, wherever it stopped (WP-A3, MLS-1).
            age = "never" if i.sensor_age_s is None else f"{i.sensor_age_s:.2f} s"
            self._hold("sensor", f"line sensor (MLS) silent ({age}); press Start once it is back")
            return 0.0, 0.0
        self._speed_inputs(i)
        choice, high = t.steer(i.sensor, self.f.followed_mm)
        stopping = t.stop is not None
        cruise_rpm, urgent_rate = t.cruise_rpm, t.urgent_rate
        if self.corner.active:
            from agv_core import config as vehicle  # noqa: PLC0415
            cruise_rpm = vehicle.CORNER_RPM if cruise_rpm is None else min(cruise_rpm, vehicle.CORNER_RPM)
            urgent_rate = SHED_FRACTION * float(vehicle.RAMP["auto"]["decel"])
        left, right, diag = self.f.update(i.sensor, i.sensor_age_s, i.dt, not stopping, choice, high,
                                          cruise_rpm=cruise_rpm, change_rate=t.change_rate(),
                                          urgent_rate=urgent_rate, rolling=self.corner.active,
                                          travel_m=self.step_m)
        self.diag = diag
        t.speed.settled(diag["v_base"])
        left, right = self._corner_shape(i, diag, left, right, stopping)
        if self.state == FAULT:
            return 0.0, 0.0
        if self.corner.active:
            self._edge_gone = self._end_gone = 0    # bounded by the turn's own angle limit
        elif not stopping and self._kink_begin(diag):
            return 0.0, 0.0
        elif self._tape_end_tick(t, diag, stopping):
            return 0.0, 0.0

        from agv_core import kinematics  # noqa: PLC0415  (profile-dependent)
        v_now, _ = kinematics.wheels_to_body(left, right)
        self.followed_m += abs(v_now) * i.dt
        if self._post_uturn_m is not None:
            self._post_uturn_m += abs(v_now) * i.dt
            if self._post_uturn_m > POST_UTURN_M:
                self._post_uturn_m = None
        # Commanded travel stands in for counts only while the drives are known to be
        # driving: a dead drive turns no wheel, and a stop must not be "reached" on paper.
        commanded = abs(v_now) * i.dt if i.drives_operational is not False else 0.0
        t.advance(self.step_m if self.step_m is not None else commanded)
        if t.fault:
            return self._tape_fault()

        # A measured stop that has come to rest. Home ends the run; any other
        # stop parks and waits for Start.
        if stopping and diag["v_base"] == 0:
            act = t.at_rest()
            if act == "home":
                return self._arrive_home()
            if act == "pivot":
                return 0.0, 0.0             # the U-turn takes over next tick
            if act == "go":
                # A RELEASE zone granted while braking for its edge: from rest the warning, then go.
                return self._begin_premove(i, "resume")
            if isinstance(act, tuple):
                self._hold(*act)
                return 0.0, 0.0
            if self._order_active():
                self.order.at_rest(t.stop["tag"])
            self._hold("station", f"at {t.stop['where']}: press Start to go on")
            return 0.0, 0.0

        # The engine stops itself when the tape has been gone for
        # LINE_LOSS_GRACE_M of travel. That is a completed run, not a fault:
        # the vehicle reached the end of the tape, or the tape ended.
        if diag["state"] in ("line_lost", "sensor_lost"):
            if self.trip is not None:
                # A trip that lost its tape is not over where it stopped (trip-recovery R3): held
                # `off_tape`, Start goes on once the tape is under the sensor again.
                return self._off_tape(f"tape lost at {self.tape.where()}")
            self.state = DONE
            self.ended_at_end = diag["state"] == "line_lost"
            self.hold_cause = ""
            self.reason = ("track lost: the tape has been out of view for the "
                           "whole line-loss distance budget")
            self.f.hard_stop()
            return 0.0, 0.0

        return left, right

    @staticmethod
    def _sensor_silent(i: Inputs):
        from agv_core import config as vehicle  # noqa: PLC0415  (profile-dependent)

        return i.sensor_age_s is None or i.sensor_age_s > vehicle.SENSOR_TIMEOUT_S

    def _blind(self, i: Inputs):
        marker_run = self.tape is not None and self.tape.mrun is not None
        return self._sensor_silent(i) or (marker_run and not self.markers_ok)

    def _blind_note(self):
        """The marker-run warning a resume carries, or "" (WP-A3)."""
        if self.tape is None or self.tape.mrun is None or self.blind_m <= 0.0:
            return ""
        return f"markers may have been missed over {self.blind_m:.2f} m"

    # -- station orders (manuals/station-call-plan.md section 9) ------------------------------
    def order_request(self, order_id, machine):
        """The bridge's `depart`. Latches one request; the result appears in order_snapshot()."""
        if not self.calling:
            return False, "calling is off"
        self._order_req = order.OrderRequest(str(order_id), str(machine))
        return True, "taken"

    def order_cancel(self, order_id, action_id, end_trip=False):
        """The bridge's `cancel`, or with end_trip its `end`. Latches one; the result appears in
        order_snapshot()."""
        if not self.calling:
            return False, "calling is off"
        self._cancel_req = (str(order_id), str(action_id), bool(end_trip))
        return True, "taken"

    def at_home_pressed(self):
        """A person pressed At home, looking at the vehicle: the wheel baseline for _home_moved."""
        self._home_base, self._home_pending = self._counts_now, False

    def _order_take(self):
        """The request of this tick, once, in every state. Refused or not, it is gone after it: the
        rule _start documents for a press."""
        req, self._order_req = self._order_req, None
        return req if self.calling else None

    def _pivot_trolley(self, i: Inputs):
        """The trolley state a pivot acts on. A no-trolley run reads unknown as absent; present stands."""
        return "absent" if self.no_trolley_run and i.trolley == "unknown" else i.trolley

    def _order_active(self):
        return self.order is not None and self.order.active

    def _order_in_warning(self):
        return self.order is not None and self.order.live_in_warning

    def _order_head(self, i: Inputs):
        """Every tick, before anything may act on it. calling only."""
        self._i, self._now, self._counts_now = i, i.now, i.counts
        self._settle.update(i.now, bool(i.panel_valid and i.panel_auto), i.reset_edge, i.trolley,
                            i.rear_clear, i.field_clear)
        if i.reset_edge:
            self._torque_latched = False
        if i.start_edge:
            self.start_refused = None
        self._home_track(i)
        if (self.zones is not None and not self.no_trolley_run and self.trip is None
                and i.trolley == "absent" and self.parked_at_home(i)):
            # With the rear lidar there is no "trolleys off" press: it reading absent at HOME is the word.
            self._zones_trolleys_off()
        self._order_cancel_tick()
        self._not_ready = [] if self._order_active() else self._order_not_ready(i)

    def _home_track(self, i: Inputs):
        from agv_core import config as vehicle  # noqa: PLC0415  (profile-dependent)

        if i.counts is None or not i.counts_per_rev:
            return
        if self._home_pending and i.wheels_still:
            self._home_base, self._home_pending = tuple(i.counts), False
        if self._home_base is not None and order.wheels_moved(i.counts, self._home_base, i.counts_per_rev,
                                                              vehicle.WHEEL_DIA_M):
            self._home_base = None      # only At home sets it again

    def _home_moved(self, i: Inputs):
        return self._home_base is None or i.counts is None or not i.counts_per_rev

    def _leave_code(self, i: Inputs):
        """Why the rear lidar says it may not leave HOME: a NOT_READY reason, or ""."""
        rows = self._rear_rows(i)
        return rows[0] if rows else ""

    def _rear_rows(self, i: Inputs):
        """The rear lidar's NOT_READY reasons, trolley first. A no-trolley run drops only the unknowns."""
        out = []
        if i.trolley != "absent":
            out.append(order.TROLLEY_PRESENT if i.trolley == "present" else order.TROLLEY_UNKNOWN)
        if i.rear_clear is not True:
            out.append(order.REAR_FIELD_NOT_CLEAR if i.rear_clear is False else order.REAR_FIELD_UNKNOWN)
        if self.no_trolley_run:
            out = [r for r in out if r not in (order.TROLLEY_UNKNOWN, order.REAR_FIELD_UNKNOWN)]
        return out

    def _leave_check(self, i: Inputs):
        return {order.TROLLEY_PRESENT: "a trolley is detected: unhitch it and move it clear",
                order.TROLLEY_UNKNOWN: "trolley state unknown (rear lidar)",
                order.REAR_FIELD_NOT_CLEAR: "the rear safety field is violated",
                order.REAR_FIELD_UNKNOWN: "rear safety field state unknown",
                "": ""}[self._leave_code(i)]

    def _order_not_ready(self, i: Inputs):
        """The contract's NOT_READY reasons, in its table's order (section 8). With no site mission
        only SITE_NOT_LIVE: every other row reads it."""
        if self.site is None:
            return [order.SITE_NOT_LIVE]
        out = []
        if not (i.panel_valid and i.panel_auto):
            out.append(order.NOT_AUTO)
        if not self._site_at_home(i.loc)[0] or self._home_moved(i):
            out.append(order.NOT_AT_HOME)
        if not i.loc_ready:
            out.append(order.LOCALIZATION_NOT_READY)
        if not (i.sensor or {}).get("has_track"):
            out.append(order.TAPE_NOT_SEEN)
        if self.state == FAULT:
            out.append(order.FAULT)
        if self._torque_latched:
            out.append(order.TORQUE_TIMEOUT)
        out += self._rear_rows(i)
        if self._home_confirm_needed():
            out.append(order.TROLLEY_NOT_CONFIRMED)
        if self.calling and self.zones is not None:
            if self.zones.restored() or self._zone_lost:
                out.append(order.ZONE_HELD)             # 13.6: held from before a restart
            if not self._zones_present(i.now):
                out.append(order.ZONES_MISSING)         # no CLUSTER polygon: fail closed
        # The supply (WP-P7) too: a physical Start is refused at or below bus_v_trip_low, so an order
        # must be refused up front, not accepted and then cancelled in its warning (2026-11-16).
        if self._prerequisite(dataclasses.replace(i, panel_valid=True, panel_auto=True),
                              torque=False) or self._source_check(i) or canmon.supply_refusal(
                                  i.supply_v, config.MON_BUS_V_TRIP_LOW):
            out.append(order.PREREQUISITE)
        if self.trip is not None or self.calls.pending:
            out.append(order.LOCAL_TRIP)
        if self._settle.settling(i.now):
            out.append(order.SETTLING)
        if i.now < self._holdoff_until:
            out.append(order.HOLDOFF)
        return out

    def _order_not_ready_first(self, i: Inputs):
        rows = self._order_not_ready(i)
        return (order.DEPARTURE_REFUSED, rows[0]) if rows else None

    def _order_machine(self, machine):
        """The machine's record if an order can go to it (a release stop, or a swap stop: a BTU lap,
        contract v1.3), else None."""
        group = self.site["MACHINES"].get(machine)
        rec = self.site["GROUPS"][group]["machines"][machine] if group is not None else None
        return rec if rec and ("release" in rec or "swap" in rec) else None

    def _order_recs(self, req):
        """The machine records of an order, closer first, or None (check 5, MACHINE). A pair: two
        different machines of one group and one kind, named in circuit order. Release and take: each its
        own release and take, a's release first and a's take last. Swap: a's stop before b's, or both at one
        stop with a listed first there (facing machines, contract v1.4: one wait, one START)."""
        names = req.machines
        recs = [self._order_machine(mc) for mc in names]
        if not 1 <= len(names) <= 2 or None in recs:
            return None
        if len(names) == 1:
            return recs
        a, b = recs
        group = self.site["MACHINES"][names[0]]
        if names[0] == names[1] or self.site["MACHINES"][names[1]] != group:
            return None
        items = self.site["CIRCUITS"][self.site["GROUPS"][group]["circuit"]]["items"]
        pos = {it["id"]: k for k, it in enumerate(items) if it["kind"] == "stop"}
        swap = ["swap" in r for r in recs]
        if any(swap) and not all(swap):
            return None
        try:
            if all(swap) and a["swap"] == b["swap"]:
                listed = list(self.site["GROUPS"][group]["machines"])
                closer_first = a["swap"] in pos and listed.index(names[0]) < listed.index(names[1])
            elif all(swap):
                closer_first = pos[a["swap"]] < pos[b["swap"]]
            else:
                closer_first = pos[a["release"]] < pos[b["release"]] < pos[b["take"]] < pos[a["take"]]
        except KeyError:
            return None
        return recs if closer_first else None

    def _order_gate(self, i: Inputs, req):
        """Contract checks 5, 6, 7, and the guards they rest on: (errorType, reason), or None."""
        if self.site is None:
            return order.DEPARTURE_REFUSED, order.SITE_NOT_LIVE
        if self._order_recs(req) is None:
            return order.VALIDATION_FAILURE, order.MACHINE
        if self._order_active():
            return order.OTHER_ORDER_ACTIVE, self.order.order_id
        if self.trip is not None or self.calls.pending:
            return order.OTHER_ORDER_ACTIVE, order.LOCAL_TRIP
        if not (i.panel_valid and i.panel_auto and (i.lease_allowed & i.lease_line)):
            return order.MOBILE_ROBOT_NOT_AVAILABLE, order.NOT_AUTO
        if not self._site_at_home(i.loc)[0] or self._home_moved(i):
            return order.START_NODE_OUT_OF_RANGE, order.NOT_AT_HOME
        return None

    def _order_start(self, i: Inputs, req):
        """The one way an order enters ARMED. Refused means nothing is stored and nothing retried."""
        from amr_line import trip as tripmod  # noqa: PLC0415

        if self.order is not None and req.order_id == self.order.order_id:
            return 0.0, 0.0                     # the same id never starts twice (second guard)
        why = self._order_gate(i, req)
        trip = route = None
        if not why:
            names = list(req.machines)
            trip = tripmod.Trip(self.site, self.site["MACHINES"][names[0]], names)
            try:
                route = self._site_cfg["compile"](trip)     # check 8
            except ValueError:                  # tape_graph.RouteError / GraphError
                why = (order.NO_ROUTE_TO_TARGET, order.ROUTE)
        why = why or self._order_not_ready_first(i)         # check 9
        if why:
            return self._order_refuse(req, *why)
        self.trip, self.trip_route, self.trip_new = trip, route, route
        self.trip_note = ""
        self.order = order.OrderRun(req, self.site["HOME"], self.site["ATTACH"], self._order_recs(req))
        self.start_refused = None
        self._not_ready = []
        self._binding = i.authority
        self.station_events.append(("ORDER_DEPARTING", f"station order {req.order_id} for {req.machine}: "
                                                       f"warning, leaving {self.site['HOME']}"))
        return self._begin_premove(i, "start")

    def _order_refuse(self, req, etype, reason):
        if req is not None and not (self.order is not None and req.order_id == self.order.order_id):
            r = self.refusal
            self.refusal = {"seq": r["seq"] + 1, "type": etype, "order_id": req.order_id, "reason": reason}
            self.station_events.append(("ORDER_REFUSED", f"station order {req.order_id} refused: "
                                                         f"{etype} {reason}"))
        return 0.0, 0.0

    def _order_refuse_in_state(self, req):
        """Any state but IDLE and DONE: never reaches _begin_premove."""
        if req is None:
            return
        if self._order_active():
            self._order_refuse(req, order.OTHER_ORDER_ACTIVE, self.order.order_id)
        elif self.trip is not None:
            self._order_refuse(req, order.OTHER_ORDER_ACTIVE, order.LOCAL_TRIP)
        else:
            self._order_refuse(req, order.DEPARTURE_REFUSED,
                               order.FAULT if self.state == FAULT else order.SITE_NOT_LIVE)

    def _order_cause(self):
        """Which reason a warning or trip ended for, from this tick's inputs."""
        i = self._i
        if i is None:
            return order.PREREQUISITE
        if self._torque_latched:
            return order.TORQUE_TIMEOUT
        if not (i.panel_valid and i.panel_auto):
            return order.NOT_AUTO
        return self._leave_code(i) or order.PREREQUISITE

    def _order_cancelled(self, reason, text):
        """The warning stopped, the AGV never moved (contract section 8)."""
        o = self.order
        o.fail()
        o.cancelled_reason, o.cancelled_text = reason, text
        self._holdoff_until = (self._now or 0.0) + self.holdoff_s
        self._settle.restart(self._now)
        self.station_events.append(("DEPARTURE_CANCELLED", f"station order {o.order_id}: departure "
                                                           f"cancelled ({reason}): {text}"))

    def _order_abort(self, why):
        """_trip_abort with an order on it. Not departed is a cancelled warning (plan 4.5 R1)."""
        reason = {"reset": "RESET", "cleared": "CLEARED",
                  order.ENDED_BY_STATION: "STATION"}.get(why) or self._order_cause()
        if self.order.live_in_warning:
            self._order_cancelled(reason, why)
            return
        o = self.order
        o.fail()
        o.aborted_reason, o.aborted_text = reason, why
        self.station_events.append(("ORDER_ABORTED", f"station order {o.order_id} aborted: {why}"))

    def _order_cancel_tick(self):
        """cancelOrder: only while the warning runs; with endTrip, only while the AGV stands still on a
        trip. It is not a stop command: stopping is physical."""
        if self._cancel_req is None:
            return
        (order_id, action_id, end_trip), self._cancel_req = self._cancel_req, None
        o = self.order
        status, error = "FAILED", order.NO_ORDER_TO_CANCEL
        if o is not None and o.active and o.order_id == order_id:
            if end_trip:
                error = self._order_end_trip()
                status = "FAILED" if error else "FINISHED"
            elif o.departed:
                error = order.CANCEL_REFUSED
            elif self.state == ARMED and self._premove["kind"] == "start":
                back_state, back_cause, _ = self._premove["back"]
                self.state, self.hold_cause = back_state, back_cause
                self._premove = None
                self._prereq.reset()
                self._binding = None
                self.trip = self.trip_route = None
                o.fail()
                self._settle.restart(self._now)     # no HOLDOFF (plan 4.5 R8)
                self.reason = f"station order {order_id} cancelled by the station"
                status, error = "FINISHED", ""
        r = self.cancel_result
        self.cancel_result = {"seq": r["seq"] + 1, "action_id": action_id, "status": status, "error": error}

    def _order_end_trip(self):
        """cancelOrder with endTrip (owner, 2026-12-16): end the order of an AGV that stands still. "" when
        ended, else the refusal. It only ever ends: no path here arms, resumes or commands anything.

        Standing still is proven, not assumed: no warning and no run, no wheel command out, and fresh
        wheel feedback below the threshold. Feedback that is missing or stale is refused as MOVING too.
        An ended trip is TRIP_ABORTED, never DEPARTURE_CANCELLED: the station reads that as "never
        moved" and frees Z1. A zone grant stays (13.5), as for every early end."""
        i = self._i
        if self.state in (ARMED, RUNNING) or i.wheels_commanded or not i.wheels_still:
            return order.CANCEL_REFUSED_MOVING
        if self.trip is None or not self.order.departed:
            return order.NO_ORDER_TO_CANCEL     # a FAULT in the home warning: this tick ends that order
        if self.state == FAULT:
            self._trip_abort(order.ENDED_BY_STATION)    # the fault and its reason stay
        else:
            self.clear(why=order.ENDED_BY_STATION)
            self.reason = f"trip {order.ENDED_BY_STATION}: bring the AGV to {self.site['HOME']}, then At home"
        # Wherever it stands, also within HOME's tolerance: a person must set At home before any order.
        self._home_base, self._home_pending = None, False
        # What is hitched is unknown: with no rear scanner, "trolleys off" at HOME as after any trip.
        self.payload.trip_ended(f"trip {order.ENDED_BY_STATION}")
        if self.zones is not None:
            self.zones.orphan()     # a grant it still holds reads as after a restart: ZONE_HELD, 13.6
        return ""

    def _start_interlock(self, i: Inputs):
        """What the rear lidar says about a START at this stop: "" or the refused reason."""
        from amr_line import trip as tripmod  # noqa: PLC0415

        if self.no_trolley_run:
            return ""
        st = self.tape.stop or {}
        role = st.get("plan_role")
        if role == "attach":
            need = "present"
        elif role == "machine":
            work = self.trip.work(st["tag"]) if self.trip else []
            kinds = {kind for _mc, kind in work}
            here = {mc for mc, _kind in work}
            # Two trolleys (a pair, or a two-call trip): a release with another release still to come
            # leaves one trolley on, so it wants present. The lidar sees "a trolley", not how many: it
            # cannot tell that one came off here. Only the LAST release wants absent.
            later = [mc for mc in self.trip.releases_pending() if mc not in here] if self.trip else []
            if tripmod.RELEASE in kinds:
                need = "present" if later else "absent"
            else:
                need = "present" if tripmod.TAKE in kinds else None
        else:
            need = None
        if need is None or i.trolley == need:
            return ""                   # swap stops have no interlock (plan O10)
        if i.trolley not in ("absent", "present"):
            return order.TROLLEY_UNKNOWN
        return order.NO_TROLLEY if need == "present" else order.TROLLEY_STILL_ON

    @staticmethod
    def _start_lock_text(lock):
        return {order.NO_TROLLEY: "no trolley detected",
                order.TROLLEY_STILL_ON: "a trolley is still detected",
                order.TROLLEY_UNKNOWN: "trolley state unknown", "": ""}[lock]

    def _start_refuse(self, reason):
        """A press refused at a stop. Dropped, not remembered; shown until the next press."""
        where = (self.tape.stop or {}).get("tag", "")
        self.start_refused = (where, reason)
        code = {order.NO_TROLLEY: "START_REFUSED_NO_TROLLEY",
                order.TROLLEY_STILL_ON: "START_REFUSED_TROLLEY_ON",
                order.TROLLEY_UNKNOWN: "TROLLEY_UNKNOWN"}.get(reason, "LINE_MISSION")
        self.station_events.append((code, f"Start at {where} refused: {reason}"))

    def drain_station_events(self):
        out, self.station_events = self.station_events, []
        return out

    def order_snapshot(self):
        """OrderState's fields (minus driving, trolley and rear field: the node's)."""
        o = self.order
        r, c = self.refusal, self.cancel_result
        node, why = self.start_refused or ("", "")
        return {
            "order_id": o.order_id if o else "",
            "machine": o.machine if o else "",
            "active": bool(o and o.active),
            "departed": bool(o and o.departed),
            "att_status": o.status["att"] if o else "",
            "mw_status": o.status["mw"] if o else "",
            "me_status": o.status.get("me", "") if o else "",      # "" on a BTU lap (no take)
            # a pair's farther machine (MW-b, ME-b); "" for one machine
            "mw2_status": o.status.get("mw2", "") if o else "",
            "me2_status": o.status.get("me2", "") if o else "",
            "last_node_id": o.last_node_id if o else "",
            "last_node_seq": o.last_node_seq if o else 0,
            "not_ready": list(self._not_ready),
            "refusal_seq": r["seq"],
            "refusal_type": r["type"],
            "refusal_order_id": r["order_id"],
            "refusal_reason": r["reason"],
            "cancelled_reason": o.cancelled_reason if o else "",
            "cancelled_text": o.cancelled_text if o else "",
            "aborted_reason": o.aborted_reason if o else "",
            "aborted_text": o.aborted_text if o else "",
            "start_refused_node": node,
            "start_refused_reason": why,
            "cancel_seq": c["seq"],
            "cancel_action_id": c["action_id"],
            "cancel_status": c["status"],
            "cancel_error": c["error"],
            # RELEASE zones (contract v1.6 section 13). zone_capable False: the bridge leaves
            # state.zoneRequests out, so this AGV reads as v1.5 to the station (13.10).
            "zone_capable": bool(self.calling and self.zones is not None and self._zones_present(self._now)),
            **(self.zones.snapshot() if self.zones is not None else {
                "zone_request_ids": [], "zone_ids": [], "zone_set_ids": [], "zone_statuses": [],
                "zone_error_type": "", "zone_error_request_id": ""}),
        }

    # -- reporting ---------------------------------------------------------
    def _markers_tick(self, snap):
        """Drain new markers into the operator log and keep this tick's for _run."""
        ok = bool(snap and snap.get("ok"))
        if snap is not None and ok != self.markers_ok:
            self._marker_log.append(("info" if ok else "warn",
                                     f"markers {'up' if ok else 'down'}: {snap.get('status', '')}"))
        self.markers_ok = ok
        self._marker_new = self.markers.scan(snap)
        for code, _direction, lcp2, gap, _good in self._marker_new:
            if not code:
                # marker_reader's TPDO1 hole entry (WP-E8): no marker was read
                self._marker_log.append(("warn", f"TPDO1 hole ({gap}): markers may have been missed"))
                continue
            note = f" ({gap} missed before it)" if gap else ""
            self._marker_log.append(("warn" if gap else "info", f"marker {code} at {lcp2:+d} mm{note}"))

    def drain_marker_events(self):
        out, self._marker_log = self._marker_log, []
        return out

    def marker_snapshot(self):
        """LineState's marker fields."""
        last = self.markers.last or {}
        return {"markers_ok": self.markers_ok, "last_marker": int(last.get("code", 0)),
                "marker_count": self.markers.count, "marker_missed": self.markers.missed}

    def mission_snapshot(self):
        """What the mission engine is doing, for LineState and the web."""
        t = self.tape
        u = t.uturn_snapshot() or {}
        at_home, why = self.at_home()
        return {
            **self.trip_status(),
            **self.serve_status(),
            "mission": t.name if (self.mission or self.site) and t.name != "empty" else
            (self.site["MISSION_NAME"] if self.site else ""),
            "station": (t.stop or {}).get("where", ""),
            "next_station": "",
            "branch_intent": t.branch.ladder.intent(),
            "slow_zone": False,   # junction slow zones retired 2026-10-09 (slow_speed); the field stays
            "high_speed": bool(t.high),
            # NORMAL+ (2026-11-11): a trip's zones say which speed; marker runs know HIGH only
            "speed_tier": getattr(t, "speed_tier", "high" if t.high else "normal"),
            "speed_select": t.speed_select,
            "speed_reason": t.speed.reason,
            "uturn_phase": (u.get("phase") or "") if u.get("active") else "",
            "stop_where": (t.stop or {}).get("where", ""),
            "at_home": at_home,
            "home_detail": why,
            "job_result": self.result,
        }

    def auto_resume(self):
        return self.state == HOLD and self.hold_cause in self._auto_causes()
