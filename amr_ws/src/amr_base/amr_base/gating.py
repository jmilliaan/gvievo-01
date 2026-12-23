"""Command source selection for the mux (spec §2.1, §3.5; unified plan §4.3). Pure, clock-fed.

Authority comes from three places, never from the command streams themselves:
  * the supervisor's ControlLease: instance + generation + allowed classes,
    expiring 0.3 s after local receipt. Under `require_supervisor` nothing is
    selected without a fresh one; a lease from another instance or generation
    is not a lease;
  * the physical panel: selector MANUAL is manual authority, AUTO is the
    executor's; a stale or invalid panel image is no authority at all. Under
    MANUAL the panel image also carries the jog pendant levels, which win over
    every other manual stream while a direction is held;
  * the emergency state (PanelState.emergency, amr_base/emergency.py, emergency-suite
    plan Part B): anything but NORMAL on a fresh, valid panel image is NONE, inhibited,
    code ESTOP, ahead of every other rule. After NORMAL a hand input held through the
    Reset stays dead until it has been seen released once (RepressGuard, repress_gate);
  * the executor's MotionPermit: FOLLOW or ROTATE, expiring 0.3 s after local
    receipt, honoured only under AUTO, only with the AUTONOMOUS lease class,
    and only if it carries the lease's instance and generation.
The drive owner must also be fresh and operational for anything but zero.
Within an authority a command must still be fresh (0.2 s); a browser
ManualCommand is additionally bounded by the lifetime it carries. Expiry is
zero at once - the mux never lets a ramp extend a command that is gone.

Sequence monotonicity of permit.seq is enforced by the node, which is the thing
that sees the stream. The browser jog stream goes through ManualIntake, which
also owns session revocation (a release is terminal, whatever its seq).
"""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass, replace

# Mirrors amr_interfaces/msg/MuxState.msg. APPEND ONLY; every value needs a NAMES
# entry (test_gating.test_names_cover_the_enum pins that).
NONE, TELEOP, FOLLOW, ROTATE, MANUAL, COMMISSIONING, PENDANT, LINE = 0, 1, 2, 3, 4, 5, 6, 7
NAMES = {
    NONE: "none",
    TELEOP: "teleop",
    FOLLOW: "follow",
    ROTATE: "rotate",
    MANUAL: "manual",
    COMMISSIONING: "commissioning",
    PENDANT: "pendant",
    LINE: "line",
}

# ControlLease.allowed bits
LEASE_MANUAL, LEASE_AUTONOMOUS, LEASE_COMMISSIONING, LEASE_LINE = 1, 2, 4, 8


@dataclass(frozen=True)
class Params:
    cmd_timeout_s: float = 0.2
    teleop_window_s: float = 0.5
    permit_timeout_s: float = 0.3
    panel_timeout_s: float = 0.2
    lease_timeout_s: float = 0.3
    drives_timeout_s: float = 0.3
    require_supervisor: bool = False  # production sets True; the bench wrappers leave it False
    teleop_enabled: bool = True  # /cmd_vel_teleop is an engineering input; production turns it off
    # Jog pendant (2026-09-18): FWD/RVS drive at pendant_v (the FAST wheel's speed); with LEFT
    # or RIGHT held as well the vehicle arcs with the slow wheel at pendant_turn_ratio of the
    # fast one (no wheel ever exceeds pendant_v); LEFT/RIGHT alone spins in place at pendant_w.
    pendant_v: float = 0.60  # body m/s while FWD or RVS is held (0.50 from 09-19 to 10-28, owner)
    pendant_w: float = 0.39  # body rad/s for a spin in place (0.30 until 2026-09-19, +30 %)
    pendant_turn_ratio: float = 0.66  # slow wheel / fast wheel while driving and turning (0.75 until 2026-10-02)
    track_m: float = 0.487  # wheel track, for the arc's yaw rate (config.TRACK_M on the mux)
    # No LINE ceiling here since 2026-10-02: the follower's two profile speeds
    # (autopilot.auto_rpm / auto_slow_rpm) are the tracked speeds.


def survey_spin_cap(w: float, surveying: bool, cap: float) -> float:
    """A manual turn rate while surveying is capped at `cap` (2026-09-19: fast spins smear the
    scans slam_toolbox matches). Only |w| above the cap changes: a pendant arc at 0.60 m/s
    (0.42 rad/s) is flattened to 0.27 rad/s; the spins are capped likewise."""
    if not surveying:
        return w
    return max(-cap, min(cap, w))


def pendant_twist(p: Params, fwd: bool, rvs: bool, left: bool, right: bool) -> tuple[float, float]:
    """Body (v, w) for the held pendant directions (opposing pairs already cancelled)."""
    drive = int(fwd) - int(rvs)
    turn = int(left) - int(right)
    if drive == 0:
        return 0.0, p.pendant_w * turn
    if turn == 0:
        return p.pendant_v * drive, 0.0
    fast, slow = p.pendant_v, p.pendant_v * p.pendant_turn_ratio
    v = drive * (fast + slow) / 2.0
    # +w turns left (ccw): the right wheel is the fast one. In reverse the same lever still
    # swings the front to the left (v < 0 and w > 0 arc the front leftwards).
    w = turn * (fast - slow) / p.track_m
    return v, w


DEFAULT = Params()


@dataclass
class Stamped:
    t: float
    v: float
    w: float


@dataclass
class Manual(Stamped):
    """A browser jog refresh (ManualCommand) as received."""

    instance: str = ""
    generation: int = 0
    session: str = ""
    seq: int = 0
    valid_for_s: float = 0.0


class ManualIntake:
    """ManualCommand stream filter (review R02, R03). Pure; the node feeds every sample.

    * valid_for_s <= 0 is a REVOCATION of that session: the held command is dropped
      at once (the next tick zeroes) and the session is tombstoned, so a delayed or
      reordered refresh from it can never revive it - a release carries no newer
      seq than the refresh it cancels, so seq ordering alone cannot express it.
      An empty session revokes whatever is held (/api/stop).
    * within a live session seq must increase (duplicates / reordering dropped);
    * a nonfinite sample drops the held command rather than leaving the previous
      nonzero one in force.
    """

    TOMBSTONES = 64

    def __init__(self) -> None:
        self.current: Manual | None = None
        self._revoked: OrderedDict[str, None] = OrderedDict()

    def offer(
        self,
        now: float,
        instance: str,
        generation: int,
        session: str,
        seq: int,
        valid_for_s: float,
        v: float,
        w: float,
    ) -> bool:
        """Returns True when the sample changed the held command."""
        if not (math.isfinite(v) and math.isfinite(w) and math.isfinite(valid_for_s)):
            self.current = None
            return True
        if session in self._revoked:
            return False
        cur = self.current
        if valid_for_s <= 0.0:
            # Tombstone the named session, and for a global stop (empty session) the one
            # currently held (review Q10): a refresh of it that arrives after the stop must
            # not revive it - the operator pressed Stop, a new press is required.
            for sid in (session, cur.session if cur is not None and not session else ""):
                if sid:
                    self._revoked[sid] = None
            while len(self._revoked) > self.TOMBSTONES:
                self._revoked.popitem(last=False)
            if cur is None or not session or cur.session == session:
                self.current = None
                return True
            return False
        if cur is not None and cur.session == session and seq <= cur.seq:
            return False  # reordered / duplicate refresh
        self.current = Manual(now, v, w, instance, int(generation), session, int(seq), float(valid_for_s))
        return True

    def clear(self) -> None:
        """Generation change: forget the held command (tombstones stay; ids are random)."""
        self.current = None


def finite_or_zero(t: float, v: float, w: float) -> Stamped:
    """A body-twist sample (teleop / Nav2). Nonfinite becomes an explicit zero (review R03)."""
    if math.isfinite(v) and math.isfinite(w):
        return Stamped(t, v, w)
    return Stamped(t, 0.0, 0.0)


@dataclass
class Wheels:
    """A per-wheel command (commissioning) as received."""

    t: float
    left: float
    right: float
    generation: int = 0


@dataclass
class Permit:
    t_recv: float
    source: int
    enabled: bool
    instance: str = ""
    generation: int = 0
    seq: int = 0
    v_max: float = 0.0  # route caps carried with the permission (review Q04); 0 = none
    w_max: float = 0.0


def capped(x: float, limit: float) -> float:
    """|x| clamped to `limit` when the limit is a positive finite number, else x unchanged."""
    if math.isfinite(limit) and limit > 0.0:
        return max(-limit, min(limit, x))
    return x


@dataclass
class Panel:
    t_recv: float
    valid: bool
    auto: bool
    # jog pendant direction levels, opposing pairs already cancelled
    fwd: bool = False
    rvs: bool = False
    left: bool = False
    right: bool = False
    emergency: int = 0  # PanelState.emergency; 0 = EMG_NORMAL (emergency-suite plan Part B)


EMG_NORMAL = 0


class RepressGuard:
    """No motion from a hand held through an emergency (emergency plan §4, kyb contract). Blocked
    from the first not-NORMAL sample until, at NORMAL, every hand input reads released at once:
    the pendant, the browser jog, teleop. Reset alone never moves the vehicle."""

    def __init__(self) -> None:
        self.blocked = False

    def update(self, emergency: int, held: bool) -> bool:
        if emergency != EMG_NORMAL:
            self.blocked = True
        elif self.blocked and not held:
            self.blocked = False
        return self.blocked


def hand_held(now: float, panel: Panel | None, manual: Manual | None, teleop: Stamped | None,
              p: Params = DEFAULT) -> bool:
    """Is any hand input asking for motion: a pendant direction, a fresh nonzero browser jog or
    a fresh nonzero teleop twist (each within cmd_timeout_s)?"""
    pend = panel is not None and (panel.fwd or panel.rvs or panel.left or panel.right)
    man = manual is not None and _fresh(manual.t, now, p.cmd_timeout_s) and (manual.v, manual.w) != (0.0, 0.0)
    tel = teleop is not None and _fresh(teleop.t, now, p.cmd_timeout_s) and (teleop.v, teleop.w) != (0.0, 0.0)
    return bool(pend or man or tel)


def repress_gate(guard: RepressGuard, sel: Selection, now: float, panel: Panel | None,
                 manual: Manual | None, teleop: Stamped | None, p: Params = DEFAULT) -> Selection:
    """After an emergency, no hand source until every hand input has read released once. The
    ESTOP selection itself (NONE) already zeroes the mux's ramps; this keeps them at zero. Without
    a panel sample there is nothing to judge and select() has already refused (PANEL_STALE)."""
    if panel is None:
        return sel
    guard.update(panel.emergency, hand_held(now, panel, manual, teleop, p))
    if guard.blocked and sel.source in (PENDANT, MANUAL, TELEOP):
        return Selection(NONE, 0.0, 0.0, "after the E-stop: release the pendant / jog once",
                         sel.generation, code="NO_SOURCE")
    return sel


@dataclass
class Lease:
    t_recv: float
    instance: str
    generation: int
    seq: int
    allowed: int


@dataclass
class Drives:
    t_recv: float
    operational: bool


@dataclass
class Selection:
    source: int
    v: float
    w: float
    reason: str
    generation: int = 0  # the lease generation applied (0 unsupervised)
    inhibited: bool = False  # true when the supervisor/drives gate closed, not merely "no command"
    wheels: bool = False  # v/w are per-wheel rad/s (COMMISSIONING), not a body twist
    # Alarm catalogue code for `reason` (agv_core/alarms.py). KEYWORD ONLY at every call
    # site: select() returns are read positionally by tests, and `reason` stays the
    # engineer's wording - the code is what the operator surface looks up.
    code: str = ""


def _fresh(t: float | None, now: float, limit: float) -> bool:
    """Received within `limit` of `now`. An age below zero - a stamp from the future, which a
    clock step can produce - is NOT fresh (unified plan WP-A5): it would otherwise read
    fresh for its whole limit plus the size of the step."""
    return t is not None and 0.0 <= now - t <= limit


def select(
    now: float,
    teleop: Stamped | None,
    follow: Stamped | None,
    rotate: Stamped | None,
    permit: Permit | None,
    panel: Panel | None,
    p: Params = DEFAULT,
    lease: Lease | None = None,
    manual: Manual | None = None,
    drives: Drives | None = None,
    commissioning: Wheels | None = None,
    # APPEND ONLY. select() is called positionally (amr_base/test/test_pendant_gating.py
    # passes 11 bare arguments), so a parameter inserted above this line re-binds
    # every argument after it with no error anywhere - commissioning wheels
    # arriving as a line command, which is how a mux stops honouring a job.
    line: Stamped | None = None,
) -> Selection:
    gen = 0
    if (panel is not None and panel.valid and panel.emergency != EMG_NORMAL
            and _fresh(panel.t_recv, now, p.panel_timeout_s)):
        # Ahead of the lease, the drives and every source: the supervisor withholds the lease
        # too, but the operator's reason is the E-stop, not "inhibited by supervisor". An invalid
        # or stale image is PANEL_STALE's below (a DIO link loss is not an E-stop press).
        return Selection(NONE, 0.0, 0.0, "E-stop: emergency not cleared", 0, True, code="ESTOP")
    if p.require_supervisor:
        if lease is None or not _fresh(lease.t_recv, now, p.lease_timeout_s):
            return Selection(NONE, 0.0, 0.0, "no supervisor lease", 0, True, code="NOT_LEASED")
        gen = lease.generation
        if lease.allowed == 0:
            return Selection(NONE, 0.0, 0.0, "inhibited by supervisor", gen, True, code="INHIBITED")
        if drives is None or not _fresh(drives.t_recv, now, p.drives_timeout_s) or not drives.operational:
            return Selection(
                NONE, 0.0, 0.0, "drives not operational or stale", gen, True, code="DRIVES_NOT_READY"
            )

    panel_ok = panel is not None and panel.valid and _fresh(panel.t_recv, now, p.panel_timeout_s)
    if not panel_ok:
        return Selection(NONE, 0.0, 0.0, "no panel authority", gen, code="PANEL_STALE")

    if not panel.auto:
        # Commissioning: the supervisor grants this class INSTEAD of MANUAL while a
        # job is prepared/running; only a fresh per-wheel command of this generation counts.
        if p.require_supervisor and (lease.allowed & LEASE_COMMISSIONING):
            c = commissioning
            if c is not None and c.generation == lease.generation and _fresh(c.t, now, p.cmd_timeout_s):
                return Selection(COMMISSIONING, c.left, c.right, "commissioning", gen, False, True)
            return Selection(
                NONE, 0.0, 0.0, "commissioning: no fresh wheel command", gen, code="SOURCE_TIMED_OUT"
            )
        if p.require_supervisor and not (lease.allowed & LEASE_MANUAL):
            return Selection(NONE, 0.0, 0.0, "MANUAL not allowed by supervisor", gen, True, code="NOT_LEASED")
        # Physical pendant: a held deadman outranks any browser or keyboard stream.
        # Its freshness is the panel image's own (panel_ok above).
        if panel.fwd or panel.rvs or panel.left or panel.right:
            v, w = pendant_twist(p, panel.fwd, panel.rvs, panel.left, panel.right)
            return Selection(PENDANT, v, w, "pendant", gen)
        # Browser jog: bound by its own carried lifetime as well as the mux timeout.
        if manual is not None and p.require_supervisor:
            same = manual.instance == lease.instance and manual.generation == lease.generation
            limit = min(p.cmd_timeout_s, max(0.0, manual.valid_for_s))
            if same and _fresh(manual.t, now, limit):
                return Selection(MANUAL, manual.v, manual.w, "manual", gen)
        if p.teleop_enabled and teleop is not None and _fresh(teleop.t, now, p.teleop_window_s):
            if _fresh(teleop.t, now, p.cmd_timeout_s):
                return Selection(TELEOP, teleop.v, teleop.w, "teleop", gen)
            return Selection(TELEOP, 0.0, 0.0, "teleop command timed out", gen, code="SOURCE_TIMED_OUT")
        return Selection(NONE, 0.0, 0.0, "MANUAL, no fresh command", gen, code="NO_SOURCE")

    # Line following: the supervisor grants LEASE_LINE exclusively in LINE mode,
    # so this is checked BEFORE the AUTONOMOUS bit - a line lease carries no
    # AUTONOMOUS bit and would otherwise be refused as "AUTO not allowed".
    #
    # The follower holds no motion permit (MotionPermit.LINE is reserved and
    # unused): it publishes a body twist directly, so this branch sits above
    # the permit machinery rather than inside it. Like COMMISSIONING, it is
    # checked before anything can fall through it and returns an explicit
    # refusal rather than falling through to the permit path.
    #
    # Freshness alone is the generation check here: the topic is
    # generation-private (nav_topic), so a replaced layer's stream arrives on a
    # topic this mux is not subscribed to and cannot look fresh.
    if p.require_supervisor and (lease.allowed & LEASE_LINE):
        if line is not None and _fresh(line.t, now, p.cmd_timeout_s):
            return Selection(LINE, line.v, line.w, "line", gen)
        return Selection(NONE, 0.0, 0.0, "line: no fresh command", gen, code="SOURCE_TIMED_OUT")

    if p.require_supervisor and not (lease.allowed & LEASE_AUTONOMOUS):
        return Selection(NONE, 0.0, 0.0, "AUTO not allowed by supervisor", gen, True, code="NOT_LEASED")
    permit_ok = permit is not None and permit.enabled and _fresh(permit.t_recv, now, p.permit_timeout_s)
    if not permit_ok:
        return Selection(NONE, 0.0, 0.0, "AUTO, no motion permit", gen, code="NO_PERMIT")
    if p.require_supervisor and (permit.instance != lease.instance or permit.generation != lease.generation):
        return Selection(
            NONE, 0.0, 0.0, "permit from another generation", gen, True, code="GENERATION_MISMATCH"
        )
    # The route's authored limits travel with the permit and are enforced HERE, the last
    # software arbitration point (review Q04): Nav2 keeps its configured speeds.
    if permit.source == FOLLOW:
        if follow is not None and _fresh(follow.t, now, p.cmd_timeout_s):
            v, w = capped(follow.v, permit.v_max), capped(follow.w, permit.w_max)
            return Selection(FOLLOW, v, w, "follow", gen)
        return Selection(NONE, 0.0, 0.0, "permit FOLLOW, no fresh /cmd_vel", gen, code="SOURCE_TIMED_OUT")
    if permit.source == ROTATE:
        if rotate is not None and _fresh(rotate.t, now, p.cmd_timeout_s):
            v, w = capped(rotate.v, permit.v_max), capped(rotate.w, permit.w_max)
            return Selection(ROTATE, v, w, "rotate", gen)
        return Selection(
            NONE, 0.0, 0.0, "permit ROTATE, no fresh /cmd_vel_rotate", gen, code="SOURCE_TIMED_OUT"
        )
    return Selection(NONE, 0.0, 0.0, "permit NONE", gen, code="NO_PERMIT")


# --- scanner fields (2026-10-02) ----------------------------------------------
#
# The nanoScan3's OSSD pair into the FX3 is the STOP; nothing here replaces it.
# This is the software side that also tries: an AUTO source is zeroed while the
# protective field is violated, and scaled while a warning field is occupied
# (warning 1, outer: x0.5; the lower wins). A warning field whose factor is 0 is a
# DECELERATION STOP over warning_stop_m (warning 2, inner, 2026-10-07: the 0.47 m between
# its front edge and the protective field's; 0.40 since 2026-10-08, leaving 0.07 m for
# detection latency). Manual sources are untouched - a person is
# driving, and the physical chain still acts on them.

AUTO_SOURCES = frozenset({FOLLOW, ROTATE, LINE})


@dataclass(frozen=True)
class FieldParams:
    protective_index: int = 0  # /output_paths status[i] of the protective field (OSSD)
    # The warning fields, OUTER first, and the AUTO speed factor each asks for while it is
    # occupied (operator: warning 1 = 50 %; warning 2 = 0, a stop within warning_stop_m, 2026-10-07).
    # Indices/polarity: amr_bringup/config/scanner_fields.yaml, which base.launch reads (mux_params).
    warning_indices: tuple[int, ...] = (2, 1)
    warning_scales: tuple[float, ...] = (0.5, 0.0)
    warning_active_level: bool = False  # status[i] while that warning field is occupied
    # status[protective_index] while the protective field is occupied (WP-E3, 2026-11-16: was
    # hard-coded True = clear). scanner_fields.yaml `protective.active`, via mux_params.
    protective_active_level: bool = False
    # Every change of the speed factor is a RAMP in time, not a step (operator,
    # 2026-10-02): clear -> warning 1 -> warning 2 and back each take these many seconds.
    warning_decel_s: float = 1.0
    warning_accel_s: float = 1.0
    # A ramp to factor 0 (a warning-field stop) is timed by DISTANCE instead: from the speed
    # at entry v0 the factor falls linearly to 0 in T = 2 * warning_stop_m / v0, i.e. a
    # constant deceleration v0^2 / (2 * warning_stop_m) that ends warning_stop_m later.
    # 0 = no distance stop (warning_decel_s applies). Below STOP_MIN_V the speed is too
    # small to time by (a spin in place), and warning_decel_s applies too.
    warning_stop_m: float = 0.0
    fresh_s: float = 0.5  # /output_paths rides every forwarded scan, ~17 Hz
    assume_clear: bool = False  # the sim, which has no scanner; NEVER on the vehicle


@dataclass
class Field:
    """One /output_paths sample as received.

    valid: is_valid[] (WP-E2, 2026-11-16). None = not checked (tests, constructed samples);
    the mux passes () for a message without the array, so every path reads invalid.
    case: active_monitoring_case, REPORTED only - never gated on (the driver sends 0 when it
    has no case data, survey scn-outputpaths-valid-safe)."""

    t_recv: float
    status: tuple[bool, ...]
    valid: tuple[bool, ...] | None = None
    case: int | None = None


@dataclass(frozen=True)
class FieldView:
    fresh: bool
    protective_clear: bool
    warning_active: bool
    warning_level: int = 0  # 0 none, else 1 + the index into warning_indices of the strictest occupied field
    warning_scale: float = 1.0  # the factor the occupied warning fields ask for
    invalid: bool = False  # a configured path's is_valid was False (WP-E2)


def field_view(now: float, field: Field | None, fp: FieldParams) -> FieldView:
    """What the fields say now. Stale or malformed is not clear: fresh=False.

    An invalid path (WP-E2) is UNKNOWN, never clear: the protective path invalid reads like a
    stale sample (fresh=False, FIELD_UNKNOWN); a warning path invalid asks for the most
    restrictive warning factor, whatever the other paths say."""
    if fp.assume_clear:
        return FieldView(True, True, False)
    if field is None or not _fresh(field.t_recv, now, fp.fresh_s):
        return FieldView(False, False, False)
    st, va = field.status, field.valid
    top = max((fp.protective_index, *fp.warning_indices))
    if len(st) <= top:
        return FieldView(False, False, False)
    if va is not None and (len(va) <= top or not va[fp.protective_index]):
        return FieldView(False, False, False, invalid=True)
    pairs = [(i, min(1.0, max(0.0, k))) for i, k in zip(fp.warning_indices, fp.warning_scales)]
    level, scale, invalid = 0, 1.0, False
    for n, (i, k) in enumerate(pairs, start=1):
        if bool(st[i]) == fp.warning_active_level and k <= scale:
            level, scale = n, k
    if va is not None and pairs and not all(va[i] for i, _ in pairs):
        invalid = True
        n, k = min(enumerate((k for _, k in pairs), start=1), key=lambda nk: nk[1])
        if k <= scale:
            level, scale = n, k
    clear = bool(st[fp.protective_index]) != fp.protective_active_level
    return FieldView(True, clear, level > 0, level, scale, invalid)


def stricter_warning(view: FieldView, level: int, fp: FieldParams) -> FieldView:
    """The view with a second reading's warning level (front_fields, high speed) where that is stricter.
    It never loosens anything, and leaves fresh and protective_clear alone."""
    if not 1 <= level <= len(fp.warning_scales):
        return view
    scale = min(1.0, max(0.0, fp.warning_scales[level - 1]))
    if view.warning_active and view.warning_scale <= scale:
        return view
    return replace(view, warning_active=True, warning_level=level, warning_scale=scale)


def warning_target(view: FieldView, fp: FieldParams, slow_exempt: bool = False) -> float:
    """The speed factor the fields ask for: the strictest occupied warning field's, else 1.0.

    slow_exempt (line_uturn_exempt): a SLOW-DOWN factor (> 0, warning 1) is not applied;
    a stop (factor 0, warning 2) always is, and the protective field never reaches here.
    """
    if not view.warning_active:
        return 1.0
    if slow_exempt and view.warning_scale > 0.0:
        return 1.0
    return view.warning_scale


# The line follower's U-turn phases (LineState.uturn_phase; "approach" is the creep to the
# tape end after the tag).
UTURN_PHASES = ("approach", "stopping", "spin", "center", "settle")


def line_uturn_exempt(
    sel: Selection, line_uturn: tuple[float, str] | None, now: float, fresh_s: float, max_v: float
) -> bool:
    """Warning 1 does not slow a U-turn (operator, 2026-10-08): the pivot and the creep
    keep the U-turn speed instead of halving it.

    Only for the LINE source, a fresh LineState saying a U-turn is in progress, and a
    commanded body speed at or below max_v (the creep, or a pivot at 0) - so the
    exemption can never carry a cruising vehicle into a warning field, even if the
    phase were wrong. max_v 0 turns it off. Warning 2 (stop) and the protective field
    still apply (warning_target, field_limit).
    """
    if max_v <= 0.0 or sel.source != LINE or line_uturn is None:
        return False
    t, phase = line_uturn
    return _fresh(t, now, fresh_s) and phase in UTURN_PHASES and abs(sel.v) <= max_v


STOP_MIN_V = 0.05  # m/s: below this a warning stop is timed by warning_decel_s, not distance


def stop_time(v0: float, fp: FieldParams) -> float | None:
    """Seconds a warning-field stop from v0 takes to end warning_stop_m later, or None
    when it is not distance-timed (no stop distance set, or barely moving)."""
    v0 = abs(v0)
    if fp.warning_stop_m > 0.0 and math.isfinite(v0) and v0 >= STOP_MIN_V:
        return 2.0 * fp.warning_stop_m / v0
    return None


class SpeedRamp:
    """The applied warning factor, moved toward its target in TIME. Each change of
    target restarts the ramp from where the factor stands, so every step (clear ->
    50 % and back) takes warning_decel_s down or warning_accel_s up, whatever the
    vehicle's speed. A zero time is a step. A step DOWN TO 0 is a stop: given the
    speed now (v_now), it takes stop_time() so it ends warning_stop_m later."""

    def __init__(self, value: float = 1.0):
        self.value = value
        self.target = value
        self._rate = float("inf")

    def snap(self, value: float) -> None:
        self.value = self.target = value
        self._rate = float("inf")

    @property
    def stopping(self) -> bool:
        """A warning-field stop is in force (ramping to, or held at, factor 0)."""
        return self.target == 0.0

    def tick(self, target: float, dt: float, fp: FieldParams, v_now: float = 0.0) -> float:
        if target != self.target:
            self.target = target
            t = fp.warning_decel_s if target < self.value else fp.warning_accel_s
            if target == 0.0 and self.value > 0.0:
                t_stop = stop_time(v_now, fp)
                if t_stop is not None:
                    t = t_stop
            span = abs(target - self.value)
            self._rate = span / t if t > 0 else float("inf")
        step = self._rate * dt
        if self.target < self.value:
            self.value = max(self.target, self.value - step)
        else:
            self.value = min(self.target, self.value + step)
        return self.value


def apply_scale(sel: Selection, k: float) -> Selection:
    """Scale an AUTO selection's v and w together (the commanded arc is kept)."""
    if sel.source not in AUTO_SOURCES or k >= 1.0:
        return sel
    return Selection(sel.source, sel.v * k, sel.w * k, f"{sel.reason} (warning field: x{k:.2f})", sel.generation)


def field_limit(
    sel: Selection, view: FieldView, p: Params, fp: FieldParams, slow_exempt: bool = False
) -> tuple[Selection, float]:
    """Apply the field rules to an AUTO selection. Returns (selection, speed scale).

    The warning scale returned here is the TARGET; the mux ramps toward it in time
    (SpeedRamp) and applies the ramped factor with apply_scale. Only the protective
    and unknown cases act at once - a stop is never ramped."""
    if sel.source not in AUTO_SOURCES:
        return sel, 1.0
    if not view.fresh and p.require_supervisor:
        why = "protective path not valid" if view.invalid else "no fresh /output_paths"
        return Selection(
            NONE, 0.0, 0.0, f"scanner fields unknown ({why})", sel.generation, code="FIELD_UNKNOWN"
        ), 0.0
    if view.fresh and not view.protective_clear:
        return Selection(NONE, 0.0, 0.0, "protective field violated", sel.generation, code="FIELD_PROTECTIVE"), 0.0
    return sel, warning_target(view, fp, slow_exempt)


@dataclass(frozen=True)
class Rear:
    """One /amr/rear/field sample as received (amr_base.rear_fields)."""

    t_recv: float
    data_ok: bool
    occupied: bool  # the active field
    field: int  # which one is active
    busy: tuple[int, ...] = ()  # every occupied field, active or not
    text: str = ""  # what it saw, or why there is no data


class RearStop:
    """The rear lidar's stop for AUTO (rear.field_check stop; owner, 2026-12-22): a deceleration stop like
    front warning 2, through the same SpeedRamp, and off again by itself. Software on Ethernet data, no PL.

    No, stale or bad data stops too. The field that caused a stop must clear as well as the active one: the
    active one can change while the vehicle stands, and the turning field does not see who stands beside it.
    Once all is clear the stop stands RESUME_S longer (owner, 2026-12-22: 2 s of horn before it goes on):
    the mux still reports the warning, so panel_node keeps the alarm horn on. Anything back in the field, or
    lost data, starts that time again.
    The selector in MANUAL drops that memory: a person has taken over (the way out of a trolley wheel
    resting in the field)."""

    FRESH_S = 0.2  # /amr/rear/field comes every 50 ms
    RESUME_S = 2.0  # clear this long, with the horn, before AUTO goes on

    def __init__(self) -> None:
        self._latch: int | None = None
        self._stopped = False  # AUTO was stopped: it owes the horn before it goes on
        self._clear_t: float | None = None
        self.lost = False

    def tick(self, now: float, rear: Rear | None, auto: bool, hand: bool) -> str:
        """Why AUTO must stop, or "". auto: an AUTO source drives. hand: the selector is in MANUAL."""
        if hand:
            self._latch, self._stopped, self._clear_t = None, False, None
        fresh = rear is not None and _fresh(rear.t_recv, now, self.FRESH_S)
        self.lost = not fresh or not rear.data_ok
        if self.lost:
            why = f"no rear lidar data ({rear.text if fresh and rear.text else 'nothing received'})"
        elif rear.occupied:
            why = rear.text or "rear field occupied"
        elif self._latch in rear.busy:
            why = "the rear field that stopped it is still occupied"
        else:
            return self._clear(now)
        self._clear_t = None
        if auto:
            self._stopped = True
            if self._latch is None and rear is not None:
                self._latch = rear.field
        return why

    def _clear(self, now: float) -> str:
        if self._stopped:
            if self._clear_t is None:
                self._clear_t = now
            if now - self._clear_t < self.RESUME_S:
                return "rear field clear: going on after the horn"
        self._latch, self._stopped, self._clear_t = None, False, None
        return ""


def nav_topic(base: str, generation: int) -> str:
    """Generation-private Nav2 output topic (unified plan §4.3 item 4).

    A controller from a replaced layer keeps publishing on ITS topic; the new
    mux listens on the new generation's, so the old stream cannot look fresh.
    Generation 0 (unsupervised bench) keeps the plain topic.
    """
    return base if generation == 0 else f"/amr/layers/g{generation}{base}"


def lease_stale(cur, instance: str, generation: int, seq: int, monotonic_generation: bool = False) -> bool:
    """True when an incoming ControlLease must be dropped as a replay or a reorder.

    `cur` is the stored lease (anything with .instance, .generation, .seq) or None.
    Within one supervisor instance and generation, seq must increase: a stale sample
    can never extend a lease. A new instance or generation is accepted as is, because
    the supervisor restarting or swapping a layer is how authority legitimately moves.
    monotonic_generation=True (the line follower, commissioning) also drops an OLDER
    generation of the same instance: a reordered lease never moves authority back to
    a layer that is gone. The drive owner and the mux accept any generation change and
    clear their caches on it instead. Pure; the caller keeps its clock and its lock.
    """
    if cur is None or cur.instance != instance:
        return False
    if monotonic_generation and int(generation) < int(cur.generation):
        return True
    return int(generation) == int(cur.generation) and int(seq) <= int(cur.seq)


def drive_gate(
    now: float,
    lease: Lease | None,
    cmd_generation: int,
    p: Params = DEFAULT,
) -> str | None:
    """The drive owner's independent check before any nonzero setpoint (§4.3 item 7).

    Returns None when the command may be applied, else the reason to zero.
    """
    if not p.require_supervisor:
        return None
    if lease is None or not _fresh(lease.t_recv, now, p.lease_timeout_s):
        return "no supervisor lease"
    if lease.allowed == 0:
        return "inhibited by supervisor"
    if cmd_generation != lease.generation:
        return f"command generation {cmd_generation} != lease {lease.generation}"
    return None


# Idle-zero thinning (unified plan WP-C9, cpu-load C#17, 2026-11-16): with no source and an
# exactly-zero output the mux repeats its zero at 10 Hz, not every 50 Hz tick. The drive
# owner reads a /cmd_wheel_vel older than freshness.cmd_s (0.2 s) as zero by itself, so a
# lost idle zero still ends at zero: 0.1 s against 0.2 s is the 2x margin.
IDLE_ZERO_PERIOD_S = 0.1


@dataclass(frozen=True)
class WheelOut:
    """What the mux last PUBLISHED on /cmd_wheel_vel (t = monotonic publish time)."""

    t: float
    generation: int
    source: int
    left: float
    right: float


def wheel_publish_due(
    now: float,
    last: WheelOut | None,
    generation: int,
    source: int,
    left: float,
    right: float,
    period_s: float = IDLE_ZERO_PERIOD_S,
) -> bool:
    """Publish this tick's wheel command? Pure.

    Only a repeated zero with source NONE, in the same generation, is thinned to one per
    period_s. Any nonzero (or nonfinite) output, any source but NONE (a held stop under an
    authority included), the first zero after anything else and a generation change are
    published on their tick. A clock that reads backwards publishes."""
    if last is None:
        return True
    if source != NONE or left != 0.0 or right != 0.0:
        return True
    if last.source != NONE or last.left != 0.0 or last.right != 0.0:
        return True  # the first idle zero, or the source just became NONE
    if generation != last.generation:
        return True
    return not (0.0 <= now - last.t < period_s)
