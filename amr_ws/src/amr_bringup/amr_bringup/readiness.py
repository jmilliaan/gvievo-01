"""Snapshots and readiness predicates for the supervisor (unified plan §3.2).

Snapshots records what the base and the current layer last said, with local
monotonic receipt times; generation-tagged layer state is dropped on a
transition (reset_layer_state) so a replaced layer's latched READY can never
satisfy a new layer's readiness. Predicates are pure functions over it.
"""

from __future__ import annotations

import os
import re
import threading
import time

from amr_base import drive_state, wire
from amr_bringup import mode_fsm as fsm

MAP_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")

STANDBY_STATES = drive_state.STANDBY_STATES


def drives_ok(operational: bool, link_state: str, left_state: str, right_state: str) -> bool:
    """mode_fsm.Conditions.drives_ok: False means an emergency (E-stop / safety chain / fault).

    Since the drives are powered only on demand (amr_base.arm_policy), "not operational" is
    the normal idle state: standby with both drives Ready to switch on is fine. Switch on
    disabled (STO held by the FX3), a fault, a fully disarmed link or anything unknown is not.
    """
    if operational:
        return True
    standby = left_state in STANDBY_STATES and right_state in STANDBY_STATES
    return link_state == drive_state.LINK_STANDBY and standby


def check_map_id(map_id: str) -> str:
    """A map id is a plain directory name: no separators, no traversal, no shell."""
    if not MAP_ID_RE.match(map_id or ""):
        raise ValueError(f"invalid map id {map_id!r}: letters, digits, '_' and '-' only")
    return map_id


def resolve_map(maps_dir: str, map_id: str, revision: int) -> tuple[str, int, str]:
    """(map_id, revision, sha256) of a verified bundle. Exact revision required (>0)."""
    return map_id, revision, _resolve(maps_dir, map_id, revision).sha256


def _resolve(maps_dir: str, map_id: str, revision: int):
    """The verified Manifest behind resolve_map (same checks, same messages)."""
    from amr_mission import map_bundle as mb  # noqa: PLC0415 - heavy, only on request

    check_map_id(map_id)
    if revision <= 0:
        raise ValueError("an exact map revision (> 0) is required")
    root = os.path.realpath(maps_dir)
    rev_dir = os.path.realpath(mb.revision_dir(maps_dir, map_id, revision))
    if not rev_dir.startswith(root + os.sep):
        raise ValueError("map path escapes the map store")
    if not os.path.isdir(rev_dir):
        raise ValueError(f"no such map revision: {map_id} rev{revision}")
    return mb.load_manifest(rev_dir, map_id, revision)  # raises BundleError on any mismatch


HINT_LIMIT_M = 1.0e5  # a pose hint beyond 100 km is a typo, not a map coordinate


def continuable(maps_dir: str, map_id: str, revision: int) -> str:
    """sha256 of a verified revision whose saved pose graph a survey can continue.
    ValueError otherwise: a merged or imported map has no pose graph to load."""
    from amr_mission import map_bundle as mb  # noqa: PLC0415 - heavy, only on request

    try:
        manifest = _resolve(maps_dir, map_id, revision)  # verifies every hash once
    except (mb.BundleError, OSError) as e:
        raise ValueError(f"cannot continue {map_id} rev{revision}: {e}") from e
    missing = mb.missing_posegraph(manifest)
    if missing:
        raise ValueError(
            f"cannot continue {map_id} rev{revision}: no saved pose graph ({', '.join(missing)}); "
            "only a surveyed revision can be continued"
        )
    return manifest.sha256


def check_hint(x: float, y: float, yaw: float) -> None:
    for v in (x, y, yaw):
        if not isinstance(v, (int, float)) or v != v or abs(v) > HINT_LIMIT_M:
            raise ValueError("the pose hint must be a finite pose on the map")


def bundle_sha(maps_dir: str, map_id: str, revision: int) -> str:
    try:
        return resolve_map(maps_dir, map_id, revision)[2]
    except Exception:  # noqa: BLE001 - diagnostic value only
        return ""


class Snapshots:
    """Thread-safe last-message store. Callbacks run on the executor; the loop reads."""

    def __init__(self, still_wheel_rad_s: float = 0.02) -> None:
        self._lock = threading.Lock()
        self.still_thr = still_wheel_rad_s
        self.mux_t = None
        self.mux_gen = 0
        self.mux_inhibited = False
        self.drives_t = None
        self.drives_ok = False
        self.drive_link = ""
        self.drive_fault = False
        self.drive_states = ("", "")
        self.run_power = False
        self.line_power = False
        self.wheels_t = None
        self.wheels_still_since = None
        self.panel_t = None
        self.panel_valid = False
        self.panel_manual = False
        self.panel_emergency = 0  # PanelState.emergency (amr_base/emergency.py), 0 = NORMAL
        self.mapping_gen = None
        self.mapping_state = None
        self.mapping_map_id = ""
        self.run_gen = None
        self.run_state = None
        self.run_mission = ""
        self.loc_gen = None
        self.loc_state = None
        self.line_gen = None
        self.line_state = None
        self.commissioning_phase = 0
        self.commissioning_t = None

    # -- callbacks --

    def on_mux(self, m) -> None:
        with self._lock:
            self.mux_t = time.monotonic()
            self.mux_gen = int(m.generation)
            self.mux_inhibited = bool(m.inhibited)

    def on_drives(self, m) -> None:
        with self._lock:
            self.drives_t = time.monotonic()
            self.drives_ok = drives_ok(
                bool(m.operational), str(m.link_state), str(m.left_state), str(m.right_state)
            )
            self.drive_link = str(m.link_state)
            self.drive_fault = drive_state.has_fault(str(m.left_state), str(m.right_state))
            self.drive_states = (str(m.left_state), str(m.right_state))

    def on_wheels(self, m) -> None:
        with self._lock:
            now = time.monotonic()
            if not (m.left_valid and m.right_valid):
                self.wheels_still_since = None
                return
            self.wheels_t = now
            still = drive_state.still(m.left_vel_rad_s, m.right_vel_rad_s, self.still_thr)
            if not still:
                self.wheels_still_since = None
            elif self.wheels_still_since is None:
                self.wheels_still_since = now

    def on_panel(self, m) -> None:
        with self._lock:
            self.panel_t = time.monotonic()
            self.panel_valid = bool(m.valid)
            self.panel_manual = not bool(m.mode_auto)
            # 0 on a PanelState built before the field (emergency-suite plan Part B)
            self.panel_emergency = int(getattr(m, "emergency", 0))

    def emergency(self, now: float, fresh_s: float = 1.0) -> int:
        """The panel's emergency state, or 0 (NORMAL) when there is no fresh panel image: a stale
        panel is PANEL_STALE's to report, and the mux has no authority without one (kyb contract).
        A future stamp is not fresh."""
        with self._lock:
            return self.panel_emergency if self._panel_fresh_locked(now, fresh_s) else 0

    def _panel_fresh_locked(self, now: float, fresh_s: float) -> bool:
        return self.panel_t is not None and 0.0 <= now - self.panel_t <= fresh_s

    def on_mapping(self, m) -> None:
        with self._lock:
            self.mapping_gen = int(m.generation)
            self.mapping_state = int(m.state)
            self.mapping_map_id = m.map_id

    def on_run(self, m) -> None:
        with self._lock:
            self.run_gen = int(m.generation)
            self.run_state = int(m.state)
            self.run_power = bool(getattr(m, "drive_power", False))
            # Kept only so the unclean-shutdown marker can name the interrupted mission
            # (power-loss plan W1); nothing gates on it.
            self.run_mission = str(getattr(m, "mission_id", "") or "")

    def on_loc(self, m) -> None:
        with self._lock:
            self.loc_gen = int(m.generation)
            self.loc_state = int(m.state)

    def on_line(self, m) -> None:
        with self._lock:
            self.line_gen = int(m.generation)
            self.line_state = int(m.state)
            self.line_power = bool(getattr(m, "drive_power", False))

    def on_commissioning(self, m) -> None:
        with self._lock:
            self.commissioning_phase = int(m.phase)
            self.commissioning_t = time.monotonic()

    def _commissioning_active_locked(self, now: float, fresh_s: float = 2.0) -> bool:
        return (
            self.commissioning_t is not None
            and now - self.commissioning_t <= fresh_s
            and self.commissioning_phase in wire.COMMISSIONING_BUSY
        )

    def commissioning_active(self, now: float, fresh_s: float = 2.0) -> bool:
        """PREPARED / RUNNING / SETTLING (1..3) on a fresh state; a stale state is not a job."""
        with self._lock:
            return self._commissioning_active_locked(now, fresh_s)

    # -- reads --

    def reset_layer_state(self) -> None:
        with self._lock:
            self.mapping_gen = self.mapping_state = None
            self.mapping_map_id = ""
            self.run_gen = self.run_state = None
            self.run_mission = ""
            self.loc_gen = self.loc_state = None
            self.line_gen = self.line_state = None

    def mux_acknowledged(self, generation: int, now: float, fresh_s: float = 0.5) -> bool:
        with self._lock:
            return self.mux_t is not None and now - self.mux_t <= fresh_s and self.mux_gen == generation

    def mapping_state_for(self, generation: int) -> bool:
        with self._lock:
            return self.mapping_gen == generation and self.mapping_state is not None

    def run_state_for(self, generation: int) -> bool:
        with self._lock:
            return self.run_gen == generation and self.run_state is not None

    def drive_link_state(self) -> str:
        with self._lock:
            return self.drive_link

    def loc_state_for(self, generation: int) -> bool:
        with self._lock:
            return self.loc_gen == generation and self.loc_state is not None

    def line_state_for(self, generation: int) -> bool:
        with self._lock:
            return self.line_gen == generation and self.line_state is not None

    def _line_active_locked(self, generation: int) -> bool:
        """ARMED / RUNNING / HOLD (1..3) of THIS generation: a job that holds the vehicle."""
        return self.line_gen == generation and self.line_state in wire.LINE_HELD

    def conditions(self, now: float, generation: int, operation_pending: bool) -> fsm.Conditions:
        with self._lock:
            return fsm.Conditions(
                now=now,
                wheels_t=self.wheels_t,
                wheels_still_since=self.wheels_still_since,
                panel_t=self.panel_t,
                panel_valid=self.panel_valid,
                panel_manual=self.panel_manual,
                run_state=self.run_state if self.run_gen == generation else None,
                survey_state=self.mapping_state if self.mapping_gen == generation else None,
                operation_pending=operation_pending,
                commissioning_active=self._commissioning_active_locked(now),  # lock already held
                line_active=self._line_active_locked(generation),
                drives_ok=bool(self.drives_t is not None and now - self.drives_t <= 1.0 and self.drives_ok),
                emergency=self.panel_emergency if self._panel_fresh_locked(now, 1.0) else 0,
            )


def drive_ack_refusal(s: Snapshots, now: float, generation: int, fresh_s: float = 1.0) -> str:
    """Why the supervisor may not acknowledge a drive-link fault now, or "" (unified plan
    WP-B4). Not while a run still holds or asks for the drives: LINE ARMED/RUNNING or a
    powered HOLD, a trackless run EXECUTING or a powered BLOCKED. A hold that waits for a
    person (the drive_fault hold itself) is exactly when Recover is meant to be used."""
    with s._lock:
        if s.drives_t is None or now - s.drives_t > fresh_s:
            return "no fresh drive report"
        if s.drive_link != drive_state.LINK_FAULT:
            return ""
        armed_or_running = s.line_state in (1, 2)  # LineState ARMED, RUNNING (wire.LINE_NAMES)
        powered_hold = s.line_state in wire.LINE_HELD and s.line_power
        if s.line_gen == generation and (armed_or_running or powered_hold):
            return "the line run still holds the drives: Reset it on the panel first"
        if s.run_gen == generation and s.run_power:
            return "the trackless run still holds the drives: stop it first"
        return ""


def base_missing(s: Snapshots, now: float, fresh_s: float = 1.0, health: bool = True) -> str:
    """What the base lacks, as the operator's item names ("mux, panel"), or "".

    A topic that is not arriving is missing. With `health` (the default; unified plan
    WP-H2, H-P1-2 A1) a topic that arrives but says the device is not usable counts too:
    a panel image that is not valid (the DIO island is down: panel_node publishes
    valid=false) and drives without torque (Switch on disabled under the safety chain, a
    fault, an unlinked bus: drives_ok()). Boot then waits for them instead of reporting
    ready over a dead DIO island. The items keep their names, so base_actions() still
    says what to do about each."""
    with s._lock:
        missing = []
        if s.mux_t is None or now - s.mux_t > fresh_s:
            missing.append("mux")
        if s.drives_t is None or now - s.drives_t > fresh_s or (health and not s.drives_ok):
            missing.append("drives")
        if s.wheels_t is None or now - s.wheels_t > fresh_s:
            missing.append("wheel feedback")
        if s.panel_t is None or now - s.panel_t > fresh_s or (health and not s.panel_valid):
            missing.append("panel")
    return ", ".join(missing)


def base_actions(s: Snapshots) -> dict:
    """What the operator does about each item of base_missing(). A drive in fault is not the safety
    chain: only a power cycle clears it, and the cabinet's reset does nothing."""
    with s._lock:
        fault = s.drive_fault
    drives = ("a drive is in fault: switch the drives off and on, Reset and a restart cannot clear it"
              if fault else "press the safety reset on the cabinet")
    return {
        "drives": drives,
        "panel": "check the control panel and its I/O island",
        "wheel feedback": drives,
        "mux": "call the engineer: the command mux did not start",
    }


SAFETY_RESET_WAIT = "waiting for the safety reset: press the safety reset on the cabinet"
# After the reset the drives pass Ready to switch on / Switched on before drive_node powers them, for a
# fraction of a second (2026-12-17 08:33:08: one FAULT tick). Boot keeps waiting through that.
SAFETY_RESET_SETTLE_S = 5.0


def awaiting_safety_reset(s: Snapshots, now: float, fresh_s: float = 1.0) -> bool:
    """The base is up except that the safety chain holds the drives (Switch on disabled on a fresh
    report, no drive fault): the state after every power-up until a person presses the cabinet's
    safety reset. Boot waits for that press in STARTING instead of calling it a FAULT. Anything else
    missing (mux, panel, a dead bus, a drive fault) is not this, and stays a BASE_NOT_READY fault.
    It only names what is awaited: the reset itself is the safety circuit's, never software's."""
    missing = set(filter(None, base_missing(s, now, fresh_s).split(", ")))
    with s._lock:
        fresh = s.drives_t is not None and now - s.drives_t <= fresh_s
        held = fresh and not s.drive_fault and all(
            st == drive_state.SWITCH_ON_DISABLED for st in s.drive_states)
    return held and "drives" in missing and missing <= {"drives", "wheel feedback"}


def base_ready(s: Snapshots, now: float, health: bool = True) -> bool:
    """No item missing. The boot (STARTING -> IDLE) and the late BASE_NOT_READY exit use the
    default, health included. ModeState.base_ready keeps topic receipt only (health=False):
    the web reads base_ready false as "Starting up", and an E-stop pressed in LINE is a hold
    on the Home page, not a vehicle starting up. ModeState.base_missing names both."""
    return base_missing(s, now, health=health) == ""


# The supervisor's executor (services, subscriptions, the ModeState timer) must keep turning
# for the lease to mean anything: a stamp older than this withholds WATCHDOG=1 and the lease
# (unified plan WP-H4, H-P1-5). The beat timer runs every 0.5 s.
EXECUTOR_STALE_S = 2.0


def executor_stale(now: float, last_beat: float, limit_s: float = EXECUTOR_STALE_S) -> bool:
    return now - last_beat > limit_s
