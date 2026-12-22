"""The rear lidar's straight and turning fields, evaluated in software (owner, 2026-12-22). Pure, clock-fed.

NOT A SAFETY FUNCTION. SICK does not intend the scanner's data output for safety (8024596 section 8.16), so
nothing here earns a PL. The fields are profiles/rear/rear_scan_fields.json, a geometry study's.

    Fields      the study file: a radius per beam, and the trolleys' hitch geometry
    HitchBound  /odom_raw -> the range the AGV-to-trolley angle must lie in (no hitch sensor is fitted)
    RearFields  scans + HitchBound -> which field is active, and is it occupied

THE ANGLE IS A RANGE, NOT A GUESS. phi = AGV heading minus trolley heading, positive in a left turn.
A trolley on fixed rear wheels, its axle L behind the hook pivot, the pivot `a` ahead of the drive axle:

    phi' = w - (v sin(phi) + a w cos(phi)) / L

Both ends of the range are integrated, each with the worst L of all trolley types plus an allowance for wheel
slip. It starts at the hook's stops (+/-84.8 deg) and closes only by driving forward, about 10 m of
straight, so an unknown trolley reads `turning` until the travel proves otherwise. The straight field is used
only while the whole range is within the study's limit AND the vehicle drives at high speed (owner,
2026-12-22): forward at rear.field_fast_mps or more, until FAST_BAND_MPS below it. A standstill of FORGET_S opens the range again:
trolleys are swapped at stops. A trolley pushed by hand sooner than that is not seen.

MISSING DATA IS OCCUPIED: no scan, a stale or frozen one, or one that does not cover the field. A beam that
could not be measured (NaN, or below the scanner's minimum) counts as inside the field.

BOTH FIELDS ARE READ ON EVERY SCAN. The active one can change while the AGV stands (FORGET_S), and the turning
field does not see a person in the straight field's side lobe: whoever stopped for a field must wait for
that one (gating.RearStop, AGV-1's review 2026-12-22).
"""

from __future__ import annotations

import json
import math
import os

import numpy as np
from agv_core import config

TURNING, STRAIGHT = 0, 1  # RearField.field
FIELD_NAMES = {TURNING: "turning", STRAIGHT: "straight"}
PATH = os.path.join(config.PROFILE_DIR, "rear", "rear_scan_fields.json")
# The owner took the trimmed field (2026-12-22): 100 mm to every trolley 1 wheel, where the study's
# straight field has none sideways to trolley E's at 5 deg.
STRAIGHT_FIELD, TURNING_FIELD = "straight_trimmed", "turning"
# The owner cut the straight field at 0.7 m to each side of the scanner (2026-12-22, 0.8 m before that); the
# study's reaches 3 m.
SIDE_LIMIT_M = 0.7

STALE_S = 0.15  # the study's project_reference_timeout; scans come every 59 ms
FROZEN_S = 0.5  # the same ranges, bit for bit, this long
# Leave `straight` this much before the study's hard 5 deg: entering a 1.5 m curve at 0.45 m/s the angle
# grows about 17 deg/s, so this is one scan (59 ms). Agreed with AGV-1, 2026-12-22.
LEAVE_MARGIN_DEG = 1.0
FORGET_S = 10.0  # standing this long: the trolley may be another one
ODOM_GAP_S = 0.25  # an odometry gap longer than this proves nothing about the angle
V_STILL, W_STILL = 0.005, 0.01  # m/s, rad/s
FAST_BAND_MPS = 0.05  # the straight field is left this much below rear.field_fast_mps
SLIP_V, SLIP_W = 0.01, 0.03  # rad per m driven, rad per rad turned: allowance for slip and calibration


class Fields:
    def __init__(self, doc: dict) -> None:
        if doc.get("schema") != "evoty.rear_scan_fields" or str(doc.get("version")) != "1.0":
            raise ValueError(f"not a rear_scan_fields 1.0 file: {doc.get('schema')} {doc.get('version')}")
        if doc["units"]["length"] != "mm" or doc["units"]["angle"] != "deg":
            raise ValueError("rear fields must be in mm and deg")
        self.step = float(doc["scanner"]["beam_step_deg"])
        self.radius = {TURNING: self._radii(doc["fields"][TURNING_FIELD]),
                       STRAIGHT: self._cut(*self._radii(doc["optional_fields"][STRAIGHT_FIELD]))}
        limits = doc["case_selection"]["thresholds_deg"]
        self.enter = float(limits["enter_straight_at_or_below"])
        self.leave = float(limits["leave_straight_no_later_than"]) - LEAVE_MARGIN_DEG
        if not 0.0 < self.enter < self.leave:
            raise ValueError("rear field thresholds: enter must be below leave")
        hook = doc["case_selection"]["hook_geometry"]
        self.pivot = float(hook["pivot_agv_xy_mm"][0]) / 1000.0
        self.stop = math.radians(float(hook["mechanical_limit_deg"]))
        lengths = []
        for t in doc["trolley_1_reference"]["types"].values():
            xs = [p[0] for w in t["wheels_agv_frame"] if w["shape"] == "polygon" for p in w["corners_xy_mm"]]
            lengths.append(self.pivot - sum(xs) / len(xs) / 1000.0)
        self.length = (min(lengths), max(lengths))

    @staticmethod
    def _radii(f: dict):
        """(first beam index, radii in m). A beam's device angle is -47.5 deg + index * step."""
        r = f["radius_mm_by_beam"]
        radii = np.asarray(r["values"], dtype=float) / 1000.0
        if len(radii) != r["count"] or r["last_beam_index"] - r["first_beam_index"] + 1 != len(radii) \
                or not np.all(np.isfinite(radii)) or radii.min() <= 0.0:
            raise ValueError("rear field radii are damaged")
        return int(r["first_beam_index"]), radii

    def _cut(self, first: int, radii):
        """The part of a field within SIDE_LIMIT_M to the left and right of the scanner."""
        side = np.abs(np.cos(np.radians(-47.5 + (first + np.arange(len(radii))) * self.step)))
        return first, np.minimum(radii, SIDE_LIMIT_M / np.maximum(side, 1e-9))

    @classmethod
    def load(cls, path: str = PATH) -> Fields:
        with open(path, encoding="utf-8") as fh:
            return cls(json.load(fh))


class HitchBound:
    """The range [lo, hi] (rad) phi must lie in."""

    def __init__(self, stop: float, pivot: float, lengths: tuple[float, float]) -> None:
        self.stop, self.pivot, self.lengths = stop, pivot, lengths
        self._t: float | None = None
        self._still: float | None = None
        self.forget()

    def forget(self) -> None:
        self.lo, self.hi = -self.stop, self.stop

    def max_deg(self) -> float:
        return math.degrees(max(abs(self.lo), abs(self.hi)))

    def odom(self, t: float, v: float, w: float) -> None:
        """One odometry sample: t its own stamp (s), v forward (m/s), w left (rad/s)."""
        last, self._t = self._t, t
        if last is None or not 0.0 < t - last <= ODOM_GAP_S or not (math.isfinite(v) and math.isfinite(w)):
            if last is None or t != last:
                self.forget()
            return
        dt = t - last
        if abs(v) < V_STILL and abs(w) < W_STILL:
            self._still = t if self._still is None else self._still
            if t - self._still >= FORGET_S:
                self.forget()
            return
        self._still = None
        slip = SLIP_V * abs(v) + SLIP_W * abs(w)

        def rates(phi):
            pull = v * math.sin(phi) + self.pivot * w * math.cos(phi)
            return [w - pull / length for length in self.lengths]

        lo = self.lo + (min(rates(self.lo)) - slip) * dt
        hi = self.hi + (max(rates(self.hi)) + slip) * dt
        self.lo = min(max(lo, -self.stop), self.stop)
        self.hi = max(min(hi, self.stop), -self.stop)


def busy(m) -> tuple[int, ...]:
    """The occupied fields of a RearField message, active or not."""
    return tuple(f for f, on in ((STRAIGHT, m.straight_occupied), (TURNING, m.turning_occupied)) if on)


def text(m) -> str:
    """What a RearField message says, for the screen and the logs; "" = clear."""
    if not m.data_ok:
        return m.detail
    if not m.occupied:
        return ""
    where = "" if math.isnan(m.nearest_m) else f" at {m.nearest_m:.2f} m, {side(m.bearing_deg)}"
    return f"rear {FIELD_NAMES.get(m.field, m.field)} field occupied{where}"


def side(bearing_deg: float) -> str:
    """An AGV-frame bearing (90 left, +/-180 back, -90 right) in words."""
    if abs(bearing_deg) > 150.0:
        return "behind"
    word = "left" if bearing_deg > 0.0 else "right"
    return f"behind {word}" if abs(bearing_deg) > 110.0 else word


class _Verdict:
    """One field's reading: the widest run inside, its nearest beam, debounced over scans."""

    def __init__(self) -> None:
        self.occupied = False
        self.beams, self.nearest, self.bearing = 0, math.nan, math.nan
        self._count = 0  # consecutive scans that contradict `occupied`

    def scan(self, d, radii, deg, range_min: float, min_beams: int, min_scans: int) -> None:
        inside = np.isnan(d) | (d < range_min) | (d < radii)
        # Runs of neighbouring beams inside: [start, end).
        edge = np.flatnonzero(np.diff(np.concatenate(([0], inside.view(np.int8), [0]))))
        starts, ends = edge[::2], edge[1::2]
        self.beams = int((ends - starts).max()) if len(starts) else 0
        self.nearest = self.bearing = math.nan
        busy = self.beams >= min_beams
        if busy:
            near = np.full(len(d), np.inf)
            for a, b in zip(starts, ends):
                if b - a >= min_beams:
                    near[a:b] = np.nan_to_num(d[a:b], nan=0.0)
            k = int(near.argmin())
            self.nearest = float(near[k])
            self.bearing = (float(deg[k]) + 270.0) % 360.0 - 180.0
        self._count = self._count + 1 if busy != self.occupied else 0
        if self._count >= min_scans:
            self.occupied, self._count = busy, 0


class RearFields:
    def __init__(self, fields: Fields, min_beams: int, min_scans: int, fast_mps: float = 0.75) -> None:
        self.fast_mps, self.fast = float(fast_mps), False
        self.fields, self.min_beams, self.min_scans = fields, int(min_beams), int(min_scans)
        self.hitch = HitchBound(fields.stop, fields.pivot, fields.length)
        self.field = TURNING
        self._t: float | None = None  # the last usable scan
        self._odom_t: float | None = None  # when odometry last moved on
        self._odom_stamp: float | None = None
        self._content, self._content_t = None, 0.0
        self._geom, self._maps = None, {}
        self._lost("no scan yet")

    def odom(self, now: float, t: float, v: float, w: float) -> None:
        """One odometry sample, received at `now`. A repeated stamp is no news."""
        if t != self._odom_stamp:
            self._odom_stamp, self._odom_t = t, now
            if v >= self.fast_mps:
                self.fast = True
            elif not v >= self.fast_mps - FAST_BAND_MPS:  # NaN is not fast
                self.fast = False
        self.hitch.odom(t, v, w)

    def _lost(self, why: str) -> None:
        """No usable data. The verdicts start over: min_scans good scans before either says anything."""
        self._bad, self._good = why, 0
        self.read = {TURNING: _Verdict(), STRAIGHT: _Verdict()}

    @property
    def active(self) -> _Verdict:
        return self.read[self.field]

    def _map(self, angle_min: float, angle_inc: float, n: int):
        """{field: (scan indices, radii, device angles)}, by ANGLE: the driver turns the scan so that 0 is
        the device front, 90 deg in the study's angles. None if the scan does not cover a field."""
        if (angle_min, angle_inc, n) == self._geom:
            return self._maps
        first, step = math.degrees(angle_min) + 90.0, math.degrees(angle_inc)
        self._geom, self._maps = (angle_min, angle_inc, n), {}
        for name, (start, radii) in self.fields.radius.items():
            deg = -47.5 + (start + np.arange(len(radii))) * self.fields.step
            idx = np.rint((deg - first) / step).astype(int)
            if abs(step - self.fields.step) > 0.01 or idx[0] < 0 or idx[-1] >= n:
                self._maps = None
                break
            self._maps[name] = (idx, radii, deg)
        return self._maps

    def _select(self) -> None:
        worst = self.hitch.max_deg()
        if not self.fast or worst >= self.fields.leave:
            self.field = TURNING
        elif worst <= self.fields.enter:
            self.field = STRAIGHT

    def scan(self, now: float, ranges, angle_min: float, angle_inc: float, range_min: float) -> None:
        r = np.asarray(ranges, dtype=float)
        if not len(r) or not math.isfinite(angle_min) or not angle_inc > 0.0:
            self._lost("malformed scan")
            return
        content = hash(r.tobytes())
        if content != self._content:
            self._content, self._content_t = content, now
        elif now - self._content_t > FROZEN_S:
            self._lost("the scan content is frozen")
            return
        maps = self._map(angle_min, angle_inc, len(r))
        if maps is None:
            self._lost("the scan does not cover the fields")
            return
        if self._t is not None and now - self._t > STALE_S:
            self._lost("")  # a gap no tick saw
        self._t, self._bad = now, ""
        self._good = min(self._good + 1, self.min_scans)
        for name, (idx, radii, deg) in maps.items():
            self.read[name].scan(r[idx], radii, deg, range_min, self.min_beams, self.min_scans)

    def tick(self, now: float) -> tuple[bool, bool, str]:
        """(the active field is occupied, data_ok, why not ok). Without data: occupied."""
        if self._odom_t is None or now - self._odom_t > ODOM_GAP_S:
            self.fast = False
            self.hitch.forget()  # silent odometry proves nothing about the angle (AGV-1's review)
        self._select()
        if not self._bad and (self._t is None or now - self._t > STALE_S):
            self._lost("the rear scan is stale")
        if self._bad:
            return True, False, self._bad
        if self._good < self.min_scans:
            return True, False, "the rear scan has only just come back"
        return self.active.occupied, True, ""
