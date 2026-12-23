"""The larger front warning fields at high speed, evaluated in software (owner, 2026-12-23). Pure, clock-fed.

NOT A SAFETY FUNCTION: Ethernet scan data, no PL. The nanoScan3's own three fields stay in force at every
speed (/output_paths, gating.field_view) and the protective field is not touched. At high speed cmd_mux also
checks /scan against a larger warning 1 and 2 (profile lidar.fast_*); the stricter reading wins
(gating.stricter_warning), so this can only slow or stop AUTO more. Same design and keys as AGV-1; the sizes
are each vehicle's own.

THE SWITCH USES THE REQUESTED SPEED, before the warning factor. On the actual speed warning 1 would halve
0.85 m/s, the small fields would come back, the object would drop out of them and the AGV would speed up at
it again. Off only when the request AND the mux output are both FAST_BAND_MPS below the limit: a request that
drops to normal does not shrink the fields while the AGV is still fast.

MISSING DATA IS WARNING 2, at high speed only: no scan, a stale or frozen one, or one that does not cover the
fields. A beam that could not be measured (NaN, or below the scanner's minimum) counts as inside. A beam
without an echo arrives as inf and reads clear.
"""

from __future__ import annotations

import math

import numpy as np

from amr_base.rear_fields import _Verdict

FAST_BAND_MPS = 0.03
STALE_S = 0.2  # scans come every 59 ms
FROZEN_S = 0.5  # the same ranges, bit for bit, this long
EDGE_DEG = 89.0  # the fields lie ahead of the scanner; its window ends near 95 deg


class FrontFields:
    """scan() for every scan, tick() at the mux rate. Sizes are (length ahead of the scan origin, full width), m."""

    def __init__(self, fast_mps: float, warning_1: tuple[float, float], warning_2: tuple[float, float],
                 min_beams: int, min_scans: int) -> None:
        self.fast_mps, self.fast = float(fast_mps), False
        self.sizes = (warning_1, warning_2)
        self.min_beams, self.min_scans = int(min_beams), int(min_scans)
        self._t: float | None = None  # the last usable scan
        self._content, self._content_t = None, 0.0
        self._geom, self._map = None, None
        self._lost("no scan yet")

    def _lost(self, why: str) -> None:
        """No usable data. min_scans good scans before the fields say anything again."""
        self._bad, self._good = why, 0
        self.read = (_Verdict(), _Verdict())

    def _beams(self, angle_min: float, angle_inc: float, n: int):
        """(slice of the scan, bearings, radii of warning 1, of warning 2), or None if it does not cover them."""
        if (angle_min, angle_inc, n) != self._geom:
            self._geom, self._map = (angle_min, angle_inc, n), None
            edge = math.radians(EDGE_DEG)
            first, last = math.ceil((-edge - angle_min) / angle_inc), math.floor((edge - angle_min) / angle_inc)
            if first >= 0 and last < n:
                a = angle_min + np.arange(first, last + 1) * angle_inc
                side = np.maximum(np.abs(np.sin(a)), 1e-9)
                radii = [np.minimum(length / np.cos(a), width / 2.0 / side) for length, width in self.sizes]
                # _Verdict turns device angles into rear bearings; -90 makes that 0 = ahead, 90 = left.
                self._map = (slice(first, last + 1), np.degrees(a) - 90.0, *radii)
        return self._map

    def scan(self, now: float, ranges, angle_min: float, angle_inc: float, range_min: float) -> None:
        r = np.asarray(ranges, dtype=float)
        if not len(r) or not math.isfinite(angle_min) or not (math.isfinite(angle_inc) and angle_inc > 0.0):
            self._lost("malformed scan")
            return
        content = hash(r.tobytes())
        if content != self._content:
            self._content, self._content_t = content, now
        elif now - self._content_t > FROZEN_S:
            self._lost("the scan content is frozen")
            return
        beams = self._beams(angle_min, angle_inc, len(r))
        if beams is None:
            self._lost("the scan does not cover the fields")
            return
        if self._t is not None and now - self._t > STALE_S:
            self._lost("")  # a gap no tick saw
        self._t, self._bad = now, ""
        self._good = min(self._good + 1, self.min_scans)
        part, deg, *radii = beams
        for verdict, rad in zip(self.read, radii):
            verdict.scan(r[part], rad, deg, range_min, self.min_beams, self.min_scans)

    def tick(self, now: float, requested: float, output: float) -> tuple[int, str]:
        """(warning level 0/1/2, what was seen or why there is no data).
        requested: the AUTO command before the warning factor, 0 when AUTO does not drive. output: the mux's own."""
        off = self.fast_mps - FAST_BAND_MPS
        if requested >= self.fast_mps:
            self.fast = True
        elif requested <= off and output <= off:
            self.fast = False
        if not self._bad and (self._t is None or now - self._t > STALE_S):
            self._lost("the scan is stale")
        if not self.fast:
            return 0, ""
        if self._bad:
            return 2, f"no front scan data ({self._bad})"
        if self._good < self.min_scans:
            return 2, "no front scan data (only just back)"
        for level in (2, 1):
            v = self.read[level - 1]
            if v.occupied:
                where = "" if math.isnan(v.nearest) else f" at {v.nearest:.2f} m, {v.bearing:+.0f} deg"
                return level, f"high-speed warning field {level} occupied{where}"
        return 0, ""
