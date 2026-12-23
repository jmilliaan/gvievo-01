"""The larger front warning fields at high speed (amr_base.front_fields; owner, 2026-12-23)."""
import math

import numpy as np
import pytest
from agv_core import config
from test_rear_stop import DT, Rig

from amr_base import front_fields as ff
from amr_base import gating as g

INC = math.radians(1 / 6)
A0, N = math.radians(-96.17), 1152  # as the driver publishes it
SIZES = ((1.70, 1.10), (1.14, 1.00))


def scan(x=None, y=0.0, half=0.05, far=8.0):
    """Ranges with a flat 2*half wide object facing the scanner at (x, y); None = open floor."""
    a = A0 + np.arange(N) * INC
    r = np.full(N, far)
    if x is not None:
        d = math.hypot(x, y)
        r[np.abs((a - math.atan2(y, x))) <= math.atan2(half, d)] = d
    return r


class FastRig(Rig):
    """The mux's own tick with a /scan every 60 ms, and an object standing still in the world."""

    def __init__(self, mode="stop"):
        super().__init__(rear_stop=False)
        self.n._fast, self.n._fast_mode = ff.FrontFields(0.55, *SIZES, 4, 2), mode
        self.n.stop_d_max = config.DECEL_RPM_S * config.MPS_PER_RPM  # as the node's __init__
        self.obj, self.y, self.dead, self.k = None, 0.0, None, 0

    def go(self, secs, v=0.85, **kw):
        for _ in range(round(secs / DT)):
            if self.k % 3 == 0 and self.dead != "silent":
                r = scan(None if self.obj is None else max(self.obj - self.x, 0.11), self.y)
                if self.dead != "frozen":
                    r[0] = 8.0 + 1e-6 * self.k  # real ranges always jitter
                self.n._fast.scan(self.t, r, A0, INC, 0.1)
            self.k += 1
            self.run(DT, v=v, **kw)
        return self.n._v

    def codes(self):
        return [c for c, _ in self.events]


def cruise(mode="stop", v=0.85):
    r = FastRig(mode)
    assert r.go(6.0, v) == pytest.approx(v)
    r.x, r.events = 0.0, []
    return r


def test_it_stops_short_of_the_protective_field_from_high_speed():
    r = cruise()
    r.obj = 3.0
    assert r.go(12.0) == 0.0
    assert 0.38 < r.obj - r.x < 1.14, "the scanner's own warning 2 (0.64 m) is never needed"
    assert r.obj - r.x > 0.64 and r.go(5.0) == 0.0, "and it stays: the request is still high"
    assert r.codes() == ["FIELD_WARNING", "FIELD_WARNING"] and "high-speed" in r.events[-1][1]
    r.obj = None
    assert r.go(6.0) == pytest.approx(0.85), "goes on by itself"


def test_warning_1_does_not_switch_itself_off():
    r = cruise()
    r.obj, r.y = 1.5, 0.52  # beside the path: in the large warning 1, outside the large warning 2
    seen = []
    for _ in range(40):
        r.x = 0.0
        seen.append(r.go(0.1))
    assert min(seen[12:]) == pytest.approx(0.425) == max(seen[12:]), "no speeding up and slowing in turn"


def test_an_object_popping_up_in_warning_2_at_full_speed_still_fits():
    r = cruise()
    r.obj = 1.14
    r.go(4.0)
    assert r.n._v == 0.0 and r.obj - r.x > 0.38


def test_at_normal_speed_only_the_scanners_fields_count():
    r = cruise(v=0.5)
    r.obj = 1.0
    assert r.go(0.5, 0.5) == pytest.approx(0.5) and not r.events
    r.dead = "silent"
    assert r.go(1.0, 0.5) == pytest.approx(0.5), "nor does lost data"


def test_the_fields_stay_large_until_the_vehicle_is_slow_too():
    f = ff.FrontFields(0.55, *SIZES, 4, 2)
    f.tick(0.0, 0.85, 0.85)
    f.tick(0.1, 0.45, 0.80)
    assert f.fast
    f.tick(0.2, 0.53, 0.50)
    assert f.fast, "inside the band"
    f.tick(0.3, 0.45, 0.52)
    assert not f.fast


@pytest.mark.parametrize("dead", ["silent", "frozen"])
def test_no_data_at_high_speed_stops_and_goes_on_when_it_is_back(dead):
    r = cruise()
    r.dead = dead
    assert r.go(4.0) == 0.0 and "no front scan data" in r.events[-1][1]
    r.dead = None
    assert r.go(6.0) == pytest.approx(0.85)


def test_the_scanners_own_fields_keep_their_say():
    r = cruise()
    assert r.go(3.0, front=(True, False, False)) == 0.0
    r = cruise()
    r.go(DT, front=(False, False, False))
    assert r.n._v == 0.0, "the protective field cuts at once"


def test_warn_only_says_so():
    r = cruise("warn")
    r.obj = 2.5
    r.go(1.2)
    assert r.n._v == pytest.approx(0.85) and set(r.codes()) == {"FIELD_FAST_TRIAL"}
    assert len(r.events) <= 2 and r.n._scale == 1.0


@pytest.mark.parametrize("x,y,level", [
    (1.65, 0.0, 1), (1.75, 0.0, 0), (1.10, 0.0, 2), (1.18, 0.0, 1),
    (0.5, 0.46, 2), (0.5, -0.46, 2), (0.6, 0.53, 1), (0.6, -0.53, 1), (0.6, 0.62, 0), (0.6, -0.62, 0),
])
def test_the_shape(x, y, level):
    f = ff.FrontFields(0.55, *SIZES, 4, 2)
    for k in range(3):
        f.scan(k * 0.06, scan(x, y, 0.02), A0, INC, 0.1)
    got, why = f.tick(0.13, 0.85, 0.85)
    assert got == level
    if level and y:
        assert f"{math.degrees(math.atan2(y, x)):+.0f}"[0] in why, "left is +"


def test_beams_without_an_echo_are_clear_and_unmeasured_ones_are_not():
    for value, level in ((math.inf, 0), (math.nan, 2), (0.0, 2)):
        f = ff.FrontFields(0.55, *SIZES, 4, 2)
        for k in range(3):
            r = scan(far=8.0 + k)
            r[570:580] = value
            f.scan(k * 0.06, r, A0, INC, 0.1)
        assert f.tick(0.13, 0.85, 0.85)[0] == level, value
    f = ff.FrontFields(0.55, *SIZES, 4, 2)
    f.scan(0.0, np.full(400, 8.0), -0.6, INC, 0.1)
    assert f.tick(0.01, 0.85, 0.85)[0] == 2, "a scan that does not cover the fields is no data"


def test_the_stricter_reading_wins():
    fp = g.FieldParams(warning_stop_m=0.4)
    clear, w1, w2 = (g.FieldView(True, True, n > 0, n, k) for n, k in ((0, 1.0), (1, 0.5), (2, 0.0)))
    assert g.stricter_warning(w2, 1, fp) is w2 and g.stricter_warning(clear, 0, fp) is clear
    assert g.stricter_warning(clear, 1, fp) == w1 and g.stricter_warning(w1, 2, fp) == w2
    stale = g.FieldView(False, False, False)
    assert not g.stricter_warning(stale, 2, fp).fresh
