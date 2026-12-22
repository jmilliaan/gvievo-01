"""The rear lidar stops AUTO like front warning 2 (rear.field_check stop; owner, 2026-12-22)."""
import types

import pytest
from builtin_interfaces.msg import Time

from amr_base import cmd_mux_kinematics_node as mux
from amr_base import gating as g
from amr_base.diff_drive import profile_geometry

STRAIGHT, TURNING = 1, 0
CLEAR_FRONT = (True, True, True)
DT = 0.02


class Rig:
    """The mux's own tick, with a LINE command and a front field that are always there."""

    def __init__(self, rear_stop=True):
        n = self.n = mux.CmdMuxKinematics.__new__(mux.CmdMuxKinematics)
        self.t, self.events, self.out = 0.0, [], []
        n._now = lambda: self.t
        n._event = lambda level, code, text: self.events.append((code, text))
        n.get_logger = lambda: types.SimpleNamespace(info=lambda *_: None, error=lambda *_: None)
        n.gp, n.fp = g.Params(require_supervisor=True), g.FieldParams(warning_stop_m=0.40)
        n.geom, n.dt, n.w_max = profile_geometry(), DT, 50.0
        n.a_max, n.alpha_max, n.d_max, n.delta_max = 0.3, 0.4, 0.5, 1.0
        n.line_d_max = n.line_alpha_max = n.line_uturn_exempt_mps = 0.0
        n.manual_a_max = n.manual_alpha_max = n.manual_jerk = n.manual_jerk_w = 1.0
        n._teleop = n._follow = n._rotate = n._permit = n._commissioning = n._line_uturn = None
        n._manual, n._repress, n._speed_ramp = g.ManualIntake(), None, None
        n._drives = g.Drives(0.0, True)
        n._target = n._scale = 1.0
        n._v = n._wz = n._a = n._alpha = n._wl = n._wr = 0.0
        n._source, n._reason, n._inhibited, n._surveying = "none", "", False, False
        n._applied_gen, n._applied_instance = 1, "i"
        n._pub = types.SimpleNamespace(publish=lambda m: None)
        n._pub_state = types.SimpleNamespace(publish=self.out.append)
        n.get_clock = lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=Time))
        n._rear_stop = g.RearStop() if rear_stop else None
        self.x = 0.0

    def rear(self, occupied=False, data_ok=True, field=TURNING, busy=()):
        return dict(data_ok=data_ok, occupied=occupied, field=field, busy=busy, text="seen" if occupied else "")

    def run(self, secs, rear="keep", auto=True, front=CLEAR_FRONT, v=0.45):
        for _ in range(round(secs / DT)):
            self.t += DT
            n = self.n
            n._panel = g.Panel(self.t, True, auto)
            n._lease = lease(self.t)
            n._drives = g.Drives(self.t, True)
            n._field = g.Field(self.t, front, (True,) * 3)
            n._line = g.Stamped(self.t, v, 0.0)
            if rear != "keep":
                n._rear = None if rear is None else g.Rear(self.t, **rear)
            n._tick()
            self.x += n._v * DT
        n._publish_state()
        return n._v


def lease(t):
    return g.Lease(t, "i", 1, 1, g.LEASE_LINE | g.LEASE_MANUAL)


def cruising(**kw):
    r = Rig(**kw)
    assert r.run(6.0, r.rear()) == pytest.approx(0.45)
    r.x = 0.0
    return r


def test_it_stops_like_warning_2_and_goes_on_by_itself():
    rear, front = cruising(), cruising()
    assert rear.run(0.1, rear.rear(True)) > 0.3, "a deceleration, not a cut"
    assert rear.run(3.0, rear.rear(True)) == 0.0
    front.run(3.1, front.rear(), front=(True, False, False))
    assert rear.x == pytest.approx(front.x, abs=0.01) and rear.x < 0.45
    m = rear.out[-1]
    assert m.warning_level == 3 and m.warning_active and m.speed_scale == 0.0 and m.reason == "seen"
    assert [c for c, _ in rear.events if c.startswith("REAR")] == ["REAR_FIELD_STOP"]
    assert not any(c == "FIELD_WARNING" for c, _ in rear.events)
    assert rear.run(6.0, rear.rear()) == pytest.approx(0.45)
    assert rear.out[-1].warning_level == 0


@pytest.mark.parametrize("lost", [None, dict(data_ok=False, occupied=True, field=TURNING, text="the rear scan is stale")])
def test_lost_data_stops_too_and_says_so(lost):
    r = cruising()
    assert r.run(4.0, lost) == 0.0
    assert ("REAR_DATA_LOST" in [c for c, _ in r.events]) and "REAR_FIELD_STOP" not in [c for c, _ in r.events]
    assert "no rear lidar data" in r.out[-1].reason
    assert r.run(6.0, r.rear()) == pytest.approx(0.45)


def test_silence_counts_as_lost():
    r = cruising()
    assert r.run(4.0) == 0.0 and "nothing received" in r.out[-1].reason


def test_the_field_that_stopped_it_must_clear_until_someone_takes_manual():
    r = cruising()
    r.run(3.0, r.rear(True, field=STRAIGHT, busy=(STRAIGHT,)))
    switched = r.rear(False, field=TURNING, busy=(STRAIGHT,))
    assert r.run(20.0, switched) == 0.0 and "still occupied" in r.out[-1].reason
    r.run(0.5, switched, auto=False)
    assert r.run(4.0, switched) == pytest.approx(0.45), "MANUAL is the way out"
    r = cruising()
    r.run(3.0, r.rear(True, field=STRAIGHT, busy=(STRAIGHT,)))
    assert r.run(6.0, r.rear()) == pytest.approx(0.45)


def test_the_other_field_being_busy_stops_nothing():
    r = cruising()
    assert r.run(2.0, r.rear(False, field=TURNING, busy=(STRAIGHT,))) == pytest.approx(0.45)


def test_auto_starts_at_zero_with_the_field_occupied():
    r = Rig()
    r.run(1.0, r.rear(True), auto=False)
    assert r.run(3.0, r.rear(True)) == 0.0 and r.x == 0.0


def test_the_front_keeps_its_say():
    r = cruising()
    r.run(3.0, r.rear(True), front=(True, False, False))
    assert r.out[-1].warning_level == 2
    assert r.run(6.0, r.rear(), front=(True, True, False)) == pytest.approx(0.225), "warning 1 after it"
    r.run(0.1, r.rear(), front=(False, True, True))
    assert r.n._v == 0.0, "the protective field cuts at once"


@pytest.mark.parametrize("source", [g.MANUAL, g.PENDANT, g.COMMISSIONING, g.TELEOP])
def test_hand_sources_are_never_touched(source):
    assert source not in g.AUTO_SOURCES


def test_without_the_check_nothing_changes():
    r = cruising(rear_stop=False)
    assert r.run(3.0, r.rear(True)) == pytest.approx(0.45) and r.out[-1].warning_level == 0


def horn(r):
    """What panel_node makes of the mux state on a running trip."""
    from amr_base import panel_io  # noqa: PLC0415

    m = r.out[-1]
    return panel_io.alarm_wanted(True, 2, None, m.field_fresh, m.protective_clear, m.warning_active)


@pytest.mark.parametrize("stop", ["object", "lost data"])
def test_two_seconds_of_horn_before_it_goes_on(stop):
    r = cruising()
    r.run(3.0, r.rear(True) if stop == "object" else r.rear(data_ok=False, occupied=True))
    assert horn(r)
    r.x = 0.0
    assert r.run(1.9, r.rear()) == 0.0 and r.x == 0.0, "clear, but the horn first"
    assert horn(r) and r.out[-1].warning_level == 3 and "after the horn" in r.out[-1].reason
    assert r.run(0.3, r.rear()) > 0.0 and not horn(r)


def test_anything_back_in_the_field_starts_the_two_seconds_again():
    r = cruising()
    r.run(3.0, r.rear(True))
    r.x = 0.0
    r.run(1.5, r.rear())
    r.run(0.1, r.rear(True))
    r.run(1.9, r.rear())
    r.run(0.1)
    r.run(0.3, None)
    assert r.run(1.9, r.rear()) == 0.0 and r.x == 0.0


def test_a_short_detection_while_braking_still_costs_the_horn():
    r = cruising()
    r.run(0.1, r.rear(True))
    assert r.run(1.9, r.rear()) == 0.0
    assert r.run(4.0, r.rear()) == pytest.approx(0.45)


def test_a_field_occupied_only_before_auto_adds_no_wait():
    """The Start has its own warning."""
    r = Rig()
    r.run(1.0, r.rear(True), auto=False)
    r.run(0.1, r.rear(), auto=False)
    assert r.run(0.3, r.rear()) > 0.0


def test_stepping_back_into_the_field_that_stopped_it_during_the_horn_counts():
    """The turning field is active by now and does not see it: the memory must last through the wait."""
    r = cruising()
    r.run(3.0, r.rear(True, field=STRAIGHT, busy=(STRAIGHT,)))
    r.run(1.0, r.rear(False, field=TURNING))
    r.x = 0.0
    assert r.run(5.0, r.rear(False, field=TURNING, busy=(STRAIGHT,))) == 0.0 and r.x == 0.0
    assert r.run(1.9, r.rear(False, field=TURNING)) == 0.0 and horn(r)
    assert r.run(0.3, r.rear(False, field=TURNING)) > 0.0
