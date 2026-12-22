"""rear.field_check (owner, 2026-12-22): warn never touches the job; stop holds and goes on after the horn."""
import types

import pytest
from test_line_authority import inputs, make, run
from test_mission_engine import World
from test_site_run import one_call

from amr_line import job as lj
from amr_line import trip_log as tl

BUSY = dict(rear_field_ok=False, rear_field_why="rear straight field occupied", rear_field=1, rear_field_busy=(1,))
CLEAR = dict(rear_field_ok=True, rear_field=1)
SWITCHED = dict(rear_field_ok=True, rear_field=0, rear_field_busy=(1,))  # turning is clear, straight is not


def held(**kw):
    w = World(None)
    w.start()
    w.drive(1.0, **CLEAR)
    w.tick(**{**BUSY, **kw})
    assert w.job.state == lj.HOLD and w.job.hold_cause == "rear_field"
    return w


def test_the_check_that_does_not_act_changes_nothing():
    job = run(make())
    for k in range(50):
        job.tick(inputs(now=102.0 + 0.02 * k, rear_field_ok=None))
    assert job.state == lj.RUNNING


def test_occupied_stops_in_standby_and_goes_on_by_itself_through_the_warning():
    w = held()
    w.tick(**BUSY)
    assert not w.job.wants_power() and not w.job.auto_resume()
    w.drive(3.0, **BUSY)
    assert w.job.state == lj.HOLD and "occupied" in w.job.reason
    seen = set()
    for _ in range(600):
        w.tick(**CLEAR)
        seen.add(w.job.state)
        if w.job.state == lj.RUNNING:
            break
    assert w.job.state == lj.RUNNING and lj.ARMED in seen, w.job.reason


def test_it_must_stay_clear_and_the_warning_is_cancelled_when_it_does_not():
    w = held()
    for _ in range(20):
        w.tick(**CLEAR)
        w.tick(**BUSY)
    assert w.job.state == lj.HOLD
    for _ in range(400):
        w.tick(**CLEAR)
        if w.job.state == lj.ARMED:
            break
    assert w.job.state == lj.ARMED
    w.tick(**BUSY)
    assert w.job.state == lj.HOLD and w.job.hold_cause == "rear_field" and not w.job.wants_power()


def test_the_field_that_stopped_it_must_clear_whatever_is_active_now():
    """AGV-1's review: 10 s of standstill makes the turning field active, blind to the side lobe."""
    w = held()
    w.drive(20.0, **SWITCHED)
    assert w.job.state == lj.HOLD and "still occupied" in w.job.reason and "MANUAL" not in w.job.reason
    # a trolley wheel resting in the field never clears: the screen names the way on
    w.drive(15.0, **SWITCHED)
    assert w.job.state == lj.HOLD and "MANUAL" in w.job.reason
    for _ in range(400):
        w.tick(rear_field_ok=True, rear_field=0)
        if w.job.state == lj.ARMED:
            break
    assert w.job.state == lj.ARMED
    w.tick(**SWITCHED)
    assert w.job.state == lj.HOLD, "back in the lobe during the warning"


def test_manual_then_start_is_the_way_out_of_a_wheel_in_the_field():
    w = one_call()
    w.job.trip_call("M1", w.t)
    w.start()
    w.drive(1.0)
    w.tick(**BUSY)
    w.drive(1.0, **SWITCHED)
    w.drive(0.5, panel_auto=False, **SWITCHED)
    w.drive(0.5, **SWITCHED)
    w.press_start()
    assert w.until(lambda: w.job.state == lj.RUNNING, 5.0, **SWITCHED), w.job.reason


def test_an_estop_during_the_hold_waits_for_start():
    w = held()
    w.tick(emergency=1, **BUSY)
    assert w.job.hold_cause == "estop"
    w.drive(10.0, emergency=0, **CLEAR)
    assert w.job.state == lj.HOLD and w.job.hold_cause == "estop"


@pytest.mark.parametrize("lapse", [dict(field_clear=False), dict(field_clear=None), dict(drives_fresh=False)])
def test_no_resume_while_another_condition_fails(lapse):
    w = held()
    w.drive(6.0, **CLEAR, **lapse)
    assert w.job.state == lj.HOLD


def test_a_trip_goes_on_after_it_and_manual_waits_for_start():
    w = one_call()
    w.job.trip_call("M1", w.t)
    w.start()
    w.drive(1.0)
    w.tick(**BUSY)
    assert w.job.hold_cause == "rear_field" and w.job.trip is not None
    assert w.until(lambda: w.job.state == lj.RUNNING, 10.0), w.job.reason
    assert w.job.trip is not None
    w.tick(**BUSY)
    w.drive(0.5, panel_auto=False)
    w.drive(10.0)
    assert w.job.state == lj.HOLD, "a MANUAL spell needs a physical Start"


def test_the_node_reads_missing_data_as_not_clear():
    from amr_line import line_follow_node as lf

    cls = next(c for c in vars(lf).values() if isinstance(c, type) and "_rear_field" in vars(c))
    msg = types.SimpleNamespace(occupied=False, data_ok=True, detail="", field=1, STRAIGHT=1,
                                nearest_m=float("nan"), bearing_deg=float("nan"))

    def read(m, age=0.0):
        return cls._rear_field(types.SimpleNamespace(_rf=m, _rf_t=100.0 - age), 100.0)

    assert read(msg) == (True, "")
    assert read(None)[0] is False and read(msg, age=0.3)[0] is False
    msg.data_ok, msg.detail = False, "the rear scan is stale"
    assert read(msg) == (False, "rear lidar: the rear scan is stale")
    msg.data_ok, msg.occupied, msg.nearest_m, msg.bearing_deg = True, True, 1.234, 95.0
    assert read(msg) == (False, "rear straight field occupied at 1.23 m, left")


def test_the_trip_report_sums_the_occupied_time():
    rows = [{"k": "tick", "job": "RUNNING", "t": 0.02 * k} for k in range(500)]
    rows += [{"k": "rear", "t": 0.0, "clear": True, "why": "", "field": 0},
             {"k": "rear", "t": 4.0, "clear": False, "why": "x", "field": 1, "travel": 2.0},
             {"k": "rear", "t": 6.0, "clear": True, "why": "", "field": 1}]
    text = "\n".join(tl.rear_lines(rows))
    assert "occupied 2.0 s of 10 s running, 1 times" in text and tl.rear_lines([]) == []


def test_a_rear_row_reaches_the_trip_log_and_the_report():
    """The node's own row builder on the real trip_log module (the port to gvievo-main missed `finite`)."""
    import json  # noqa: PLC0415
    import math  # noqa: PLC0415
    from types import SimpleNamespace  # noqa: PLC0415

    from amr_line import trip_log  # noqa: PLC0415
    from amr_line.line_follow_node import LineFollowNode  # noqa: PLC0415

    rows = []
    node = SimpleNamespace(
        _rf=None, _rf_logged=None, job=SimpleNamespace(state=lj.RUNNING, followed_m=1.5),
        triplog=SimpleNamespace(add=lambda k, **f: rows.append({"k": k, **f})))
    m = SimpleNamespace(data_ok=True, field=1, hitch_max_deg=1.0, beams=20, nearest_m=0.5, bearing_deg=90.0)
    LineFollowNode._trip_log_rear(node, 10.0, True, "")
    node._rf = m
    LineFollowNode._trip_log_rear(node, 11.0, False, "rear straight field occupied at 0.50 m, left")
    m.data_ok, m.nearest_m, m.bearing_deg = False, math.nan, math.nan
    LineFollowNode._trip_log_rear(node, 12.0, False, "rear lidar: stale")
    assert [r["near"] for r in rows] == [None, 0.5, None]
    json.dumps(rows, allow_nan=False)
    ticks = [{"k": "tick", "job": "RUNNING", "t": 10.0 + 0.02 * i} for i in range(150)]
    text = "\n".join(trip_log.rear_lines(rows + ticks))
    assert "2 times" in text and "0.50 m, left" in text


def test_lost_rear_data_is_not_reported_as_an_object():
    from amr_line.line_follow_node import LineFollowNode as Node  # noqa: PLC0415

    said = []
    msg = types.SimpleNamespace(occupied=True, data_ok=True, detail="", field=1, STRAIGHT=1,
                                nearest_m=0.5, bearing_deg=90.0)
    node = types.SimpleNamespace(
        _rf=msg, _rf_t=100.0, _rf_check="warn", _rf_logged=None, _rf_warned=None, _rf_event_t={},
        triplog=types.SimpleNamespace(active=False), job=types.SimpleNamespace(state=lj.RUNNING),
        _event=lambda code, text: said.append(code))
    node._rear_field = lambda now: Node._rear_field(node, now)
    Node._rear_field_tick(node, 100.0)
    msg.data_ok, msg.detail = False, "the rear scan is stale"
    Node._rear_field_tick(node, 100.1)
    Node._rear_field_tick(node, 100.2)
    assert said == ["REAR_FIELD_OCCUPIED", "REAR_SCANNER_SILENT"]
