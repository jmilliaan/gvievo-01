"""End a trip from the station: cancelOrder with endTrip (owner, 2026-12-16). It ends the order of an AGV
that stands still and nothing else: it never moves it, never reports DEPARTURE_CANCELLED, keeps a fault
and a zone grant, and no later START or order drives on until a person has set At home."""

import pytest
from calling_world import SETTLE, go_on, parked_at, settled, waiting_call
from test_zone_trips import world as zone_world

from amr_line import job as lj
from amr_line import zones as zmod

MOVING = ("FAILED", "CANCEL_REFUSED MOVING")
UNKNOWN = ("FAILED", "NO_ORDER_TO_CANCEL")
DONE = ("FINISHED", "")


def end(w, order_id="O1", action_id="end-O1-1", **over):
    """One endTrip and the tick that takes it; (status, error)."""
    assert w.job.order_cancel(order_id, action_id, end_trip=True)[0]
    assert w.tick(**over) == (0.0, 0.0) or w.job.state == lj.RUNNING
    s = w.job.order_snapshot()
    assert s["cancel_action_id"] == action_id
    return s["cancel_status"], s["cancel_error"]


def running(w):
    w.order()
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0), w.job.reason
    w.still = False
    w.drive(0.5)
    return w


def at_att(w):
    running(w)
    parked_at(w, "ATT")
    w.still = True
    w.drive(0.1)
    return w


def held(w, **over):
    running(w)
    w.tick(**over)
    assert w.job.state == lj.HOLD
    w.still = True
    return w


def assert_ended(w, node="HOME", seq=0):
    s = w.job.order_snapshot()
    assert not s["active"] and s["departed"] and w.job.trip is None
    assert s["aborted_text"] == "ended from the station" and s["aborted_reason"]
    assert s["cancelled_reason"] == "" and s["cancelled_text"] == ""
    assert "DEPARTURE_CANCELLED" not in [c for c, _t in w.job.drain_station_events()]
    assert (s["last_node_id"], s["last_node_seq"]) == (node, seq)
    assert {s["att_status"], s["mw_status"], s["me_status"]} <= {"FINISHED", "FAILED"}
    assert not w.job.wants_power()


def assert_stays_put(w, **over):
    """START presses, time and a new order: no motion and no warning."""
    S = w.S
    for _ in range(3):
        w.tick(start_edge=True, start_edge_t=w.t, **over)
        assert w.job.state in (lj.IDLE, lj.FAULT), w.job.reason
        for _ in range(60):
            assert w.tick(**over) == (0.0, 0.0)
        assert w.job.state in (lj.IDLE, lj.FAULT), w.job.reason
    w.drive(SETTLE + 1.0, **over)
    assert "NOT_AT_HOME" in w.not_ready()
    w.job.order_request("O2", "M1")
    w.tick(**over)
    assert w.job.order_snapshot()["order_id"] == "O1" and w.job.trip is None and w.S == S


def test_waiting_at_a_stop():
    w = at_att(settled())
    assert end(w) == DONE and w.job.state == lj.IDLE
    assert_ended(w, "ATT", 2)
    assert_stays_put(w)


def test_a_finished_wait_stays_finished():
    w = at_att(settled())
    w.trolley = "present"
    w.drive(0.1)
    go_on(w)
    w.still = True
    w.tick(panel_auto=False)
    assert end(w, panel_auto=False) == DONE
    s = w.job.order_snapshot()
    assert (s["att_status"], s["mw_status"], s["me_status"]) == ("FINISHED", "FAILED", "FAILED")


@pytest.mark.parametrize("over", [{"field_clear": False}, {"drives_fresh": False}, {"emergency": 1},
                                  {"reset_edge": True}])
def test_on_hold(over):
    w = held(settled(), **over)
    over.pop("reset_edge", None)
    assert end(w, **over) == DONE and w.job.state == lj.IDLE
    assert_ended(w)
    assert_stays_put(w)


def test_in_manual_and_back_in_auto():
    w = held(settled(), panel_auto=False)
    assert end(w, panel_auto=False) == DONE
    assert_ended(w)
    assert_stays_put(w, panel_auto=False)
    assert_stays_put(w)


def test_held_for_a_position():
    w = held(settled(), panel_auto=False)
    w.job._need_pos = "moved by hand"
    assert end(w, panel_auto=False) == DONE
    assert_ended(w)


def test_fault_keeps_the_fault():
    """A FAULT ends a trip by itself on its next tick; an endTrip in that tick ends it instead."""
    w = running(settled())
    w.still = True
    w.tick(authority=("other", 9))
    assert w.job.state == lj.FAULT and w.job.trip is not None
    reason = w.job.reason
    assert end(w, authority=("other", 9)) == DONE
    assert w.job.state == lj.FAULT and w.job.reason == reason
    assert_ended(w)
    assert_stays_put(w)
    assert end(w, action_id="end-O1-2") == UNKNOWN


def test_a_start_in_the_same_tick_does_not_go_on():
    w = at_att(settled())
    w.trolley = "present"
    w.drive(0.1)
    assert end(w, start_edge=True, start_edge_t=w.t) == DONE
    assert w.job.state == lj.IDLE
    assert_ended(w, "ATT", 2)


# -- refused: it moves, or is about to ------------------------------------------------------------
def test_running_is_moving_and_the_trip_goes_on():
    w = running(settled())
    assert end(w) == MOVING
    assert w.job.state == lj.RUNNING and w.job.order_snapshot()["active"]
    w.still = True      # stopped by a warning field with the run still on: a command is out
    assert end(w, action_id="end-O1-2") == MOVING
    parked_at(w, "ATT")


@pytest.mark.parametrize("over", [{"wheels_still": False}, {"wheels_commanded": True}])
def test_held_but_rolling_or_jogged_is_moving(over):
    """wheels_still is False on stale or missing wheel feedback too: unproven is refused."""
    w = held(settled(), panel_auto=False)
    assert end(w, panel_auto=False, **over) == MOVING
    s = w.job.order_snapshot()
    assert s["active"] and w.job.state == lj.HOLD and w.job.trip is not None
    assert end(w, action_id="end-O1-2", panel_auto=False) == DONE


def test_the_warning_at_home_is_moving_and_goes_on():
    w = settled()
    w.order()
    assert w.job.state == lj.ARMED and end(w) == MOVING and w.job.state == lj.ARMED
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)


def test_the_warning_at_a_stop_is_moving_and_goes_on():
    w = at_att(settled())
    w.trolley = "present"
    w.drive(0.1)
    w.press_start()
    assert w.job.state == lj.ARMED and end(w) == MOVING and w.job.state == lj.ARMED
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)


# -- no such order -----------------------------------------------------------------------------------
def test_another_order_id_changes_nothing():
    w = at_att(settled())
    assert end(w, order_id="O9") == UNKNOWN
    assert w.job.order_snapshot()["active"] and w.job.hold_cause == "station"


def test_no_order_and_an_ended_one():
    w = settled()
    assert end(w) == UNKNOWN
    at_att(w)
    assert end(w, action_id="a") == DONE and end(w, action_id="b") == UNKNOWN


def test_a_plain_cancel_at_a_stop_is_still_refused():
    w = at_att(settled())
    w.job.order_cancel("O1", "cancel-O1")
    w.tick()
    s = w.job.order_snapshot()
    assert (s["cancel_status"], s["cancel_error"]) == ("FAILED", "CANCEL_REFUSED") and s["active"]


# -- afterwards ---------------------------------------------------------------------------------------
def test_standing_in_the_home_bay_still_needs_at_home():
    """Stopped just after it left: the locator still says HOME. Only At home makes it ready again."""
    w = settled()
    w.order()
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)
    w.still = True
    w.tick(field_clear=False)
    assert w.job.at_home()[0] and end(w) == DONE
    assert_ended(w)
    assert_stays_put(w)
    w.job.at_home_pressed()
    w.drive(0.1)
    assert "NOT_AT_HOME" not in w.not_ready()


def test_a_local_call_left_waiting_does_not_start_either():
    w = at_att(settled())
    waiting_call(w)
    assert end(w) == DONE
    for _ in range(3):
        w.press_start()
        w.drive(1.0)
        assert w.job.state == lj.IDLE, w.job.reason


# -- RELEASE zones ------------------------------------------------------------------------------------
def in_zone(tmp_path):
    w = zone_world(tmp_path)
    w.auto = {"OUT"}
    w.order(machine="M1")
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)
    parked_at(w, "ATT")
    go_on(w)
    z = next(z for z in w.job.trip_route.release_zones if z["zone"] == "OUT")
    assert w.until(lambda: w.S > z["S_in"] + 0.5, 30.0)
    return w, w.zone("OUT")[0]


def test_a_zone_grant_stays(tmp_path):
    w, rid = in_zone(tmp_path)
    w.still = True
    w.tick(field_clear=False)
    assert end(w) == DONE
    w.drive(3.0)
    assert "ZONE_HELD" in w.not_ready()
    w.tick(reset_edge=True)
    assert w.zone("OUT") == (rid, zmod.GRANTED) and rid in w.snap()["zone_request_ids"]
    w.job.zone_response(rid, "REVOKED")         # 13.7, no trip: the station's revoke releases it
    w.tick()
    assert w.zone("OUT") == (None, "") and "ZONE_HELD" not in w.not_ready()


@pytest.mark.parametrize("revoked", [False, True])
def test_the_run_page_releases_what_the_ended_trip_left(tmp_path, revoked):
    w, rid = in_zone(tmp_path)
    w.still = True
    if revoked:
        w.job.zone_response(rid, "REVOKED")
    w.tick(field_clear=False)
    assert end(w) == DONE
    ok, _msg = w.job.release_zone()
    w.tick()
    assert ok and w.zone("OUT") == (None, "") and "ZONE_HELD" not in w.not_ready()
    assert w.snap()["zone_error_type"] == "" and w.job._zone_lost == ""


def test_home_wants_at_home_and_trolleys_off_with_no_rear_scanner(tmp_path):
    w, _rid = in_zone(tmp_path)
    w.still = True
    w.tick(field_clear=False)
    assert end(w) == DONE
    w.job.release_zone()
    w.tick()
    assert {"NOT_AT_HOME", "TROLLEY_NOT_CONFIRMED"} <= set(w.not_ready())
    w.press_start()                             # away from HOME: confirms nothing, moves nothing
    assert "TROLLEY_NOT_CONFIRMED" in w.not_ready() and w.job.state == lj.IDLE
    w.S = w.route.S_start                       # brought home by hand
    w.job.at_home_pressed()
    w.drive(0.1)
    assert "TROLLEY_NOT_CONFIRMED" in w.not_ready() and "NOT_AT_HOME" not in w.not_ready()
    w.press_start()
    w.drive(SETTLE + 0.1)
    assert w.not_ready() == [] and w.job.state == lj.IDLE
    w.order("O2")
    assert w.job.state == lj.ARMED, "the next order goes out as usual"


def test_a_request_not_granted_yet_is_withdrawn(tmp_path):
    w = zone_world(tmp_path)
    w.order(machine="M1")
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)
    parked_at(w, "ATT")
    w.press_start()
    w.drive(0.3)
    rid, st = w.zone("OUT")
    assert st == zmod.REQUESTED and w.job.hold_cause == "traffic"
    w.still = True
    assert end(w) == DONE and w.zone("OUT") == (None, "")
    w.job.zone_response(rid, "GRANTED")         # late: not ours any more, and nothing moves
    w.drive(3.0)
    assert w.job.state == lj.IDLE and w.zone("OUT") == (None, "")


def test_a_revoked_zone_waits_for_the_operators_reset(tmp_path):
    w, rid = in_zone(tmp_path)
    w.job.zone_response(rid, "REVOKED")
    w.tick()
    w.still = True
    assert end(w) == DONE and w.zone("OUT") == (rid, zmod.REVOKED)
    w.drive(1.0)
    assert "ZONE_HELD" in w.not_ready()
    w.tick(reset_edge=True)
    w.tick()
    assert w.zone("OUT") == (None, "") and w.job._zone_lost == "" and "ZONE_HELD" not in w.not_ready()
    assert w.snap()["zone_error_type"] == "" and w.job.state == lj.IDLE
