"""cancelOrder with endTrip (contract v1.6 section 14): the station ends the order of an AGV that stands
still. It never stops one, never moves one, and never reads as a departure that did not happen."""

import pytest
from calling_world import SETTLE, parked_at, settled
from test_zone_trips import world as zone_world

from amr_line import job as lj
from amr_line import order as om
from amr_line import zones as zmod


def snap(w):
    return w.job.order_snapshot()


def end(w, order_id="O1", **tick):
    ok, msg = w.job.order_end(order_id, "end-1")
    assert ok, msg
    assert w.tick(**tick) == (0.0, 0.0) or w.job.state == lj.RUNNING
    s = snap(w)
    assert s["cancel_action_id"] == "end-1" and s["cancel_seq"] == 1
    return s["cancel_status"], s["cancel_error"]


def running(w=None):
    w = w or settled()
    w.order()
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0), w.job.reason
    w.drive(0.5)
    return w


def at_att(w=None):
    w = running(w)
    parked_at(w, "ATT")
    w.still = True
    w.tick()
    return w


def assert_ended(w):
    s = snap(w)
    assert not s["active"] and w.job.trip is None
    assert s["aborted_reason"] and s["aborted_text"] == "ended from the station"
    assert s["cancelled_reason"] == "", "never DEPARTURE_CANCELLED: Z1 would let the other AGV leave"
    assert "RUNNING" not in (s["att_status"], s["mw_status"], s["me_status"])
    assert om.NOT_AT_HOME in s["not_ready"]


def assert_start_does_nothing(w):
    w.trolley = "present"
    for _ in range(3):
        w.press_start()
        for _ in range(100):
            assert w.tick() == (0.0, 0.0)
            assert w.job.state not in (lj.ARMED, lj.RUNNING), w.job.reason


def test_waiting_at_a_stop_ends_the_order_and_a_start_moves_nothing():
    w = at_att()
    assert w.job.hold_cause == "station"
    before = snap(w)["last_node_seq"]
    assert end(w) == ("FINISHED", "")
    assert_ended(w)
    s = snap(w)
    assert s["last_node_seq"] == before == 2 and s["att_status"] == "FAILED"
    assert w.job.state == lj.IDLE and not w.job.wants_power()
    assert_start_does_nothing(w)


@pytest.mark.parametrize("hold", [{"field_clear": False}, {"panel_auto": False}, {"reset_edge": True}])
def test_a_hold_and_manual_end_the_order(hold):
    w = running()
    w.tick(**hold)
    assert w.job.state == lj.HOLD, w.job.reason
    w.still = True
    stay = {k: v for k, v in hold.items() if k != "reset_edge"}
    assert end(w, **stay) == ("FINISHED", "")
    assert_ended(w)
    assert_start_does_nothing(w)


def test_manual_at_a_stop():
    """The state both AGVs stood in when this was asked for: MANUAL, at ATT."""
    w = at_att()
    w.tick(panel_auto=False)
    assert end(w, panel_auto=False) == ("FINISHED", "")
    assert_ended(w)
    assert_start_does_nothing(w)


def test_a_fault_stays_a_fault():
    w = at_att()
    w.job.state = lj.FAULT              # before the tick that would end the trip by itself
    assert end(w) == ("FINISHED", "")
    assert_ended(w)
    assert w.job.state == lj.FAULT and om.FAULT in w.not_ready()
    w.press_start()
    w.drive(1.0)
    assert w.job.state == lj.FAULT, "still needs its Reset"


@pytest.mark.parametrize("still", [False, True])
def test_a_driven_trip_is_refused_even_at_zero_speed(still):
    w = running()
    w.still = still
    assert end(w) == ("FAILED", om.CANCEL_REFUSED)
    assert w.job.state == lj.RUNNING and snap(w)["active"]
    parked_at(w, "ATT")                 # the trip goes on


def test_turning_or_unknown_wheels_in_a_hold_are_refused():
    w = at_att()
    w.tick(panel_auto=False)
    w.still = False                     # jogged in MANUAL, or stale feedback (the node reports False)
    assert end(w, panel_auto=False) == ("FAILED", om.CANCEL_REFUSED)
    assert snap(w)["active"] and w.job.trip is not None


@pytest.mark.parametrize("where", ["HOME", "ATT"])
def test_a_start_warning_is_refused(where):
    if where == "HOME":
        w = settled()
        w.order()
    else:
        w = at_att()
        w.trolley = "present"
        w.drive(0.1)
        w.press_start()
    w.still = True
    assert w.job.state == lj.ARMED, w.job.reason
    assert end(w) == ("FAILED", om.CANCEL_REFUSED)
    assert w.job.state == lj.ARMED and snap(w)["active"] and snap(w)["cancelled_reason"] == ""


@pytest.mark.parametrize("active", [False, True])
def test_no_order_or_another_one(active):
    w = at_att() if active else settled()
    assert end(w, "OTHER") == ("FAILED", om.NO_ORDER_TO_CANCEL)
    assert snap(w)["active"] is active


def test_a_plain_cancel_at_a_stop_is_still_refused():
    w = at_att()
    w.job.order_cancel("O1", "cancel-O1")
    w.tick()
    assert snap(w)["cancel_error"] == om.CANCEL_REFUSED and snap(w)["active"]


def test_a_start_or_an_order_in_the_same_tick_moves_nothing():
    w = at_att()
    w.trolley = "present"
    w.job.order_request("O2", "M1")
    assert end(w, start_edge=True, start_edge_t=w.t) == ("FINISHED", "")
    w.drive(2.0)
    assert w.job.state == lj.IDLE and snap(w)["order_id"] == "O1"
    w.job.order_request("O3", "M1")
    w.drive(1.0)
    assert w.job.state == lj.IDLE and snap(w)["order_id"] == "O1"


def test_ended_beside_home_still_needs_at_home():
    """A few centimetres after leaving: the locator would still say HOME."""
    w = settled()
    w.order()
    assert w.until(lambda: w.job.state == lj.RUNNING, 3.0)
    w.tick(panel_auto=False)
    w.still = True
    assert end(w, panel_auto=False) == ("FINISHED", "")
    assert_ended(w)
    w.drive(SETTLE + 1.0)
    assert om.NOT_AT_HOME in w.not_ready()
    w.job.at_home_pressed()
    w.drive(0.1)
    assert om.NOT_AT_HOME not in w.not_ready()


def granted_at_att(tmp_path):
    w = at_att(zone_world(tmp_path))
    w.press_start()
    w.drive(0.2)
    rid, st = w.zone("OUT")
    assert st == zmod.REQUESTED and w.job.hold_cause == "traffic"
    return w, rid


def test_an_ungranted_request_is_withdrawn(tmp_path):
    w, _rid = granted_at_att(tmp_path)
    assert end(w) == ("FINISHED", "")
    assert w.zone("OUT") == (None, "")


def test_a_grant_stays_until_a_person_releases_it(tmp_path):
    w, rid = granted_at_att(tmp_path)
    w.link = False                      # granted, but held at the edge
    w.drive(zmod.LINK_FRESH_S + 0.5)
    w.job.zone_response(rid, "GRANTED")
    w.drive(0.2)
    assert w.job.state == lj.HOLD
    assert end(w) == ("FINISHED", "")
    assert_ended(w)
    w.link = True
    w.drive(SETTLE + 1.0)
    assert w.zone("OUT") == (rid, zmod.GRANTED) and w.job.state == lj.IDLE
    assert om.ZONE_HELD in w.not_ready() and om.TROLLEY_NOT_CONFIRMED in w.not_ready()
    assert snap(w)["zone_statuses"] == [zmod.GRANTED]
    ok, msg = w.job.release_zone()
    assert ok, msg
    w.tick()
    assert w.zone("OUT") == (None, "") and om.ZONE_HELD not in w.not_ready()


def test_the_stations_revoke_frees_a_grant_left_by_an_ended_trip(tmp_path):
    w, rid = granted_at_att(tmp_path)
    w.link = False
    w.drive(zmod.LINK_FRESH_S + 0.5)
    w.job.zone_response(rid, "GRANTED")
    w.tick()
    assert end(w) == ("FINISHED", "")
    w.job.zone_response(rid, "REVOKED")
    w.tick()
    assert w.zone("OUT") == (None, "")


def test_a_revoked_zone_stays_listed_and_can_be_released(tmp_path):
    """ZONE_RELEASE_LOST, then ended: not stuck until a restart, and no next trip stops for it."""
    w, rid = granted_at_att(tmp_path)
    w.job.zones.entries[rid]["status"] = zmod.GRANTED
    w.job.zones.on_response(rid, "REVOKED", "inside")
    w.job._zone_lost = rid
    w.tick()
    assert end(w) == ("FINISHED", "")
    assert w.zone("OUT") == (rid, zmod.REVOKED) and om.ZONE_HELD in w.not_ready()
    assert w.job.release_zone()[0]
    assert snap(w)["zone_error_type"] == "" and w.job._zone_lost == ""


def test_calling_off_takes_no_end():
    from test_site_run import one_call

    assert one_call().job.order_end("O1", "end-1")[0] is False
