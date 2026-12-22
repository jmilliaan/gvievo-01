"""A held trip goes on from the place the map gives (owner, 2026-12-22; map_position). No ROS."""
import math

import pytest
from site_fixture import AREAS, graph, site
from test_mission_engine import NO_TAPE
from test_site_run import one_call, parked_at, spin
from test_trip_recovery import trip_world, wrong_branch

from amr_line import job as lj
from amr_line import map_position as mp
from amr_line import tape_locator as tl
from amr_line import tape_runtime as tr
from amr_line import trip as trip_mod
from amr_line import trip_route as trr


def hook(w, sure=True, off=0.0, turn=0.0, pose_S=None):
    """The world's own place as the map would give it; map_take moves the world's locator (bias 0)."""
    w.taken = []

    def fix(ident):
        assert ident == w.route.ident
        x, y, h = w.route.point(w.S if pose_S is None else pose_S)
        pose = (x - off * math.sin(h), y + off * math.cos(h), h + math.radians(turn))
        found = tuple(mp.places(w.route, pose))
        return mp.Fix(places=found, sure=sure, note="" if sure else "localization reads LOST",
                      other_m=tuple(mp.other_tape(w.g, w.route, S, pose) for S, _d in found))

    def take(S, ident, sigma):
        w.taken.append((round(S, 2), sigma))
        w.bias = 0.0
        return True, ""
    w.job.map_fix, w.job.map_take = fix, take
    return w


def by_hand(w, S, lose=True):
    """MANUAL, driven to S with the counts out for a moment (the selector), then back in AUTO."""
    w.tick(panel_auto=False)
    if lose:
        w.still = False
        w.tick(panel_auto=False, counts=None)
        w.t += lj.COUNTS_GAP_S                  # a shorter gap standing still keeps the position (57547ca)
    was, w.S = w.S, S
    w.bias = was - S                # the trip still believes the old place
    w.still = True
    w.tick(panel_auto=False)
    w.tick()
    return w


def running(w, seconds=4.0):
    w.still = False
    return w.until(lambda: w.job.state == lj.RUNNING, seconds)


def test_the_logged_case_goes_on_from_the_map_with_one_start_and_the_warning():
    w = hook(trip_world(5.0))
    S = w.S + 0.8
    by_hand(w, S)
    assert "no encoder counts" in w.job._need_pos
    assert "the map has the AGV at" in w.job.reason and "before ATT" in w.job.reason, w.job.reason
    w.drive(1.0)
    assert w.job.state == lj.HOLD, "never by itself"
    w.press_start()
    assert w.job.state == lj.ARMED, "the usual warning first"
    assert running(w), w.job.reason
    assert w.taken == [(round(S, 2), mp.SIGMA_SURE_M)]
    assert abs(parked_at(w, "ATT")) < 0.05


def test_without_the_map_it_stays_i_am_at():
    w = by_hand(trip_world(5.0), 7.0)
    w.press_start()
    w.drive(1.0)
    assert w.job.state == lj.HOLD and lj.NEEDS_POSITION in w.job.reason


@pytest.mark.parametrize("over", [{"sensor": NO_TAPE}, {"field_clear": False}, {"emergency": True}])
def test_a_start_that_may_not_move_takes_nothing(over):
    w = hook(trip_world(5.0))
    by_hand(w, w.S)
    w.tick(start_edge=True, **over)
    assert w.job.state == lj.HOLD and not w.taken, w.job.reason


def test_lost_or_implausible_needs_a_second_start_and_a_wide_sigma():
    for sure, far in ((False, 0.5), (True, 2.5)):
        w = hook(trip_world(3.0), sure=sure)
        by_hand(w, w.S + far)
        assert "press Start twice" in w.job.reason, w.job.reason
        w.press_start()
        w.drive(0.2)
        assert w.job.state == lj.HOLD and "press Start again" in w.job.reason and not w.taken
        w.press_start()
        assert running(w), w.job.reason
        assert w.taken[0][1] == mp.SIGMA_UNSURE_M > w.params.sigma_junction_m


def test_the_second_start_must_come_in_time():
    w = hook(trip_world(5.0), sure=False)
    by_hand(w, w.S)
    w.press_start()
    w.drive(mp.CONFIRM_S + 0.5)
    w.press_start()
    assert w.job.state == lj.HOLD and not w.taken


def test_off_the_tape_the_wrong_way_round_or_at_a_fork_is_refused():
    for kw, S, needle in (({"off": 0.5}, 7.0, "off this trip's tape"), ({"turn": 180}, 7.0, "off this trip's"),
                          ({}, 10.3, "too close to J-A")):
        w = hook(trip_world(3.0), **kw)
        by_hand(w, S)
        w.press_start()
        assert w.job.state == lj.HOLD and not w.taken and needle in w.job.reason, w.job.reason


def test_an_unserved_stop_is_never_skipped_but_standing_at_it_is_met_again():
    w = hook(trip_world(3.0))
    by_hand(w, w.at("ATT") + 1.0)
    w.press_start()
    assert w.job.state == lj.HOLD and "ATT is not done yet" in w.job.reason and not w.taken
    w = hook(trip_world(3.0))
    by_hand(w, w.at("ATT") + 0.1)
    for _ in range(2):
        w.press_start()
    assert w.taken and w.taken[0][0] == round(w.at("ATT"), 2)


def test_a_position_fault_without_a_manual_spell_still_waits_for_a_person():
    w = hook(wrong_branch())
    w.press_start()
    w.drive(0.5)
    assert w.job.state == lj.HOLD and not w.taken and "MANUAL" in w.job.reason


def test_home_before_the_trolley_starts_the_trip_again():
    w = hook(trip_world(5.0))
    by_hand(w, w.route.S_start)
    assert "starts again" in w.job.reason, w.job.reason
    for _ in range(2):
        w.press_start()
        w.drive(0.1)
    assert running(w), w.job.reason
    assert abs(parked_at(w, "ATT")) < 0.05


def past_attach():
    w = trip_world(1.0)
    parked_at(w, "ATT")
    w.press_start()
    assert running(w)
    w.drive(2.0)
    return hook(w)


def test_home_with_the_trip_half_done_ends_it_and_nothing_moves():
    w = past_attach()
    by_hand(w, w.route.S_start)
    assert "half done" in w.job.reason, w.job.reason
    w.press_start()
    assert w.job.state == lj.IDLE and w.job.trip is None and not w.taken
    assert "ABORTED" in w.job.trip_note


def test_home_from_a_trip_that_only_reached_attach_ends_it():
    w = trip_world(1.0)
    parked_at(w, "ATT")
    hook(w)
    by_hand(w, w.route.S_start)
    w.press_start()
    assert w.job.state == lj.IDLE and w.job.trip is None, "a trolley may already be hitched"


def way_home():
    w = one_call()
    w.job.trip_call("M1", w.t)
    w.start()
    for sid in ("ATT", "MW-1"):
        parked_at(w, sid)
        w.press_start()
        assert running(w)
    assert w.until(lambda: w.job.tape.uturn_req is not None, 60.0), w.job.reason
    spin(w)
    parked_at(w, "ME-1")
    w.press_start()
    assert running(w)
    w.drive(3.0)
    return hook(w)


def test_home_with_all_stops_done_finishes_the_trip():
    w = way_home()
    by_hand(w, w.route.S_end - 0.2)
    assert "all stops are done" in w.job.reason, w.job.reason
    for _ in range(2):
        w.press_start()
        w.drive(0.1)
    assert running(w), w.job.reason
    assert w.until(lambda: w.job.state == lj.DONE, 15.0), w.job.reason
    assert "served" in w.job.result


def test_home_overshot_by_a_little_does_not_drive_on():
    w = way_home()
    by_hand(w, w.route.S_end + 0.3)
    S = w.S
    for _ in range(2):
        w.press_start()
        w.drive(0.1)
    w.still = False
    w.bias = w.taken[0][0] - w.S
    assert w.until(lambda: w.job.state == lj.DONE, 10.0), w.job.reason
    assert w.S - S < 0.15


def test_never_back_over_the_u_turn_with_a_trolley():
    w = way_home()
    by_hand(w, w.at("MW-1") + 1.0)
    w.press_start()
    assert w.job.state == lj.HOLD and "has made its U-turn" in w.job.reason and not w.taken, w.job.reason


# ---- choose(): the traffic zones ------------------------------------------------------------------------

def _route():
    m = site(trip_calls=1)
    g = graph(m)
    t = trip_mod.Trip(m, "M", ["M1"])
    return m, g, t, trr.compile_trip(t, m, g, areas=AREAS)


@pytest.mark.parametrize("z, granted, needle", [
    ({"done": True, "S_in": 6.0, "S_out": 9.0}, False, "already given back"),
    ({"done": False, "S_in": 6.0, "S_out": 9.0}, False, "without the station's release"),
    ({"done": False, "S_in": 6.0, "S_out": 9.0}, True, "")])
def test_a_traffic_zone_needs_its_grant(z, granted, needle):
    _m, _g, t, r = _route()
    c = mp.choose(mp.Fix(places=((7.0, 0.0),), sure=True), r, t, reached=False, back=False,
                  zones=[dict(z, zone="CLUSTER")], granted=lambda _z: granted)
    assert (c.kind == "no" and needle in c.text) if needle else c.kind == "go", c


def test_two_tapes_or_a_closer_other_tape_is_refused():
    _m, _g, t, r = _route()
    kw = {"reached": False, "back": False}
    two = [{"pos_mm": -30}, {"pos_mm": 40}]
    assert mp.choose(mp.Fix(places=((7.0, 0.0),)), r, t, tracks=two, **kw).kind == "no"
    close = [{"pos_mm": -7}, {"pos_mm": 7}]
    assert mp.choose(mp.Fix(places=((7.0, 0.0),)), r, t, tracks=close, **kw).kind == "go"
    assert "another tape" in mp.choose(mp.Fix(places=((7.0, 0.05),), other_m=(0.1,)), r, t, **kw).text


def test_home_is_the_only_place_met_twice():
    _m, _g, _t, r = _route()
    S = r.S_start
    while S < r.S_end:
        found = mp.places(r, r.point(S))
        assert min(abs(p[0] - S) for p in found) < 0.05
        if len(found) > 1:
            assert abs(S - r.S_start) <= 0.55 or abs(S - r.S_end) <= 0.55 or abs(S - r.uturn["S"]) < 0.5, S
        S += 0.1


# ---- TapeRuntime.map_fix: when the map may be used -------------------------------------------------------

def _runtime(S=7.0, state=2):
    m, g, _t, r = _route()
    rt = tr.TapeRuntime(m, tl.Params(), maps_dir=".", state_dir=".", selection=None, status="off: test")
    rt.graph, rt.route = g, r
    rt.tick(0.0, 0.0, 2, True)
    rt.loc = tl.TapeLocator(r, tl.Params(), g)
    rt.loc.start(20.0, 0.4, 0.0, 0.0)
    rt.readiness(0.0, state)
    x, y, h = r.point(S)
    rt.amcl(0.0, 0.0, x, y, h, 1e-4, 0.0, 1e-4)
    return rt, r


def test_the_map_gives_the_place_ready_or_lost_and_take_moves_the_locator():
    for state in (2, 3):
        rt, r = _runtime(state=state)
        fix = rt.map_fix(r.ident)
        assert not fix.why and fix.sure is (state == 2) and abs(fix.places[0][0] - 7.0) < 0.01
        assert rt.map_take(7.0, r.ident, 0.1) == (True, "")
        assert rt.loc.S == 7.0 and rt.loc.sigma == 0.1 and not rt.loc.lost


def test_no_place_without_a_trustworthy_pose():
    for state in (0, 1):
        rt, r = _runtime(state=state)
        assert "no confirmed" in rt.map_fix(r.ident).why
    rt, r = _runtime()
    assert rt.map_fix("other#1").why and not rt.map_take(7.0, "other#1", 0.1)[0]
    rt.tick(2.5, 0.0, 2, True)
    assert "not reporting" in rt.map_fix(r.ident).why
    rt, r = _runtime()
    rt.tick(0.1, 0.5, 2, False)
    assert "back" in rt.map_fix(r.ident).why, "driven on since the pose"
    rt, r = _runtime()
    x, y, h = r.point(7.0)
    rt.amcl(0.0, 0.0, x, y, h, 0.05, 0.0, 0.05)
    assert "uncertain" in rt.map_fix(r.ident).why


def test_a_short_gap_in_the_counts_is_fine_a_long_one_needs_a_new_pose():
    rt, r = _runtime()
    rt.tick(0.1, None, 2, True)
    rt.tick(0.5, None, 2, True)
    rt.tick(0.6, 0.0, 2, True)
    assert not rt.map_fix(r.ident).why
    rt.tick(0.7, None, 2, True)
    rt.tick(1.8, None, 2, True)
    rt.tick(1.9, 0.0, 2, True)
    assert "wheel counts were out" in rt.map_fix(r.ident).why
    x, y, h = r.point(7.0)
    rt.amcl(1.9, 1.9, x, y, h, 1e-4, 0.0, 1e-4)
    assert not rt.map_fix(r.ident).why


# ---- a gap in the encoder counts (57547ca) and the map position together ---------------------------------

def test_no_place_is_taken_while_the_counts_are_out():
    """The pose may be from before the gap; still wheels and a good pose are not enough."""
    w = hook(trip_world(5.0))
    by_hand(w, w.S)
    w.tick(counts=None, counts_per_rev=0.0)
    w.tick(counts=None, counts_per_rev=0.0, start_edge=True)
    assert w.job.state == lj.HOLD and not w.taken and "no encoder counts yet" in w.job.reason, w.job.reason
    w.drive(0.1)
    w.press_start()
    assert running(w) and w.taken, w.job.reason


@pytest.mark.parametrize("metres, blind", [(0.0, 0), (0.3, 1)])
def test_travel_inside_a_gap_makes_the_last_pose_old(metres, blind):
    """Also once the position is already lost: the locator and AMCL never see that travel."""
    w = hook(trip_world(5.0))
    by_hand(w, w.S)
    assert w.job._need_pos
    calls = []
    w.job.map_blind = lambda: calls.append(1)
    for _ in range(5):
        w.tick(panel_auto=False, counts=None, counts_per_rev=0.0, wheels_still=False)
    w.move(metres)
    w.tick(panel_auto=False)
    assert len(calls) == blind


def test_a_pose_made_old_by_unseen_travel_waits_for_a_new_one():
    rt, r = _runtime()
    rt.pose_blind()
    assert "wheel counts were out" in rt.map_fix(r.ident).why
    x, y, h = r.point(7.0)
    rt.amcl(0.1, 0.0, x, y, h, 1e-4, 0.0, 1e-4)
    assert rt.map_fix(r.ident).why, "taken before it moved, delivered after"
    rt.amcl(0.1, 0.1, x, y, h, 1e-4, 0.0, 1e-4)
    assert not rt.map_fix(r.ident).why


# ---- what the 2026-12-22 review of the AGV-1 port found ---------------------------------------------------

def test_a_reset_between_trips_keeps_the_map():
    w = hook(trip_world(5.0))
    w.job.map_blind = blind = object()
    fix, take = w.job.map_fix, w.job.map_take
    w.job.reset()
    assert w.job.map_fix is fix and w.job.map_take is take and w.job.map_blind is blind


def test_a_latched_wrong_branch_goes_on_from_the_map_too():
    """The locator keeps its wrong branch until map_take restarts it."""
    w = hook(trip_world(5.0))
    take = w.job.map_take

    def restart(S, ident, sigma):
        w.wrong = ""
        return take(S, ident, sigma)
    w.job.map_take = restart
    w.wrong = "wrong branch at J-B: ordered right, the pose fits J-B:straight>X"
    w.tick()
    assert w.job.hold_cause == "relocate", w.job.reason
    by_hand(w, w.S, lose=False)
    w.press_start()
    w.drive(0.2)
    assert w.job.state == lj.HOLD and not w.taken and "press Start again" in w.job.reason, w.job.reason
    w.press_start()
    assert w.job.state == lj.ARMED and w.taken, w.job.reason
    assert running(w), w.job.reason
    w.drive(0.5)
    assert w.job.state == lj.RUNNING, w.job.reason


def test_attach_once_reached_stays_reached_when_put_back_before_it():
    w = trip_world(1.0)
    parked_at(w, "ATT")
    w.job.tape.reseat(w.at("ATT") - 3.0)
    assert w.job.tape.attach_reached()


def test_home_is_no_fresh_start_once_a_zone_was_given_back():
    _m, _g, t, r = _route()
    for done, kind in ((False, "go"), (True, "end")):
        c = mp.choose(mp.Fix(places=((r.S_start, 0.0),), sure=True), r, t, reached=False, back=False,
                      zones=[{"done": done, "S_in": 6.0, "S_out": 9.0, "zone": "CLUSTER"}])
        assert c.kind == kind, c
