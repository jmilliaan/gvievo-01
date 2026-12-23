"""Trip recovery (manuals/trip-recovery-plan.md, owner 2026-12-09, D1-D3, R1-R8): a trip under way
survives a Reset, MANUAL, a withdrawn lease, the tape lost and position faults, and goes on from
where it stands after a physical Start (and I am at, where the position is not known). No ROS."""
import pytest
from test_line_authority import inputs, make, run
from test_mission_engine import NO_TAPE
from test_site_run import one_call, parked_at

from amr_line import end_combo
from amr_line import job as lj

ACTIVE = 1


def trip_world(drive_s=1.0):
    w = one_call()
    w.job.trip_call("M1", w.t)
    w.start()
    w.drive(drive_s)
    assert w.job.state == lj.RUNNING and w.job.trip is not None, w.job.reason
    return w


def start_runs(w):
    w.press_start()
    assert w.until(lambda: w.job.state == lj.RUNNING, 2.0), w.job.reason


def to_manual(w):
    w.tick(panel_auto=False)
    return w


# ---- R1 / D1: Reset ----------------------------------------------------------------------------------

def test_reset_while_running_holds_the_trip_and_start_continues_it():
    w = trip_world()
    w.tick(reset_edge=True)
    assert w.job.state == lj.HOLD and w.job.hold_cause == "operator" and w.job.trip is not None
    assert "ABORTED" not in w.job.trip_note
    w.drive(0.5)
    assert w.job.state == lj.HOLD, "never by itself"
    start_runs(w)
    err = parked_at(w, "ATT")
    assert abs(err) < 0.05, "the trip goes on to its next stop"


@pytest.mark.parametrize("hold", [{"drives_fresh": False}, {"field_clear": False}])
def test_reset_in_any_hold_keeps_the_trip(hold):
    w = trip_world()
    w.tick(**hold)
    cause = w.job.hold_cause
    assert w.job.state == lj.HOLD
    w.tick(reset_edge=True, **hold)
    assert w.job.state == lj.HOLD and w.job.hold_cause == cause and w.job.trip is not None


def test_reset_at_a_stop_keeps_the_stop():
    """E-stop while parked at a stop (DI09 bypassed: nothing relabels it), release, Reset: kept."""
    w = trip_world()
    parked_at(w, "ATT")
    w.tick(reset_edge=True)
    assert w.job.hold_cause == "station" and w.job.trip is not None
    start_runs(w)
    assert "ATT" in w.job.trip.served


def test_end_trip_ends_it_and_needs_one():
    w = trip_world()
    ok, msg = w.job.end_trip("test")
    assert ok and w.job.state == lj.IDLE and w.job.trip is None and "ABORTED" in w.job.trip_note, msg
    assert not w.job.end_trip("again")[0]


def test_a_plain_run_still_ends_on_reset():
    job = run(make())
    job.tick(inputs(now=102.0, reset_edge=True))
    assert job.state == lj.IDLE


# ---- R4 / D3: MANUAL -----------------------------------------------------------------------------------

def test_manual_holds_the_trip_and_a_short_jog_resumes_on_start():
    w = to_manual(trip_world())
    assert w.job.state == lj.HOLD and w.job.hold_cause == "manual" and w.job.trip is not None
    w.tick(panel_auto=False, start_edge=True, start_edge_t=w.t)
    assert w.job.state == lj.HOLD, "no Start under MANUAL"
    for _ in range(5):
        w.counts = (w.counts[0] + 30, w.counts[1] + 30)
        w.tick(panel_auto=False)
    w.drive(0.2)                                    # back in AUTO: still held
    assert w.job.state == lj.HOLD and "press Start" in w.job.reason, w.job.reason
    start_runs(w)
    assert w.job.trip is not None


def test_end_trip_works_during_a_manual_spell_also_when_the_position_is_needed():
    w = to_manual(trip_world())
    w.move(2.5)
    w.tick(panel_auto=False)
    ok, msg = w.job.end_trip("test")
    assert ok and w.job.state == lj.IDLE and w.job.trip is None, msg
    w.tick(panel_auto=False)
    assert w.job.state == lj.IDLE


def test_a_long_jog_needs_i_am_at():
    w = to_manual(trip_world())
    w.move(2.5)
    w.tick(panel_auto=False)
    w.drive(0.2)
    w.press_start()
    w.drive(0.5)
    assert w.job.state == lj.HOLD and lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_a_turn_by_hand_needs_i_am_at():
    w = to_manual(trip_world())
    w.yaw = 1.0                                     # rad/s with the wheels moving
    w.drive(1.0, panel_auto=False)
    w.yaw = "counts"
    w.drive(0.2)
    assert lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_a_field_hold_that_went_manual_waits_for_start():
    w = trip_world()
    w.tick(field_clear=False)
    assert w.job.hold_cause == "field"
    w.tick(panel_auto=False)
    assert w.job.hold_cause == "manual" and not w.job.wants_power()
    w.drive(4.0)
    assert w.job.state == lj.HOLD, "a former field hold never resumes by itself after MANUAL"


def test_manual_at_a_stop_keeps_the_stop_and_start_serves_it():
    w = trip_world()
    parked_at(w, "ATT")
    w.tick(panel_auto=False)
    assert w.job.hold_cause == "station"
    w.drive(0.2)
    start_runs(w)
    assert "ATT" in w.job.trip.served


def test_the_selector_still_ends_a_plain_run():
    job = run(make())
    job.tick(inputs(now=102.0, panel_auto=False))
    assert job.state == lj.FAULT


# ---- R3 / R8: the lease ----------------------------------------------------------------------------------

def test_a_withdrawn_lease_holds_a_trip_until_it_is_back_and_start():
    w = trip_world()
    w.tick(lease_allowed=0)
    assert w.job.state == lj.HOLD and w.job.hold_cause == "authority" and w.job.trip is not None
    w.tick(lease_allowed=0, start_edge=True, start_edge_t=w.t)
    assert w.job.state == lj.HOLD
    w.drive(0.2)
    start_runs(w)


def test_an_estop_with_the_lease_withdrawn_is_an_estop_hold_not_a_fault():
    """R8: with DI09 on the supervisor withholds the lease during an emergency."""
    job = run(make())
    job.tick(inputs(now=102.0, emergency=ACTIVE, lease_allowed=0))
    assert job.state == lj.HOLD and job.hold_cause == "estop"
    job.tick(inputs(now=103.0, emergency=0, lease_allowed=0, torque_off=True))   # NORMAL before the lease
    assert job.state == lj.HOLD and job.hold_cause == "estop"
    job.tick(inputs(now=103.5, lease_allowed=0, reset_edge=True))
    assert job.state == lj.HOLD and job.hold_cause == "estop"


def test_the_lease_withdrawn_before_the_emergency_is_relabelled_estop():
    w = trip_world()
    w.tick(lease_allowed=0)
    assert w.job.hold_cause == "authority"
    w.tick(lease_allowed=0, emergency=ACTIVE)
    assert w.job.hold_cause == "estop"


def test_a_stale_lease_is_debounced_not_a_fault():
    job = run(make())
    job.tick(inputs(now=102.0, authority=None))
    assert job.state == lj.RUNNING
    job.tick(inputs(now=102.6, authority=None))
    assert job.state == lj.HOLD and job.hold_cause == "prereq"


# ---- R3: off the tape -----------------------------------------------------------------------------------

def test_a_trip_off_its_tape_holds_and_goes_on_from_the_tape():
    w = trip_world()
    assert w.until(lambda: w.job.state == lj.HOLD, 3.0, sensor=NO_TAPE), w.job.reason
    assert w.job.hold_cause == "off_tape" and w.job.trip is not None, w.job.reason
    w.tick(sensor=NO_TAPE, start_edge=True, start_edge_t=w.t)
    assert w.job.state == lj.HOLD, "no Start without the tape"
    w.drive(0.2)
    start_runs(w)
    err = parked_at(w, "ATT")
    assert abs(err) < 0.1


# ---- Phase 2: position faults and I am at -----------------------------------------------------------------

def wrong_branch():
    w = trip_world()
    w.wrong = "wrong branch at J-B: ordered right, the pose fits J-B:straight>X"
    w.tick()
    assert w.job.state == lj.HOLD and w.job.hold_cause == "relocate", w.job.reason
    assert w.job.trip is not None
    w.wrong = ""
    return w


def test_a_wrong_branch_holds_for_i_am_at():
    w = wrong_branch()
    w.drive(0.2)
    w.press_start()
    w.drive(0.5)
    assert w.job.state == lj.HOLD and lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_i_am_at_is_refused_unless_manual_still_and_on_the_tape():
    w = wrong_branch()
    w.tick()
    assert "MANUAL" in w.job.relocate_check("ATT")[1]
    w.tick(panel_auto=False)
    w.still = True
    w.tick(panel_auto=False, sensor=NO_TAPE)
    assert "tape" in w.job.relocate_check("ATT")[1]
    w.tick(panel_auto=False)
    assert "not on this trip" in w.job.relocate_check("NOPE")[1]
    ok, why, target = w.job.relocate_check("ATT")
    assert ok and target["S"] == w.at("ATT"), why


def test_i_am_at_a_stop_carries_the_trip_on_and_serves_nothing():
    w = wrong_branch()
    w.still = True
    w.tick(panel_auto=False)
    ok, why, target = w.job.relocate_check("ATT")
    assert ok, why
    w.S = target["S"]                       # the operator stands it there; the locator restarts
    w.job.relocated(target)
    assert w.job.hold_cause == "manual" and not w.job._need_pos
    assert "ATT" not in w.job.trip.served
    w.still = False
    w.drive(0.2)
    start_runs(w)
    parked_at(w, "ATT", 10.0)               # met again where it stands: its Start serves it
    start_runs(w)
    assert "ATT" in w.job.trip.served


def test_relocate_targets_are_unique_and_in_route_order():
    w = trip_world()
    pts = w.job.relocate_targets()
    ids = [p["id"] for p in pts]
    assert len(ids) == len(set(ids)) and "ATT" in ids
    assert [p["S"] for p in pts] == sorted(p["S"] for p in pts)
    assert ids[0] != "HOME" or pts[0]["S"] > w.route.S_start


def test_reseat_past_the_u_turn_is_the_return_leg_and_skips_what_is_behind():
    w = trip_world()
    t = w.job.tape
    u = w.route.uturn
    t.reseat(u["S"] + 1.0)
    assert t.phase == "back"
    assert all(t._next in t._skip or e["S"] >= u["S"] for e in w.route.events[t._next:t._next + 1])
    t.reseat(w.at("ATT") - 0.5)
    assert t.phase == "out"
    nxt = w.route.events[t._next]
    assert nxt["S"] >= w.at("ATT") - 0.5 or nxt["kind"] == "order"


# ---- the panel's End trip -----------------------------------------------------------------------

def test_end_press_fires_once_after_1_2_seconds_of_reset():
    p = end_combo.EndPress()
    assert not p.tick(0.0, True, False, True, True)
    assert not p.tick(1.1, True, False, True, False)
    assert p.tick(1.25, True, False, True, False)
    assert not p.tick(4.0, True, False, True, False), "once per hold"
    assert not p.tick(4.1, True, False, False, False)


@pytest.mark.parametrize("valid, start_held", [(False, False), (True, True)])
def test_end_press_needs_a_valid_panel_and_reset_alone(valid, start_held):
    p = end_combo.EndPress()
    p.tick(0.0, valid, start_held, True, True)
    assert not p.tick(5.0, valid, start_held, True, False)


@pytest.mark.parametrize("reset_first", [True, False])
def test_at_home_never_ends_a_trip_even_with_start_let_go_first(reset_first):
    p = end_combo.EndPress()
    p.tick(0.0, True, not reset_first, True, True)      # Reset goes down
    p.tick(0.5, True, True, True, False)                # Start with it: At home
    p.tick(1.0, True, False, True, False)               # Start up, Reset still down
    assert not p.tick(9.0, True, False, True, False)
    p.tick(9.1, True, False, False, False)
    p.tick(9.2, True, False, True, True)                # a new press counts
    assert p.tick(11.2, True, False, True, False)


def test_a_reset_held_since_before_the_baseline_never_fires():
    p = end_combo.EndPress()
    assert not p.tick(0.0, True, False, True, False)      # held, no edge
    assert not p.tick(10.0, True, False, True, False)


# ---- TapeRuntime.relocate: the AMCL cross-check (store-free) ------------------------------------

def _runtime(ready, pose=None):
    import math

    from site_fixture import AREAS, graph, site

    from amr_line import tape_locator as tl
    from amr_line import tape_runtime as tr
    from amr_line import trip as trip_mod
    from amr_line import trip_route as trr
    m = site(trip_calls=1)
    g = graph(m)
    route = trr.compile_trip(trip_mod.Trip(m, "M", ["M1"]), m, g, areas=AREAS)
    rt = tr.TapeRuntime(m, tl.Params(), maps_dir=".", state_dir=".", selection=None, status="off: test")
    rt.graph, rt.travel, rt.t, rt.ready = g, 0.0, 0.0, ready
    rt.loc = tl.TapeLocator(route, tl.Params(), g)
    rt.loc.start(route.S_start + 3.0, 0.4, 0.0, 0.0)
    rt.loc.wrong_branch = rt.loc.lost = "wrong branch at J-B"
    if pose is not None:
        x, y, h = route.point(pose[0])
        px, py = x + pose[1] * -math.sin(h), y + pose[1] * math.cos(h)
        rt._poses.append((0.0, px, py, h + math.radians(pose[2])))
        rt._pose_travel = 0.0
    return rt, route


def test_relocate_without_amcl_seeds_it_and_keeps_sigma_honest():
    rt, route = _runtime(ready=False)
    S = route.stop("ATT")["S"]
    ok, msg, seed = rt.relocate(S, "ATT", route.ident)
    assert ok and seed is not None and "not checked" in msg, msg
    assert rt.loc.S == S and rt.loc.sigma == rt.p.sigma_junction_m and not rt.loc.wrong_branch


def test_relocate_agreeing_with_amcl_leaves_it_alone():
    rt, route = _runtime(ready=True)
    S0 = route.stop("ATT")["S"]
    rt, route = _runtime(ready=True, pose=(S0 + 0.2, 0.02, 3.0))
    ok, msg, seed = rt.relocate(S0, "ATT", route.ident)
    assert ok and seed is None and "AMCL agrees" in msg, msg


@pytest.mark.parametrize("off, lateral, turn, needle", [(2.0, 0.0, 0.0, "disagrees"),
                                                         (0.0, 0.5, 0.0, "disagrees"),
                                                         (0.0, 0.0, 170.0, "facing")])
def test_relocate_disagreeing_with_amcl_is_refused(off, lateral, turn, needle):
    rt, route = _runtime(ready=True)
    S0 = route.stop("ATT")["S"]
    rt, route = _runtime(ready=True, pose=(S0 + off, lateral, turn))
    before = rt.loc
    ok, msg, _seed = rt.relocate(S0, "ATT", route.ident)
    assert not ok and needle in msg and rt.loc is before, msg


def test_relocate_refuses_another_route():
    rt, route = _runtime(ready=False)
    assert not rt.relocate(route.stop("ATT")["S"], "ATT", "other")[0]


# -- a gap in the encoder counts at the move to MANUAL (2026-12-15..21: six trips lost to it) -------
def gap(w, ticks):
    """The drives power up or down: no valid feedback, so no counts and not known to be still."""
    for _ in range(ticks):
        w.tick(panel_auto=False, counts=None, counts_per_rev=0.0, wheels_still=False)


def test_a_short_gap_standing_still_keeps_the_position():
    w = to_manual(trip_world())
    gap(w, 15)                                      # 0.3 s
    w.drive(0.2, panel_auto=False)
    w.drive(0.2)
    assert lj.NEEDS_POSITION not in w.job.reason, w.job.reason
    start_runs(w)
    assert w.job.trip is not None


@pytest.mark.parametrize("ticks, metres", [(80, 0.0), (5, 0.3), (5, 0.8)])
def test_a_long_gap_or_travel_inside_one_still_needs_i_am_at(ticks, metres):
    """Travel inside a gap may never reach the locator (canopen.WheelPosition drops its baseline)."""
    w = to_manual(trip_world())
    gap(w, ticks)
    w.move(metres)
    w.tick(panel_auto=False)
    w.drive(0.2)
    assert lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_small_travel_adds_up_over_the_gaps_of_a_spell():
    w = to_manual(trip_world())
    for _ in range(4):
        gap(w, 5)
        w.move(0.02)
        w.drive(0.1, panel_auto=False)
    w.drive(0.2)
    assert lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_a_gap_already_open_when_the_selector_moves_is_measured():
    w = trip_world()
    w.tick(counts=None, counts_per_rev=0.0, wheels_still=False)
    gap(w, 1)
    assert w.job._manual is not None and w.job._manual["gap"] is not None
    w.move(0.4)
    w.tick(panel_auto=False)
    w.drive(0.2)
    assert lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_a_gap_over_the_limit_that_ends_standing_still_needs_i_am_at():
    w = to_manual(trip_world())
    gap(w, 5)
    w.t += lj.COUNTS_GAP_S                          # the node stalled inside the gap
    w.tick(panel_auto=False, wheels_still=True)
    w.drive(0.2)
    assert lj.NEEDS_POSITION in w.job.reason, w.job.reason


def test_no_start_while_the_counts_are_missing():
    w = to_manual(trip_world())
    gap(w, 5)
    for k in range(3):
        w.tick(counts=None, counts_per_rev=0.0, wheels_still=False, start_edge=k == 1, start_edge_t=w.t)
    assert w.job.state == lj.HOLD
