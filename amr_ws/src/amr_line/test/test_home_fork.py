"""The HOME stop measured from the last fork before it (tape_loc.home_fork_anchor, 2026-12-22)."""
from types import SimpleNamespace

import pytest

from amr_line import tape_locator as tl
from amr_line import tape_runtime

FORK, NODE, HOME = 94.1, 94.3, 100.0


class Line:
    """A straight route along x, its last node a fork 5.9 m before HOME."""
    S_start, S_end, label, ident, circuit = 0.0, HOME, "t", "t", "C"

    def __init__(self, order="left", fork=FORK):
        self.nodes = [{"id": "J-SPLIT", "kind": "junction", "order": order, "fork": True,
                       "S": NODE, "S_fork": fork, "sigma": 0.0734, "leg_in": "a", "leg_out": "b"}]

    def point(self, S):
        return S, 0.0, 0.0

    def project(self, x, y, lo, hi, hint=None):
        return min(max(x, lo), hi), y

    def at(self, S):
        return 0, SimpleNamespace(id="a"), S


def world(true_minus_S=0.0, on=True, **route):
    """A runtime whose locator believes S = 93 while the AGV stands at 93 + true_minus_S."""
    p = tl.Params(home_fork_anchor=on, sigma_station_m=0.05)
    rt = tape_runtime.TapeRuntime(None, p, maps_dir=".", state_dir=".", status="off: test")
    rt.route = Line(**route)
    rt.loc = tl.TapeLocator(rt.route, p)
    rt.loc.readiness(True)
    rt.loc.start(93.0, 0.015, 0.0, 0.0)
    rt.ready, rt.ready_t = True, 0.0
    w = SimpleNamespace(rt=rt, t=0.0, travel=0.0, base=93.0 + true_minus_S)
    return w


def drive(w, to, amcl_bias=None, begin=FORK, end=FORK + 0.45):
    """The AGV moves to the true position `to`; two tracks between begin and end."""
    while w.base + w.travel < to - 1e-9:
        w.travel = min(w.travel + 0.01, to - w.base)
        w.t += 0.02
        w.rt.ready_t = w.t
        x = w.base + w.travel
        w.rt.tick(w.t, w.travel, 3 if begin <= x < end else 2, False)
        if amcl_bias is not None and round(w.t / 0.02) % 5 == 0:
            w.rt.amcl(w.t, w.t, x + amcl_bias, 0.0, 0.0, 1e-4, 0.0, 1e-4)
    return w.rt.loc


@pytest.mark.parametrize("error", [0.20, -0.15, 0.0])
def test_the_fork_corrects_s_and_a_biased_amcl_does_not_pull_it_off_again(error):
    loc = drive(world(error), HOME, amcl_bias=-error or 0.08)
    assert loc.anchored == "J-SPLIT"
    assert loc.S == pytest.approx(HOME, abs=0.02), "S is where the AGV is, so the stop is at HOME"
    assert loc.health == tl.HEALTHY and loc.sigma < 0.05


def test_off_or_not_an_ordered_fork_or_too_far_from_home_changes_nothing():
    for w in (world(0.2, on=False), world(0.2, order="merge"), world(0.2, fork=HOME - 12.0)):
        assert not drive(w, HOME, amcl_bias=-0.2).anchored


def test_a_fork_that_began_too_early_is_refused_and_amcl_goes_on():
    w = world(0.0)          # a ghost track: two tracks from long before the fork
    loc = drive(w, 96.0, amcl_bias=0.0, begin=93.3)
    assert not loc.anchored and loc.accepted > 0
    assert any(lv == "warn" and "not used for the HOME stop" in tx for lv, tx in w.rt.drain_events())


def test_an_error_beyond_the_gate_is_refused():
    loc = drive(world(0.6), 96.0)
    assert not loc.anchored


def test_where_the_fork_ends_does_not_matter():
    a = drive(world(0.1), HOME, end=FORK + 0.2).S
    b = drive(world(0.1), HOME, end=FORK + 0.7).S
    assert a == pytest.approx(b, abs=0.011)


def test_driven_past_home_or_restarted_amcl_counts_again():
    loc = drive(world(0.1), HOME + 1.0, amcl_bias=0.0)
    assert not loc.anchored and loc.accepted > 0
    w = world(0.1)
    drive(w, 97.0)
    w.rt._restart(97.0, 0.03)
    assert not w.rt.loc.anchored


def move(w, to, seen=lambda x: True):
    """Either way to the true position `to`, AMCL right; no tape where seen(x) is False."""
    way = 1 if to > w.base + w.travel else -1
    while (to - w.base - w.travel) * way > 1e-9:
        w.travel += 0.01 * way
        w.t += 0.02
        w.rt.ready_t = w.t
        x = w.base + w.travel
        w.rt.tick(w.t, w.travel, (3 if FORK <= x < FORK + 0.45 else 2) if seen(x) else 0, False)
        if round(w.t / 0.02) % 5 == 0:
            w.rt.amcl(w.t, w.t, x, 0.0, 0.0, 1e-4, 0.0, 1e-4)


@pytest.mark.parametrize("into", [0.05, 0.1, 0.2, 0.3, 0.38])
def test_put_on_the_tape_inside_the_fork_it_is_not_where_the_fork_begins(into):
    w = world()
    move(w, HOME, seen=lambda x: x < 93.5 or x >= FORK + into)
    assert not w.rt.loc.anchored
    assert w.rt.loc.S == pytest.approx(HOME, abs=0.02)
    assert any("of single tape before it" in tx for _lv, tx in w.rt.drain_events())


def test_backed_into_the_fork_from_beyond_it_is_not_its_begin_either():
    w = world()
    move(w, 95.0, seen=lambda x: x >= FORK + 0.6)       # onto the tape past the fork
    move(w, FORK + 0.2)
    move(w, HOME)
    assert not w.rt.loc.anchored and w.rt.loc.S == pytest.approx(HOME, abs=0.02)


def test_backed_out_before_the_fork_and_on_again_it_counts():
    w = world(0.1)
    move(w, FORK - 0.6)
    move(w, FORK - 0.9)
    move(w, HOME)
    assert w.rt.loc.anchored and w.rt.loc.S == pytest.approx(HOME, abs=0.02)
