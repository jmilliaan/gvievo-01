"""The doubled-tape guards (2026-12-17, AGV-2, BTU4 on ROW3: the MLS read one tape as two tracks ~21 mm
apart from HOME on; J-N's LEFT was never taken, stood through J-S and turned the AGV left there, towards
STU). site_run: DOUBLE_TRACK_M holds a trip on a doubled tape away from junctions; CHAIN_HEAD_LATE_M stops
a chain whose first order is still standing at its node, before the next fork. Driven on the C-BTU teach
lap's J-N / J-S readings (test_site_chain)."""
import pytest
from agv_core import config as vehicle
from test_site_chain import READINGS, route, sensor, site

from amr_line import branch, site_run
from amr_line import tape_locator as tl
from amr_line import trip as tripmod

STEP_M = 0.008
GHOST_MM = 21


def ghosted(o, nlcp, tracks):
    """What AGV-2's MLS read on 17 Dec: every single track doubled 21 mm to its right."""
    if nlcp == branch.SINGLE_NLCP and len(tracks) == 1:
        return 3, [tracks[0], tracks[0] + GHOST_MM]
    return nlcp, tracks


def lap(o):
    """The lap's own reading at offset o from J-N's fork (one centred track outside it)."""
    k = max((i for i, r in enumerate(READINGS) if r[0] <= o), default=None)
    if k is None or o > READINGS[-1][0] + STEP_M:
        return 2, [0]
    return READINGS[k][1], list(READINGS[k][2])


class Run:
    def __init__(self, reading, start=4.0):
        self.m = site()
        self.r = route(self.m)
        self.run = site_run.SiteRun(self.m, tripmod.Trip(self.m, "B", ["B1"]), self.r, tl.Params())
        self.run.depart(0.0)
        self.jn = next(e for e in self.r.events if e.get("then"))
        self.js = next(e for e in self.r.events if e.get("after"))
        self.reading = reading
        self.S = self.jn["S_fork"] - start
        self.followed = 0.0

    @property
    def o(self):
        return self.S - self.jn["S_fork"]

    def step(self):
        """One 20 ms tick; returns the hold request or the fault, else None."""
        run = self.run
        nlcp, tracks = self.reading(self.o)
        run.locate({"route": self.r.ident, "started": True, "S": self.S, "sigma": 0.015, "lost": ""}, 0.0)
        run.advance(STEP_M)
        run.scan(0.0, True, None)
        if run.fault is not None:
            return ("fault", run.fault)
        choice, _high = run.steer(sensor(tracks, nlcp), self.followed)
        pick = branch.select_track(sensor(tracks, nlcp)["tracks"], choice, vehicle.BRANCH_POSITIVE_IS_LEFT,
                                   self.followed)
        if pick is not None:
            self.followed = pick["pos_mm"]
        self.S += STEP_M
        if run.fault is not None:
            return ("fault", run.fault)
        if run.hold_req is not None:
            req, run.hold_req = run.hold_req, None      # the job takes it; a Start resumes the run
            return req
        return None

    def until(self, o_end):
        while self.o < o_end:
            out = self.step()
            if out is not None:
                return out
        return None


# -- guard 1: a doubled tape away from every junction holds -----------------------------------------------
def test_a_doubled_tape_holds_within_a_metre_and_well_before_j_n():
    w = Run(lambda o: ghosted(o, *lap(o)), start=4.0)
    out = w.until(2.0)
    assert out is not None and out[0] == "double_track", out
    assert w.o < -3.0 + 0.05, "about 1 m after it began, 3 m before J-N's fork"
    assert "double" in out[1]


def test_after_the_stop_a_start_on_a_still_doubled_tape_stops_again_at_once():
    w = Run(lambda o: ghosted(o, *lap(o)), start=4.0)
    assert w.until(2.0)[0] == "double_track"
    at = w.o
    out = w.until(2.0)
    assert out is not None and out[0] == "double_track" and w.o - at < 0.05, (out, w.o - at)


def test_one_clean_track_for_half_a_metre_clears_it_and_the_lap_goes_through():
    fixed_at = []

    def reading(o):
        if not fixed_at:
            return ghosted(o, *lap(o))
        return lap(o)

    w = Run(reading, start=4.0)
    assert w.until(2.0)[0] == "double_track"
    fixed_at.append(w.o)                    # the sensor reset: one track again
    out = w.until(2.2)
    assert out is None and w.run.fault is None, out
    assert any("one track again" in d[2] for d in w.run.decisions)


def test_a_tape_read_a_few_mm_split_does_not_hold():
    """Worn or patched tape: ~6-9 mm apart for a metre on good trips (ROW3 S 38.3-38.9)."""
    def reading(o):
        nlcp, tracks = lap(o)
        if -3.5 <= o <= -2.0 and nlcp == branch.SINGLE_NLCP:
            return 6, [tracks[0] - 3, tracks[0] + 5]
        return nlcp, tracks

    w = Run(reading, start=4.0)
    assert w.until(2.2) is None and w.run.fault is None


def test_the_real_lap_through_j_n_j_s_never_holds():
    w = Run(lap, start=4.0)
    assert w.until(2.2) is None and w.run.fault is None


@pytest.mark.parametrize("o0", [-0.45, 0.2])
def test_two_tracks_inside_a_junction_stretch_alone_do_not_hold(o0):
    """At a junction two tracks are the junction: only the chain and ForkWatch judge there."""
    def reading(o):
        nlcp, tracks = lap(o)
        if o0 <= o <= o0 + 0.3 and nlcp == branch.SINGLE_NLCP:
            return 6, [tracks[0], tracks[0] + GHOST_MM]
        return nlcp, tracks

    w = Run(reading, start=4.0)
    out = w.until(2.2)
    assert out is None or out[0] != "double_track", out


# -- guard 2: the chain's first order still standing at its node stops before the next fork --------------
def test_the_17_dec_reading_with_guard_1_off_stops_before_j_s_opens(monkeypatch):
    monkeypatch.setattr(site_run, "DOUBLE_TRACK_M", 1e9)
    w = Run(lambda o: ghosted(o, *lap(o)), start=4.0)
    out = w.until(2.2)
    assert out is not None and out[0] == "fault" and "not taken by its node" in out[1], out
    assert w.S <= w.jn["S_node"] + site_run.CHAIN_HEAD_LATE_M + 2 * STEP_M
    assert w.S < w.js["S_fork"], "decided before J-S's fork: a ~0.12 m stop ends about at it"
    assert w.run.branch.ladder.intent() != branch.STRAIGHT, "J-N's LEFT was never taken"


def test_a_late_but_real_take_of_j_n_is_not_stopped():
    """Good trips took J-N up to 0.05 m past its node (S 28.03, node 27.98)."""
    w = Run(lap, start=4.0)
    assert w.until(2.2) is None and w.run.fault is None
    assert site_run.CHAIN_HEAD_LATE_M >= 0.08


def test_the_double_track_hold_names_the_sensor_polarity():
    w = Run(lambda o: ghosted(o, *lap(o)), start=4.0)
    real = w.run.steer
    w.run.steer = lambda s, f, held=False: real({**s, "polarity": "south"}, f, held=held)
    out = w.until(2.0)
    assert out[0] == "double_track" and "(sensor polarity south)" in out[1], out
