"""slow_mps (2026-12-22, AGV-2 J-SPLIT): a junction its circuit item gives a slow_mps is met below the
cruise. On 14-21 Dec the kink pivots there were 18-26 deg at 0.40 m/s, and up to the 75 deg limit at 0.48."""
import copy
import json
import os
from types import SimpleNamespace

import pytest
from agv_core import config as vehicle  # noqa: E402
from agv_core import mission as missions  # noqa: E402
from site_fixture import DOC  # noqa: E402

from amr_line import site_run  # noqa: E402
from amr_line import tape_locator as tl  # noqa: E402

CRUISE_MPS, SLOW_MPS = 0.45, 0.4
CRUISE, SLOW = CRUISE_MPS * vehicle.RPM_PER_MPS, SLOW_MPS * vehicle.RPM_PER_MPS
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
NODE = {"id": "J-X", "kind": "junction", "order": "left", "S": 20.4, "S_fork": 20.0, "fork": True,
        "sigma": 0.05, "leg_in": "a", "leg_out": "b"}


def doc_with(item, index=3):
    d = copy.deepcopy(DOC)
    d["circuits"]["C-M"][index] = item
    return d


# -- the loader ---------------------------------------------------------------------------------
def test_the_loader_passes_slow_mps_with_the_circuit():
    m = missions.parse_site(doc_with({"junction": "J-B", "order": "right", "slow_mps": 0.3}))
    assert m["CIRCUITS"]["C-M"]["slow"] == {"J-B:right": 0.3}
    assert missions.parse_site(copy.deepcopy(DOC))["CIRCUITS"]["C-M"]["slow"] == {}


@pytest.mark.parametrize("value", [0, -0.1, 0.41, "slow", None])
def test_the_loader_refuses_a_slow_mps_that_is_no_speed_up_to_the_cruise(value):
    with pytest.raises(missions.MissionError, match="slow_mps"):
        missions.parse_site(doc_with({"junction": "J-B", "order": "right", "slow_mps": value}))


def test_the_loader_refuses_slow_mps_with_keep_speed_or_on_an_unlaid_junction():
    with pytest.raises(missions.MissionError, match="one or the other"):
        missions.parse_site(doc_with(
            {"junction": "J-A", "order": "merge", "keep_speed": True, "slow_mps": 0.3}, index=1))
    d = doc_with({"junction": "J-A", "order": "merge", "slow_mps": 0.3}, index=1)
    d["junctions"]["J-A"]["laid"] = False
    with pytest.raises(missions.MissionError, match="not laid"):
        missions.parse_site(d)


def test_agv1_meets_j_split_at_0_40_on_every_circuit():
    with open(os.path.join(REPO, "missions", "site-103-shared-agv1.json")) as fh:
        m = missions.parse_site(json.load(fh))
    assert m["CRUISE_MPS"] == CRUISE_MPS
    for cid, c in m["CIRCUITS"].items():
        assert c["slow"] == {"J-SPLIT:right": SLOW_MPS}, cid


# -- the speed ----------------------------------------------------------------------------------
def run_on(slow=True, zones=()):
    site = {"MISSION_NAME": "t", "HOME": "HOME", "STOP_DISTANCE_M": 0.5, "CRUISE_MPS": CRUISE_MPS,
            "CIRCUITS": {"C-X": {"slow": {"J-X:left": SLOW_MPS} if slow else {}}}}
    route = SimpleNamespace(ident="trip:x", circuit="C-X", events=[], nodes=[dict(NODE)], zones=list(zones),
                            uturn=None, stops=[{"id": "HOME"}, {"id": "HOME"}], notes=[])
    r = site_run.SiteRun(site, SimpleNamespace(describe=lambda: "t"), route, tl.Params())
    r._step_ok = True
    return r


def ceiling_at(r, S, sigma=0.01):
    r.locate({"route": "trip:x", "started": True, "S": S, "sigma": sigma, "lost": ""})
    r._speed()
    return r._ceiling


def test_slow_from_before_the_fork_to_past_the_node_and_the_cruise_elsewhere():
    r = run_on()
    a, b = 20.0 - site_run.SLOW_LEAD_M, 20.4 + site_run.SLOW_PAST_M
    assert ceiling_at(r, 10.0) == pytest.approx(CRUISE)
    for S in (a, 20.0, 20.4, b - 0.01):
        assert ceiling_at(r, S) == pytest.approx(SLOW), S
        assert not r._high and r.speed_tier == "normal"
    assert ceiling_at(r, b) == pytest.approx(CRUISE)


def test_a_doubted_position_still_slows():
    assert ceiling_at(run_on(), 20.0, sigma=0.4) == pytest.approx(SLOW)


def test_without_slow_mps_nothing_changes():
    r = run_on(slow=False)
    for S in (10.0, 19.0, 20.0, 21.0):
        assert ceiling_at(r, S) == pytest.approx(CRUISE), S


def test_from_a_high_zone_it_brakes_at_the_envelope_rate_and_is_slow_in_time():
    r = run_on(zones=[(5.0, 35.0, "Z", "high")])
    assert ceiling_at(r, 10.0) == pytest.approx(vehicle.AUTO_HIGH_RPM)
    last = ceiling_at(r, 14.0)
    for n in range(1, 501):
        S = 14.0 + 0.01 * n
        c = ceiling_at(r, S)
        v = 0.5 * (c + last) * vehicle.MPS_PER_RPM
        assert c <= last + 1e-6
        assert (last - c) / (0.01 / v) <= r.a_rpm_s * 1.05, S       # never harder than the envelope
        last = c
    assert last == pytest.approx(SLOW)


def test_a_slow_area_and_a_slow_junction_together_take_the_lower_speed(monkeypatch):
    """Both methods stay (2026-12-23): neither may lift the other's limit."""
    monkeypatch.setattr(vehicle, "AUTO_SLOW_RPM", 0.3 * vehicle.RPM_PER_MPS)
    r = run_on()
    r.route.slow = [(5.0, 12.0, "BEND"), (19.5, 20.0, "AT-FORK")]
    assert ceiling_at(r, 8.0) == pytest.approx(0.3 * vehicle.RPM_PER_MPS)
    assert ceiling_at(r, 19.8) == pytest.approx(0.3 * vehicle.RPM_PER_MPS)
    assert ceiling_at(r, 20.4) == pytest.approx(SLOW)
