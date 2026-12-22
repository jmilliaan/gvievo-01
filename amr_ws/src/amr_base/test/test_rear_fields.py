"""amr_base.rear_fields: the rear software field and the hitch angle estimate. Synthetic scans, no ROS."""

import ast
import json
import math
import pathlib

import numpy as np
import pytest

from amr_base import rear_fields as rf

HERE = pathlib.Path(rf.__file__).resolve().parent
PATH = HERE.parent / "config" / "rear_scan_fields.json"
D = json.loads(PATH.read_text())
F = rf.Fields.load(str(PATH))
INC = math.radians(1 / 6)
A0 = math.radians(-105.0)
N = 1261
CX = -0.3229  # scan centre, AGV frame


def empty():
    return np.full(N, np.inf)


def _put(r, i, d):
    if 0 <= i < N:
        r[i] = min(r[i], d)


def target(r, agv_deg, dist, width=0.07):
    """A flat target facing the scanner: agv_deg 90 = left, 180 = straight back."""
    ros = math.radians(agv_deg - 180.0)
    half = math.atan2(width / 2, dist)
    for i in range(N):
        if abs(A0 + i * INC - ros) <= half:
            _put(r, i, dist)
    return r


def disc(r, x, y, rad):
    """A circle in the AGV frame, as the scanner sees it."""
    dx, dy = x - CX, y
    dist, bearing = math.hypot(dx, dy), math.atan2(dy, dx) - math.pi
    for i in range(N):
        off = math.remainder(A0 + i * INC - bearing, 2 * math.pi)
        s = dist * math.sin(off)
        if abs(off) < math.pi / 2 and abs(s) < rad:
            _put(r, i, dist * math.cos(off) - math.sqrt(rad * rad - s * s))
    return r


def make(case=rf.TURNING, **kw):
    m = rf.RearFields(F, rf.Params(**kw))
    t = 0.0
    m.odom(t, 0.4, 0.0)
    if case == rf.STRAIGHT:
        while m.case != rf.STRAIGHT:
            t += 0.02
            m.odom(t, 0.4, 0.0)
            assert t < 60
    return m, t


def feed(m, t, r, n=20, v=0.4, w=0.0, auto=True):
    for _ in range(n):
        t += 0.06
        m.odom(t, v, w)
        m.scan(t, r, A0, INC, 0.1)
    return m.read(t, auto), t


# ---- the study file -------------------------------------------------------------------------------


def test_the_study_file_gives_the_documented_geometry():
    assert F.first_deg == pytest.approx(-14.8333) and F.last_deg == pytest.approx(194.8333)
    assert (F.enter_deg, F.hard_leave_deg) == (3.0, 5.0)
    assert F.trolley_m == pytest.approx((2.05, 2.285), abs=0.01)
    assert float(F.radius_m(rf.TURNING, 90.0)) == pytest.approx(0.2371)
    assert float(F.radius_m(rf.STRAIGHT, 0.0)) == 3.0


@pytest.mark.parametrize("leave", [3.0, 5.1])
def test_a_leave_angle_outside_the_study_is_refused(leave):
    with pytest.raises(ValueError, match="leave angle"):
        rf.RearFields(F, rf.Params(leave_deg=leave))


def test_a_field_with_missing_beams_is_refused():
    d = json.loads(PATH.read_text())
    d["fields"]["turning"]["radius_mm_by_beam"]["values"].pop()
    with pytest.raises(ValueError, match="turning"):
        rf.Fields(d)


# ---- evaluation -----------------------------------------------------------------------------------


@pytest.mark.parametrize("agv_deg", [80.0, 90.0, 270.0, 280.0])
def test_a_leg_just_inside_the_side_lobe_is_seen_on_its_side(agv_deg):
    m, t = make(rf.STRAIGHT)
    got, t = feed(m, t, target(empty(), agv_deg, 2.9))
    assert got.occupied and got.warning and got.case == rf.STRAIGHT
    assert got.nearest_agv_deg == pytest.approx(agv_deg, abs=1.0) and got.nearest_m == pytest.approx(2.9)
    m, t = make(rf.STRAIGHT)
    assert not feed(m, t, target(empty(), agv_deg, 3.05))[0].occupied


def test_the_turning_field_ignores_what_only_the_straight_field_covers():
    r = target(empty(), 90.0, 1.5)
    m, t = make(rf.TURNING)
    assert not feed(m, t, r, n=5)[0].occupied
    m, t = make(rf.STRAIGHT)
    assert feed(m, t, r)[0].occupied


def test_debounce_needs_neighbours_and_scans_and_a_clear_time():
    m, t = make(rf.STRAIGHT)
    r = empty()
    r[600:604] = 0.3  # four beams: below min_beams
    got, t = feed(m, t, r)
    assert not got.occupied and got.beams == 4
    hit = target(empty(), 90.0, 1.0)
    got, t = feed(m, t, hit, n=1)
    assert not got.occupied
    got, t = feed(m, t, hit, n=1)
    assert got.occupied
    got, t = feed(m, t, empty(), n=5)  # 0.3 s
    assert got.occupied
    assert not feed(m, t, empty(), n=6)[0].occupied


# ---- never clear without good data ----------------------------------------------------------------


def test_no_stale_or_narrow_data_reads_occupied():
    m, _ = make()
    got = m.read(0.0, True)
    assert got.occupied and not got.data_ok and not got.warning and got.detail
    got, t = feed(m, 0.0, empty())
    assert got.data_ok and not got.occupied
    got = m.read(t + 0.2, True)
    assert got.occupied and not got.data_ok
    # back again: the full clear time first
    got, t = feed(m, t + 0.2, empty(), n=2)
    assert got.data_ok and got.occupied and not got.warning, "nothing was seen"
    assert not feed(m, t, empty())[0].occupied
    m.scan(t + 0.06, np.full(1152, np.inf), math.radians(-96.17), INC, 0.1)  # the old +/-95 deg window
    got = m.read(t + 0.06, True)
    assert got.occupied and not got.data_ok and "cover" in got.detail


@pytest.mark.parametrize("bad", [math.nan, 0.0, 0.05])
def test_beams_without_a_valid_distance_are_not_clear(bad):
    m, t = make()
    r = empty()
    r[600:620] = bad
    got, _ = feed(m, t, r)
    assert got.occupied and got.data_ok and math.isnan(got.nearest_m)


def test_the_operator_is_told_only_in_auto_and_moving():
    hit = target(empty(), 180.0, 0.2)
    m, t = make()
    assert feed(m, t, hit)[0].warning
    m, t = make()
    assert not feed(m, t, hit, auto=False)[0].warning
    m, t = make()
    got, _ = feed(m, t, hit, v=0.0)
    assert got.occupied and not got.warning


# ---- the trolley's own wheels ---------------------------------------------------------------------


def _trolley_scan(kind, phi_deg):
    """The swivel wheels' swept circles and the fixed wheels of a trolley turned about the hook pivot."""
    r, px, a = empty(), F.pivot_x_m, math.radians(-phi_deg)  # trolley heading = AGV heading - phi
    for w in D["trolley_1_reference"]["types"][kind]["wheels_agv_frame"]:
        if w["shape"] == "circle":
            c, rad = w["centre_xy_mm"], w["radius_mm"] / 1000
        else:
            c, rad = np.mean(w["corners_xy_mm"], axis=0), 0.075
        x, y = c[0] / 1000 - px, c[1] / 1000
        disc(r, px + x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a), rad)
    return r


@pytest.mark.parametrize("kind", sorted(D["trolley_1_reference"]["types"]))
def test_no_trolley_sees_its_own_wheels_in_the_field_it_gets(kind):
    m, t = make(rf.STRAIGHT)
    for phi in (-5.0, -2.5, 0.0, 2.5, 5.0):
        got, t = feed(m, t, _trolley_scan(kind, phi), n=12)
        assert got.case == rf.STRAIGHT and got.beams == 0, phi
    m, t = make(rf.TURNING)
    for phi in (-84.0, -56.0, -30.0, 0.0, 30.0, 56.0, 84.0):
        got, t = feed(m, t, _trolley_scan(kind, phi), n=2)
        assert got.case == rf.TURNING and got.beams == 0, phi


# ---- the hitch angle ------------------------------------------------------------------------------


def test_positive_is_a_left_turn():
    m, t = make(rf.STRAIGHT)
    for _ in range(100):
        t += 0.02
        m.odom(t, 0.4, 0.3)
    assert m.hitch.lo > 0 and m.case == rf.TURNING


@pytest.mark.parametrize("length", [2.05, 2.15, 2.285])
@pytest.mark.parametrize("phi0", [-80.0, 0.0, 80.0])
def test_the_true_angle_stays_inside_the_bounds_and_straight_is_never_wrong(length, phi0):
    """A simulated trailer through straights, tight curves both ways and a reverse."""
    m = rf.RearFields(F, rf.Params())
    phi, t, dt, seen = math.radians(phi0), 0.0, 0.02, set()
    m.odom(t, 0.45, 0.0)
    legs = [(0.45, 0.0, 25), (0.4, 0.2, 5), (0.45, 0.0, 25), (0.4, -0.2, 6), (0.45, 0.0, 25),
            (-0.1, 0.02, 5), (0.45, 0.0, 25), (0.0, 0.0, 3), (0.45, 0.0, 2)]
    for v, w, secs in legs:
        for _ in range(int(secs / dt)):
            t += dt
            phi += dt * (w - (v * math.sin(phi) + F.pivot_x_m * w * math.cos(phi)) / length)
            m.odom(t, v, w)
            assert m.hitch.lo - 1e-3 <= phi <= m.hitch.hi + 1e-3
            seen.add(m.case)
            if m.case == rf.STRAIGHT:
                assert abs(math.degrees(phi)) <= 5.0
    assert seen == {rf.TURNING, rf.STRAIGHT}


def test_hysteresis_keeps_the_case_between_the_two_angles():
    m, _ = make(rf.STRAIGHT)
    for deg, want in ((3.9, rf.STRAIGHT), (4.0, rf.TURNING), (3.1, rf.TURNING), (3.0, rf.STRAIGHT)):
        m.hitch.lo = m.hitch.hi = math.radians(deg) * (1 - 1e-9)
        if deg == 4.0:
            m.hitch.lo = m.hitch.hi = math.radians(4.001)
        m._select()
        assert m.case == want, deg


def test_the_angle_is_unknown_after_a_stop_a_gap_or_bad_odometry():
    m, t = make(rf.STRAIGHT)
    for _ in range(200):  # 4 s: still known
        t += 0.02
        m.odom(t, 0.0, 0.0)
    assert m.case == rf.STRAIGHT
    for _ in range(60):
        t += 0.02
        m.odom(t, 0.0, 0.0)
    assert m.case == rf.TURNING and m.hitch.worst_deg() == pytest.approx(84.8)
    m, t = make(rf.STRAIGHT)
    m.odom(t + 0.5, 0.4, 0.0)
    assert m.case == rf.TURNING
    m, t = make(rf.STRAIGHT)
    m.odom(t + 0.02, math.nan, 0.0)
    assert m.case == rf.TURNING
    m, t = make(rf.STRAIGHT)
    assert m.read(t + 0.5, True).case == rf.TURNING


# ---- no motion authority --------------------------------------------------------------------------


def test_the_node_only_reports_and_nothing_that_moves_listens():
    tree = ast.parse((HERE / "rear_field_node.py").read_text())
    calls = [c for c in ast.walk(tree) if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)]
    assert not [c for c in calls if c.func.attr in ("create_client", "create_service")]
    pubs = {c.args[1].value for c in calls if c.func.attr == "create_publisher"}
    assert pubs == {"/amr/rear/field", "/amr/events"}
    src = HERE.parent.parent
    readers = {p.name for p in src.glob("*/*/*.py")
               if "test" not in p.parts and "/amr/rear/field" in p.read_text()}
    assert readers == {"rear_field_node.py", "adapter.py", "blackbox.py"}
