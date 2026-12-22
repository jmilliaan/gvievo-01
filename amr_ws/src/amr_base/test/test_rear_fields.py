"""The rear study fields and the hitch-angle range (amr_base.rear_fields, 2026-12-22)."""
import json
import math

import numpy as np
import pytest

from amr_base import rear_fields as rf

F = rf.Fields.load()
A_MIN, A_INC, N = math.radians(-105.5), math.radians(1 / 6), 1267
SICK = np.degrees(A_MIN) + 90.0 + np.arange(N) / 6


def scan(*targets, far=20.0):
    """Ranges, open floor plus (sick_from_deg, sick_to_deg, range_m) targets."""
    r = np.full(N, far)
    for a, b, d in targets:
        r[(SICK >= a) & (SICK <= b)] = d
    r[0] += scan.n * 1e-6  # a real scan never repeats
    scan.n += 1
    return r


scan.n = 0


def feed(x, n=3, t=0.0, targets=()):
    for k in range(n):
        x.scan(t + 0.06 * k, scan(*targets), A_MIN, A_INC, 0.1)
    return x.tick(t + 0.06 * (n - 1))


def fields(straight=False):
    x = rf.RearFields(F, 4, 2)
    if straight:
        x.hitch.lo = x.hitch.hi = 0.0
        x._odom_t, x.fast = math.inf, True  # odometry is not what these tests are about
    return x


def pick(x):
    """The field for the angle range as it stands."""
    x._odom_t, x.fast = math.inf, True
    x.tick(0.0)


def test_the_file_is_the_study_and_the_lengths_are_plausible():
    assert (F.enter, F.leave) == (3.0, 4.0)
    assert 2.0 < F.length[0] < F.length[1] < 2.35 and F.pivot == pytest.approx(0.0415)
    assert F.radius[rf.TURNING][1].max() == 0.6


def test_the_straight_field_ends_0_7_m_to_each_side_and_is_the_study_s_inside_that():
    """The owner's cut, 2026-12-22."""
    with open(rf.PATH) as fh:
        study = np.array(json.load(fh)["optional_fields"]["straight_trimmed"]["radius_mm_by_beam"]["values"]) / 1000
    start, radii = F.radius[rf.STRAIGHT]
    side = radii * np.cos(np.radians(-47.5 + (start + np.arange(len(radii))) / 6))
    assert side.max() == pytest.approx(0.7) and side.min() == pytest.approx(-0.7)
    whole = np.abs(side) < 0.7 - 1e-9
    assert whole.any() and np.array_equal(radii[whole], study[whole]) and np.all(radii <= study)
    for d, want in ((0.65, True), (0.75, False)):
        for a in (0.0, 180.0):
            assert feed(fields(straight=True), targets=[(a - 2, a + 2, d)])[0] is want


@pytest.mark.parametrize("breakage", [
    lambda d: d.update(version="2.0"),
    lambda d: d["units"].update(length="m"),
    lambda d: d["fields"]["turning"]["radius_mm_by_beam"]["values"].pop(),
    lambda d: d["fields"]["turning"]["radius_mm_by_beam"]["values"].__setitem__(5, 0.0),
])
def test_a_damaged_file_is_refused(breakage):
    with open(rf.PATH) as fh:
        doc = json.load(fh)
    breakage(doc)
    with pytest.raises(ValueError):
        rf.Fields(doc)


def test_start_up_is_the_turning_field_and_occupied_until_scans_prove_it_clear():
    x = fields()
    assert x.field == rf.TURNING and x.tick(0.0) == (True, False, "no scan yet")
    assert feed(x, n=1)[:2] == (True, False) and feed(x, n=2, t=0.1) == (False, True, "")


def test_left_and_right_come_out_on_the_right_side():
    """Acceptance 1. SICK 0 deg = AGV left, 180 = right, 90 = straight back."""
    for a, bearing in ((0.0, 90.0), (180.0, -90.0), (90.0, 180.0)):
        x = fields(straight=True)
        assert feed(x, targets=[(a - 2, a + 2, 0.25)])[0]
        got = x.active
        assert abs(abs(got.bearing) - abs(bearing)) < 3.0 and (got.bearing * bearing > 0 or abs(bearing) == 180.0)
        assert got.nearest == pytest.approx(0.25)


@pytest.mark.parametrize("field", [rf.STRAIGHT, rf.TURNING])
def test_a_70_mm_leg_just_inside_and_just_outside(field):
    """Acceptance 4, on every tenth of the field."""
    start, radii = F.radius[field]
    for k in range(60, len(radii) - 60, 120):
        d = -47.5 + (start + k) / 6
        for off, want in ((-0.03, True), (0.03, False)):
            # the leg is square to the beam; the border there may slope, so use its local extreme
            half = math.degrees(0.035 / radii[k])
            near = radii[max(0, k - int(half * 6) - 1):k + int(half * 6) + 2]
            r = (near.min() if want else near.max()) + off
            x = fields(straight=field == rf.STRAIGHT)
            assert feed(x, targets=[(d - half, d + half, r)])[0] is want, (field, d, r)


def test_few_beams_or_one_scan_is_not_occupied():
    x = fields()
    feed(x)
    assert not feed(x, n=3, t=1.0, targets=[(89.9, 90.4, 0.2)])[0], "3 beams"
    assert not feed(x, n=1, t=1.2, targets=[(80, 100, 0.2)])[0], "1 scan"
    assert feed(x, n=1, t=1.26, targets=[(80, 100, 0.2)])[0]


def test_no_stale_frozen_or_partial_data_is_never_clear():
    """Acceptance 5: cable unplugged = occupied."""
    x = fields()
    assert not feed(x, t=0.0)[0]
    assert x.tick(0.12 + rf.STALE_S + 0.01) == (True, False, "the rear scan is stale")
    assert feed(x, n=1, t=1.0)[:2] == (True, False), "one scan after a gap: no data yet, not a detection"
    assert feed(x, n=1, t=1.06) == (False, True, "")
    same = scan()
    for k in range(12):
        x.scan(2.0 + 0.06 * k, same, A_MIN, A_INC, 0.1)
    assert x.tick(2.66) == (True, False, "the scan content is frozen")
    x = fields()
    x.scan(0.0, scan()[60:-60], A_MIN + 60 * A_INC, A_INC, 0.1)
    assert x.tick(0.0)[:2] == (True, False) and "does not cover" in x.tick(0.0)[2]
    assert feed(fields(), targets=[(80, 100, float("nan"))])[0], "unmeasured beams"
    assert feed(fields(), targets=[(80, 100, 0.0)])[0], "below the minimum"
    assert not feed(fields(), targets=[(80, 100, float("inf"))])[0], "inf is nothing there"


# ---- the hitch range -------------------------------------------------------------------------------

def drive(h, legs, phi=0.0, length=2.2, dt=0.02, t=0.0, check=True, wheel=1.0):
    """The true trolley beside the range. legs: (v, w, seconds). wheel: odometry's scale error."""
    for v, w, secs in legs:
        for _ in range(round(secs / dt)):
            t += dt
            h.odom(t, v * wheel, w)
            for _ in range(4):
                phi += (w - (v * math.sin(phi) + F.pivot * w * math.cos(phi)) / length) * dt / 4
            phi = max(-F.stop, min(F.stop, phi))
            if check:
                assert h.lo - 2e-3 <= phi <= h.hi + 2e-3, (t, h.lo, phi, h.hi)
    return phi, t


@pytest.mark.parametrize("length", F.length)
@pytest.mark.parametrize("phi0", [-1.4, 0.0, 1.4])
@pytest.mark.parametrize("wheel", [0.995, 1.005])
def test_the_true_angle_is_always_inside_the_range(length, phi0, wheel):
    h = rf.HitchBound(F.stop, F.pivot, F.length)
    legs = [(0.0, 0.0, 0.1), (0.45, 0.0, 30), (0.3, 0.2, 7.85), (0.45, 0.0, 30), (0.3, -0.2, 7.85),
            (0.45, 0.0, 12), (0.0, 0.0, 5), (-0.1, 0.0, 5), (0.45, 0.1, 5), (0.0, 0.5, 6.28), (0.45, 0.0, 30)]
    drive(h, legs, phi0, length, wheel=wheel)
    assert h.max_deg() < 3.0


def test_straight_only_after_enough_travel_and_left_before_5_deg_in_a_curve():
    x = fields()
    h = x.hitch
    _, t = drive(h, [(0.45, 0.0, 15)])
    pick(x)
    assert x.field == rf.TURNING, "6.8 m is not enough"
    phi, t = drive(h, [(0.45, 0.0, 15)], t=t)
    pick(x)
    assert x.field == rf.STRAIGHT, h.max_deg()
    while x.field == rf.STRAIGHT:
        phi, t = drive(h, [(0.45, 0.3, 0.02)], phi, t=t)
        pick(x)
        assert abs(math.degrees(phi)) < 5.0
    # 3..5 deg keeps the case it has
    h.lo = h.hi = math.radians(3.9)
    pick(x)
    assert x.field == rf.TURNING
    h.lo = h.hi = math.radians(2.9)
    pick(x)
    h.lo = h.hi = math.radians(3.9)
    pick(x)
    assert x.field == rf.STRAIGHT


def test_silent_odometry_forgets_the_angle_on_the_node_s_clock():
    """AGV-1's review: the range was only dropped when the next sample arrived."""
    x = fields()
    x.odom(0.0, 0.0, 0.85, 0.0)
    x.hitch.lo = x.hitch.hi = 0.0
    x.tick(rf.ODOM_GAP_S - 0.01)
    assert x.field == rf.STRAIGHT
    x.odom(0.2, 0.0, 0.85, 0.0)  # the same stamp again: a frozen publisher is silence too
    x.tick(rf.ODOM_GAP_S + 0.01)
    assert x.field == rf.TURNING and x.hitch.max_deg() == pytest.approx(84.8)


def test_a_long_stop_or_an_odometry_gap_forgets_the_angle():
    h = rf.HitchBound(F.stop, F.pivot, F.length)
    _, t = drive(h, [(0.45, 0.0, 40), (0.0, 0.0, rf.FORGET_S - 1)])
    assert h.max_deg() < 3.0
    drive(h, [(0.0, 0.0, 2.0)], t=t)
    assert h.max_deg() == pytest.approx(84.8)
    _, t = drive(h, [(0.45, 0.0, 40)], t=t + 0.02)
    h.odom(t + 1.0, 0.45, 0.0)
    assert h.max_deg() == pytest.approx(84.8)
    h.odom(t + 1.02, float("nan"), 0.0)
    assert h.max_deg() == pytest.approx(84.8)


def test_a_person_in_the_side_lobe_stays_seen_when_braking_changes_the_field():
    """AGV-1's review: the turning field reads clear with the person still there. Braking for them is enough."""
    x = fields()
    x.odom(0.0, 0.0, 0.85, 0.0)
    x.hitch.lo = x.hitch.hi = 0.0
    v, seen = 0.85, []
    for k in range(1, 100):
        t = 0.06 * k
        x.odom(t, t, v, 0.0)
        x.scan(t, scan((-5, 5, 0.6)), A_MIN, A_INC, 0.1)
        x.tick(t)
        seen.append((x.field, x.active.occupied, x.read[rf.STRAIGHT].occupied))
        v = max(0.0, v - 0.03) if x.read[rf.STRAIGHT].occupied else v
    assert (rf.STRAIGHT, True, True) in seen
    assert seen[-1] == (rf.TURNING, False, True)


def test_the_straight_field_needs_straight_and_high_speed():
    """Owner, 2026-12-22. AGV-2: normal 0.50, normal+ 0.65, high 0.85 m/s; AGV-1 high 0.90."""
    def field(v, deg, was=rf.TURNING):
        x = fields()
        x.odom(0.0, 0.0, 0.85 if was == rf.STRAIGHT else 0.0, 0.0)
        x.hitch.lo = x.hitch.hi = 0.0
        x.tick(0.0)
        assert x.field == was
        x.odom(0.02, 0.02, v, 0.0)
        x.hitch.lo = x.hitch.hi = math.radians(deg)
        x.tick(0.02)
        return x.field

    assert field(0.82, 0.0) == field(0.85, 2.9) == field(0.90, 0.0) == rf.STRAIGHT
    assert field(0.50, 0.0) == field(0.66, 0.0) == field(0.74, 0.0) == rf.TURNING, "straight but slow"
    assert field(0.85, 3.5) == field(0.85, 20.0) == rf.TURNING, "fast but not straight"
    assert field(0.72, 0.0, was=rf.STRAIGHT) == rf.STRAIGHT, "no flicker around 0.75"
    assert field(0.66, 0.0, was=rf.STRAIGHT) == field(0.85, 4.1, was=rf.STRAIGHT) == rf.TURNING
    assert field(float("nan"), 0.0, was=rf.STRAIGHT) == field(-0.85, 0.0) == rf.TURNING


# ---- the trolleys' own wheels, from the study file --------------------------------------------------

with open(rf.PATH) as _fh:
    TYPES = json.load(_fh)["trolley_1_reference"]["types"]


def wheel_scan(kind, phi_deg):
    """What the scanner sees of trolley 1's wheels at phi: turned by -phi about the hook pivot."""
    p = -math.radians(phi_deg)
    c, s = math.cos(p), math.sin(p)

    def turn(x, y):
        x -= F.pivot * 1000
        return F.pivot * 1000 + x * c - y * s + 322.9, x * s + y * c  # from the scan centre, AGV axes

    a = np.radians(SICK + 90.0)
    dx, dy = np.cos(a), np.sin(a)
    r = np.full(N, 20000.0)
    for w in TYPES[kind]["wheels_agv_frame"]:
        if w["shape"] == "circle":
            x, y = turn(*w["centre_xy_mm"])
            along, off = x * dx + y * dy, x * dy - y * dx
            hit = (along > 0) & (np.abs(off) < w["radius_mm"])
            d = along - np.sqrt(np.maximum(w["radius_mm"] ** 2 - off ** 2, 0.0))
            r = np.where(hit, np.minimum(r, d), r)
        else:
            pts = [turn(*q) for q in w["corners_xy_mm"]]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
                ex, ey = x2 - x1, y2 - y1
                den = dx * ey - dy * ex
                with np.errstate(divide="ignore", invalid="ignore"):
                    d, u = (x1 * ey - y1 * ex) / den, (x1 * dy - y1 * dx) / den
                r = np.where((d > 0) & (u >= 0) & (u <= 1), np.minimum(r, d), r)
    return r / 1000.0


def wheels_occupy(kind, phi):
    x = fields()
    r = wheel_scan(kind, phi)
    for k in range(3):
        r[0] += 1e-6
        x.scan(0.06 * k, r, A_MIN, A_INC, 0.1)
    return {f: v.occupied for f, v in x.read.items()}


@pytest.mark.parametrize("kind", sorted(TYPES))
def test_no_trolley_wheel_in_its_field_over_the_whole_angle_range(kind):
    """Acceptance 2 and 3, on the study's geometry."""
    assert wheel_scan(kind, 0.0).min() < 1.5, "the wheels are in view"
    for phi in np.arange(-84.0, 84.1, 1.0):
        busy = wheels_occupy(kind, phi)
        assert not busy[rf.TURNING], phi
        assert abs(phi) > 5.0 or not busy[rf.STRAIGHT], phi


def test_a_wheel_can_rest_in_the_straight_field_past_its_limit():
    """Why a rear_field hold needs a way out (amr_line.job REAR_STUCK_S)."""
    assert any(wheels_occupy(k, p)[rf.STRAIGHT] for k in TYPES for p in (10.0, 20.0, 30.0))
