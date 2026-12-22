"""Station call plan 11.3: trolley detection and the rear case gate. Synthetic scans, no ROS."""

import ast
import math
import pathlib

import pytest

from amr_base import trolley_detect as td

P = td.Params(
    roi_x_min_m=0.1,
    roi_x_max_m=1.2,
    roi_half_width_m=0.4,
    present_points=20,
    absent_points=5,
    present_s=0.5,
    absent_s=1.0,
    stale_s=0.3,
    max_invalid_ratio=0.5,
)
N, A0, DA = 721, -math.pi / 2, math.pi / 720
RMIN, RMAX = 0.05, 40.0


def scan(boxes=(), invalid=False):
    """Ranges to the first of a list of rectangles (x0, x1, half width), else nothing there."""
    out = []
    for k in range(N):
        a = A0 + k * DA
        c, s = math.cos(a), math.sin(a)
        r = math.inf
        for x0, x1, hw in boxes:
            if c > 1e-6 and abs(x0 / c * s) <= hw and x0 <= x1:
                r = min(r, x0 / c)
        out.append(float("nan") if invalid else r)
    return out


TROLLEY = [(0.5, 1.0, 0.3)]
OUTSIDE = [(2.0, 3.0, 2.0)]


def feed(d, t0, seconds, ranges, step=0.05):
    t = t0
    while t < t0 + seconds:
        d.scan(t, ranges, A0, DA, RMIN, RMAX)
        t += step
    return t


def test_starts_unknown():
    d = td.TrolleyDetect(P)
    assert d.tick(0.0) == td.UNKNOWN


def test_present_needs_the_debounce():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 0.4, scan(TROLLEY))
    assert d.tick(t) == td.UNKNOWN
    t = feed(d, t, 0.2, scan(TROLLEY))
    assert d.tick(t) == td.PRESENT


def test_absent_needs_the_debounce():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 0.9, scan())
    assert d.tick(t) == td.UNKNOWN
    t = feed(d, t, 0.2, scan())
    assert d.tick(t) == td.ABSENT


def test_one_bad_scan_does_not_flip_it():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan())
    d.scan(t, scan(TROLLEY), A0, DA, RMIN, RMAX)
    t = feed(d, t + 0.05, 0.2, scan())
    assert d.tick(t) == td.ABSENT


def test_between_keeps_the_state_and_resets_the_timer():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 0.6, scan(TROLLEY))
    assert d.state == td.PRESENT
    few = scan(TROLLEY)
    keep = [k for k, r in enumerate(few) if math.isfinite(r)][:10]
    between = [few[k] if k in keep else math.inf for k in range(N)]
    t = feed(d, t, 0.9, scan())  # going absent, not yet
    t = feed(d, t, 0.1, between)  # between: timer resets, state stays
    assert d.state == td.PRESENT
    t = feed(d, t, 0.9, scan())
    assert d.state == td.PRESENT, "the 1 s starts over"
    t = feed(d, t, 0.2, scan())
    assert d.tick(t) == td.ABSENT


def test_a_stale_scan_is_unknown():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan())
    assert d.tick(t) == td.ABSENT
    assert d.tick(t + 0.4) == td.UNKNOWN


@pytest.mark.parametrize("ranges, inc", [([], DA), (None, DA), ([1.0], 0.0)])
def test_a_malformed_scan_is_unknown(ranges, inc):
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan())
    d.scan(t, ranges, A0, inc, RMIN, RMAX)
    assert d.state == td.UNKNOWN


def test_too_many_invalid_beams_is_unknown():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan())
    d.scan(t, scan(invalid=True), A0, DA, RMIN, RMAX)
    assert d.state == td.UNKNOWN and "invalid" in d.detail


def test_a_frozen_scan_is_unknown():
    d = td.TrolleyDetect(P)
    r = scan()
    for n in range(30):
        d.scan(n * 0.05, r, A0, DA, RMIN, RMAX, counter=n)
    assert d.state == td.ABSENT
    for n in range(30, 40):
        d.scan(n * 0.05, r, A0, DA, RMIN, RMAX, counter=30)
    assert d.state == td.UNKNOWN and "frozen" in d.detail


def test_leaving_unknown_needs_a_full_debounce():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan())
    assert d.tick(t + 1.0) == td.UNKNOWN
    t += 1.0
    t = feed(d, t, 0.9, scan())
    assert d.state == td.UNKNOWN
    t = feed(d, t, 0.2, scan())
    assert d.tick(t) == td.ABSENT


def test_points_outside_the_zone_do_not_count():
    d = td.TrolleyDetect(P)
    t = feed(d, 0.0, 1.1, scan(OUTSIDE))
    assert d.tick(t) == td.ABSENT and d.points == 0


@pytest.mark.parametrize(
    "case, proven, status, want",
    [
        ("no_trolley", False, [True], td.FIELD_CLEAR),
        ("other", False, [True], td.FIELD_UNKNOWN),
        ("unknown", False, [True], td.FIELD_UNKNOWN),
        ("proven", True, [True], td.FIELD_CLEAR),
        ("other_with_proven", True, [True], td.FIELD_UNKNOWN),
        ("no_trolley", False, [False], td.FIELD_VIOLATED),
        ("other", False, [False], td.FIELD_VIOLATED),
    ],
)
def test_rear_clear_needs_the_case_gate(case, proven, status, want):
    active = {"no_trolley": 3, "other": 4, "other_with_proven": 4, "unknown": 0, "proven": 0}[case]
    f = td.RearField(0.5, 0, 3 if case != "proven" else -1, proven)
    f.update(0.0, status, active)
    assert f.read(0.1)[0] == want


def test_the_drivers_no_data_case_is_never_the_no_trolley_case():
    assert td.case_of(0, 3) == td.CASE_UNKNOWN and td.case_of(None, 3) == td.CASE_UNKNOWN
    assert td.case_of(3, -1) == td.CASE_UNKNOWN


def test_a_normal_start_is_no_event_but_a_dead_scanner_is():
    """As on AGV-2, 2026-12-22: nothing for 2 s, then scans every 59 ms, tick at 10 Hz."""
    from agv_core import config

    d, told, t, n = td.TrolleyDetect(td.Params.from_profile(config)), [], 0.0, 0
    while t < 5.0:
        t += 0.01
        if t >= 2.0 and int(t / 0.059) != n:
            n = int(t / 0.059)
            d.scan(t, [5.0 + n * 1e-6] * 1152, -1.658, 0.0029, 0.1, 40.0, counter=n)
        if round(t * 100) % 10 == 0:
            d.tick(t)
            told.append(td.silent(d, t))
    assert n and d.state == td.ABSENT and not any(told)
    d.tick(5.0 + d.p.stale_s + 0.1)
    assert td.silent(d, 5.5), "a scan lost after the start counts at once, grace or not"
    dead = td.TrolleyDetect(d.p)
    dead.tick(1.0)
    assert not td.silent(dead, td.START_GRACE_S - 0.1) and td.silent(dead, td.START_GRACE_S)
    dead.scan(1.0, [], 0.0, 0.0, 0.1, 40.0)
    assert td.silent(dead, 1.0), "malformed counts at once"


def test_the_trolley_state_never_selects_a_case():
    """Static: nothing here sets a case, calls a scanner service or publishes an input."""
    here = pathlib.Path(td.__file__).parent
    for name in ("trolley_detect.py", "trolley_node.py"):
        tree = ast.parse((here / name).read_text())
        names = [
            c.func.attr
            for c in ast.walk(tree)
            if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)
        ]
        assert "create_client" not in names, name
        publishers = [
            ast.unparse(c.args[1])
            for c in ast.walk(tree)
            if isinstance(c, ast.Call)
            and isinstance(c.func, ast.Attribute)
            and c.func.attr == "create_publisher"
        ]
        assert set(publishers) <= {"scanner_config.REAR_TOPICS[vehicle_config.REAR_SOURCE]", "'/amr/events'",
                                   "'/amr/rear/field'"}, name
    from agv_core import scanner_config

    assert set(scanner_config.REAR_TOPICS.values()) == {"/amr/rear/trolley", "/amr/rear/trolley_monitor"}


def test_rear_field_is_unknown_when_stale():
    f = td.RearField(0.5, 0, 3, False)
    assert f.read(0.0) == (td.FIELD_UNKNOWN, td.CASE_UNKNOWN)
    f.update(0.0, [True], 3)
    assert f.read(0.4)[0] == td.FIELD_CLEAR
    assert f.read(0.6) == (td.FIELD_UNKNOWN, td.CASE_UNKNOWN)


def test_rear_field_malformed_is_no_evidence():
    f = td.RearField(0.5, 1, 3, False)
    f.update(0.0, [True, True], 3)
    f.update(0.4, [True], 3)
    assert f.read(0.45)[0] == td.FIELD_CLEAR, "the old reading ages out"
    assert f.read(0.6)[0] == td.FIELD_UNKNOWN


def test_an_invalid_rear_path_is_unknown():
    """WP-E2: is_valid[index] False reads FIELD_UNKNOWN at once, whatever status says; a short or
    empty array (trolley_node passes () for a message without one) too. Valid restores it."""
    f = td.RearField(0.5, 1, 3, False)
    f.update(0.0, [True, True], 3, [True, True])
    assert f.read(0.1)[0] == td.FIELD_CLEAR
    f.update(0.2, [True, True], 3, [True, False])
    assert f.read(0.25) == (td.FIELD_UNKNOWN, td.CASE_NO_TROLLEY), "not the old clear: unknown now"
    f.update(0.3, [True, False], 3, [True, False])
    assert f.read(0.35)[0] == td.FIELD_UNKNOWN, "an invalid violation is not a violation either"
    for valid in ((), (True,)):
        f.update(0.4, [True, True], 3, valid)
        assert f.read(0.45)[0] == td.FIELD_UNKNOWN, valid
    f.update(0.5, [True, True], 3, [False, True])  # another path invalid: not this one's business
    assert f.read(0.55)[0] == td.FIELD_CLEAR


def test_the_rear_index_and_polarity_are_the_named_exception_to_scanner_fields():
    """WP-E3: the front index and polarity come from scanner_fields.yaml only. The rear has no
    Safety Designer copy there (no rear role), so its index is the profile's
    rear.field_output_index and its polarity True = clear, by design until the rear fit (P8)."""
    import importlib.util

    root = pathlib.Path(__file__).resolve().parents[2] / "amr_bringup"
    path = root / "amr_bringup" / "scanner_fields.py"
    spec = importlib.util.spec_from_file_location("scanner_fields", path)
    sf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sf)
    assert not any("rear" in role for role in sf.ROLES), "a rear role exists: move the rear index there"
    src = (pathlib.Path(td.__file__).parent / "trolley_node.py").read_text()
    assert "vehicle_config.REAR_FIELD_OUTPUT_INDEX" in src and "scanner_fields" not in src
    f = td.RearField(0.5, 0, 3, False)
    f.update(0.0, [True], 3, [True])
    assert f.read(0.1)[0] == td.FIELD_CLEAR, "rear polarity: True = clear"
