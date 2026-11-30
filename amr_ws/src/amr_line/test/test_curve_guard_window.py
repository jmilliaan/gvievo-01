"""The curve guard's window and limit (owner, 2026-11-30).

C-LOOP laps lost HIGH on straight tape: the vehicle weaves out of the S-bend before Speed2 and the
weave read 0.25-0.38 1/m for a few centimetres. agv-01 now trips at curve_guard_kappa 0.4 held
over curve_guard_window_m 0.3 m. The map's speed areas keep their own straight-tape limit
(area_curve_kappa 0.25), so no zone moved. No ROS: runs on the dev box.
"""
from agv_core import config as vehicle

from amr_line import speed_zone, tape_run


def _guard():
    return speed_zone.CurveGuard(vehicle.CURVE_GUARD_KAPPA, vehicle.CURVE_GUARD_E_MM,
                                 window_m=vehicle.CURVE_GUARD_WINDOW_M)


def _drive(g, kappa, metres, v=0.7, step=0.014):
    trip, done = None, 0.0
    while done < metres and trip is None:
        trip = g.update(True, kappa * v, v, 0.0, step)
        done += step
    return trip, done


def test_agv01_values():
    assert (vehicle.CURVE_GUARD_KAPPA, vehicle.CURVE_GUARD_WINDOW_M, vehicle.AREA_CURVE_KAPPA) == (0.4, 0.3, 0.25)


def test_a_weave_peak_shorter_than_the_window_never_trips():
    g = _guard()
    for _ in range(5):                   # five weave peaks of 0.2 m at 0.5 1/m, straight between
        assert _drive(g, 0.5, 0.2)[0] is None
        assert _drive(g, 0.0, 0.5)[0] is None


def test_the_old_trips_are_under_the_limit():
    """The 2026-11-30 laps tripped at 0.25-0.38 1/m: under 0.4 for any distance."""
    assert _drive(_guard(), 0.38, 3.0)[0] is None


def test_a_real_corner_trips_after_the_window():
    trip, done = _drive(_guard(), 0.5, 2.0)
    assert trip and "curvature" in trip
    assert vehicle.CURVE_GUARD_WINDOW_M - 0.02 <= done <= vehicle.CURVE_GUARD_WINDOW_M + 0.03


def test_the_run_uses_the_profile_window():
    run = tape_run.TapeRun(None)
    assert run.guard.window_m == vehicle.CURVE_GUARD_WINDOW_M
    assert run.guard.kappa_trip == vehicle.CURVE_GUARD_KAPPA
