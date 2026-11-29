"""The start limit and the softer speed-up ramp (owner, 2026-11-29).

Start limit: for autopilot.start_limit_s after every entry into RUNNING (a Start, every resume -
after a safety stop too -, a field auto-resume, a departure) the line ceiling is at most
start_limit_mps; then the area's own ceiling applies. start_limit_s 0 turns it off. MANUAL is not
the job's and is not limited.

Speed-up ramp: speeding up uses ramp_up_accel_rpm_s / ramp_up_jerk_rpm_s2 and spreads NORMAL ->
HIGH over high_ramp_up_s; slowing down keeps ramp_accel_rpm_s / ramp_jerk_rpm_s2 / high_ramp_s,
so no stop gets longer. No ROS: runs on the dev box.
"""
import pytest
from agv_core import config as vehicle
from test_line_authority import inputs, make, run

from amr_line import autopilot, runtime
from amr_line import job as lj

runtime.load_from_profile()
pytestmark = pytest.mark.profile_ramps
DT = 0.02
CAP = vehicle.START_LIMIT_MPS * vehicle.RPM_PER_MPS


def drive(job, t0, seconds, **over):
    """Tick for `seconds`; returns [(now, v_base)]."""
    out = []
    for k in range(int(round(seconds / DT))):
        now = t0 + k * DT
        job.tick(inputs(now=now, **over))
        out.append((now, job.diag.get("v_base", 0.0) if job.state == lj.RUNNING else None))
    return out


def test_a_start_is_held_at_the_start_limit_for_start_limit_s_then_speeds_up():
    assert vehicle.START_LIMIT_S > 0, "agv-01 has the start limit on"
    job = run(make(), t=101.0)
    rows = drive(job, 101.02, vehicle.START_LIMIT_S + 4.0)
    inside = [v for t, v in rows if v is not None and t < 101.0 + vehicle.START_LIMIT_S - 0.05]
    after = [v for t, v in rows if v is not None and t > 101.0 + vehicle.START_LIMIT_S + 2.5]
    assert inside and max(inside) <= CAP + 1e-6, f"over the limit: {max(inside):.0f} > {CAP:.0f}"
    assert max(inside) > 0.95 * CAP, "it does reach the limit speed"
    assert after and max(after) > CAP + 100.0, "after the limit the normal ceiling applies"


def test_the_limit_starts_again_on_a_field_auto_resume():
    job = run(make(), t=101.0)
    drive(job, 101.02, vehicle.START_LIMIT_S + 4.0)
    assert job.diag["v_base"] > CAP + 100.0
    t = 101.02 + vehicle.START_LIMIT_S + 4.0
    job.tick(inputs(now=t, field_clear=False))
    assert job.state == lj.HOLD and job.hold_cause == "field"
    k = 1
    while job.state != lj.RUNNING and k < 400:            # resumes by itself once clear 2 s
        job.tick(inputs(now=t + k * DT))
        k += 1
    assert job.state == lj.RUNNING, job.reason
    t_run = t + k * DT
    rows = drive(job, t_run, vehicle.START_LIMIT_S - 0.2)
    assert max(v for _t, v in rows if v is not None) <= CAP + 1e-6
    assert job.start_limit_left(t_run) > vehicle.START_LIMIT_S - 0.1


def test_start_limit_s_zero_turns_it_off(monkeypatch):
    monkeypatch.setattr(vehicle, "START_LIMIT_S", 0.0)
    job = run(make(), t=101.0)
    rows = drive(job, 101.02, 3.0)
    assert max(v for _t, v in rows if v is not None) > CAP + 100.0
    assert job.start_limit_left(104.0) == 0.0


def test_leaving_running_ends_the_limit():
    job = run(make(), t=101.0)
    drive(job, 101.02, 1.0)
    assert job.start_limit_left(102.0) > 0.0
    job.clear()
    job.tick(inputs(now=102.1))
    assert job.start_limit_left(102.1) == 0.0


# ---- the speed-up ramp --------------------------------------------------------------------

def _profile(start_rpm, target_rpm, rate_limit=None):
    f = autopilot.LineFollower()
    f._v_rpm, f._a_rpm_s = start_rpm, 0.0
    v = [start_rpm]
    for _ in range(int(15.0 / DT)):
        v.append(f._ramp(target_rpm, DT, rate_limit=rate_limit))
        if v[-1] == target_rpm and f._a_rpm_s == 0.0:
            break
    a = [(v[k] - v[k - 1]) / DT for k in range(1, len(v))]
    return v, a


def test_speeding_up_uses_the_speed_up_ramp():
    v, a = _profile(0.0, vehicle.AUTO_RPM)
    assert v[-1] == vehicle.AUTO_RPM
    assert max(a) <= vehicle.RAMP_UP_ACCEL_RPM_S + 1e-6
    worst = max(abs(a[k] - a[k - 1]) for k in range(1, len(a)))
    assert worst <= 1.2 * vehicle.RAMP_UP_JERK_RPM_S2 * DT


def test_slowing_down_keeps_the_profile_ramp():
    if vehicle.RAMP_UP_ACCEL_RPM_S >= vehicle.RAMP_ACCEL_RPM_S:
        pytest.skip("this profile has one ramp for both directions")
    v, a = _profile(vehicle.AUTO_RPM, 0.0)
    assert v[-1] == 0.0
    assert min(a) < -vehicle.RAMP_UP_ACCEL_RPM_S, "slowing down is not held to the speed-up rate"
    assert min(a) >= -vehicle.RAMP_ACCEL_RPM_S - 1e-6


def test_normal_to_high_is_spread_over_high_ramp_up_s():
    change = (vehicle.AUTO_HIGH_RPM - vehicle.AUTO_RPM) / vehicle.HIGH_RAMP_S
    up = change * vehicle.HIGH_RAMP_S / vehicle.HIGH_RAMP_UP_S
    v, a = _profile(vehicle.AUTO_RPM, vehicle.AUTO_HIGH_RPM, rate_limit=change)
    assert max(a) <= up + 1e-6
    v, a = _profile(vehicle.AUTO_HIGH_RPM, vehicle.AUTO_RPM, rate_limit=change)
    assert min(a) < -up, "HIGH -> NORMAL keeps high_ramp_s"
