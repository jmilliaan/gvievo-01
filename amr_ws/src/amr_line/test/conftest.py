"""Import paths for the amr_line tests, once (lean plan D27): the repo root (agv_core), the
packages they test against from source (amr_line, amr_sim, amr_base) and this directory
(harness, site_fixture, shared test modules). Same insert order the files used to repeat."""

import os
import sys

# The reference profile on either PC (manuals/agv-02-plan.md R4): before any agv_core import, as
# vehicle.sh exports AGV_PROFILE=agv-02 on unit 2 and these tests pin agv-01's values.
os.environ["AGV_PROFILE"] = "agv-01"

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
SRC = os.path.join(ROOT, "amr_ws", "src")
for _p in (ROOT, os.path.join(SRC, "amr_line"), os.path.join(SRC, "amr_sim"),
           os.path.join(SRC, "amr_base"), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)


# The start limit and the speed-up ramp (owner, 2026-11-29) change when a run reaches its cruise.
# The suites written before them pin cruise speeds, ramps and golden tick counts from the moment
# of Start, so they run with both off (start_limit_s 0, the speed-up ramp = the slow-down ramp):
# what they test is unchanged. test_start_limit.py (marker `profile_ramps`) tests them as profiled.
import pytest  # noqa: E402


def pytest_configure(config):
    config.addinivalue_line("markers", "profile_ramps: run with the profile's start limit and speed-up ramp")


@pytest.fixture(autouse=True)
def _legacy_ramps(request, monkeypatch):
    if request.node.get_closest_marker("profile_ramps"):
        yield
        return
    from agv_core import config as vehicle  # noqa: PLC0415
    from amr_line import runtime  # noqa: PLC0415
    same = {"START_LIMIT_S": 0.0, "RAMP_UP_ACCEL_RPM_S": vehicle.RAMP_ACCEL_RPM_S,
            "RAMP_UP_JERK_RPM_S2": vehicle.RAMP_JERK_RPM_S2, "HIGH_RAMP_UP_S": vehicle.HIGH_RAMP_S}
    for name, value in same.items():
        monkeypatch.setattr(vehicle, name, value)
        if name != "START_LIMIT_S" and name in vars(runtime):
            monkeypatch.setattr(runtime, name, value)
    yield
