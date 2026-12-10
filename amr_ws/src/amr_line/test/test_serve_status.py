"""The machine operator's view fields (manuals/home-hmi-plan.md) through real trips of the real job."""
import pytest
from site_fixture import graph, site  # noqa: E402
from test_site_run import TripWorld, go_on, one_call, parked_at, spin  # noqa: E402

from amr_line import job as lj  # noqa: E402


def serve(w):
    s = w.job.serve_status()
    return s["serve_machines"], s["serve_work"], s["serve_stopped"], s["serve_uturn"]


def test_one_machine_from_home_to_home():
    w = one_call()
    assert serve(w) == ("", "", False, "")
    w.job.trip_call("M1", w.t)
    w.start()
    w.drive(2.0)
    assert w.job.serve_status()["trip_machines"] == "M1"
    assert serve(w) == ("", "attach", False, "")
    parked_at(w, "ATT")
    assert serve(w) == ("", "attach", True, "")
    go_on(w)
    w.drive(1.0)
    assert serve(w) == ("M1", "release", False, "")
    parked_at(w, "MW-1")
    assert serve(w) == ("M1", "release", True, "cw"), "the next Start leads into the U-turn"
    w.press_start()
    assert w.job.state == lj.ARMED and serve(w) == ("M1", "release", True, "cw")
    assert w.until(lambda: w.job.state == lj.RUNNING, 2.0)
    assert w.until(lambda: w.job.tape.uturn_req is not None, 60.0)
    assert serve(w) == ("M1", "take", False, "cw"), "turning"
    spin(w)
    w.drive(0.5)
    assert serve(w) == ("M1", "take", False, ""), "turned"
    parked_at(w, "ME-1")
    assert serve(w) == ("M1", "take", True, "")
    go_on(w)
    w.drive(1.0)
    assert serve(w) == ("", "home", False, "")
    assert w.until(lambda: w.job.state == lj.DONE, 200.0)
    assert serve(w) == ("", "", False, ""), "calling off: HOME is confirmed on the web"


@pytest.mark.parametrize("direction", ["cw", "ccw"])
def test_a_pair_turns_only_after_its_second_release_and_the_way_its_point_says(direction):
    m = site(uturn_points={"UT-M1": {"direction": "cw"}, "UT-M2": {"direction": direction}})
    w = TripWorld(m, graph(m))
    w.job.trip_call("M1", w.t)
    w.job.trip_call("M2", w.t + 1)
    w.start()
    parked_at(w, "ATT")
    go_on(w)
    parked_at(w, "MW-1")
    assert serve(w) == ("M1", "release", True, "")
    go_on(w)
    parked_at(w, "MW-2")
    assert serve(w) == ("M2", "release", True, direction)


def test_a_field_stop_on_the_way_still_names_the_next_machine():
    w = one_call()
    w.job.trip_call("M1", w.t)
    w.start()
    parked_at(w, "ATT")
    go_on(w)
    w.drive(1.0)
    w.job._hold("field", "test")
    assert serve(w) == ("M1", "release", False, "")


def test_home_waits_for_the_trolleys_off_start_until_it_comes():
    from test_no_trolley_run import NoTrolleyWorld  # noqa: PLC0415

    m = site(trip_calls=1)
    w = NoTrolleyWorld(m, graph(m), confirm=False)
    w.drive(0.2)
    assert serve(w) == ("", "home", True, "")
    w.confirm_home()
    assert serve(w) == ("", "", False, "")
