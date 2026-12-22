"""The machine operator's trip view (manuals/home-hmi-plan.md, 2026-12-10): what the Home page shows
at a machine, and when it must not show it. alarms.trip_view decides; home.html draws."""

import pytest

from amr_web import alarms as view

from test_operator_ux import app_for, merged

MODE = {"mode_name": "LINE", "fault_code": "", "reason": "", "base_ready": True, "generation": 1}
PANEL = {"valid": True, "mode_auto": True, "age_s": 0.05}


def st(line=None, **over):
    ln = {"state_name": "HOLD", "hold_cause": "station", "code": "", "message": "at R3-14: press Start to go on",
          "age_s": 0.2, "trip_machines": "BTU2 BTU1", "serve_machines": "BTU1", "serve_work": "swap",
          "serve_stopped": True, "serve_uturn": ""}
    ln.update(line or {})
    s = merged(mode=MODE, panel=PANEL, line=ln)
    s.update(over)
    return s


def shown(line=None, hold=1.0, **over):
    s = st(line, **over)
    rows = view.standing(s)
    return view.trip_view(s, rows, view.home_tile(s, rows), hold)


def test_a_swap_names_the_machine_and_how_to_go_on():
    v = shown()
    assert v["big"] == ["BTU 1"] and v["title"] == "TUKAR TROLI" and v["press"] and not v["uturn"]
    assert v["steps"][0] == "Lepas troli kosong." and v["steps"][1] == "Pasang troli penuh."
    assert "TEKAN & TAHAN" in v["steps"][-1] and "1 detik" in v["steps"][-1]
    assert v["trip"] == ["BTU 2", "BTU 1"] and v["active"] == ["BTU 1"]


def test_the_text_follows_the_profiles_start_hold():
    assert "detik" not in shown(hold=0.0)["steps"][-1]
    assert "0.5 detik" in shown(hold=0.5)["steps"][-1]
    short = shown(hold=0.3)["steps"][-1]
    assert "TEKAN & TAHAN START (hijau) sebentar" in short and "detik" not in short


def test_facing_machines_are_both_named():
    v = shown({"trip_machines": "BTU24 BTU15", "serve_machines": "BTU24 BTU15"})
    assert v["big"] == ["BTU 24", "BTU 15"] and "KEDUA" in v["title"]


@pytest.mark.parametrize("turn", ["cw", "ccw"])
def test_a_release_before_the_u_turn_is_not_the_ordinary_stop(turn):
    v = shown({"serve_machines": "STU9", "trip_machines": "STU9", "serve_work": "release", "serve_uturn": turn})
    assert v["uturn"] == turn and v["caution"] and "BERPUTAR" in v["title"]
    assert "SEMUA" in v["steps"][0] and "mundur" in v["steps"][1]


def test_a_pairs_first_release_takes_one_trolley_and_does_not_turn():
    v = shown({"serve_machines": "MRU1", "trip_machines": "MRU1 MRU3", "serve_work": "release"})
    assert not v["uturn"] and not v["caution"] and "SATU" in v["title"]


def test_take():
    assert shown({"serve_machines": "STU9", "serve_work": "take"})["title"] == "AMBIL TROLI PENUH"


def test_attach_counts_the_trips_trolleys():
    v = shown({"serve_machines": "", "serve_work": "attach"})
    assert v["big"] == ["PASANG 2 TROLI"] and "BTU 2 dan BTU 1" in v["title"]


@pytest.mark.parametrize("name,turn,kind", [("RUNNING", "", "driving"), ("RUNNING", "cw", "turning"),
                                            ("ARMED", "", "leaving"), ("ARMED", "ccw", "turning")])
def test_on_the_move(name, turn, kind):
    v = shown({"state_name": name, "hold_cause": "", "serve_stopped": name == "ARMED", "serve_uturn": turn})
    assert v["kind"] == kind and v["uturn"] == turn and not v["press"]


@pytest.mark.parametrize("cause", ["field", "traffic"])
def test_a_hold_that_ends_by_itself_never_asks_for_start(cause):
    v = shown({"hold_cause": cause, "serve_stopped": False, "auto_resume": True})
    assert not v["press"] and "jalan sendiri" in v["note"]


@pytest.mark.parametrize("cause", ["payload", "trolley", "position", "off_tape", "drives", "estop", "chain",
                                   "manual", "panel", "relocate", "never heard of it"])
def test_every_other_hold_keeps_the_tile(cause):
    assert shown({"hold_cause": cause}) is None


def test_an_emergency_a_fault_and_a_stale_state_keep_the_tile():
    assert shown(emergency={"state": 1, "estop_ok": False, "since_s": 1.0}) is None
    assert shown({"state_name": "FAULT"}) is None
    assert shown({"age_s": 9.0}) is None
    assert shown(mode=dict(MODE, mode_name="FAULT", fault_code="X")) is None
    assert shown(panel=dict(PANEL, valid=False)) is None


def test_an_amr_interfaces_not_rebuilt_keeps_the_tile():
    s = st()
    for k in [k for k in s["line"] if k.startswith(("serve_", "trip_"))]:
        del s["line"][k]
    rows = view.standing(s)
    assert view.trip_view(s, rows, view.home_tile(s, rows)) is None


def test_the_selector_at_manual_is_said():
    assert "AUTO" in shown(panel=dict(PANEL, mode_auto=False))["selector"]


HOME = {"state_name": "DONE", "hold_cause": "", "trip_machines": "", "serve_machines": "", "serve_work": "home",
        "at_home": True, "loc_health": "HEALTHY"}


@pytest.mark.parametrize("name", ["IDLE", "DONE"])
@pytest.mark.parametrize("auto", [True, False])
def test_home_says_the_trolleys_are_not_confirmed_and_to_hold_start(name, auto):
    s = st(dict(HOME, state_name=name), panel=dict(PANEL, mode_auto=auto))
    t = view.home_tile(s, view.standing(s), {"show": True, "loc": "ok"}, 1.0)
    assert t["kind"] == "confirm" and t["level"] == view.TILE_WARN and t["press"] == ["start"]
    assert "1 detik" in t["steps"][-1]["text"] and "SEMUA troli" in t["steps"][0]["text"]
    assert "1 detik" in t["press_text"]
    assert view.trip_view(s, [], t, 1.0) is None, "the home operator keeps the ordinary page"


@pytest.mark.parametrize("over", [{"serve_stopped": False}, {"serve_work": ""}, {"age_s": 9.0}])
def test_home_confirmed_is_ready_again(over):
    s = st(dict(HOME, **over))
    assert view.home_tile(s, view.standing(s), {"show": True, "loc": "ok"}, 1.0)["kind"] == "ready"


def test_home_not_localized_comes_first():
    s = st(HOME)
    for loc, kind in (("lost", "lost"), ("checking", "checking")):
        pos = {"show": True, "loc": loc, "status": "x"}
        assert view.home_tile(s, view.standing(s), pos, 1.0)["kind"] == kind


def test_the_api_and_the_page_carry_it(tmp_path):
    client, _ = app_for(st(), tmp_path)
    d = client.get("/api/alarms").get_json()
    assert d["trip"]["big"] == ["BTU 1"]
    html = client.get("/home").get_data(as_text=True)
    assert 'id="trip-view"' in html and 'data-dir="cw"' in html and 'data-dir="ccw"' in html
    idle, _ = app_for(merged(), tmp_path)
    assert idle.get("/api/alarms").get_json()["trip"] is None


def test_a_rear_stop_says_where_to_look_and_that_it_goes_on_by_itself():
    run = {"state_name": "RUNNING", "hold_cause": "", "serve_stopped": False}
    mux = {"source": "line", "warning_level": 3, "reason": "seen"}
    ok = {"occupied": True, "data_ok": True, "detail": "", "field": "straight"}
    v = shown(run, mux=mux, rear_field=ok, rear_check="stop")
    assert v["kind"] == "field" and "belakang" in v["title"] and "jalan sendiri" in v["note"] and not v["press"]
    v = shown(run, mux=mux, rear_field=dict(ok, data_ok=False), rear_check="stop")
    assert "Tidak ada data" in v["title"]
    assert shown(run, mux=dict(mux, warning_level=0), rear_field=ok, rear_check="stop")["kind"] == "driving"
