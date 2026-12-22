"""Teach page and API (tracked plan 3, P1): engineer-gated teaching, open At home, the site lists."""

from test_operator_ux import app_for


def test_teach_page_and_site_lists(tmp_path):
    client, _stub = app_for({}, tmp_path)
    assert client.get("/teach").status_code == 200
    from agv_core import config
    site = client.get("/api/line/site").get_json()
    # The profile's tape_loc.site_mission: the straight test today, site-103 later.
    assert site["mission"] == config.TAPE_LOC_SITE_MISSION and not site["error"]
    assert config.TAPE_LOC_SHADOW_CIRCUIT in site["circuits"] and site["stations"]


def test_the_tools_are_in_the_rail_and_the_orders_have_the_column(tmp_path):
    client, _stub = app_for({}, tmp_path)
    page = client.get("/teach").data.decode()
    rail, main = page.split("<main", 1)
    tools = ('id="teach-tools"', 'id="tc-tabs"', 'data-act="pass_start"', 'data-act="mark_role"',
             'id="tc-msg"')
    for needle in tools:
        assert needle in rail and needle not in main, needle
    orders = ('id="gd-left"', 'id="gd-straight"', 'id="gd-right"', 'id="gd-mark"', 'id="gd-uturn"',
              'id="gd-high"')
    for needle in orders:
        assert needle in main and needle not in rail, needle
    assert main.index('data-side="right"') < main.index('data-side="straight"') < main.index('data-side="left"')
    assert main.count("teach-huge") == 2 and page.count('id="log"') == 1


def test_teaching_needs_the_engineer_view(tmp_path):
    client, stub = app_for({}, tmp_path)
    client.post("/api/role", json={"role": "operator"})
    r = client.post("/api/line/teach", json={"action": "pass_start", "arg": "C-MRU"})
    assert r.status_code == 403 and not any(c[0] == "line_teach" for c in stub.calls)
    # At home only sets AMCL's initial pose: open to the operator.
    assert client.post("/api/line/at_home").status_code == 200
    assert ("line_at_home", ()) in stub.calls


def test_the_engineer_teach_call_is_forwarded(tmp_path):
    client, stub = app_for({}, tmp_path)   # engineer is the default view
    r = client.post("/api/line/teach", json={"action": "station", "arg": "MW-1"})
    assert r.status_code == 200 and ("line_teach", ("station", "MW-1")) in stub.calls


def test_the_site_lists_carry_machines_points_and_roles(tmp_path, monkeypatch):
    from agv_core import config
    monkeypatch.setattr(config, "TAPE_LOC_LIVE", False)  # agv-01 runs live since station calling; pinned
    client, _stub = app_for({}, tmp_path)
    site = client.get("/api/line/site").get_json()
    assert site["machines"]["MRU"] == ["MRU1", "MRU2", "MRU3", "MRU4"] and site["trip_calls"] == 1
    assert site["stations"][0] == site["home"] == "HOME-N2" and site["live"] is False
    # UT-MRU4 since 2026-11-11. 2026-12-10: the shared site-103 mission keeps every U-turn point
    # (teaching is on the shared graph), so AGV-2's STU points are listed too.
    assert site["points"][:4] == ["UT-MRU1", "UT-MRU2", "UT-MRU3", "UT-MRU4"]
    page = client.get("/teach").data
    assert b'id="tc-role"' in page and b'data-act="mark_role"' in page


def test_calls_and_confirmations_are_open_to_the_operator_and_checked(tmp_path):
    client, stub = app_for({}, tmp_path)
    client.post("/api/role", json={"role": "operator"})
    # Calls is on Run under the job since 2026-10-29 (one scrolling column, no tabs)
    r = client.get("/calls")
    assert r.status_code == 302 and r.headers["Location"].endswith("/run#calls")
    page = client.get("/run")
    assert page.status_code == 200 and b'data-confirm="confirm_released"' in page.data
    assert b'id="calls"' in page.data and b'id="btn-line-select"' in page.data
    assert b'class="tab' not in page.data and b'href="/calls"' not in page.data
    r = client.post("/api/line/trip", json={"action": "call", "arg": "MRU2"})
    assert r.status_code == 200 and stub.calls[-1] == ("line_trip", ("call", "MRU2"))
    r = client.post("/api/line/trip", json={"action": "confirm_off", "arg": "ignored"})
    assert r.status_code == 200 and stub.calls[-1] == ("line_trip", ("confirm_off", ""))
    n = len(stub.calls)
    for bad in ({"action": "start"}, {"action": "call", "arg": "MRU 2"}, {"action": "call"}, {}):
        assert client.post("/api/line/trip", json=bad).status_code == 422, bad
    assert len(stub.calls) == n     # nothing refused reached the robot


def test_the_site_mission_is_offered_as_a_job_only_when_live(tmp_path, monkeypatch):
    from agv_core import config
    monkeypatch.setattr(config, "TAPE_LOC_LIVE", False)  # the profile's value is agv-01's live true: pinned
    client, _stub = app_for({}, tmp_path)
    assert config.TAPE_LOC_SITE_MISSION not in client.get("/api/line/missions").get_json()["missions"]
    monkeypatch.setattr(config, "TAPE_LOC_LIVE", True)
    data = client.get("/api/line/missions").get_json()
    site_note = data["notes"][config.TAPE_LOC_SITE_MISSION]
    assert config.TAPE_LOC_SITE_MISSION in data["missions"] and "Run → Calls" in site_note


def test_high_speed_areas_are_drawn_by_the_engineer_on_the_teaching_map(tmp_path):
    import json
    import os

    from amr_web import tapegraph_view
    client, _stub = app_for({}, tmp_path)
    sd = client.application.config["STATE_DIR"]
    os.makedirs(sd, exist_ok=True)
    with open(os.path.join(sd, "line_graph.json"), "w") as fh:
        json.dump({"map_id": "m", "map_revision": 2, "graph_revision": None}, fh)
    areas = os.path.join(sd, "teach", "m-rev2", "areas.json")
    assert client.get("/tape-areas").status_code == 200
    sq = [[0, 0], [4, 0], [4, 2], [0, 2]]
    r = client.post("/api/line/areas", json={"id": "H-1", "polygon": sq})
    assert r.status_code == 200 and "H-1 saved on m rev2" in r.get_json()["message"]
    assert json.load(open(areas)) == {"H-1": {"polygon": sq, "kind": "high"}}
    assert tapegraph_view.view(sd, str(tmp_path))["areas"] == [{"id": "H-1", "polygon": sq, "kind": "high"}]
    # NORMAL+ (2026-11-11): a kind; the same id saved again changes it without redrawing
    r = client.post("/api/line/areas", json={"id": "H-1", "polygon": sq, "kind": "plus"})
    assert r.status_code == 200 and "NORMAL+ there" in r.get_json()["message"]
    assert json.load(open(areas)) == {"H-1": {"polygon": sq, "kind": "plus"}}
    assert tapegraph_view.view(sd, str(tmp_path))["areas"][0]["kind"] == "plus"
    r = client.post("/api/line/areas", json={"id": "S-1", "polygon": sq, "kind": "slow"})
    assert r.status_code == 200 and "SLOW there" in r.get_json()["message"]
    assert client.post("/api/line/areas", json={"id": "S-1", "delete": True}).status_code == 200
    for bad_kind in ("turbo", None, 1):
        r = client.post("/api/line/areas", json={"id": "H-1", "polygon": sq, "kind": bad_kind})
        assert r.status_code == 422 and "kind" in r.get_json()["message"], bad_kind
    assert json.load(open(areas))["H-1"]["kind"] == "plus", "a refused kind leaves the file as it was"
    sliver = [[0, 0], [0.1, 0], [0, 0.1]]
    for bad in ({"id": "H 2", "polygon": sq}, {"id": "H-2", "polygon": sq[:2]},
                {"id": "H-2", "polygon": sliver}, {"id": "H-2", "polygon": [[0, "a"]] * 3}):
        assert client.post("/api/line/areas", json=bad).status_code == 422, bad
    assert client.post("/api/line/areas", json={"id": "H-1", "delete": True}).status_code == 200
    assert json.load(open(areas)) == {}
    client.post("/api/role", json={"role": "operator"})
    r = client.post("/api/line/areas", json={"id": "H-1", "polygon": sq})
    assert r.status_code == 403
    assert r.get_json()["message"] == "high-speed areas need the engineer view (PIN)"  # D132: verbatim
    # refused before the body is read: a malformed body gets the role answer, not a 400
    assert client.post("/api/line/areas", data="not json", content_type="application/json").status_code == 403


def test_dynamic_areas_come_from_the_map_revisions_edit_chain(tmp_path):
    """2026-11-11: rev4's dynamic areas (and rev2's A-E through rev3) drawn read-only on the map."""
    import json
    import os

    from amr_web import tapegraph_view
    sq = lambda x: [[x, 0], [x + 1, 0], [x + 1, 1], [x, 1]]  # noqa: E731
    revs = {2: (1, [{"op": "dynamic", "polygon": sq(0)}, {"op": "dynamic", "polygon": sq(5)}]),
            3: (2, [{"op": "paint", "value": "free", "polygon": sq(9)}]),
            4: (3, [{"op": "dynamic", "polygon": sq(20)}, {"op": "undynamic", "polygon": sq(5)}])}
    for rev, (parent, ops) in revs.items():
        d = tmp_path / "m" / f"rev{rev}"
        os.makedirs(d)
        (d / "edits.json").write_text(json.dumps({"parent": {"revision": parent}, "ops": ops}))
    got = tapegraph_view.dynamic_areas(str(tmp_path), "m", 4)
    assert got == [{"rev": 2, "polygon": sq(0)}, {"rev": 4, "polygon": sq(20)}]
    assert tapegraph_view.dynamic_areas(str(tmp_path), "m", 9) == [], "no edits: none"
