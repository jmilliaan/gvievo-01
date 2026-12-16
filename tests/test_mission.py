"""Tape-mission validation (agv_core/mission.py, schema v3 2026-12-16: RFID removed).

Every refusal below is a rule that would otherwise fail SILENTLY on the floor - a
key that is never read produces no error, only a vehicle that does not do what the
file says.
"""
import copy
import json
import os
import tempfile

from helpers import check

from agv_core import mission

# v2.2 (2026-10-09): the zone is a pair of MLS marker codes.
ZONE = {"pair_spacing_m": 0.5, "outer_code": 2, "inner_code": 1}


def base(**over):
    d = copy.deepcopy(mission.EMPTY)
    d["mission_name"] = "t"
    d.update(over)
    return d


def refused(name, doc, needle):
    try:
        mission.parse(doc)
        check(name, False, "accepted")
    except mission.MissionError as e:
        check(name, needle in str(e), str(e)[:80])


def test_empty_and_listing():
    print("\nmission: the built-in empty mission")
    m = mission.parse(mission.EMPTY)
    check("the built-in empty has nothing site-specific",
          set(m) == {"MISSION_NAME", "BRANCH_DEFAULT", "HIGH_ZONE", "MARKER_RUN", "GUIDED"}
          and m["BRANCH_DEFAULT"] == "straight" and m["HIGH_ZONE"] is None, str(sorted(m)))
    m = mission.load("empty")
    check("missions/empty.json is plain line following: no zone, no marker run",
          m["HIGH_ZONE"] is None and m["MARKER_RUN"] is None and m["GUIDED"] is None)
    # 2026-10-08 (operator): always branch left - the site's file, not the built-in fallback.
    check("missions/empty.json branches left at every diverter and merge", m["BRANCH_DEFAULT"] == "left")
    tmp = tempfile.mkdtemp()
    check("without the file, empty is the built-in one",
          mission.load("empty", directory=tmp)["BRANCH_DEFAULT"] == "straight")
    check("empty is always offered", "empty" in mission.list_missions())
    check("line-a went with RFID", "line-a" not in mission.list_missions())
    with open(os.path.join(tmp, "a.json"), "w") as f:
        json.dump(base(mission_name="b"), f)
    try:
        mission.load("a", directory=tmp)
        check("a mission_name that does not match its file is refused", False, "accepted")
    except mission.MissionError as e:
        check("a mission_name that does not match its file is refused", "does not match" in str(e))
    for bad in ("../x", ".hidden", ""):
        try:
            mission.load(bad, directory=tmp)
            check(f"name {bad!r} refused", False, "accepted")
        except mission.MissionError:
            check(f"name {bad!r} refused", True)

    # D77 (2026-10-25): load and load_site read through one reader; the refusals stay theirs.
    with open(os.path.join(tmp, "broken.json"), "w") as f:
        f.write("{not json")
    site = json.load(open(os.path.join(mission.MISSION_DIR, "site-103.json")))
    with open(os.path.join(tmp, "site-x.json"), "w") as f:
        json.dump(site, f)
    for load in (mission.load, mission.load_site):
        for name, needle in (("../x", "not a mission name"), ("nope", "no mission 'nope'"),
                             ("broken", "not valid JSON")):
            try:
                load(name, directory=tmp)
                check(f"{load.__name__}({name!r}) is refused", False, "accepted")
            except mission.MissionError as e:
                check(f"{load.__name__}({name!r}) is refused: {needle}", needle in str(e), str(e)[:60])
    try:
        mission.load("nope", directory=tmp)
    except mission.MissionError as e:
        check("a missing tape mission lists what there is", "; have [" in str(e), str(e)[:80])
    try:
        mission.load_site("site-x", directory=tmp)
        check("a site mission whose name does not match its file is refused", False, "accepted")
    except mission.MissionError as e:
        check("a site mission whose name does not match its file is refused", "does not match" in str(e))


def test_basic_missions():
    print("\nmission: the four basic jobs - plain line following, branch rule x speed rule")
    want = {"empty": ("left", False), "basic-right": ("right", False),
            "basic-high-left": ("left", True), "basic-high-right": ("right", True)}
    for name, (branch, high) in want.items():
        m = mission.load(name)
        z = m["HIGH_ZONE"]
        check(f"{name}: always {branch}, {'HIGH zones' if high else 'NORMAL'}",
              m["BRANCH_DEFAULT"] == branch and m["MARKER_RUN"] is None
              and (z is not None and (z["outer"], z["inner"]) == (2, 1)) == high
              and (z is None) == (not high))
    check("the picker note says the branch and the speed rule",
          mission.summary(mission.load("empty")) == "always branch left · normal speed"
          and mission.summary(mission.load("basic-high-right"))
          == "always branch right · HIGH zones (markers 2→1)")
    check("every tape mission on disk loads under schema v3",
          all(mission.load(n) for n in mission.list_missions()))


def test_refusals():
    print("\nmission: refusals")
    for key, value in (("tags", []), ("branch_latch", []), ("max_tag_gap_m", 5.0)):
        refused(f"the retired {key} is refused by name (removed with RFID)",
                base(**{key: value}), "removed with RFID")
    refused("an old v2 tag table is refused, not half-loaded",
            base(tags=[{"tag": "0010", "action": "stop", "ignore_s": 2, "stop_distance_m": 0.5,
                        "role": "home", "label": "Home"}]), "removed with RFID")
    refused("an unknown key is refused", base(extra=1), "unknown key")
    refused("a missing key is refused", {"mission_name": "t", "branch_default": "left"}, "missing key")
    refused("a branch default other than straight/left/right is refused",
            base(branch_default="up"), "branch_default")
    refused("a v1 route document is refused by name, not half-loaded",
            base(route=[], route_guard={}), "retired v1")


def test_high_zone():
    print("\nmission: high zone (v2.2, MLS marker pair)")
    m = mission.parse(base(high_zone=ZONE))
    z = m["HIGH_ZONE"]
    check("one shared outer and inner marker code", z["outer"] == 2 and z["inner"] == 1)
    check("there is no HIGH distance budget (2026-10-24): HIGH lasts until the exit pair",
          set(z) == {"inner", "outer", "spacing_m", "arm_m"}, str(sorted(z)))
    check("the entry window is the pair spacing plus the marker tolerance", abs(z["arm_m"] - 0.65) < 1e-9)
    refused("the v2.1 high_zone without marker codes is refused",
            base(high_zone={"pair_spacing_m": 0.5}), "outer_code")
    refused("a zone code not laid on the floor is refused",
            base(high_zone=dict(ZONE, inner_code=7)), "not laid on the floor")
    refused("a zone code written as text is refused", base(high_zone=dict(ZONE, outer_code="2")), "integer")
    refused("the same code for outer and inner is refused",
            base(high_zone=dict(ZONE, inner_code=2)), "differ")
    refused("the retired shortest_straight_m is refused by name",
            base(high_zone=dict(ZONE, shortest_straight_m=10.0)), "removed 2026-10-24")
    refused("a pair spacing outside [0.3, 1.0] m is refused",
            base(high_zone=dict(ZONE, pair_spacing_m=0.1)), "pair_spacing_m")


def _site(**over):
    d = json.load(open(os.path.join(mission.MISSION_DIR, "site-103.json")))
    d.update(over)
    return d


def _site_refused(name, mutate, needle):
    d = _site()
    mutate(d)
    try:
        mission.parse_site(d)
    except mission.MissionError as e:
        check(name, needle in str(e), str(e))
    else:
        check(name, False, "accepted!")


def test_site_mission():
    """Schema site-4 (tracked plan 3 section 2.5, plan 4): designed data for tape-graph localization."""
    print("\nmission: missions/site-103.json, the site mission (schema site-4)")
    m = mission.load_site("site-103")
    check("AGV-01's two groups: 4 MRU and 16 BTU machines, one call a trip",
          sorted(m["GROUPS"]) == ["BTU", "MRU"] and len(m["MACHINES"]) == 20 and m["TRIP_CALLS"] == 1)
    # Owner 2026-11-17: the pairs shifted by one - R2-k serves BTU(25-k) and BTU(16-k), BTU17 is alone at
    # R2-8 and BTU16 alone at its own stop R2-0, first on the C-BTU lap.
    btu = m["GROUPS"]["BTU"]["machines"]
    check("facing BTU machines share one stop: BTU24 and BTU15 at R2-1; BTU16 alone at R2-0",
          btu["BTU24"]["swap"] == btu["BTU15"]["swap"] == "R2-1" and btu["BTU16"]["swap"] == "R2-0"
          and [mc for mc, r in btu.items() if r["swap"] == "R2-8"] == ["BTU17"],
          str({mc: r["swap"] for mc, r in btu.items()}))
    legs = [leg["id"] for leg in m["CIRCUITS"]["C-MRU"]["legs"]]
    check("C-MRU has one leg each way between J-ML and the tape end: row 2 joins at J-ML",
          "J-ML:merge>U-MRU" in legs and "U-MRU:pivot>J-ML" in legs, str(legs))
    check("J-ML southbound is an explicit LEFT", "J-ML:left>J-STEM" in legs)
    check("a site mission is not a tag-table job, nor listed as one",
          "site-103" not in mission.list_missions() and "site-103-agv2" not in mission.list_missions()
          and mission.list_site_missions() == ["site-103", "site-103-agv2", "site-103-shared-agv1",
                                             "site-103-shared-agv2", "test-mru-straight"])
    t = mission.load_site("test-mru-straight")
    check("the straight test (plan 3 section 7): one leg, pivot to pivot through the home turnaround",
          [leg["id"] for leg in t["CIRCUITS"]["C-STRAIGHT"]["legs"]] == ["U-MRU:pivot>U-MRU"]
          and t["CIRCUITS"]["C-STRAIGHT"]["home_arrive"][-1] == "T-HOME")
    _site_refused("a junction without an order is refused",
                  lambda d: d["circuits"]["C-MRU"][3].pop("order"), "without an order")
    _site_refused("straight on from the stem of a T is refused",
                  lambda d: d["circuits"]["C-BTU"][6].update(order="straight"), "no straight on")
    _site_refused("a machine in two groups is refused",
                  lambda d: d["groups"]["BTU"]["machines"].update(MRU1={"swap": "R2-1"}), "already in group")
    _site_refused("a release after the U-turn is refused (never pivots with a trolley)",
                  lambda d: d["groups"]["MRU"]["machines"]["MRU1"].update(release="ME-1", take="MW-1"),
                  "never pivots")
    _site_refused("a machine stop not on its group's circuit is refused",
                  lambda d: d["groups"]["MRU"]["machines"]["MRU1"].update(release="R2-1"),
                  "not a machine stop")
    _site_refused("a circuit not starting at home is refused",
                  lambda d: d["circuits"]["C-MRU"].pop(0), "start and end")
    _site_refused("one station on two legs is refused",
                  lambda d: d["circuits"]["C-BTU"].insert(4, {"stop": "MW-1"}), "one station, one place")
    _site_refused("more than two calls a trip is refused", lambda d: d.update(trip_calls=3), "trip_calls")


def _with_points(d):
    d["uturn_points"]["UT-MRU4"] = {"direction": "cw"}
    d["groups"]["MRU"]["machines"]["MRU4"]["uturn"] = "UT-MRU4"


def test_site_mission_positions():
    """Schema site-4 (tracked plan 4 section 2.2): cruise and mid-line U-turn points."""
    print("\nmission: site-4 - U-turn points are named in the mission, placed by teaching")
    d = _site()
    _with_points(d)
    m = mission.parse_site(d)
    plain = mission.load_site("site-103")
    # 2026-11-11: MRU4 too - the line was extended 1 m and MRU4 releases and turns at its edge.
    check("site-103 cruises at 0.4 m/s; MRU1-4 turn at their U-turn points; a "
          "U-turn point is its machine's, on the release leg",
          plain["CRUISE_MPS"] == 0.4
          and sorted(plain["UTURN_POINTS"]) == ["UT-MRU1", "UT-MRU2", "UT-MRU3", "UT-MRU4"]
          and plain["GROUPS"]["MRU"]["machines"]["MRU4"]["uturn"] == "UT-MRU4"
          and m["UTURN_POINTS"]["UT-MRU4"]["machine"] == "MRU4"
          and plain["CIRCUITS"]["C-MRU"]["steers"] == {"J-STEM:merge": "left"}
          and set(m["POINTS"].values()) == {"J-ML:merge>U-MRU"}, str(m["POINTS"]))
    _site_refused("the retired site-3 schema is refused by name", lambda d: d.update(schema="site-3"),
                  "retired")
    _site_refused("a steer on a junction that is not a merge is refused",
                  lambda d: d["circuits"]["C-MRU"][3].update(steer="left"), "steer only on a merge")
    _site_refused("a steer on a crossing is refused",
                  lambda d: d["circuits"]["C-BTU"][5].update(steer="left"), "steer only on a merge")
    check("C-BTU holds the lane through J-N (left) and J-S (right), both legs keep their straight name",
          plain["CIRCUITS"]["C-BTU"]["steers"] == {"J-N:straight": "left", "J-S:straight": "right",
                                                   "J-ML:merge": "right", "J-STEM:merge": "left"}
          and "J-N:straight>J-S" in [leg["id"] for leg in plain["CIRCUITS"]["C-BTU"]["legs"]],
          str(plain["CIRCUITS"]["C-BTU"]["steers"]))
    _site_refused("mission zones are refused by name (areas on the map since 2026-10-25)",
                  lambda d: d.update(zones={}), "areas drawn on the map")
    _site_refused("a cruise above NORMAL is refused", lambda d: d.update(cruise_mps=0.6), "cruise_mps")
    _site_refused("a machine U-turn that is not a uturn_points id is refused",
                  lambda d: d["groups"]["MRU"]["machines"]["MRU2"].update(uturn="UT-X"),
                  "not in uturn_points")
    _site_refused("one U-turn point for two machines is refused",
                  lambda d: (_with_points(d), d["groups"]["MRU"]["machines"]["MRU2"].update(uturn="UT-MRU4")),
                  "one point, one machine")
    # D76/D58 (2026-10-25): every shape checks its slowdowns against 6084h through one helper.
    _site_refused("a site stop shorter than the drives can decelerate is refused",
                  lambda d: d.update(stop_distance_m=0.01), "stop_distance_m: stopping from")
    _site_refused("a site U-turn slowdown shorter than the drives can decelerate is refused",
                  lambda d: [u.update(decel_m=0.01, lead_m=1.5) for u in d["uturns"].values()],
                  "decel_m:")
    _site_refused("a U-turn point no machine uses is refused",
                  lambda d: d["uturn_points"].update({"UT-MRU9": {"direction": "cw"}}), "no machine's uturn")


MARKER_RUN = {"uturn_code": 2, "home_code": 1, "direction": "cw", "approach_mps": 0.1, "decel_m": 0.3,
              "max_approach_m": 2.0, "stop_distance_m": 0.5, "label": "T-HOME"}


def test_marker_run():
    """marker_run (plan 3 section 7.5): code 2 the U-turn, code 1 home."""
    print("\nmission: marker_run, the straight in front of MRU")
    m = mission.load("mru-straight-markers")
    check("the straight's marker run loads: U-turn on code 2 (cw), home on code 1",
          m["MARKER_RUN"]["uturn_code"] == 2 and m["MARKER_RUN"]["home_code"] == 1
          and m["MARKER_RUN"]["direction"] == "cw")
    refused("a marker run with a high zone on its own codes is refused (the codes would mean two things)",
            base(marker_run=MARKER_RUN, high_zone=ZONE), "two things")
    refused("the same code for U-turn and home is refused",
            base(marker_run=dict(MARKER_RUN, home_code=2)), "must differ")
    refused("a marker run code not laid on the floor is refused",
            base(marker_run=dict(MARKER_RUN, home_code=5)), "not laid")
    refused("a marker run block with a missing key is refused",
            base(marker_run={k: v for k, v in MARKER_RUN.items() if k != "label"}), "exactly")
    # 2026-10-23: the read acts only past the junction guard (0.3 m), and the stop still
    # counts from the strip, so a stop that short could not be measured (it also bounds the
    # drives' deceleration, which this check used to cover at 0.05 m).
    refused("a home stop inside the junction guard is refused",
            base(marker_run=dict(MARKER_RUN, stop_distance_m=0.35)), "marker_run.stop_distance_m")
    refused("a marker-run U-turn slowdown shorter than the drives can decelerate is refused",
            base(marker_run=dict(MARKER_RUN, decel_m=0.01)), "marker_run.decel_m:")


SHARED = dict(MARKER_RUN, uturn_code=3, home_code=3, home_arm_m=20.0, label="HOME-N")


def test_guided():
    """guided (2026-10-23): branches by hand, a cruise cap, one marker code for U-turn and home."""
    print("\nmission: guided run (the engineer walks C-MRU and gives each branch order)")
    m = mission.load("c-mru-guided")
    check("c-mru-guided loads: code 3 for U-turn and home, armed after 40 m, 0.4 m/s",
          m["MARKER_RUN"]["uturn_code"] == m["MARKER_RUN"]["home_code"] == 3
          and m["MARKER_RUN"]["home_arm_m"] == 40.0 and m["GUIDED"]["cruise_mps"] == 0.4
          and m["HIGH_ZONE"] == {"inner": 1, "outer": 2, "spacing_m": 0.5, "arm_m": 0.65})
    check("a mission without the block is not guided", mission.load("mru-straight-markers")["GUIDED"] is None)
    refused("one shared code with home armed inside the U-turn strip's re-pass is refused",
            base(marker_run=dict(SHARED, home_arm_m=2.5)), "home_arm_m")
    # 2026-10-24: the guided page's speed toggle (NORMAL by default) lets the marker pair grant HIGH
    g = mission.parse(base(high_zone=ZONE, guided={"cruise_mps": 0.3}))
    check("guided with a high zone loads (HIGH only by the guided page's toggle)",
          g["HIGH_ZONE"]["outer"] == 2 and "HIGH zones by toggle" in mission.summary(g))
    m = mission.parse(base(marker_run=SHARED, high_zone=ZONE))
    check("a marker run on code 3 with a high zone on codes 2/1 loads",
          m["MARKER_RUN"]["uturn_code"] == 3 and m["HIGH_ZONE"]["inner"] == 1)
    refused("a guided cruise above the normal speed is refused",
            base(guided={"cruise_mps": 0.9}), "cruise_mps")
    refused("a guided block with an unknown key is refused",
            base(guided={"cruise_mps": 0.3, "high": True}), "exactly")


def test_only_groups():
    """2026-12-09: a shared site mission, each vehicle running its own groups (tape_loc.site_groups)."""
    print("\nmission: only_groups (profile tape_loc.site_groups)")
    site = mission.load_site("site-103")
    every = mission.only_groups(site, [])
    check("empty: every group, as before", every["GROUPS"] == site["GROUPS"])
    check("ALL_GROUPS lists the file's groups", every["ALL_GROUPS"] == list(site["GROUPS"]))
    one = mission.only_groups(site, ["MRU"])
    check("cut to MRU: BTU machines are gone", list(one["GROUPS"]) == ["MRU"]
          and "BTU9" not in {m for g in one["GROUPS"].values() for m in g["machines"]})
    check("circuits, stations and the source stay whole",
          one["CIRCUITS"] == site["CIRCUITS"] and one["STATIONS"] == site["STATIONS"]
          and list(site["GROUPS"]) == every["ALL_GROUPS"])
    try:
        mission.only_groups(site, ["ROW3"])
        check("an unknown group is refused", False, "accepted")
    except mission.MissionError as e:
        check("an unknown group is refused", "ROW3" in str(e), str(e)[:80])


TESTS = [test_only_groups, test_empty_and_listing, test_basic_missions, test_refusals,
         test_high_zone, test_site_mission, test_site_mission_positions, test_marker_run, test_guided]
