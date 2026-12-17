"""The operator's action for a base that did not come up: a drive fault is not the safety chain."""

import types

from amr_bringup import readiness as rd


def snap(left, right):
    s = rd.Snapshots()
    s.on_drives(
        types.SimpleNamespace(operational=False, link_state="disarmed", left_state=left, right_state=right)
    )
    return s


def test_a_drive_fault_says_power_cycle_not_reset():
    a = rd.base_actions(snap("FAULT", "FAULT"))
    assert "off and on" in a["wheel feedback"] and "off and on" in a["drives"]
    assert "safety reset" not in a["wheel feedback"]


def test_one_faulted_drive_is_enough():
    assert "off and on" in rd.base_actions(snap("Ready to switch on", "Fault reaction active"))["drives"]


def test_the_safety_chain_still_says_reset():
    for s in (rd.Snapshots(), snap("Switch on disabled", "Switch on disabled"), snap("-", "-")):
        assert "safety reset" in rd.base_actions(s)["wheel feedback"]


# ---- boot waits for the safety reset in STARTING (owner, 2026-12-17) ----------------------------

def ready_but(left="Switch on disabled", right="Switch on disabled", panel=True, now=100.0):
    s = snap(left, right)
    s.drives_t = s.mux_t = s.wheels_t = s.panel_t = now
    s.panel_valid = panel
    return s


def test_switch_on_disabled_alone_is_awaiting_the_reset():
    s = ready_but()
    assert rd.base_missing(s, 100.0) == "drives"
    assert rd.awaiting_safety_reset(s, 100.0)
    s.wheels_t = None                       # no wheel feedback while held: still the reset
    assert rd.awaiting_safety_reset(s, 100.0)


def test_anything_else_is_not_the_reset():
    assert not rd.awaiting_safety_reset(ready_but(panel=False), 100.0)           # panel too
    assert not rd.awaiting_safety_reset(ready_but("FAULT", "Switch on disabled"), 100.0)
    assert not rd.awaiting_safety_reset(ready_but("Ready to switch on", "Switch on disabled"), 100.0)
    assert not rd.awaiting_safety_reset(ready_but(), 102.0)                      # stale drive report
    assert not rd.awaiting_safety_reset(rd.Snapshots(), 100.0)                   # nothing heard
    s = ready_but()
    s.mux_t = None
    assert not rd.awaiting_safety_reset(s, 100.0)
