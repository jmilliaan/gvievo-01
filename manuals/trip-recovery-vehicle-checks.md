# Trip recovery: checks on the real AGV (for Claude on the vehicle PC)

Written 2026-12-09 on the Windows dev box, after Phase 1 and Phase 2 of `manuals/trip-recovery-plan.md`
were built. Nothing here has run on the vehicle. The dev box has no ROS, so the node code, the web page
and every hardware signal below are **unverified**. Work down this list and tell the owner what failed.
Do not claim a pass you did not see.

## 1. Build and the tests that could not run on Windows

```
cd ~/agv_can/amr_ws && colcon build --packages-select amr_line amr_web amr_base amr_station
env AMR_SIM_TESTS=0 ROS_DOMAIN_ID=89 python3 -m pytest -q src/amr_line/test src/amr_station/test src/amr_web/test src/amr_base/test
cd ~/agv_can && python3 tests/run_all.py
```

- No `amr_interfaces` change: the new trip actions use `LineTeach` (`/amr/line/trip`, actions
  `targets`, `at`, `end`).
- Never run on the dev box, all touching `line_follow_node.py`:
  - `test_line_follow_triggers.py`;
  - `test_trip_log.py`;
  - `test_tape_runtime.py` and `test_tape_merge.py` (they need the file store).

  Any new failure there is real.
- A Windows run of amr_line: 800 passed, the same 8 failures and 6 errors as before the change (all
  store or ROS). `tests/test_alarms.py` passes; the RUNBOOK alarm section is regenerated.

## 2. What the code assumes about the hardware (check each)

| # | Assumption | Where | How to check |
|---|---|---|---|
| 1 | Encoder counts (6064h) keep coming while STO holds and while the drives are in standby | the MANUAL spell travel, the locator through any hold | E-stop pressed, push the AGV 0.5 m, watch `/wheel_states` counts change |
| 2 | `PanelState.start_held` / `reset_held` are published (built amr_interfaces) | Reset held 1.2 s = End trip (`end_combo.py`) | AUTO, then again in MANUAL, trip under way: short Reset → holds `operator`; Reset held 1.2 s → trip ends (event "end trip (panel: Reset held 1.2 s)") |
| 3 | `wheels_still` is true at rest and false while jogging | the yaw of a MANUAL spell is integrated only while moving | Jog 1 m straight under MANUAL, back to AUTO, Start; the event "back in AUTO after MANUAL (x m, y deg)" must show about 1 m and a few degrees. On agv-02 watch the gyro bias |
| 4 | The MLS reports `has_track` false with no tape under it | Start is refused off the tape after `off_tape` / MANUAL | Lift the sensor off the tape: Start refused "the tape is not under the sensor" |
| 5 | AMCL's last pose is fresh enough at standstill (`_last_pose_here`: within 0.2 m of travel) | I am at's AMCL check | After a jog AMCL may not have updated: I am at then answers "not checked against AMCL", seeds `/initialpose`, and AMCL goes CHECKING. Confirm the scans as after At home, and check that READY comes back |
| 6 | Seeding `/initialpose` mid-route harms nothing else | I am at with AMCL not READY | With station calling on: no order is affected (`LOCALIZATION_NOT_READY` only refuses new orders); `position_confirm` does nothing away from HOME |
| 7 | The supervisor's lease rules | a withdrawn lease is now a hold `authority`; a stale lease is debounced (`prereq`), not FAULT | The mux must still stop the wheels at once (it needs a fresh lease for LINE). Look for any case where the wheels kept turning for the 0.5 s grace |

## 3. Things I may have missed

- **Mode lock:** a held trip keeps LINE locked (`readiness._line_active_locked`). Trips now stay held
  where they used to FAULT, so "Restart tape layer" and mode changes are refused longer. End trip
  frees them. Check that the owner can live with this.
- **Station screen:** AGV_HOLD now carries new `holdCause` values: `operator`, `manual`, `off_tape`,
  `relocate`, `authority`. Check that gvievo-sta shows them sensibly, and brief that session. The
  order stays active through these holds, so Z1 is not held for an abort.
- **Traffic hold:** a Reset in a `traffic` hold still ends the trip (contract 13.7). Everywhere else a
  short Reset only holds. Operators must learn this exception.
- **Plain and guided runs** (not site trips) are unchanged for Reset and the selector. A withdrawn
  lease now holds them too, instead of FAULT.
- **I am at onto the stop the AGV stands at:** on Start it creeps 0–3 cm into a measured stop at that
  stop, then holds `station`. A second Start serves it. Check that this is smooth on the floor.
- **Junctions:** relocating just past a fork drops that fork's order (S ≥ S_fork). Relocating between
  the arm point and the fork re-arms it. Check one of each at J-B.
- **U-turn:** relocating inside a half-done U-turn aborts the U-turn and re-seats. Picking the U-turn
  point re-runs the stop and the pivot. Picking a point on the return leg means "already turned".
  Check the AGV really faces that way first: AMCL's heading check refuses a mismatch only when AMCL is
  READY.

## 3a. On gvievo-sub (AGV-02) only

The same change, cherry-picked onto gvievo-sub on 2026-12-09 with no conflicts. One line was added:
`SiteRun.reseat` also clears `_fork_sep`, the chain's widest fork reading, which exists only on sub.
Check these sub-only paths with trip recovery:

- **STO standby relabel** (`drives_sto`, `DRIVE_STO_RACE_S`): an STO stop that drive_node reports as
  a link standby becomes the safety cause, not `drive_fault`. With trip recovery, its short Reset must
  now leave the trip held in its safety hold, not ended. Press the E-stop on a trip at I1/I2, release
  it, press Reset: the trip must still be under way, and Start must carry on from there.
- **Junctions frozen in a hold** (`steer(..., held=True)`): after I am at near J-N/J-S, the chain
  order must re-arm only once the AGV drives again. Relocate once between ATT and J-N, then Start.
- **Chain fault "only fork came … early"**: on a trip this now holds `relocate` (pick a position)
  instead of needing a jog back. The fault text still says "jog back"; ignore that.

## 4. Floor tests (from the plan, Part B)

1. Reset while RUNNING, then Start: stops, `operator`, continues, next stop in the right place.
2. E-stop while parked at a stop, release, Reset, Start: the trip goes on from that stop.
3. Scanner field stop with Reset pressed during it: the trip is kept.
4. MANUAL jog 0.3 m sideways off and back onto the tape, AUTO, Start: continues.
5. MANUAL pivot 90°: Start refused, "position needed"; I am at at the nearest stop, AUTO, Start:
   continues, and the U-turn and HOME are right.
6. I am at with a wrong stop picked while AMCL is READY: refused.
7. Pull the DIO Ethernet 15 s while RUNNING, plug it back in, Start: `panel` hold, then continues.
8. End trip on Run, and Reset held 1.2 s: the trip ends; the station holds Z1 as for any early end.

## 5. Not built (deliberately)

- R7: restoring a trip after a restart.
- R9: the DIO hang alarm and the reconnect back-off.
- The TÜV and operation-manual text (D5).

A restart mid-trip still means jogging to HOME.
