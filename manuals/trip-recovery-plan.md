# Trip recovery plan: continue a trip where it stopped

Branch `gvievo-main` · 2026-12-09 · **Owner 2026-12-09: D1–D6 all as recommended; Phase 1 (R1, R2,
R3 `off_tape`/`authority`, R4, R8) started. The TÜV documents (D5, manual Rev B) wait.**

## 0. Why

A site trip starts only within 0.5 m of HOME (`job._site_at_home`, `site_run.HOME_START_M`).
Nothing about a trip or its position is saved. Today these all end the trip, and the AGV then has
to be jogged back to HOME, which is far and practically unacceptable for most runs:

| Today | Where | Common trigger |
|---|---|---|
| Reset in any hold except `estop` | `job.py` tick, `if i.reset_edge and self.state != IDLE` | E-stop pressed while parked at a stop (DI09 bypassed, nothing relabels the hold); Reset in a `field`, `panel`, `sensor`, `station` hold |
| Reset while RUNNING | same | Reset used as a normal stop (operation manual 10.6) |
| Selector to MANUAL during a trip | `job._taken_over` → FAULT | Nudging the AGV back onto the tape, round a trolley |
| LEASE_LINE withdrawn by the supervisor | `job._taken_over` → FAULT | Supervisor executor stall; **every E-stop once DI09 is turned back on** (section 4, R8) |
| Tape lost on a trip | `job.py` "A trip that lost its tape" → FAULT | Off the tape at a corner, damaged tape |
| Wrong branch, fork not seen, other tape taken, U-turn resume refused, kink or post-U-turn search failed | `site_run`, `_uturn_fault`, `_tape_fault` → FAULT | Junction and U-turn trouble |
| Software restart or PC power loss | the job, the trip and the locator live in memory only | DIO module hang needing a full restart, `SERVICE_CRASHED`, Restart button |

What already survives and stays as it is: the `estop` hold (O-3), the `field` auto-resume,
`panel`, `sensor`, `drives`, `drive_fault` (breaker, Recover, Start), and the U-turn hold resume.

## 1. Owner decisions

| # | Decision | Recommendation |
|---|---|---|
| D1 | **A short Reset never ends a trip.** It reverses the rest of station-call O13 and the second half of O-3 ("a Reset in any other non-idle hold still aborts"). While RUNNING, Reset still stops the AGV: it becomes a hold `operator` that keeps the trip. In FAULT, Reset clears the fault to a hold that keeps the trip (R3) | **Yes.** It removes the most common way a trip is lost by accident |
| D2 | **The deliberate "End trip" gesture**, now that Reset does not do it: (a) an **End trip** button on the Run page, which is `/amr/line/clear`, allowed in FAULT; (b) **Reset held 1.2 s**, AUTO or MANUAL (owner 2026-12-22; was 3 s, AUTO only); (c) both | **(c).** (a) for the engineer, (b) for the operator at the cabinet. Neither is a safety reset, so the "physical Reset only" rule of emergency plan §4 is untouched |
| D3 | **MANUAL during a trip keeps the trip** (hold `manual`). Back in AUTO it never resumes by itself: a physical Start, the warning, and the position checks of R4 | **Yes.** The 2026-09-17 phantom-MANUAL case is covered by the coincidence guard in `panel_io` |
| D4 | **A trip after a restart**: (a) restore it as a **local continuation**: the station sees the order aborted, as today, and Z1 is held until cleared there. The AGV carries on with the trip's stops as a local trip, Start at each. No contract change. (b) resume the **same orderId**: contract v1.7, the gvievo-sta session, and fresh requestIds | **(a) now**, (b) only if the station side asks for it |
| D5 | **Operation manual text.** Rev A (sent to TÜV) says RESET "stops the vehicle and ends the run" (4.x control table, 10.6 table and text). D1 changes that | Rev B item. The owner decides when Rev B goes out |
| D6 | **DI09 back on** only after R8 is built and its bench check (emergency plan §9.4) is done | **Yes**, in that order |

## 2. Rules every work package keeps

1. **Reset still stops a moving vehicle.** It is never ignored while ARMED or RUNNING.
2. **No new motion without a physical Start and the pre-move warning.** No recovery hold resumes by
   itself, whatever it was before (a `field` hold that went MANUAL waits for Start too).
3. **Re-localization never marks a release as served.** `Trip.may_pivot()` still reads only recorded
   releases. A restored snapshot restores `served` exactly as saved.
4. **An operator's position is checked, not trusted** (R5). Sigma stays honest, so the mid-line
   U-turn look-hold (`position`) and the HIGH gate still fire when the position is uncertain.
5. **The contract stays v1.6** unless D4 (b) is chosen. New `holdCause` strings in AGV_HOLD are
   text the station shows; brief gvievo-sta, no wire change.
6. **Not in the safety path.** Scanners, Flexi Soft and STO are untouched. Everything here only
   adds holds, keeps state, or refuses.

## 3. Part A: dev box

### Phase 1: stop losing trips

**R1. Reset keeps the trip** (D1). `job.py` tick, the Reset branch:

| State at the Reset edge | Today | New |
|---|---|---|
| ARMED (warning) | back to IDLE, trip ended | cancel back to where the Start came from (as `_premove_cancel`), trip kept |
| RUNNING | `reset()`, trip ended | `_hold("operator", "Reset pressed")`, trip kept, Start continues |
| HOLD `estop` | kept (O-3) | unchanged |
| HOLD, any other cause | `reset()`, trip ended | hold kept. The reason says "Reset seen; press Start to continue" |
| HOLD `traffic` with REJECTED or ZONE_RELEASE_LOST | `reset()` ends the trip (contract 13.7) | **unchanged**: the contract names the operator Reset. It drops the zone as today |
| FAULT with a trip | Reset → IDLE, trip already aborted | see R3 |
| FAULT without a trip, or a plain or marker run | Reset → IDLE | unchanged |

- Things a Reset does today that stay: refuse an order handed in that same tick (`_order_refuse`).
  `position_confirm` reads `reset_edge` only while the job is idle, so it is unaffected.
  `zones.operator_reset()` still runs where the trip still ends.
- New hold cause `operator`: hold_device "", alarm code `TRIP_HELD_RESET` (INFO), does not call.
- Tests to change: `test_line_authority.py::test_reset_ends_a_run_at_once`,
  `::test_reset_clears_a_hold_to_idle`, `::test_reset_and_the_selector_end_the_warning`,
  `test_line_emergency.py::test_reset_in_any_other_hold_still_aborts_the_trip`,
  `test_site_run.py::test_reset_mid_trip_aborts_it`. Check `test_station_order.py` (Reset with an
  order) and `test_station_off.py::test_a_waiting_call_stays_idle_after_reset_clear_and_a_selector_return`.
  `test_zone_trips.py::test_revoked_inside_stops_and_reset_drops_it` must still pass unchanged.

**R2. End trip** (D2).
- `/amr/line/clear`: allowed in FAULT with calling on (today it answers "press Reset on the panel").
  It calls `_trip_abort("ended by the operator")`, so the order ends TRIP_ABORTED and the station holds
  Z1 as today.
- Run page: **End trip** button with an in-page confirm (no browser dialog), shown only with a trip.
- Panel: a new pure helper, like `home_combo.py`: Reset held `END_HOLD_S` = 1.2 s, AUTO or MANUAL, on a
  valid image, counted from its own rising edge, once per hold. Start also held
  or an invalid image → start over, so it can never collide with At home (MANUAL, Start + Reset 1 s).
  The first edge of that press is already R1's "hold, keep the trip", so holding it on only adds the end.

**R3. FAULTs that keep the trip.** On a trip, these become a hold instead of FAULT. The cause
says what the operator must do. Each one resumes only by a physical Start under AUTO, with the tape
seen (`track_ok`), the position trusted (R4/R5), and the warning.

| Today's FAULT | New hold | Position afterwards |
|---|---|---|
| tape lost (`line_lost` / `sensor_lost` in `_run`), kink not found, post-U-turn search failed | `off_tape` | trusted if R4's jog limits hold, else "position needed" |
| U-turn resume refused (no counts, turned > 30° while held, no angle left) | `uturn_recover`: align on the tape past the pivot, or before it | needs R5 |
| locator wrong branch (LOST latch), order not used 1 m past its node, ForkWatch other tape, chained fork not taken | `position`, text "position needed" | needs R5 (it clears the latch) |
| LEASE_LINE withdrawn, same instance and generation (executor stall, emergency) | `authority`, waits for the lease back | trusted |
| lease **replaced** (new instance or generation: the layer restarted) | FAULT, as today | the job object is gone anyway: R7 |
| `tape.fault` from route or mission errors (refused route, missing station) | FAULT, as today | n/a |

- One helper, `_recover_hold(cause, why, needs_position)`, used where `_tape_fault`,
  `_uturn_fault` and the `diag["state"]` branch now set FAULT **for a trip**. Plain and marker runs
  keep today's FAULT/DONE and the guided "continue".
- `needs_position` makes `_prerequisite`-time checks refuse Start with "position needed: use I am at"
  until R5 has run.
- `test_line_authority.py` (authority FAULT tests) and the site-run fault tests change. Name each
  test in the commit.

**R4. MANUAL keeps the trip** (D3).
- `_taken_over`: the selector leaving AUTO during a trip → `_hold("manual", …)`, not FAULT. The drives
  go to standby, so the jog takes them with Manual Arm as today. The mux already reads the panel first.
- While in `manual`, the job records the **signed wheel travel** and the **net yaw** since the hold
  (gyro, wheels as fallback, as the U-turn resume does). The locator keeps predicting from wheel travel
  as now: the counts are valid in ARMED and STANDBY.
- Back in AUTO the hold stays `manual`. Start is accepted when the tape is seen and either:
  - |net yaw| ≤ 30° **and** |travel| ≤ `tape_loc.jog_trust_m` (new key, placeholder 2.0 m). Sigma
    grows by `k_jog` × |travel| (new key, placeholder 0.05); or
  - AMCL is READY and accepts a correction at standstill within `confirm_timeout_s`.

  Otherwise "position needed: use I am at" (R5).
- Tests: a jog of 0.5 m and back resumes; a 90° turn needs R5; Start under MANUAL is refused; no
  auto-resume of a former `field` hold after a MANUAL spell.

**R8. The E-stop lease** (before D6).
- With DI09 on, the supervisor's `_allowed()` returns 0 while the panel says emergency, and the job's
  `_taken_over` runs **before** `_emergency` in `tick()`. An E-stop would then FAULT the trip. The O-3
  tests in `test_line_emergency.py` keep the lease granted, so they miss it.
- Fix: R3's `authority` hold for a withdrawn lease (same binding). While `i.emergency` is set, it is
  labelled `estop`, never `authority`.
- New test: the emergency sequence with the lease the real supervisor would send (allowed 0 during the
  emergency, back after NORMAL), from RUNNING and from a station hold.

### Phase 2: tell it where it is

**R5. "I am at"**: re-localize on a trip, anywhere on its route.
- **Service:** `/amr/line/trip` (LineTeach, so no interface change), action `at`, arg = a stop or
  point id of **this trip's route**: ATT, its machine stops (MW/ME are separate ids, so the direction is
  in the name), the U-turn point, the junction nodes.
- **Refused unless:**
  - a trip exists and the job is in a hold or FAULT with a trip;
  - selector MANUAL on a fresh panel (a person at the vehicle, as At home with calling on);
  - wheels still, and the tape seen (`has_track`).
- **Cross-checks:**
  - AMCL READY with a fresh pose: the pose projected on the route within `max_lateral_m` and within
    1.0 m (`confirm_max_offset_m`) of the picked S, else refused with both numbers.
  - AMCL not READY: accepted with sigma = `sigma_junction_m`, so HIGH stays off and the mid-line
    U-turn look-hold fires until AMCL corrects it.
  - More than max(5 m, 3 sigma) from the last S: accepted with a WARN event naming the jump.
- **Effect:**
  - `TapeLocator.start(S_pick, sigma, …)`, which clears the LOST latch;
  - the stop's taught pose on `/initialpose` (as `_publish_seed`);
  - `SiteRun.reseat(S_pick)` (R6);
  - the hold's `needs_position` cleared. `trip.served` is untouched (rule 3).
- **Optional R5b, "Use map position":** with AMCL READY, the job proposes S from the projected pose
  and the nearest stop. The operator confirms with the same service. Behind a flag until the vehicle
  shows the projection is unambiguous on the two-way tapes.
- **Web:** Run page, a "Position" card while a trip is held. It shows the trip's stops in order with
  their S, the locator's estimate highlighted, and the nearest three first. Pick, then confirm.
- **Tests:** reseat before and after the U-turn; refused under AUTO; refused with an AMCL
  disagreement; a release before S_pick that was not served still triggers the `payload` hold at the
  pivot.

**R6. `SiteRun.reseat(S)`**: the new entry point R5 and R7 need. `begin_trip` only places the
locator from a HOME offset.
- `_next` = the first route event with S_event > S − `STOP_SNAP_M`. `phase` = "back" past the
  route's U-turn S, else "out".
- Clear `_armed`, `_watches`, `_fork_last`, `_fork_codes`, `_chain_odo`, `_creeping` and
  `_pivot_held`.
- Release zones: `done` for any zone wholly behind S. A CLUSTER grant persisted under contract 13.6
  stays as it is.
- Refused inside a U-turn (between its measured stop and the reacquire). The operator aligns at the
  point or past it.
- Stops skipped between the old and new S are logged as **missed**, never as served.
- Pure, tested in `test_site_run.py`.

### Phase 3: survive a restart

**R7. Trip snapshot** (D4 a).
- **File:** `state_dir/trip.json`, written atomically (`agv_core.fsio`, as the zone file). Written
  when the trip forms, at every hold entry, every stop served, the U-turn done, and every 1 s while
  RUNNING. Deleted at arrival HOME (DONE) and on End trip.
- **Content:**
  - schema version and time;
  - map id, revision, graph revision and sha; mission name and sha;
  - trip group, machines, `called`, `served`; payload;
  - last S, sigma, phase, U-turn done, hold cause;
  - order id and how it stood.
- **On boot**, with a matching map, graph and mission:
  - the job comes up in HOLD `restored` with the trip rebuilt (`compile_trip` on the same graph);
  - it never moves by itself, and always needs R5 (the wheel travel across a restart is unknown),
    then Start;
  - `NOT_READY` reason `TRIP_RESTORED` for station orders until it ends.
- **Station:** the order is reported aborted as today (`orderId` "", Z1 held until cleared on the
  station). The trip continues as a **local trip**: no orderId, Start at each stop.
- **Mismatch** (graph or mission changed, file unreadable): refused, with the reason "the trip from
  before the restart cannot be restored: bring the AGV to HOME". The file is kept for the log.
- **Open design item:** a restored trip inside CLUSTER holds the persisted grant. 13.6 says "with no
  trip". The trip must take the grant over, not raise ZONE_HELD. Brief gvievo-sta before building.

### Alongside

**R9. DIO hang.** The cause is not in the repo: the driver retries forever, so a hang that only a
power cycle clears is in the module or the network.
- **Code** (small):
  - alarm `DIO_DOWN` after 10 s down, text: "power-cycle the DIO module only, then press Start: the
    trip continues";
  - reconnect back-off to 2 s after 3 failures in a row, to cut socket churn if the module runs out of
    connection slots;
  - the reconnect count and last exception in the IO page.
- **Electrical:** does the CK-TP5162 have its own fuse or breaker that can be opened alone? Electrical
  question, add to the HT list.

**R10. Documents.**
- **Operation manual (Rev B, D5):**
  - RESET's row in the control table and 10.6 (Reset holds, Reset held 1.2 s ends the trip);
  - a new section "Continue a trip after a stop" (E-stop, DIO, MANUAL, off the tape, I am at, after a
    restart);
  - the alarm table: `TRIP_HELD_RESET`, `TRIP_POSITION_NEEDED`, `TRIP_RESTORED`, `DIO_DOWN`.
- **Alarm catalogue:** `agv_core/alarms.py` and `amr_web/alarms.py`.
- **Contract v1.6:** an editorial note (new holdCause values `operator`, `manual`, `off_tape`,
  `uturn_recover`, `position`, `authority`, `restored`; 13.7 Reset unchanged). Brief the gvievo-sta
  session.
- **Change Brief artifact:** update once built.
- **`run_all` EXPECTED_CHECKS:** bump with the new tests.

## 4. Order of work

| Step | WPs | Depends on |
|---|---|---|
| 1 | R1, R2, R8 | D1, D2 |
| 2 | R3 (`off_tape`, `authority`), R4 | D3, step 1 |
| 3 | R6, R5, R3 (`position`, `uturn_recover`) | step 2 |
| 4 | R7 | D4, step 3, gvievo-sta briefing |
| any time | R9, R10 | — (R10 grows with each step) |
| after step 1 on the vehicle | DI09 bench §9.4, then `estop_signal_enabled: true` per unit | D6, R8 |

## 4b. As built, 2026-12-22: the place from the map (R5b, owner's go the same day)

`amr_line/map_position.py`. After a MANUAL spell with the position lost, the operator only turns the selector
back to AUTO. The screen names the place the map (AMCL) gives; a Start takes it and the usual warning follows.
I am at still works as before.

- **When:** a trip held with "position needed" after a MANUAL spell. A position fault with no MANUAL spell still
  waits for a person to move the AGV. A short trusted jog (2 m, 30 deg) resumes as before.
- **The pose must fit:** within 0.3 m of the trip's tape, facing its way within 20 deg, one place only, one tape
  under the sensor, no other taught tape as close.
- **Two Starts within 10 s** when localization reads LOST, when the trip did not know its place before, or when the
  place is more than 1 m further from the hold than the hand travel. The locator then restarts at sigma 0.25 m, so
  no RELEASE zone is let go before a junction or AMCL confirms the place.
- **Refused, with the reason on the screen:** 0.6 m before a junction's fork to 1 m past its node; an unserved stop
  behind; before the U-turn once it was made; more than 1 m before ATT once it was served; a zone already given back;
  inside a zone with no grant.
- **At HOME** (owner's rule): ATT never reached: the trip starts again. All stops served: Start finishes the trip.
  Otherwise Start ends the trip and nothing moves.
- **Proven offline only** (all 10 logged MANUAL cases). Floor checks: a jog of 3 m or more on plain tape; back to HOME
  before ATT; back to HOME with the trolley on; next to a fork (refused); after the U-turn.

**Fixed 2026-12-22, from the review of AGV-1's port:** a Reset outside a trip no longer switches the map
position off; a wrong branch goes on from the map too; an ATT once reached stays reached; at HOME no fresh
start once a zone was given back; travel while the encoder counts are out makes the last map position old,
and no Start is taken until the counts are back.

## 4a. As built, 2026-12-09 (dev box only, uncommitted)

Phase 1 and Phase 2 are built. Laptop tests: amr_line 800 passed, with the same 8 Windows failures as
before. The hardware checks for the vehicle are in `manuals/trip-recovery-vehicle-checks.md`.
Differences from the plan text above:

- **R1:** only for a trip under way. A Start from HOME still in its warning, plain runs and guided runs
  keep today's Reset.
- **R2:** End trip is `/amr/line/trip end` and the Run page's Clear button, which reads **End trip**
  during a trip and asks to confirm. Reset held 1.2 s is `amr_line/end_combo.py`. `clear()` is still
  refused in FAULT with calling on.
- **R3:**
  - Hold causes are `off_tape` (tape lost, kink and post-U-turn search) and `relocate` (every SiteRun
    position fault and every U-turn failure on a trip). One cause covers both, so there is no
    `uturn_recover`.
  - A withdrawn lease holds `authority` for **every** run, not only trips, and an emergency then
    relabels it `estop`.
  - A **stale** lease (no fresh message) is no longer treated as "replaced": it goes through the
    prerequisite debounce (`prereq`). Before, it FAULTed, against the job's own docstring.
- **R4:**
  - The trust limits are module constants (`job.MANUAL_TRUST_M` 2.0, `MANUAL_TRUST_DEG` 30), not
    profile keys.
  - There is no extra sigma growth (`k_jog`); the locator's own k_odo applies.
  - There is no AMCL route out of "position needed": AMCL does not update at rest. I am at is the
    way out.
  - Station, traffic, payload, trolley, estop and position holds keep their cause through MANUAL;
    any other hold becomes `manual`.
- **R5:**
  - I am at needs AMCL's last pose to be within 0.2 m of travel (`_last_pose_here`). If AMCL agrees,
    it is not re-seeded.
  - If AMCL is not READY, the point is seeded and AMCL goes CHECKING, so confirm the scans.
  - The checks are 1.0 m along, `max_lateral_m` across and 45° of heading.
  - After I am at the hold becomes `manual` (the `estop` hold keeps its cause) and a new MANUAL spell
    starts.
- **R6:** while held, the job now refreshes the SiteRun's locator snapshot. Without that, a cleared
  wrong-branch latch faulted again at once.
- **R8:** the job is fixed and tested. DI09 is still bypassed until the §9.4 bench check.
- **New alarm codes:** TRIP_HELD_RESET, TRIP_HELD_MANUAL, TRIP_OFF_TAPE and TRIP_POSITION_NEEDED.
  The RUNBOOK section is regenerated.
- **Tests:** `test_trip_recovery.py` is new. Tests that pinned the old FAULT and abort behaviour were
  changed in `test_line_authority.py`, `test_line_emergency.py`, `test_site_run.py`,
  `test_station_order.py` and amr_station `test_mapping_table.py`.

## 5. Part B: on the vehicle

Laptop tests prove only the logic. Each step needs these on the vehicle; none have run.

| WP | Test | Pass |
|---|---|---|
| all | **First:** do the encoder counts keep coming under STO and with the drives in standby? Push the AGV 0.5 m with the E-stop pressed and watch `/wheel_states` | the counts change by about 0.5 m of travel. If not, every "position trusted" row below needs R5 |
| R1 | Reset while RUNNING on a trip, then Start | stops, holds `operator`, continues, serves the next stop at the right place |
| R1 | E-stop while parked at a stop, release, Reset, Start | the trip goes on from that stop |
| R1 | Scanner field stop, press Reset during it | the trip is kept; it resumes after the field clears (or on Start) |
| R2 | Reset held 1.2 s; End trip on the Run page | the trip ends; the station holds Z1 as today |
| R3 | Lift the AGV off the tape (MANUAL jog 0.3 m sideways), back on, AUTO, Start | continues; the next stop within the usual stop tolerance |
| R4 | MANUAL jog 1 m back along the tape, AUTO, Start | continues; S agrees with AMCL within 0.1 m |
| R4 | MANUAL pivot 90°, back on the tape, AUTO, Start | refused: "position needed" |
| R5 | At a machine stop mid-trip, MANUAL, I am at MW-x | locator at that stop, AMCL seeded and READY; Start continues and the U-turn and HOME stops are right |
| R5 | Same, with the wrong stop picked | refused with the AMCL disagreement |
| R7 | `systemctl restart amr` while held at a stop mid-trip | comes up `restored`; I am at; Start drives the rest as a local trip |
| R8 + D6 | §9.4 bench check, then an E-stop while RUNNING with DI09 on | holds `estop`, not FAULT; release, Reset, Start continues |
| R9 | Pull the DIO Ethernet for 15 s while RUNNING, plug it back in, Start | `panel` hold, `DIO_DOWN` alarm, continues on Start |
| R9 | Next real hang: ping 192.168.1.30, note the IO page detail and counts, power-cycle the module alone if possible | record what brought it back |
