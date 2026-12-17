# One branch for both AGVs: gvievo-sub into gvievo-main

2026-12-17, revised the same day with AGV-2's review. Owner decision: the one branch is **gvievo-main**. AGV-1 and AGV-2 both run it, and
the vehicle is chosen by `~/.amr/vehicle.env` (`AGV_PROFILE`) and the identity check, as built in
agv-02-plan R1–R10. gvievo-sub is retired after the cutover: the ref is kept and gets no new commits.

Workers: **AGV-1** = the Claude session on gvipc-evo-01 (integrator). **AGV-2** = the Claude
session on gvipc-evo-02 (ports gvievo-sub's own work). Nothing is pushed, restarted or
driven without the owner's go. The steps that need it are marked **[owner go]**.

## 1. Starting point (study, 2026-12-17)

| | gvievo-main (AGV-1) | gvievo-sub (AGV-2) |
|---|---|---|
| Tip | `991e8a7` + local `test_canopen.py` assert split | `f9ed41a`, clean, pushed, running since 08:48:56 |
| Since merge-base `8c943c5` (11-25) | 15 commits | 21 commits |
| Same patch on both | 3 (`389f47d`, `7e7d9c4`, `7bfe7aa`) | 3 |
| run_all checks | 954 | 961 |

- A test `git merge` gives 70 conflicting files: 28 code, 27 tests, 11 profile/mission, 4 docs.
- Cause: 7 features were written twice instead of copied as one commit. They are trip recovery,
  `site_groups`/shared site, the home trip view, the drive power log, RFID removal, endTrip and
  TPDO3 supply readings.
- `LineState.msg`/`WheelStates.msg` are field-identical on both branches, and no `setup.py`,
  `package.xml` or msg/srv change is involved. So the cutover is a restart, not a colcon build
  (C1/C2 re-check this).
- No code branches on the vehicle name. Every difference between the AGVs is profile, mission
  or `~/.amr` state.

**Therefore: no textual merge.** Build gvievo-main forward: keep its version of every feature
written twice, and port gvievo-sub's own behaviour as clean commits with their tests.

## 2. Rules

- **R1 Each vehicle owns its files.**
  - `profiles/agv-01.json` and AGV-1 missions come from gvievo-main.
  - `profiles/agv-02.json`, `missions/site-103-shared-agv2.json` and
    `missions/site-103-agv2.json` come from gvievo-sub `f9ed41a`.
  - Neither worker edits the other vehicle's files. (gvievo-sub's copy of `agv-01.json`
    has the rotary lamp on DO03; AGV-1's is DO02.)
  - Shared docs that state a per-vehicle fact carry one row per vehicle, never one branch's
    value: lamp channel, cruise speed, MLS variant (W2).
- **R2 For a feature written twice, gvievo-main's version wins.** These are the 7 features in §1,
  plus cosmetic rewrites: canopen `TPDO*_ENTRIES`, the docstring wording, the JSON formatting
  of the basic and guided missions (same content).
- **R3 Port gvievo-sub's own behaviour.** Port the code, not the commits: 895f5c0 and 25974d8
  mix it with features written twice. Each port is one commit, with its tests carried over
  from gvievo-sub.
- **R4 Freeze from W0 until the cutover.**
  - No feature commits on either branch.
  - A blocking production fix goes on that vehicle's current branch, and the worker tells the
    other one.
  - AGV-1 replays the fix onto `merge/one-branch` with `git cherry-pick -x`.
- **R5 After the cutover, one commit serves both.** A change for both vehicles is committed
  once, on gvievo-main. Per-vehicle values go in the profile and never become code conditions.
- **R6 Safety invariants (CLAUDE.md) bind every step.**
  - Nothing here touches `gating.py`, `cmd_mux_kinematics_node.py` or `scanner_fields.*`.
- **R7 Work in a worktree, never in the service tree.**
  - `amr.service` runs straight from `~/agv_can` (egg-links, plus `agv_core` on PYTHONPATH).
  - S1–S7 and W2–W5 are done in a separate `git worktree`.
  - Tests and the sim run with `ROS_DOMAIN_ID` ≠ 10 and `ROS_LOCALHOST_ONLY=1`.
  - The only `guard.py` change is S2, with its list test.

## 3. Work packages

### AGV-1: W0 and W1, prepare (before AGV-2 starts)

| WP | Work |
|---|---|
| W0 | The local `test_canopen.py` assert split: commit it as a test tidy-up, or drop it **[owner go]**. Tag `pre-one-branch/agv1` = gvievo-main tip and `pre-one-branch/agv2` = `f9ed41a`. Announce the freeze (R4). |
| W1 | Create `merge/one-branch` from the gvievo-main tip and push it for AGV-2 **[owner go]**. |

### AGV-2: S1–S7, port gvievo-sub's own work onto `merge/one-branch`, in this order

Each S is one commit. Its tests must pass on its own: `python3 tests/run_all.py`,
`ruff check .`, `cd amr_ws && ruff check src/`, and the focused pytest files named below.

| S | What | Source on gvievo-sub | Files | Tests |
|---|---|---|---|---|
| S1 | `mls.reset_at_start`: NMT Reset Node to the MLS alone at bus-up. Optional key, default false (`_OPTIONAL_KEYS`), so AGV-1 is unchanged. | ed2ab3c | `agv_core/config.py` (schema, optional key, doc), `mls_track.py` `reset_mls`, `drive_node.py` hook | `test_mls_track.py` (+reset); `tests/test_config.py`: a refusal test for a non-bool value |
| S2 | `read_mls offset-cal`, plus 202Bh in `guard.py` `SENSOR_ALLOWED` | f12a047 | `agv_core/drivers/canbus/read_mls.py`, `guard.py` | `tests/test_canmon.py`: (0x202B,0) moves from the refused check to the allowed list; 1010h/1011h/202Ah, zero point, store and 2070h:06,07 stay refused; the drive deny-list (FREE) is unchanged. `tests/test_mls.py`: offset-cal mode. `EXPECTED_CHECKS` |
| S3 | STO held as a safety stop: link standby with a drive in Switch on disabled and no fault code → hold on the safety cause, not `drive_fault`; `DRIVE_STO_RACE_S` 0.5 s. | 895f5c0 (job/drive_state/line_follow_node parts) | `drive_state.safety_off`, `job.py` (`Inputs.drives_sto`, `_sto_standby`, `_drive_fault_standby`, the module docstring for `drive_fault`), `line_follow_node.py` (`_drives_sto` feed), RUNBOOK paragraph "A safety-circuit stop without the E-stop signal (2026-12-03)" | `test_drive_state.py`, `test_line_emergency.py` |
| S4 | Junction state frozen while held: `steer(held=True)` in HOLD and the resume warning. Includes tape_run's "branch left/right" event. | 895f5c0 (tape_run/site_run/job parts) | `tape_run.py`, `site_run.py`, `job.py` | `test_hold_freezes_junctions.py`; bring the "branch left/right" event assertions in `test_mission_engine.py` / `test_guided_run.py` (their other differences are the RFID double-write) |
| S5 | Guards on junction order sequences: a fork counts as opened by its widest reading (`_fork_sep`, also cleared in `SiteRun.reseat`, from e4dcae8); a sequence's first order taken too early (`CHAIN_EARLY_M`) is re-armed, and faults if it is never taken; `ForkWatch.MIDDLE_SHARE` (a merged-hump reading is unjudged). **Hard prerequisite for C2:** without `CHAIN_EARLY_M`, J-N's order is used at S ≈ 22.3 on every ROW3/STU trip (the 11-25 failure). | b4f0d3c, 788006f, 25974d8 (site_run parts), e4dcae8 (reseat line) | `site_run.py`; `manuals/trip-recovery-vehicle-checks.md` §3a, rewritten for one branch (the STO relabel, frozen junctions, the chain fault holding `relocate`) | `test_site_chain.py`, `test_site_run.py` additions, plus a reseat case: I am at clears `_fork_sep` |
| S6 | endTrip hardening, on top of **gvievo-main's** endTrip: also refuse while the mux has a wheel command out (`Inputs.wheels_commanded`, `line_follow_node._mux_cmd`). The station still gets `CANCEL_REFUSED` with reason `MOVING`. | ac4b314 (that check only) | `job.py` `_may_end_order`, `line_follow_node.py` | gvievo-main's `test_station_end_trip.py`, plus one case: still wheels with a jog command → refused |
| S7 | AGV-2's own files | b4f0d3c, 2fd4587, c095832, 25974d8, f9ed41a, 37150da | `profiles/agv-02.json`, `missions/site-103-shared-agv2.json`, `missions/site-103-agv2.json` (all byte-identical to `f9ed41a`), `tools/shared_site/*`; in `manuals/contract-v1.6.md` the pairs text and the STU U-turn wording (clockwise, release 1.5 m further on, 2fd4587) | `test_agv2_pairs.py`, `test_vda_agv2_pairs.py`, `tests/test_vehicles.py` |

S7 comes last: `agv-02.json` uses `mls.reset_at_start`, which the schema refuses until S1
is in.

What S7 carries in `agv-02.json` compared with gvievo-main's stale copy (gvievo-main's copy must never run on AGV-2):
- `mls.variant` 4 (not 3) and `mls.reset_at_start` true
- `dio.motion_on` [1, 3, 8], `call_lamp` [3], DO3 named "Rotary lamp (move)"
- `panel.start_hold_s` 0.3; `can.supply_pdo_ms` 100; `timing.auto_start_delay_s` 2.5
- `site_mission` site-103-shared-agv2 with `site_groups` ["ROW3", "STU"]

All of these pass gvievo-main's validator except `reset_at_start`.

**Not ported (R2).** AGV-2 will see these changes after the cutover:
- The trip-log summaries and the `trip_report` layout become gvievo-main's. The `power`
  rows also carry rpm/torque.
- The Run page "Job" row shows `job_result` / `at <stop>`.
- **At home** under MANUAL now ends a held trip (15b7689). It is new on AGV-2.
- Boot waits `SAFETY_RESET_SETTLE_S` 5 s through the drives switching on after the safety
  reset (991e8a7). It is new on AGV-2.
- gvievo-main's endTrip code:
  - the bridge adds `reason MOVING` itself;
  - an end with no trip or departed order is answered `CANCEL_REFUSED`, where gvievo-sub
    answered `NO_ORDER_TO_CANCEL`. The station must read both as a refusal; confirm with the
    station session before C2;
  - a REVOKED zone held at the end goes through `zones.trip_ended()` → ZONE_HELD, not
    gvievo-sub's `_zone_lost`.
- Alarm and help texts, and the wording of `panel_io`/`config` docs.

When S1–S7 are done, AGV-2 pushes `merge/one-branch` **[owner go]** and sends AGV-1 the
commit list.

### AGV-1: W2–W6, integrate and check

| WP | Work |
|---|---|
| W2 | Docs, in parallel with S1–S7 (no shared files). README and RUNBOOK: one branch for both vehicles, the vehicle chosen by `vehicle.env`, cutover and rollback (§5); per-vehicle rows (R1): rotary lamp DO02 AGV-1 / DO03 AGV-2, trip cruise 0.48 on both (README says 0.40 for agv-02). `documentation/electrical/01-schematic/io-mapping.md` lamp row per vehicle (gvievo-main still lists DO2–DO7 as spare; follow `documentation/electrical/agent/SKILL.md`). Port gvievo-sub's `manuals/home-hmi-plan.md` §7 "Gap fix (2026-12-10, planned, not built)". Add a line to `manuals/agv-02-plan.md` that one-branch supersedes the two-branch note. |
| W3 | Review S1–S7 against their gvievo-sub sources. Expected empty: `git diff <W1 base>.. -- profiles/agv-01.json missions/*agv1*`. Expected identical to `f9ed41a`: `profiles/agv-02.json` and both AGV-2 missions. No hunk in `gating.py`, the mux or `scanner_fields.*`. |
| W4 | Record the history with `git merge -s ours origin/gvievo-sub`, message "gvievo-sub ported (one-branch plan); content is merge/one-branch". gvievo-sub becomes an ancestor, so a later accidental merge of it is a no-op, not 70 conflicts. |
| W5 | Verify (§4). Update `EXPECTED_CHECKS` deliberately to the new count. |
| W6 | Fast-forward gvievo-main to `merge/one-branch` and push **[owner go]**. |

## 4. Verification before any cutover

1. `python3 tests/run_all.py` (pins agv-01; `test_vehicles.py` covers agv-02), plus `ruff check .`.
2. `cd amr_ws && ruff check src/`, and the focused pytest files from S1–S7 plus
   `test_station_end_trip.py`, `test_trip_log.py`, `test_canopen.py`,
   `test_r25_r27_supervisor_failures.py`.
3. The unified sim, once, sequentially, **on a profile copy with `station.enabled` false**.
   With calling on, the sim reaches the real broker at .250.
   - Steps 1–3 run in the worktree (R7), with `ROS_DOMAIN_ID` ≠ 10 and `ROS_LOCALHOST_ONLY=1`.
4. Cutover pre-check on each vehicle:
   `git diff --stat <running commit> origin/gvievo-main -- '*/msg/*' '*/srv/*' '*/setup.py' '*/package.xml' '*/setup.cfg'`
   - Empty means restart only.
   - Anything listed means `colcon build --symlink-install` first.

## 5. Cutover, one vehicle at a time, owner present

| Step | AGV-1 | AGV-2 |
|---|---|---|
| Before | AGV idle at HOME, no trip; owner stops `amr.service` **[owner go]** | same |
| C1 / C2 | `git pull --ff-only`; §4.4 | `git fetch && git checkout -B gvievo-main origin/gvievo-main`; confirm `vehicle.env` = agv-02 and `validate.sh` identity passes; §4.4 |
| After | owner starts `amr.service` **[owner go]** | same |
| Boot check | BOOT_READY → IDLE → LINE; groups MRU+BTU; map rev8/g14 | BOOT_READY → IDLE → LINE; groups ROW3+STU; rev8/g6; MLS reset logged |
| Rollback | stop, `git checkout --detach pre-one-branch/agv1`, start | stop, `git checkout --detach pre-one-branch/agv2`, start |

The service is stopped across the checkout: it runs from the tree, and a node that respawns or
lazy-imports during a checkout would run mixed code.

AGV-1 goes first, because its tree barely changes (S1–S6 only). AGV-2 goes after AGV-1's
floor checks pass. `~/.amr` (teach, graphs, `zone_seq.json`, logs) and `/data/amr/maps` are
not touched by either switch.

## 6. Floor checks (owner-supervised; a check the operator sees pass counts as PASS)

| # | Check | AGV-1 | AGV-2 |
|---|---|---|---|
| F1 | Power-up, then the safety reset: STARTING waits and BOOT_READY comes with no FAULT tick (991e8a7) | ✓ | ✓ |
| F2 | A normal trip of its own groups, out and back to HOME | MRU + BTU at 0.48 | ROW3 through J-N. The trip report shows the re-arms "a fork … before J-N used the order, more than 1.0 m early" at S ≈ 22.3–22.5 (the ghost forks between ATT and J-N); J-N reads ordered or unjudged, never "other" (S5) |
| F3 | E-stop mid-trip → Reset → Start: the trip continues (S3) | ✓ | ✓ |
| F4 | A protective-field stop standing on J-N → clear → Start: it takes the ordered tape (S4) | ✓ | ✓ |
| F4b | I am at between ATT and J-N, then Start: the J-N order re-arms only once driving (S4 + S5 reseat) | ✓ | ✓ |
| F5 | endTrip from the station: held and still → FINISHED; moving → refused MOVING (S6); ended while holding CLUSTER → ZONE_HELD until released | ✓ | ✓ |
| F6 | Rotary lamp through the warning and the stop call | DO02 | DO03 |
| F7 | STU7–10 trip with the CW U-turn | – | ✓ |
| F8 | Power cycle: one MLS track past J-BMERGE (S1) | – | ✓ |
| F9 | At home under MANUAL ends a held trip (new on AGV-2) | – | ✓ |

## 7. Failure modes and recovery (changes in or near the stop path)

- **S2 `guard.py` 202Bh.**
  - *Failure:* the MLS user offset calibration triggered with tape under the sensor stores a
    wrong offset, and every lateral reading shifts, so the follower runs off-centre.
  - *Barriers:* only the bench tool sends it, behind `--go`, refused while `amr.service` holds
    can0, with a bare-floor prompt.
  - *Recovery:* run `read_mls offset-cal --go` again over bare floor; the tool refuses if it
    sees a track. SICK OI §8.4.5.1 has no "clear offset" object, and each run recalibrates on
    the field seen at that moment. That it *replaces* the old offset is AGV-2's reading; the
    manual does not say so in those words.
  - *Last resort, outside the tool:* 202Ah "set parameters to default" is a supervised
    owner/SICK action. Its effect on the user offset is unverified (confirm with SICK first),
    and it also wipes the variant, marker config, teach lock and TPDO/IMU COB-IDs. `guard.py`
    keeps 202Ah, 1010h and 1011h refused.
  - The teach key (held > 8 s) also runs an offset calibration. Keep `mls.teach_lock` true on
    both profiles.
  - Status: 202Bh has never been written on either AGV.
- **S3 STO hold.**
  - *Failure:* a real drive fault that shows Switch on disabled without a fault code is held as
    a safety stop. The operator then presses Reset instead of power-cycling.
  - *Recovery:* if drive_node then gives the link up (FAULT), the hold is relabelled
    `drive_fault` (`_DRIVE_FAULT_OVERRIDES` includes estop/chain/field). A Start is refused
    while the link is FAULT or the torque is off (start prerequisites). Then power-cycle and
    Recover, as before. Motion still needs the physical Start; nothing here allows motion.
- **S4 junction freeze.**
  - *Failure:* the vehicle is pushed past a fork while held, the fork is not counted, and a
    later order is used at the wrong fork.
  - *Recovery:* the existing wrong-tape / position checks stop the trip. With trip recovery
    that is a `relocate` hold: I am at, then Start, or End trip.
- **S5 sequence guards.**
  - *Failure:* a legitimate fork more than `CHAIN_EARLY_M` before its taught place is refused.
  - *Recovery:* the trip holds `relocate` with the fork named. Then I am at, then Start, or
    End trip, and the taught fork position is checked. The fault text still says "jog back";
    see §8.
- **S6.** It only refuses more often. A refused endTrip leaves the trip as it was.

## 8. Open, for the owner

- W0: commit or drop the local `test_canopen.py` assert split.
- The go for each push (W1, S7 hand-off, W6) and each restart (C1, C2).
- A time slot for the floor checks, AGV-1 then AGV-2.
- The endTrip floor test planned for today on AGV-2 ran on gvievo-sub's code. After C2 it
  is repeated as F5 on gvievo-main's code.
- Brief AGV-2's operators: At home under MANUAL now ends a held trip (F9).
- Follow-up, not in this plan: `site_run` fault texts on both branches still say "MANUAL,
  jog back … Reset", which trip recovery has replaced with I am at. Reword them once, after
  the cutover.
- Housekeeping after C2: AGV-2's local feature branches (end-trip, home-hmi(-main),
  power-log, safety-reset-wait, shared-site-groups(-main), supply-tpdo3) and worktrees
  `~/agv_can-endtrip/-tpdo3/-shared/-hmi/-shared-main`.
