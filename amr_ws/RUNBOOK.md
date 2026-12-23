# Unified AMR operator and cutover runbook

`amr.service` is the intended production service. It starts the hardware base,
operator web app, then enters **LINE** (tracked, the
default) unless the profile is trackless-only, which stays in **IDLE**. It does
not load a map, start a survey, resume a commissioning job or run a route after
boot, and LINE moves nothing until the physical Start under AUTO (with `station.enabled`: or an
accepted station order at HOME under AUTO, see "Station calling"). Surveys and
the AMCL position are on the **Mapping** page (2026-10-28). The web app no longer
draws routes or enters NAVIGATION: the tape AGV is the product, and its one map
(`rev-boiacca-map-01`) is the tape-localization map. The other maps were moved to
`~/amr_maps_archive/` on 2026-10-28.

The physical controls remain authoritative:

- **MANUAL** permits bounded browser jog or a held commissioning plan.
- **AUTO** permits a run only after a fresh physical **Start** edge. With `station.enabled` true,
  and only then, an accepted station order also leaves HOME, once, through the 2.5 s horn.
- E-stop and the FX3/STO chain remain the immediate physical stop path.
- A stale panel, supervisor lease, drive state or command inhibits motion.

The web app is `http://192.168.2.110:5001/`. Its tabs are **Home**, **Run** (tape
jobs on top; machine calls, the trip and its confirmations under them (off, and the rear lidar decides, with `station.enabled`) - one scrolling column
that scrolls to the calls when the site mission is the job), **Manual**, **Alarms** (events), **Mapping** (survey and AMCL
position), and for the engineer **Teach**, **Monitor**, **I/O** and **Params**. Every page has the same left
rail: tiles for Mode, Selector, Drives, Command, Localisation, Run, Wheels and
Generation, with the event log below. A tile with a yellow bar needs attention and
a red bar means a fault or stale data. If the whole rail is greyed out and the
header pill says `DISCONNECTED`, the values are last known, not live. After a
software update, hard-refresh the browser so it does not keep old styles or
scripts: the **↻** button at the top right of every page does
it from the touch panel; Ctrl+Shift+R with a keyboard.

## 1. Normal service operation

```bash
systemctl status amr.service
journalctl -u amr.service -f
sudo systemctl start amr.service
sudo systemctl stop amr.service
sudo systemctl restart amr.service
```

The unit is `Type=notify` with `WatchdogSec=30`: the supervisor pings systemd on
every loop tick, so a WEDGED supervisor (alive process, dead loop) is restarted
like a crash. The web process group is respawned by the supervisor itself, 10 s
apart, three times, after which the Alarms page shows `WEB_DOWN` and the Home
page offers **Restart**.

### Who sees what: operator and engineer

The pages open in the **operator** view: **Home · Run · Manual · Alarms ·
Mapping** (Position and Jog tabs only), and nothing else. Home is one line of state, one sentence of action and one button,
all chosen server-side from the alarm catalogue (`agv_core/alarms.py`, section 4).

The **engineer** view adds Teach (the guided-run orders and the teach tools on one
page; Guide was merged into it on 2026-10-28), Monitor, I/O, Params and the Survey
tab on Mapping,
and on Home opens **More** with the supervisor, readiness and the Restart tape layer /
Recover / Restart service buttons (the old Status page, merged 2026-10-24). Press `Op` in the header and type the PIN; press `Eng` to go back.

**Drive faults (2026-10-28).** A latched drive alarm (8130h and the like) clears
only with a power cycle: switch the drives off and on, wait for them to boot,
then the engineer presses **Recover**. Recover acknowledges the drive link
(`/drives/ack_fault`) and is refused while a run still holds or asks for the
drives (stop or Reset the run first); its answer is drive_node's, word for word,
"cleanup owed" included. There is no alarm-reset wiring. **One drive lost trips
both** on purpose: when one drive goes silent, the PC withholds its heartbeat
and the healthy drive trips 1016h (8130h) too, so both need the power cycle
(owner decision, unified plan §1 item 4).
The PIN is **1805** by default and lives in `~/.amr/web.json` (0600, created on
first run) or in `AMR_WEB_ENGINEER_PIN`, never in the repository. It is a mistake
guard, not security: every endpoint is still reachable directly on the network,
and the vehicle is protected by the physical panel and the supervisor's lease, as
it always was.

A healthy start reaches `IDLE`, with the base and web processes running and no
mapping/navigation layer. The Home page must read `READY` with nothing standing.
In the engineer view, Home → More and the rail must show:

- Supervisor `IDLE`, with no red FAULT tile under Home → More;
- Selector `MANUAL` or `AUTO` (not `STALE`/`INVALID`) and Drives `ARMED` or `OFF`, without a red bar;
- Command `none` while untouched;
- Active map `—`, Localisation and Run `–`.

Stopping the service revokes the control lease first. The supervisor then stops
the active layer, base and web process groups. The base shutdown
zeros wheel commands, clears the drive heartbeat consumer and de-energizes the
drives; the panel owner drives its output coil low. After stop, check that no
child remains:

```bash
systemctl show amr.service -p ActiveState -p SubState -p MainPID -p Result
pgrep -af 'amr_|nav2|slam_toolbox' || true
```

Do not use process-name kills during normal operation. The supervisor owns the
child process groups and performs bounded SIGINT → SIGTERM → SIGKILL cleanup.

### Tape or trackless: the profile's `tracked` key

One vehicle, two products, chosen by a single top-level key in
`profiles/<name>.json` and read once at boot:

| `"tracked"` | boots to | offered | refused with |
|---|---|---|---|
| `false` (default, the SLAM AMR) | `IDLE` | surveys and the AMCL position (no routes on the web since 2026-10-28) | LINE: "this vehicle is trackless (profile tracked=false)" |
| `true` (the magnetic-tape AGV) | `IDLE` → `LINE` by itself | the tape follower (physical Start under AUTO, or a station order at HOME with `station.enabled`; no software arm) | surveys, NAVIGATION: "this vehicle is a tape AGV (profile tracked=true)" |
| `null` (both, agv-01) | `IDLE` → `LINE` by itself (since 2026-10-08) | both: the tape follower, and a survey on Mapping (started from LINE) | nothing by product |

The Home header's mode shows `LINE` and `/api/state` carries `product`
(`"tape"` / `"slam"`). Switching = edit the key, then
`sudo systemctl restart amr.service` (the key is missing → the profile refuses
to load and the service does not start; the error names it). The boot entry
into LINE happens at boot. Jogging needs no mode change (MANUAL jogs in LINE too).
Since 2026-10-29 there is no navigation switch: on a tape vehicle (`true`/`null`)
IDLE is a way through, not a mode to park in. A saved or aborted survey and a
**Recover** pass through IDLE and go back to LINE by themselves; if the tape
layer cannot start, that swap faults and the next Recover tries once more. The
web has no IDLE button. The engineer's one mode button is Home → More →
**Restart tape layer** (LINE → LINE: stops and starts the tape layer, which
loads a map or graph selected on Teach; from IDLE it enters LINE). A
commissioning plan, which needs IDLE, is CLI only: `ros2 service call
/amr/mode/request amr_interfaces/srv/RequestMode "{target: 1}"`. Like every
mode change these move nothing and are refused unless the vehicle is stopped,
nothing is running (the follower armed or running included) and there is no
emergency.

**The LINE follower's rules (after the 2026-09-21 review fixes):**

| Event | Follower | To continue |
|---|---|---|
| `station.enabled` only: an accepted station order at HOME, under AUTO | ARMED as for a Start, once; the torque wait is `station.order_torque_wait_s` | a refused or cancelled order stores nothing: the station may send again |
| physical Start under AUTO from IDLE or DONE (2026-10-07: no Arm button) | ARMED if every prerequisite holds: the drives power up and the alarm horn sounds for `timing.auto_start_delay_s` (2.5 s), then RUNNING with the movement horn; otherwise stays IDLE, "Start refused: …" in the event log | fix the cause, press Start again (a refused press is dropped, never remembered) |
| drives not powered within `timing.premove_timeout_s` (8 s) of a Start | back where the Start came from, "Start cancelled: drives did not power up" | release the E-stop, Reset the safety relay, Start |
| selector leaves AUTO, or the supervisor withdraws LEASE_LINE | FAULT `authority` at once, not after the 0.5 s grace | Reset, Start |
| Reset (any state but IDLE) | IDLE | Start |
| field violated | HOLD `field` | resumes by itself 2 s after clear (`auto_resume_hold_s`) |
| torque lost with the field clear — also while already held for `drives`/`rate`/`track` | HOLD `estop`, drives to standby | physical Start (the 2.5 s warning again) |
| no fresh `/output_paths` (0.5 s) | Start refused ("protective field state unknown"); a torque loss counts as `estop` | scanner driver up |
| tape samples under `line_min_track_hz` (profile), or fewer than 3 seen, or SDO | Start refused / HOLD `rate` | MLS TPDO stream (`nmt_starts` in diagnostics) |

> **Branching (2026-10-08):** every run takes the LEFT track at every diverter and merge:
> `branch_default` is `left` in `missions/empty.json` (plain line following); guided
> missions take branch orders by hand. The RIGHT trial flag is gone.

Speed: the tracked speeds and the MLS marker zones that grant HIGH are written once, in
`manuals/rfid-tag-table.md` ("Speeds", "Speed zones"); the profile `autopilot` block holds
the values. A warning field halves either. In the sim the launch passes
`field_source:=assume_clear` (no scanner there); never on a vehicle.

## 2. Survey a map and give AMCL its position (`Mapping` page)

Nothing here moves the vehicle except browser jog and the preset moves, both under
**MANUAL**. Mapping is one page (2026-10-28, replacing Run trackless, Maps, Routes,
Review and Continue survey): a **Map** list over three tabs, **Survey** (engineer),
**Position** and **Jog**, beside one map. While surveying the map is the live grid;
otherwise it is the revision picked in **Map**, with the live scan (on the AMCL map
only) and the taught tape graph.

Before you begin:

- The service is in `LINE` or `IDLE` (Home → More) and the drives are operational.
- Someone is at the vehicle with the E-stop in reach, and the area is clear.
- The selector is on **MANUAL**.
- Mark a start position and heading on the floor (tape an arrow). The survey
  begins and ends there.

**Station link.** A far trip can lose `agv_field`; a running trip carries on, because the job has no
network input. `agv-wifi-reconnect` rejoins as soon as the AP is heard, repairs a dead link (`nmcli con up`,
then a reload of `iwlwifi` if the radio is stuck) and logs every action: `journalctl -u agv-wifi-reconnect`.
`STATION_LINK_DOWN` and `STATION_LINK_UP` in the event log give the trip position and how long it was down.
At home with no link for over 60 s, `STATION_LINK_HOME` stands on Home and Alarms until it comes back. Machine
calls cannot reach the AGV until then. To measure recovery, see `tools/wifi_recovery_test.sh`.

**Header (top right).** The Wi-Fi readout shows the robot's link on `wlp1s0`
(SSID and dBm; red `no link` when `agv_field` is out of range). Next to it, **NET**
shows whether the ROBOT reaches the internet (green dot = online, red = offline,
rechecked every 4 s by a TCP connect to 1.1.1.1 / 8.8.8.8 on 443; hover for the
round trip). Both are information only: nothing on the vehicle needs Wi-Fi or the
internet. ROS runs on loopback, the lidar and the I/O island are wired, and the
pages are served by the robot itself. Without `agv_field` the tablet cannot reach
the pages (use a wired or USB connection), and boot waits at most about 30 s for
NetworkManager before `amr.service` starts.

**Jogging.** A jog pad appears on the Manual page and on Mapping → **Jog**. Hold
a pad button, or hold W/A/S/D or the arrow keys, to drive. The held button turns
blue. Releasing stops the vehicle, even if you let go before the page has
received its jog session. So do Space, Esc, the centre **Stop** button, switching
browser tabs or windows, and typing in a text field. There is one manual speed, the
pendant's (2026-10-02; 0.60 m/s since 2026-10-28; the server caps jog at it and 0.39 rad/s).
The diagonal buttons drive like the pendant: the fast wheel at 0.60 m/s, the slow one at
66 % of it. Left/Right spin at 0.39 rad/s (0.27 while surveying). Check the survey's
return review (see below) after the first survey at 0.60.

**Drive power (2026-10-08).** The drives are not powered while idle: they sit in
standby (CANopen up, wheel counts read, power stage off). Under **MANUAL** they are
powered only while the **Manual Arm** switch (DI08) is on; jog pad, pendant, survey
moves and commissioning moves do nothing with it off (Home shows Drives `OFF`,
reason "Manual Arm (DI08) off"). Under **AUTO** they are powered by a run: every
move after a Start first sounds the alarm horn for 2.5 s (tape and trackless alike),
holds that wait for Start drop to standby, holds that clear by themselves keep power.

**Stop call (2026-11-13, manuals/stop-call-alarm-plan.md).** Parked at a stop for attach /
release (line hold `station`, `payload` or `trolley`) under AUTO, panel_node pulses the
alarm horn (DO01) 1 s on / 2 s off until Start; the Start's 2.5 s warning follows continuous.
The rotary lamp (`dio.call_lamp`, DO03 on AGV-2) flashes with it, and is on through the Start's warning and while the wheels turn. The
movement horn follows the warning without a gap (`panel_io.Departure`, at most 1 s until the wheels turn).
MANUAL, Reset or a LineState older than 3 s silences it. Event `CALL_ALARM` logs each
on/off. Tune or switch off with `dio.call_alarm_on_s` (0 = off) / `call_alarm_off_s`
(0 = continuous) in the profile; a service restart applies it.

**Phantom panel images (2026-09-17, 2026-10-24).** The DIO island has delivered input
images in which several bits change at once for ~1 s with nobody at the box (Manual Arm
reads off, plus Start, Reset, the selector or a pendant button). Two guards discard them:
the selector and a pendant button changing together are withheld for 1.5 s, and a Start or
Reset edge in the same or the next scan as any other input change is ignored. Both log a
`PANEL` warning "panel image suspect: ... (raw DI 0x....)"; if a real press was ignored,
press again. These guards only take authority away; the FX3/STO path is unaffected.

**Pendant.** The hard-wired jog pendant on the DIO island works under the same
authority as the jog pad (selector **MANUAL**, Manual Arm on, no fault) and
needs no browser. Hold a direction button to drive; releasing it stops the
vehicle. Opposing buttons pressed together cancel each other. A button
already held when the pendant becomes able to drive (power-on or a panel
reconnect, the selector turning MANUAL, Manual Arm switching on) does nothing
until it is let go and pressed again (2026-10-28; the I/O log says "held at
enable: release it"). The pendant outranks the jog pad while a direction is held. Speeds (2026-09-19, mux
parameters in `base.launch.py`): FWD/RVS 0.60 m/s (`pendant_v_m_s`, the jog pad's speed too;
0.60 since 2026-10-28 - it was tried on 2026-09-19 and reverted after a survey came out
rotated, which the 0.27 rad/s survey spin cap below was then added for); FWD/RVS
with LEFT/RIGHT arcs with the slow wheel at 66 % of the fast one
(`pendant_turn_ratio`, fast wheel 0.60 m/s, slow 0.40); LEFT/RIGHT alone
spins in place at 0.39 rad/s (`pendant_w_rad_s`). **While surveying** (mode MAPPING)
every manual spin, pendant and jog pad alike, is capped at 0.27 rad/s (mux
`survey_w_max_rad_s`): a fast spin smears the scans the map is built from. Manual sources follow an
S-curve: acceleration builds at 1.0 m/s³ to 0.3 m/s² (`manual_jerk`,
`manual_a_max`), so 0 → 0.60 m/s takes about 2.3 s. Releasing a button is not
shaped by the mux: the command drops to zero at once (held, not latched) and the drives
brake on their own 6084h ramp, 3200 r/min/s = 1.0 m/s² (0.60 m/s → 0 in 0.6 s, ~0.18 m). Wiring
(profile `pendant`, 0-based DI channels): FWD DI04, RVS DI05, LEFT DI06,
RIGHT DI07. The IO page shows the live bits under those names.

### A. Survey a map (`Mapping` → **Survey**)

1. Park the vehicle on the floor mark, facing the marked heading, and keep it
   **still**.
2. Fill in **Map id**, using letters, digits, `_` and `-` only (for example
   `line_section`). Fill in **Start mark** (for example "tape
   arrow A, facing the rack ends").
3. Press **Start survey**. The supervisor switches to `MAPPING`, and
   this takes a few seconds. The state box then shows
   `MAPPING map <id>  surveying '<id>' from (x, y, heading)`.
   - `not ready: vehicle is moving`: stop and press again.
   - `not ready: IMU not calibrated`: the IMU calibrates during the first
     ~2.3 s of standing still after the service starts. Wait and press again.
   **Preset moves** (2026-09-19, Mapping → **Jog**, only while surveying):
   type a distance and press *Forward* / *Reverse* (0.05–10 m at 0.30 m/s), or a
   *Left* / *Right* spin of 20, 30, 45, 90, 135 or 180° (0.20 rad/s). Press once: the vehicle
   drives the whole move by itself under the same authority as the jog pad
   (selector **MANUAL**). **Any pendant button, the E-stop, the selector, the jog
   pad or *Stop move* ends it at once.** After each move the page reports how far
   SLAM corrected the vehicle's position during it; a red "the map may have
   slipped here" (a heading correction of 2° or more) means the scan matcher
   probably took a wrong alignment: back up and drive that stretch again, slowly.
   **"the map is broken from here"** (5° or more in one move) is a wrong scan
   match that is already part of the map, and driving it again does not undo it.
   **Abort the survey** and start again, or continue from the last saved revision
   (A1). On 2026-10-23, two 20° slips went unnoticed and the loop never closed
   (2.9 m at the start mark).
   Smooth preset moves and slow spins are what the mapping copes with best in
   large open areas. On a large site, survey in parts: close each part at its
   start mark, save it, and **Continue survey** from there (A1). A bad slip then
   costs one part, not the whole site.
4. Drive the area slowly with the jog pad. Watch the map: grey and black
   cells grow, the green arrow is the vehicle and red points are the current
   scan.
   - Drive every aisle the vehicle will use, and a little beyond.
   - Pass junctions and loop back over areas you have already mapped, so SLAM
     can close the loop.
   - Avoid fast turns in place. If walls start to look doubled, slow down.
5. Drive back to the **same floor mark and heading**, stop, and press
   **Returned to start**. The page shows the closure: how far SLAM thinks the
   vehicle is from where the survey started (`dx`, `dy`, `dyaw`). The state is
   `RETURN_REVIEW`.
   - Small values, a few cm and 1–2°, with walls that look single and straight
     mean a good map.
   - If the values are large or walls look doubled, you can drive another loop
     and press **Returned to start** again, or abort.
6. Optionally fill in **Review note** (for example "span 12.00 m measured
   11.96"), then press **Save map revision**. The state goes `SAVING` → saved,
   and the supervisor goes back to `LINE` on its own (through `IDLE`).
7. The map appears in the **Map** list as `<id> rev N`. A revision never changes
   after it is saved. Surveying the same map id again creates `rev N+1`.

**Abort survey** discards the survey and goes back to `LINE` the same way. You cannot change
mode while an unsaved survey exists: save it or abort it first. A new
survey can start straight away, with no service restart.

**`SLAM STALLED N s`** in the session message (also refused by "Returned to
start" and "Save") means slam_toolbox stopped consuming scans while the scanner
is still publishing: its process has hung. The live map freezes and the pose
falls back to `odom` a few seconds later. Nothing recovers it: abort and start
the survey again (a fresh slam_toolbox is launched). SLAM and AMCL read
`/scan_gated` (scan_gate_node), which releases each scan only once its odometry
transform exists, to keep them off the tf2 code path that hung on 2026-09-17.

### A1. Continue a saved survey (`Mapping` → **Survey**)

A large area does not have to be surveyed in one go (2026-10-23). Save part of it,
and later keep surveying **the same map** from wherever the vehicle stands, as long
as that spot is inside the saved map. slam_toolbox loads the saved pose graph, so
old and new parts close loops with each other like one survey. The save becomes
the next revision of the same map id; the saved revision is not changed.

1. Stop the vehicle somewhere **inside the saved map**, preferably where walls or
   pillars run in two directions. Selector **MANUAL**, mode `IDLE` or `LINE`.
2. Pick the revision in **Map**. The **Pose graph** tile under *Continue the
   selected map* says whether it can be continued (surveyed or continued
   revisions can, merged ones cannot).
3. Say where the vehicle is:
   - **Where its survey ended**: the vehicle has not moved since that save.
   - **At its start mark**: parked on the map's floor mark, at its heading.
   - **Drag pose on map**: drag from the vehicle's position towards its
     heading. About 1 m and 30° is close enough.
4. Optionally describe the spot (**Start mark**), then press
   **Continue survey**. The robot matches the live scan against the saved map
   around your pose first:
   - `continue refused: the scan fits the saved map poorly here`: the pose is off,
     or the vehicle is outside the mapped area. Correct the pose, or drive further in.
   - `continue refused: ambiguous`: another pose fits almost as well (a long
     corridor, repeated rack rows). Move to where the walls run in two directions.
   - Nothing has loaded after a refusal: press again.
5. On a good match it loads the pose graph. This takes up to about two minutes for a
   large map. The Survey tab then shows `MAPPING`, `continues revN`, and the scan
   match score.
   - `... loaded, but SLAM put the vehicle ...` or `... could not load ...`: the
     supervisor goes to FAULT. Press **Recover**, then start again.
6. Survey as in section A.
7. **Returned to start** means the map's **original** start mark, in the same frame.
   Driving back to it measures the closure of the whole map, old and new. You can
   also press it where you are and save, as with a partial survey; the closure
   numbers then mean nothing.
8. **Save map revision**. The new revision's info tile says `continued from revN`.

- Keepout and dynamic masks of the continued revision are **not carried over**:
  the new revision is a fresh map.
- The tape graph belongs to a revision: re-teach it on the new one (Teach → Pass:
  **Select map**).

### B. Give AMCL its position (`Mapping` → **Position**)

AMCL runs on one map at a time; the **AMCL map** tile names it. In LINE that is
the tape-localization map the line layer started with (Teach → Pass: **Select
map**). Home's **Set position** button opens this tab.

1. Keep the AMCL map selected in **Map**. **Set initial pose on map** and
   **Confirm** are greyed out while another map is in view, and a pose drawn on a
   map that is no longer the AMCL map is refused.
2. At HOME press **At home** (the taught pose, also on the Home page), or on the vehicle's panel, selector
   MANUAL, hold **Start and Reset together for 0.3 s** (2026-11-11, 0.3 s since 2026-12-22; same checks, logged as "panel"): the AGV confirms by itself in
   about 3 to 6 s, and step 3 is only needed if it can't, in which case Home says why. Elsewhere press **Set initial
   pose on map**, press the vehicle's real position on the map, **drag towards the
   way it faces** and release; **Pose = survey mark** puts it on the map's floor
   mark. Localisation shows `CHECKING` and the red scan points should lie on the
   map's walls. If not, set the pose again. A short jog (about 0.5 m forward and
   back, a small turn) helps it converge.
3. Wait until **Can confirm** shows `YES`: covariance small, **Scan match** ≥ 0.6,
   sensors fresh (ages over 1 s turn yellow). A new pose or **Reset** clears the
   earlier evidence. Check yourself that the red scan overlays the walls, then
   press **Confirm: scans align**. The state becomes `READY`. **Reset** starts over.

| Localisation | Meaning |
|---|---|
| `UNLOCALIZED` | No initial pose yet. Set one. |
| `CHECKING` | Pose given, converging. Confirm once `can_confirm` is true and the scans align. |
| `READY` | Confirmed. |
| `LOST` | A sensor went stale, uncertainty grew, or the pose jumped. Parked at HOME with station calling on, it re-seeds AMCL and rechecks by itself. Otherwise set the initial pose and confirm again. |

Map clean-up and dynamic areas are no longer on the web (2026-10-28); the shell
tool still writes a derived revision:

```bash
ros2 run amr_mission map_edit --map <map_id> --rev <N> \
    --dynamic-rect 4.0 -1.5 6.5 -0.4 --note "trolley bay by rack C"
```

## 3. Diagnostics

Use `/monitor`, `/io`, `/alarms` and `/params` for read-only diagnosis. The
pages consume owner-published snapshots; opening more browser clients must not
create another CAN or Modbus poller. Drive-alarm reset remains a physical power
cycle where required by the drive procedure.

The blind-run page (`/commissioning`) was removed from the web app on 2026-10-24.
The commissioning node still runs in the base (`/amr/commissioning/plan`,
`/amr/commissioning/clear`, evidence in `~/.amr/commissioning/`), but nothing in
the web app plans or clears a job any more. While a plan is held or running, jog
and mode requests are refused; drop it with
`ros2 service call /amr/commissioning/clear std_srvs/srv/Trigger`.

**Profile position (PP) is locked** (`pp.enabled: false` in the profile). The
motor is a BLMR6400SKM-GFV-B (400 W, 1:30 gearhead). The BLV-R manual requires
motion-extension mode for that combination, and no positioning type offers it.

There is no vendor confirmation. Running PP is an internal decision to accept
that risk, bounded by the drive settings below, the 0.30 m/s PP speed cap for
the first sessions, and a bench test on blocks before the floor.

Unlock PP only after all of these:
- **Drives:** a person has set, in both drives with MEXE02, then saved and power-cycled:

  | MEXE02 parameter | Object | Value |
  |---|---|---|
  | Max torque | 6072h | 10000 (default) |
  | Position deviation alarm (p6) | 6065h | 36000 |
  | IN-POS positioning completion signal range (p7) | 6067h | 1000 |
  | Halt option | 605Dh | 1 (default) |
  | Stopping method at alarm generation (p6) | 605Eh | 2 (default) |
  | Quick stop rate (p7) | 6085h | 1600 (also shortens alarm stops in PV) |
- **Profile:** those values are entered under `pp.expect`, and `pp.vendor_ref` records who decided, when and on what basis (`manuals/obsolete/agent-prompts/pp-profile-fill.md` does both, reading the drives back first).

Software never writes those objects. Before every PP move the drive owner
reads them back from both drives and refuses the move on any difference.

A PP move is held, not latched. It halts (controlword Halt, on the profile ramp) on any of:
- the commissioning job stops re-sending it for 0.2 s;
- the supervisor lease loses COMMISSIONING or changes generation;
- the panel is not a fresh, valid MANUAL;
- a drive raises a following error (6041h bit 13);
- twice the planned time plus 2 s passes.

A halt not confirmed at rest within 3 s faults the drive owner and withholds
the PC heartbeat, so the drives' own 1016h reaction takes over. Bench first,
on blocks:
1. PP refused while locked.
2. A deliberately mismatched value refused.
3. One wheel turn at 0.1 m/s lands within the position window.
4. Selector to AUTO mid-move halts.
5. Stopping the commissioning node mid-move halts within 0.2 s.
6. `kill -9` of drive_node trips 1016h.

### Controlled stop input QSTOP (planned, set only once Q4 is wired)

The safety controller output `-KE2:Q4` will drive IN2 (pin 18) of both drives
as QSTOP: on a safety stop the drives brake at the quick stop rate, then the
safety controller removes torque (STO) at standstill (circuit diagram pages 42
and 50; `documentation/electrical/01-schematic-iec/q4-controlled-stop-plan.md`).
Set in both drives with MEXE02, then save, power-cycle and read back:

| MEXE02 parameter | Value |
|---|---|
| DIN2 input function | 4: QSTOP |
| DIN2 inverting mode | 1: invert (0 V = stop) |
| QSTOP input action | 2: deceleration stop, current cut off after stopping (default) |
| DIN2 ON signal dead-time | 0 (default) |
| Quick stop rate (p7), 6085h | 1600, as in the PP table above |

**Do not set DIN2 before Q4 and IN-COM are wired.** With inverting on, an
open IN2 is a held quick stop: the drives sit in Switch on disabled and will
not enable. While QSTOP is held the drive state looks the same as STO held.

### MLS marker codes (bench, 2026-10-09)

Markers are short 15 mm strips of south-up tape beside the north-up track. The MLS
decodes them itself (SICK standard mode). Codes 1–3 are used: 30 mm, 60 mm, and 60 + 30 mm
from the track centre. The plan, the bench tests B0–B7 and the reasoning are in
`manuals/mls-marker-plan.md`, and the layout drawing is
`documentation/layout-reference/mls-marker-codes-standard.html`. Markers appear on Home
and in the event log (`LINE_MARKER`). Since 2026-10-09 **the markers
decide speed**: the mission's `high_zone` names an outer and an
inner marker code (`basic-high-left`: outer 2, inner 1), and that pair grants HIGH (`manuals/rfid-tag-table.md`,
"Speed zones"). A zone marker counts only while RUNNING, line good and within 30 mm of the
tape centre; the marker stream going down or losing events drops to NORMAL. To run NORMAL
only, pick a mission without a `high_zone` (plain line following, `basic-right`). No marker
changes the run's state.

Every command below needs `amr.service` stopped, and every write goes through `guard.py`:

```bash
python3 -m agv_core.drivers.canbus.read_mls snapshot              # marker objects, polarity, teach lock
python3 -m agv_core.drivers.canbus.read_mls markers --nmt --seconds 60   # every marker / polarity change
python3 -m agv_core.drivers.canbus.read_mls marker-level           # Hall profile: marker peak vs the 30 % level
python3 -m agv_core.drivers.canbus.read_mls set-markers            # dry run; --go writes, resets node 10, reads back
```

- **Always on (2026-10-23):** there is no profile switch; `mls.markers_enabled` is retired and a
  profile that still has it is refused. When the sensor is not configured to match, drive_node
  publishes no marker events and Home shows "sensor not set up": zone missions run NORMAL and a
  marker run refuses Start.
- **Polarity lock:** `set-markers --polarity-lock` (202Dh:05) only after a full lap with
  `markers` has shown `north` everywhere. With the lock, south-up track is invisible to the
  sensor.
- **Teach key:** `set-markers` locks the sensor's capacitive teach key (2029h = 1). Any
  future zero-point, inversion or offset-calibration step done on the keypad must first
  unlock it with an SDO write of 2029h = 0. Don't run an offset calibration over tape
  (manual p. 44).


## Station calling (`station.enabled`, manuals/station-call-plan.md)

Machine calls from the station PC over MQTT (broker `192.168.2.250:1883`). A subset of VDA5050 3.0.0, not compliant.
**Default off:** no bridge is launched, no order path exists, hand trips run as before.

- **Turn on:** set `tape_loc.live: true` and `station.enabled: true` in the profile, `validate.sh`, restart the service. Needs paho-mqtt (`alpha-setup.md` 5.2) and `$AMR_STATE_DIR/station-mqtt.json`, mode 600. The first real departure is the named approval in the plan's P9.
- **Turn off:** `station.enabled: false`, restart. Rear lidar hardware has its own setting (`rear.source`).
- **Trolley state unknown:** without a calibrated rear lidar (`rear.source` `none`, or `monitor` as on both AGVs today) every order and every hand trip from HOME is refused, unless `station.no_trolley_run` is on: then a physical START at HOME confirms the trolleys are off (`manuals/home-start-confirm-plan.md`).
- **At HOME under AUTO, treat the vehicle as about to move.** Set the selector to MANUAL before working on or around it.
- **At home** needs the selector in MANUAL. After a restart or any wheel movement at HOME: MANUAL, At home, confirm the scans align, AUTO, 5 s. Press it looking at the vehicle: heading is not measured. On the panel: MANUAL, hold Start + Reset together 0.5 s (each button pressed fresh; once per hold). Never under AUTO, where Start alone is a departure. **Pressed in MANUAL while a trip is held, it ends that trip** (since 2026-12-23, as on AGV-1), then sets the position.
- **Clear in FAULT** is refused: press Reset on the panel.
- **Released and Trolleys off** are refused: the rear lidar decides, or with `station.no_trolley_run` the START at HOME.

| `NOT_READY` reason | Means | Do |
|---|---|---|
| `NOT_AUTO` | selector not AUTO, or the panel is stale | selector to AUTO |
| `NOT_AT_HOME` | not at HOME, or a wheel moved since At home or since arrival | MANUAL, At home, AUTO |
| `LOCALIZATION_NOT_READY` | no fresh scan match since At home | wait: parked at HOME it rechecks by itself. If Home shows a failure, MANUAL, At home, AUTO |
| `TAPE_NOT_SEEN` | no tape under the sensor | put the AGV on the tape |
| `FAULT` | the job is in FAULT | Reset |
| `TORQUE_TIMEOUT` | a warning found no torque: E-stop or safety chain | release the E-stop, press Reset |
| `TROLLEY_PRESENT`, `TROLLEY_UNKNOWN` | trolley in the zone, or no fresh rear lidar reading | move it clear, or call maintenance |
| `REAR_FIELD_NOT_CLEAR`, `REAR_FIELD_UNKNOWN` | rear field violated, stale, or its monitoring case not proven | clear it, or call maintenance |
| `PREREQUISITE` | front field, drives, lease or tape reading | as for a refused Start |
| `SITE_NOT_LIVE` | the site mission is not the job | select it on Run, or set `tape_loc.live` |
| `LOCAL_TRIP` | a call from Run → Calls is waiting or running | finish or cancel it |
| `SETTLING`, `HOLDOFF` | 5 s after a change at the vehicle; 15 s after a cancelled warning | wait |

**After an aborted call** (selector, Reset, tape loss, wrong branch): the station closes the call and does not retry. The AGV may be anywhere and may hold a trolley. MANUAL, bring it to HOME, take the trolley off, At home, AUTO. A Reset after an E-stop does **not** abort the trip (owner O-3, 2026-11-16): the trip is held as `estop` and goes on after release, Reset, Start. Any other Reset during a trip still aborts it.

## Rear lidar (`rear.*`, both AGVs since 2026-12-22)

A second nanoScan3, read over Ethernet through the DIO module's second port (`enp2s0`): lidar `192.168.1.11`, UDP to
`192.168.1.10:6061`. **No performance level: it is software, not the safety stop, and does not protect people.** Its safety
outputs are not wired to the FX3.

- **What it does** (`rear.field_check: stop`): something in the rear field brings every AUTO drive to a stop within 0.40 m,
  like front warning field 2, with the warning horn. When the field is clear the horn sounds 2 s longer, then the AGV goes
  on by itself. Anything back in the field starts the 2 s again. MANUAL is never affected.
- **No data from it stops AUTO too** (`REAR_DATA_LOST`). Check its power and cable, and the DIO module: the cable runs
  through it. In MANUAL the AGV can still be driven.
- **The fields** (`profiles/rear/rear_scan_fields.json`): *straight*, 0.7 m to each side of the lidar, and *turning*, a small
  area right behind the AGV. The straight one is used only when the AGV drives **straight and at high speed**: the
  AGV-to-trolley angle, calculated from the wheels, must be within 3 deg (about 10 m of straight driving after a start or a
  10 s stop) **and** the speed at least 0.75 m/s (`rear.field_fast_mps`). It is left from 4 deg or below 0.70 m/s. At the
  normal speed and at normal+ (0.65 m/s) only the turning field watches.
- **What it does not see:** anything beside the AGV below 0.70 m/s, or further than 0.7 m to the side at any speed; the
  gaps between trolleys; most of the area beside them.
- **It does not go on although nothing is there:** a trolley wheel may stand in the field. MANUAL, drive clear, AUTO, Start.
- **Parked in a crowded place AUTO will not start.** Drive into the open in MANUAL first.
- **Settings:** `rear.field_check` `off`, `warn` (message and trip log only) or `stop`; then restart. `rear.source` stays
  `monitor`: `scanner` lets the trolley detection into the trips, and that is not calibrated yet.
- **After a trip:** `python3 tools/trip_report.py` shows how long and how often the fields were occupied.
- **Look at it live:** `ros2 topic echo /amr/rear/field`. `validate.sh` warns when the lidar does not answer.

## Larger front warning fields at high speed (`lidar.fast_*`)

The front nanoScan3's own three fields work at every speed as before. At high speed `cmd_mux` also checks the scan against a
larger warning 1 and 2; the stricter one wins. **No performance level: software on Ethernet data.** The protective field and
the scanner's settings are not touched.

- **AGV-2** (length ahead of the scanner x full width): warning 1 1.70 x 1.10 m, warning 2 1.14 x 1.00 m. Its scanner's own are
  1.20 x 0.90 m and 0.64 x 0.80 m. AGV-1 has its own sizes: never copy one to the other.
- **On** when the trip asks for 0.55 m/s or more, **off** at 0.52 m/s or less (asked for and driven). What the trip asks for
  counts, not the speed after a warning: otherwise the AGV would speed up at the object again.
- **No usable scan at high speed stops AUTO** like warning 2. It goes on by itself when the scan is back.
- **It slows or stops beside a wall or machine:** the fields are 0.10 m wider on each side than the scanner's. Events
  `FIELD_WARNING` with "high-speed" in the text say where and how far.
- **Settings:** profile `lidar.fast_field_check` `off`, `warn` (event `FIELD_FAST_TRIAL` only) or `stop`; then restart.

## 4. Fault recovery

Every code below is a row in `agv_core/alarms.py`; the operator sees the title and
the action, this table adds the engineer's note. Regenerate after changing the
catalogue: `python3 -m agv_core.alarms --md` (tests/test_alarms.py fails if this
block and the catalogue disagree). The laminated card is `--card`.

### After an E-stop: release, Reset, Start (emergency-suite plan Part B, 2026-11-16)

The PC reads the E-stop from DI09 (Flexi Soft Q3, `panel.di_estop`; HIGH = pressed, LOW or no
signal = normal, owner 2026-11-16; informational only). A DIO link gap is never an E-stop. The Flexi Soft has
already taken STO in hardware; the PC only explains the stop and adds no-motion layers (no
drive power, no lease, the mux selects nothing, all panel outputs LOW). Every web page but Home
shows a red **EMERGENCY STOP** banner with the time since and three steps, ticked as they are
done; Home shows the same in its status tile. There is no web Reset: only the cabinet button.

1. **Make the area safe, then release (twist) the E-stop.** The banner ticks step 1 and asks for
   Reset (`ESTOP_RESET_NEEDED`). A Reset pressed with the E-stop still in does nothing.
2. **Press the yellow RESET on the cabinet.** The banner says "resetting…" while the drives leave
   STO (drive_node sends Shutdown to standby drives after the Reset), then clears. If it says
   **Reset did not take** (`ESTOP_RESET_FAILED`, after `panel.estop_reset_timeout_s`), check the
   E-stop is out and press Reset again; if it repeats, call the engineer (FX3 diagnostics, both
   drives' statusword on Monitor).
3. **Press START.** An E-stop never ends a run (owner O-3): a moving run (LINE, NAVIGATION, a
   station trip) stopped in the `estop` hold (`ESTOP_HOLD`) and now continues where it stopped,
   after the pre-move warning, at NORMAL speed on tape. The Reset in step 2 does not abort it.
   Start or a new order pressed before NORMAL is refused at once, with no warning.

Jog: under MANUAL the pendant (and the web pad) must be released once after NORMAL before it
drives again. A survey move (Mapping) ended by the E-stop is not resumed: start it again; the
mapping session itself goes on. A stop with the E-stop **not** pressed and the front field clear
is `SAFETY_CHAIN_STOP` (the hold cause `chain`): no banner, press Start once the cause is clear.
A protective-field stop never raises the banner and still resumes by itself.

**A safety-circuit stop without the E-stop signal (2026-12-03).** With `panel.estop_signal_enabled`
false (both AGVs today) the PC cannot see DI09. When the Flexi Soft takes STO under a running run (the
E-stop, or an E-stop input fault such as a blinking I1/I2 pair), the drives sit in Switch on disabled
with no fault code: the run is held as `estop`, not `drive_fault`. Clear the cause (an I1/I2 input
fault may need the E-stop pressed and released before RESET takes), press the cabinet RESET, then START: the trip goes on, as after an
E-stop. A drive link FAULT (DRIVE_SILENT, DRIVE_FAULT, DRIVE_REBOOTED, CAN_TX_FAILED) is unchanged:
`drive_fault`, and a Reset there still ends the trip.

<!-- BEGIN GENERATED: python3 -m agv_core.alarms --md -->
<!-- generated by python3 -m agv_core.alarms --md; do not edit by hand -->
Every code the vehicle can show, what the operator does about it, and the
engineer's note. Generated from `agv_core/alarms.py`.

### Cleared by: auto

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `CAN_BUS_LOST` | error | No frames on the drive bus | Check the CAN cable and the drives' power. It clears when the bus answers again. | DeviceHealth can_bus LOST, or the correlator: both drives and the MLS track lost within 1 s (agv_core.health.classify), so the shared cause is the bus, its adapter or the 24 V to the drives, not three devices. The drive link itself faults on its own rules (DRIVE_SILENT). |
| `IO_ISLAND_LOST` | error | No link to the I/O island | Check the I/O island's power and its network cable to the PC. It clears when it answers. | DeviceHealth dio LOST/STALE: no successful Modbus scan of the DIO module (dio.ip) within the panel's source age. DIO only since decision 23. The panel image is invalid meanwhile: no motion authority (PANEL_STALE, PANEL_LINK_LOST). |
| `MLS_OFFLINE` | error | The tape sensor is offline | Check the tape sensor's cable and power. It clears when the sensor answers again. | Correlator: the MLS track and the MLS gyro lost within 1 s, so it is the sensor (node 10), its cable or its supply, not the two readings. drive_node probes it every 5 s. |
| `SCANNER_CONTAMINATED` | error | Stopped: the safety scanner's window is dirty | Clean the scanner's front cover with a soft clean cloth, then press Reset if asked. | The nanoScan3 reports a contamination ERROR ('Contamination error' True in the driver's State diagnostics): it has switched its OSSD pair off, so the protective field reads violated and the FX3 takes the torque. The detail names the scanner and its IP. If cleaning does not clear it, the optics cover may be scratched or the scanner needs its cover calibration: engineer. |
| `SUPPLY_TOO_LOW` | error | The battery is too low to start a run | Charge the battery. A new run starts once the voltage is back above the limit. | Drive main supply at or below monitor.bus_v_trip_low (a placeholder until set from the BMS cut-off): a NEW run is refused. A run already going is not stopped by it; the drives' own undervoltage alarm is the backstop. Same detection latency as SUPPLY_LOW. |
| `DEPARTURE_CANCELLED` | warn | Automatic departure cancelled | Clear the cause. The station can send it again. | The warning of a station order ended before motion (field, trolley, torque wait, selector, Reset). HOLDOFF and SETTLING follow; a torque-wait cancel also latches TORQUE_TIMEOUT until a physical Reset edge. |
| `DIO_LINK_LOST` | warn | The control panel link dropped | Check the I/O island's power and its network cable to the PC. It clears when it answers. | panel_node: the DIO image stopped being current input (no successful Modbus scan of dio.ip within panel.source_max_age_s, or the socket closed); the text has the driver's reason and the address. The panel image is invalid from this edge: no motion authority. |
| `DRIVE_FEEDBACK_IMPLAUSIBLE` | warn | A wheel's speed reading does not match its position | Nothing to do now. If it stays or comes back, call the engineer. | drive_node (H-P2-2, unified plan WP-P8): while armed, a wheel's 6064h count travel and its 606Ch velocity disagreed over two 0.5 s windows in a row (wheel_odom.FeedbackCheck; tolerance 5 % of the rated wheel speed + 30 %). That wheel is reported invalid in /wheel_states, so odometry and the gyro reference stop using it; the drive link is not faulted. Clears after two agreeing windows or when the drives power down. Suspect a slipping encoder coupling or a frozen TPDO2. drive_node feedback_check:=false turns it off. |
| `FIELD_PROTECTIVE` | warn | Stopped: something is in the protective field | Clear the area in front of the vehicle; it continues by itself. | The mux zeroes every AUTO source while /output_paths says the protective field is violated - the software side of a stop the scanner's OSSD pair already makes. |
| `GENERATION_MISMATCH` | warn | Motion is held after a mode change | Wait. If it stays, press Restart on the Home page. | A command or permit carries a superseded generation; the mux drops it by design. |
| `IMU_STALE` | warn | No yaw rate from the tape sensor | Nothing to do now. If it stays, call the engineer. | DeviceHealth mls_gyro STALE/LOST: no 2034h:03 sample (TPDO or SDO poll) within its limit while the track may still be alive. Odometry falls back to the wheels. |
| `MLS_NO_STREAM` | warn | The tape sensor answers but does not stream | Nothing to do now. If it stays, call the engineer. | DeviceHealth mls_track DEGRADED: the MLS answers SDO but sends no TPDO1, so the track is polled (slower). NMT state or 1800h on the sensor; drive_node keeps sending NMT Start. |
| `NOT_LEASED` | warn | Waiting for the supervisor | Wait. If it stays, press Restart on the Home page. | Mux has no fresh ControlLease (supervisor down, starting or in a transaction). |
| `PP_ABANDONED` | warn | A blind move was abandoned | Nothing to do. | Blind-run move dropped (authority lost or the owner disarmed). |
| `PP_REFUSED` | warn | A blind move was refused | Nothing to do; ask the engineer if it was expected. | Blind-run move refused by the drive owner. |
| `PP_VETOED` | warn | A blind move was stopped before it started | Nothing to do; ask the engineer if it was expected. | Blind-run move vetoed at start: authority re-read after the drive setup (audit R02) no longer allowed it; the veto's controlwords were sent. |
| `REAR_DATA_LOST` | warn | Stopped: no data from the rear lidar | Check the rear lidar's power and network cable. In MANUAL the AGV can still be driven. If it stays, call maintenance. | rear.field_check stop: /amr/rear/field is silent for 0.2 s or says data_ok false (the reason is in the detail). cmd_mux brings AUTO to zero as for REAR_FIELD_STOP and goes on once data is back. |
| `REAR_FIELD_OCCUPIED` | warn | Something is beside or behind the AGV | Look beside and behind the AGV. It does not stop for this. | rear.field_check warn: /amr/rear/field reads occupied on a running trip; lost data is REAR_SCANNER_SILENT. Trial of the rear fields; the trip log's `rear` rows have every change. |
| `REAR_FIELD_STOP` | warn | Stopped: something is beside or behind the AGV | Clear the area beside and behind the AGV. It goes on by itself after 2 s of horn. If a trolley wheel is in the way, turn to MANUAL, drive clear, then AUTO and Start. | rear.field_check stop: cmd_mux brings AUTO to zero like warning 2 (gating.RearStop, MuxState warning_level 3) while /amr/rear/field reads occupied and for 2 s after; it waits for the field that caused the stop too. A software check of Ethernet scan data with no PL (amr_base.rear_fields), never the safety stop. |
| `REAR_SCANNER_SILENT` | warn | No data from the rear scanner | Call maintenance. | trolley_node saw no /rear/scan within rear.stale_s, a malformed scan, or a repeated scan counter. The state goes UNKNOWN and needs a full debounce to leave. The stop path is the FX3, not this. |
| `SCANNER_DIRTY` | warn | The safety scanner's window is getting dirty | Clean the scanner's front cover at the next stop, before it stops the vehicle. | Contamination WARNING in the driver's State diagnostics: the scanner still runs. Left alone it becomes SCANNER_CONTAMINATED, which stops the vehicle. |
| `SERVICE_CRASHED` | warn | The vehicle software restarted itself | If the drives do not arm, switch them off and on. Tell the engineer if it keeps happening. | A marker from THIS boot survived (same kernel boot_id): the supervisor died and systemd's Restart=on-failure or the 30 s watchdog (SIGINT, ordered teardown) brought it back; the text names systemd's $SERVICE_RESULT from last_stop.json. 8130h is possible: a base killed without its teardown (SIGKILL, OOM, a stop past the 12 s orphan budget) leaves the drives' 1016h to time out, and that latch needs a power cycle. journalctl -u amr.service -b has the reason. |
| `SOURCE_TIMED_OUT` | warn | The command stopped arriving | Press and hold again. If a page is jogging, check the Wi-Fi link. | The selected stream went stale (cmd_timeout_s 0.2 s): closed tab, dropped Wi-Fi or a released button - indistinguishable to the vehicle, by design. |
| `STATION_LINK_HOME` | warn | At home with no link to the station | Machine calls cannot reach the AGV. Check Wi-Fi and the station PC. Driving is not affected. | amr_station bridge: LineState.at_home and the link not ready (connected, subscribed) for over 60 s. Nothing reads it to decide about motion. agv-wifi-reconnect is trying to repair the link: journalctl -u agv-wifi-reconnect. |
| `SUPPLY_HIGH` | warn | The drive supply voltage is high | Nothing to do now. If it stays, call the engineer. | Drive main supply at or above monitor.bus_v_warn_high: regeneration the battery is not taking, or a charger left connected. The drives trip on overvoltage at 63 V. |
| `SUPPLY_LOW` | warn | The battery is getting low | Finish the trip, then charge the battery. | Drive main supply (40A4h) at or below monitor.bus_v_warn_low on a drive. Report only. Detection is slow: 40A4h is one object of the monitor round-robin, so a reading is up to 22 slots old (about 6 s still, 22 s moving at the monitor_period_* defaults) plus the 1 s diagnostics period. A short sag under load can pass unseen. |
| `SURVEY_IMU_GAP` | warn | The IMU dropped out during the survey | Check the map for bent walls before saving; if it looks wrong, survey again. | amr_mission.survey_trace.ImuGaps (unified plan WP-E9): /imu/data gaps longer than imu_age_limit_s while SLAM took scans. One event per survey; MappingState.message carries the running total and the saved review's trace.imu_gap_s records it. Advisory only. |
| `SURVEY_SCAN_GAP` | warn | The map has a gap: no scan while surveying | Drive back over that stretch once the scanner is sending again. | scanner_health.ScanGap: the front /scan was older than 1.0 s during a survey, so slam_toolbox had nothing to add there. Reported once per gap; the text gives how long. Front scanner only. |
| `TROLLEY_UNKNOWN` | warn | Trolley state unknown | Call maintenance if it does not clear. | station.enabled: /amr/rear/trolley is stale, UNKNOWN or the rear lidar is not fitted. Every order, hand trip from HOME and Start at a trolley stop is refused. No bypass on the vehicle. |
| `WEB_BUG` | warn | A page did not work | Reload the page. Save a report if it keeps happening. | Unhandled exception in the Flask app or the page script; the reference id is in the web log. |
| `BOOT_READY` | info | The vehicle is ready | Nothing to do. | End-of-boot report from the supervisor; the text lists anything missing. |
| `CALL_ALARM` | info | The vehicle is calling at a stop | Attach or release the trolleys, then press Start. | panel_node pulses the alarm horn (dio.alarm_on) while the line job holds for attach / release (hold_policy.CALL_CAUSES) under AUTO; on/off pair per stop, dio.call_alarm_on_s/off_s. |
| `DEVICE_HEALTH` | info | A device link changed | Nothing to do. | event_recorder: a DeviceHealth row reached OK or ABSENT with no code standing before it (the first row of each device at start). |
| `DIO_LINK_OK` | info | The control panel link is up | Nothing to do. | panel_node: DIO scans are current again; the panel re-baselines (no edge from a held button) before the image is valid. |
| `DIO_SCAN_RETRIED` | info | The I/O island link is flaky | Nothing to do now. If it keeps showing, have the I/O island cable checked. | DeviceHealth dio DEGRADED: a scan failed and the immediate retry on a new socket saved it, or the link dropped, within the last 10 minutes (dio retries_10min / drops_10min). No stop came of it; a rising count is a connector going bad. |
| `FIELD_BLOCKED` | info | Stopped: something is in the safety field | Clear the area. The vehicle starts again by itself. | Scanner OSSD -> FX3 -> STO. Executor/line hold cause 'field'; auto-resume after the hold window. |
| `FIELD_FAST_TRIAL` | info | Something was in a larger warning field at high speed | Nothing to do: the vehicle does not react to this. | lidar.fast_field_check warn (amr_base.front_fields): at high speed /scan showed something in the larger warning 1 or 2 that the scanner's own fields did not. With stop it slows or stops AUTO as FIELD_WARNING. |
| `FIELD_WARNING` | info | Slowed or stopped: something is in a warning field | Clear the area ahead; auto speed returns by itself when the warning fields clear. | cmd_mux scales every AUTO source while a warning field is occupied: warning 1 (outer, 1.77 m ahead) x0.5, warning 2 (inner, 0.97 m) a deceleration stop within 0.40 m, the stricter winning; the slowdown and the recovery ramp over 1 s. Paths and factors: amr_bringup/config/scanner_fields.yaml. At high speed also the larger fields of the profile's lidar.fast_* keys, checked on /scan; the text says so. |
| `HOME_TROLLEYS_CONFIRMED` | info | Trolleys off at HOME confirmed | The next station call may now leave HOME. | A physical START at HOME after a trip's arrival or a service start, with station calling on and no rear lidar (station.no_trolley_run): it clears NOT_READY TROLLEY_NOT_CONFIRMED and restarts SETTLING. It never moves the vehicle (manuals/home-start-confirm-plan.md). |
| `INHIBITED` | info | Motion is held by the supervisor | Wait for the mode change to finish. | Lease allowed = 0: a transaction, a save, STARTING, FAULT or STOPPING. |
| `LINE_LOC` | info | Tape localization event | Nothing to do in shadow mode; a LOST or unexpected-fork entry is worth a look on the Teach page. | amr_line.tape_runtime (tracked plan 3, P1 shadow): where the locator would have stopped, ordered a junction or approached the U-turn, and whether its uncertainty allowed it; LOST and re-acquired; teach passes and stations. Nothing here changes motion yet. |
| `LINE_MARKER` | info | Track marker read | Nothing to do; this records a marker code the line sensor read beside the tape. | MLS marker codes (manuals/mls-marker-plan.md): the sensor decodes the code, drive_node publishes /amr/line_marker, the line follower logs it. The mission's high-zone codes also set the speed (2026-10-09); no marker changes the run's state. Also logged: the marker stream going up or down, and markers lost on the topic (warn). |
| `LINE_MISSION` | info | Tape mission event | Nothing to do; this records what the mission engine did. | amr_line.tape_run events: stops, speed changes, branch orders, U-turns, the run's result at Home. The text names the cue and the action. |
| `MLS_FIELD_WEAK` | info | Weak tape signal under the line sensor | Nothing to do now; the engineer checks the tape where this keeps happening. | The MLS raised its magnetic-field event (2080h:04 = 1, manual 8.8): the field fell below the critical strength, so the unfiltered LCP is not within data-sheet spec. Worn, lifted or dirty tape, or the sensor too high. Only counted with a track under the sensor on the sample before; at most one per 2 s (the text counts the rest). History only, no motion change. Per-position record: ~/.amr/reports/tape_health (tools/tape_health_report.py). |
| `MODE_CHANGE` | info | The vehicle changed mode | Nothing to do. | Supervisor FSM transition; the text carries from -> to. |
| `MUX_SOURCE` | info | The vehicle is taking commands from somewhere else | Nothing to do. | Command-source edge in the mux (pendant, manual, follow, line...). |
| `NO_PERMIT` | info | Waiting for a mission step | Nothing to do; the executor drives this. | AUTO with no MotionPermit, or a permit whose source has no fresh /cmd_vel. |
| `NO_SOURCE` | info | Nothing is asking the vehicle to move | Nothing to do. Press Start, or jog from the Manual page. | Selector position is fine but no fresh command stream is selected. |
| `ORDER_DEPARTING` | info | Leaving HOME for a station call | Stay clear of the vehicle. | An accepted station order entered the pre-move warning (FollowJob._order_start). The only move with no physical Start, and only with station.enabled (plan section 3). |
| `ORDER_REFUSED` | info | A station order was refused | Check the reason on the Run page. | The event text carries the contract's errorType and reason. Nothing is stored or retried by the AGV: the station resends if it may. |
| `PANEL` | info | The control panel changed | Nothing to do. | Selector, Start/Reset edge or pendant change from panel_node. |
| `PP_START` | info | A blind move started | Nothing to do. | Profile-position (blind-run) move accepted by the drive owner. |
| `RUN_SUMMARY` | info | A mission finished | Nothing to do. | One line per run at DONE/ABORT/FAULT: duration, distance, holds by cause. |
| `STATION_LINK_DOWN` | info | No link to the station | Check Wi-Fi and the station PC. The vehicle keeps working. | amr_station bridge: broker unreachable, wrong or too-open credentials (<state_dir>/station-mqtt.json, mode 600), or paho-mqtt missing. An order already running finishes: the job has no network input. The text gives the trip position. |
| `STATION_LINK_UP` | info | Link to the station is back | Nothing to do. | amr_station bridge: connected again. The text gives how long it was down and the trip position. |
| `WAITING_FOR_PREREQ` | info | Waiting: a sensor or the panel is not ready yet | Wait a moment. If it stays, look at the Alarms page. | Hold cause 'pending': a prerequisite went stale inside the grace window. |
| `ZONE_WAIT` | info | Waiting before the junctions for the other AGV | Nothing to do: it goes on by itself, after the warning horn, once the station lets it in. If it waits long, check the station screen. | Line layer hold cause 'traffic' (contract v1.6 section 13): a station trip waits before the RELEASE zone CLUSTER (the junctions from J-N to J-SPLIT) until the station grants it and the station link is up. At ATT after START the stop stays open (ATT RUNNING). A grant revoked while inside also holds here (ZONE_RELEASE_LOST): Reset ends that trip. |

### Cleared by: start button

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `AUTHORITY_LOST` | warn | Stopped: the vehicle lost permission to drive | Put the selector back to AUTO and press Start. | Line hold cause 'authority': lease/permit withdrawn or the selector left AUTO. |
| `DRIVES_NOT_READY` | warn | Stopped: the motors are not powered | MANUAL: switch Manual Arm (DI08) on. AUTO: press Start (after the cabinet's safety reset if the E-stop was used). | DriveStatus not operational while something wanted to move: the hold cause 'drives', or the mux gating a command. Since 2026-10-08 the drives are powered only on demand (DriveStatus.power_reason says why not). |
| `ESTOP_HOLD` | warn | Stopped by the E-stop: press Start to continue | Make sure the area is clear, then press Start. The run continues where it stopped. | The run's 'estop' hold (owner policy, emergency plan §4: an emergency never ends a run). Shown once the emergency is NORMAL again; never resumes by itself. |
| `LINE_DOUBLE_TRACK` | warn | Stopped: the line sensor reads the tape double | Power-cycle the AGV (switch it off and on) with it standing on the tape: a service restart or a sensor reset does not clear this. Then check the line sensor shows ONE track on plain tape and press Start. Start re-checks and stops again at once while it still reads double. | Line layer hold cause 'double_track' (2026-12-17, AGV-2 BTU4 turned towards STU at J-S): two or more tracks for 1 m of travel away from every taught junction, or any after such a stop until 0.5 m of one clean track. No junction order can be judged on a doubled tape. The MLS reads one tape as two after some power-ups; only a power cycle clears it, and the north polarity lock did not prevent it (AGV-2, 2026-12-17 14:17). manuals/mls-ghost-track/. |
| `LINE_PREREQ_LOST` | warn | Stopped: a condition for driving lapsed | Look at the reason shown; once it is fixed, press Start. | Line hold cause 'prereq': a prerequisite (panel, lease, drive report, protective field state) failed for longer than prereq_grace_s while running. Never resumes by itself. |
| `MARKERS_LOST` | warn | Stopped: the line sensor's markers are not reporting | Check where the vehicle is (the home marker may have been passed), then press Start. | Line layer hold cause 'markers': a marker run (mission marker_run) lost the MLS marker stream, or marker events, while driving, so the U-turn or home marker may have been driven past. Never resumes by itself; Start is refused while the stream is down. |
| `MLS_SILENT` | warn | Stopped: the tape sensor stopped reporting | Check the tape sensor and its cable; once it reports again, check where the vehicle is, then press Start. | Line hold cause 'sensor': no MLS sample for longer than SENSOR_TIMEOUT_S while running. A silent sensor used to end the run DONE wherever it stopped (unified plan WP-A3). On a marker run the resume names the distance driven blind. |
| `PANEL_LINK_LOST` | warn | Stopped: the control panel link dropped | Check the panel and the I/O island; once the panel answers, press Start. | Hold cause 'panel': the I/O island reported its image invalid while the vehicle was armed or moving, so selector, Start and E-stop state were unknown. Held at once, not after the grace, and never read as the protective field. |
| `PATH_BLOCKED` | warn | Stopped: the way ahead is blocked | Clear the route, then press Start. | Nav2 controller aborted the step (hold cause 'controller'); bounded retries, then FAULT. Waits for Start since 2026-10-28: only the protective field resumes by itself (owner decision, unified plan WP-A2). |
| `PAYLOAD_UNCONFIRMED` | warn | Stopped before the U-turn: a release is not recorded | Check the trolley is released, confirm it on Run → Calls, then press Start. | Line layer hold cause 'payload' (tracked plan 4, site D9/D10): a trip reached its U-turn with a release stop not served, so a trolley may still be attached. No sensor sees the trolley: the confirmation on Run → Calls is the record. Start alone does not pivot. |
| `POSITION_UNSURE` | warn | Stopped: not sure enough where it is on the tape | Check the AGV is clear of any released trolley, then press Start to pivot. | Line layer hold cause 'position' (tracked plan 4, 2026-11-06): before a mid-line U-turn with the tape locator's sigma over sigma_junction_m, once, so the operator's Start decides; or no locator on this trip's route (At home). AMCL no longer holds stops, orders or the tape end. |
| `SAFETY_CHAIN_STOP` | warn | Stopped: the safety circuit removed the drive power | Check around the vehicle (rear scanner, safety relay). Once it is clear, press Start. | Hold cause 'chain' (2026-11-16): the drives lost torque with the E-stop NOT pressed (DI09 clear on a fresh panel) and the front protective field clear - a rear OSSD or another Flexi Soft input. Never resumes by itself (station-call O8); becomes 'field' if the front field shows violated within 0.5 s (reported late), 'estop' if DI09 goes active. |
| `SAFETY_RESET_NEEDED` | warn | Motors are off: the safety circuit needs a reset | Press the yellow Reset button on the cabinet. | Both drives in 'Switch on disabled' (statusword 0x1270): STO held by the FX3, arming retries every 2 s and succeeds the moment the chain closes. |
| `TRACK_LOST` | warn | Stopped: the tape is not under the sensor | Push the vehicle back onto the tape, then press Start. | Line layer hold cause 'track': MLS reports no track for longer than the loss grace. |
| `TRIP_HELD_MANUAL` | warn | Held: the selector went to MANUAL during the trip | Jog as needed, back onto the trip's tape, then AUTO and press Start. If the screen names a place, check it first; if it says 'position needed', do what it says. | Line layer hold cause 'manual' (trip-recovery D3): the trip is kept. After the spell the position is trusted for up to 2 m of wheel travel and 30 deg of turn; beyond that, or with the wheel counts lost, the map (AMCL) gives the place back in AUTO and Start takes it (map_position, 2026-12-22), or I am at. |
| `TRIP_OFF_TAPE` | warn | Stopped: the tape is not under the sensor (the trip is kept) | Put the vehicle back on the tape (MANUAL if needed), then AUTO and press Start. | Line layer hold cause 'off_tape' (trip-recovery R3): tape lost, a corner or a post-U-turn search that did not find it. It was a FAULT that ended the trip. |
| `TROLLEY_AT_PIVOT` | warn | Stopped before the U-turn: a trolley is detected or unknown | Check the trolley is off and clear, then press Start. | Line layer hold cause 'trolley' (station call plan O7, station.enabled only): a trip about to pivot with the rear lidar reading present or unknown. Start checks it again. A person in the zone reads as a trolley: this is not personnel protection. |
| `AT_STATION` | info | Parked at a station | Press Start when the station work is done; it moves after the start delay. | A trip's station stop (amr_line.site_run): a measured stop over stop_distance_m, then a LineState HOLD with cause 'station'. The Home stop ends the run (DONE) instead. |
| `START_REFUSED_NO_TROLLEY` | info | Start refused: no trolley detected | Hitch the trolley, then press Start. | station.enabled: a Start at ATT or ME-n needs the rear lidar to read a trolley. The press is dropped, not remembered. Check the zone calibration if a trolley is on (rear.* in the profile). |
| `START_REFUSED_TROLLEY_ON` | info | Start refused: a trolley is still detected | Unhitch the trolley and move it clear, then press Start. | station.enabled: a Start at MW-n needs the rear lidar to read no trolley. Also refused while the trolley stands in the zone unhitched (plan O9). A person in the zone reads the same. |
| `TRIP_HELD_RESET` | info | Stopped by Reset: the trip goes on | Press Start to continue the trip. To end it instead, hold Reset for 1.2 s (or End trip on Run). | Line layer hold cause 'operator' (manuals/trip-recovery-plan.md D1, 2026-12-09): a Reset during a trip holds it and never ends it; Reset held 1.2 s (AUTO or MANUAL), or Run -> End trip, ends it. |

### Cleared by: reset button

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `ESTOP` | error | EMERGENCY STOP | Make the area safe. Release (twist) the E-stop button, then press the yellow Reset button on the cabinet. | DI09 (panel.di_estop, Flexi Soft Q3) active - HIGH, owner 2026-11-16 - on a valid panel image (emergency plan Part B). A DIO gap is never this (PANEL_STALE). STO is the Flexi Soft's; the PC withholds power and the lease, inhibits the mux and holds any run as 'estop' (ESTOP_HOLD; an emergency never ends a run, owner O-3 2026-11-16). |
| `ESTOP_RESET_NEEDED` | warn | E-stop released: press Reset | Press the yellow Reset button on the cabinet. | DI09 (panel.di_estop, Flexi Soft Q3) is clear again but no Reset edge has been seen since the emergency (amr_base/emergency.py RESET_NEEDED). |

### Cleared by: ack

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `EXEC_ACTION_FAILED` | error | The navigation software refused a step | Press Acknowledge on the Home page. If it repeats, call the engineer. | Nav2 action aborted/rejected/lost, or its server was unavailable. |
| `EXEC_ENDPOINT_MISSED` | error | The step finished in the wrong place | Press Acknowledge on the Home page, then reload the mission. | Endpoint position/heading error over tolerance at step completion. |
| `EXEC_OFF_PATH` | error | The vehicle drifted off its route | Press Acknowledge on the Home page, then reload the mission. | Cross-track over the route's allowance; the step was interrupted. |
| `EXEC_OVERSHOOT` | error | The vehicle went past the step's end | Press Acknowledge on the Home page, then reload the mission. | Travel past the straight's length, or a turn overshoot, beyond tolerance. |
| `EXEC_POSE_INJECTED` | error | The position was changed while the vehicle was moving | Press Acknowledge on the Home page, then reload the mission. | An /initialpose arrived during EXECUTING: progress is no longer trustworthy. |
| `EXEC_PREREQ_LOST` | error | A sensor or the panel dropped out mid-step | Press Acknowledge on the Home page, then check the Alarms page. | A prerequisite stayed bad past prereq_grace_s, or wheel feedback stopped without a safety stop. |
| `EXEC_TURN_FAILED` | error | The turn did not come out right | Press Acknowledge on the Home page, then reload the mission. | Turn centre drift, wrong direction of rotation, or remaining angle out of tolerance. |
| `PP_FAULTED` | warn | A blind move failed | Press Acknowledge on the Home page. | Blind-run move faulted mid-flight. |

### Cleared by: operator

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `LOC_COV_GREW` | error | The vehicle is unsure where it is | Set the position on the Mapping page and confirm the scans line up. | AMCL covariance over the limit for longer than cov_hold_s. |
| `LOC_JUMP` | error | The vehicle's position jumped | Set the position on the Mapping page and confirm the scans line up. | map->odom correction over the jump trigger since the last accepted pose. |
| `LOC_LOST` | error | The vehicle lost its position | Set the position on the Mapping page and confirm the scans line up. | Umbrella code for a LocalizationState LOST without a more specific cause. |
| `LOC_SCAN_MISMATCH` | error | The vehicle is not where it thinks it is | Set the position on the Mapping page and confirm the scans line up. | Too many beams pass THROUGH mapped obstacles (scan_long over the limit): the unambiguous wrong-pose signature. |
| `MAP_SAVE_FAILED` | error | The map was not saved | Try Save again on the Mapping page. If it fails twice, call the engineer. | mapping_session save returned an error; the survey is still open. |
| `LOC_NOT_SET` | warn | The vehicle does not know where it is yet | On the Mapping page (Position): set the initial pose, then confirm. | LocalizationState UNLOCALIZED: no accepted initial pose since the layer started. |
| `ORDER_ABORTED` | warn | A station trip was aborted | Bring the vehicle to HOME by hand. | A station order ended after it left HOME (Reset, Clear, selector, tape loss, wrong branch). The station closes the call as aborted and does not retry; the AGV may be holding a trolley. |
| `SAVE_UNKNOWN_OUTCOME` | warn | The map may or may not have been saved | Check the Mapping page for a new revision before saving again. | The save RPC passed its deadline after the request was accepted; a late answer is ignored. |
| `SURVEY_NOT_READY` | warn | The vehicle is not ready to survey | Fix what the Alarms page lists, then start the survey again. | mapping_session refused: sensor ages or mode preconditions not met. |
| `SURVEY_START_REFUSED` | warn | The survey would not start | Fix what the Alarms page lists, then start the survey again. | mapping_session refused the start request. |
| `TRIP_POSITION_NEEDED` | warn | Held: tell it where it is on the trip | MANUAL: put the vehicle back on the trip's tape, away from junctions. Then AUTO, check the place on the screen and press Start. Or use Run -> Position (I am at), or end the trip. | Line layer hold cause 'relocate' (trip-recovery R3/R5): a wrong branch, a fork not seen, a U-turn that could not go on, or a MANUAL spell too long to trust. After a MANUAL spell the map gives the place (map_position); I am at restarts the locator at a picked point (checked against AMCL when READY). |
| `LOC_NOT_CONFIRMED` | info | Waiting for you to confirm the position | On the Mapping page (Position), check the scans line up with the map and press Confirm. | LocalizationState CHECKING with can_confirm true. |

### Cleared by: recover

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `COORDINATOR_UNAVAILABLE` | error | The survey software is not answering | Press Recover on the Home page, then start the survey again. | mapping_session service missing when the supervisor needed it. |
| `LAYER_EXITED` | error | The mapping or navigation software stopped | Press Recover on the Home page, then load the mission again. | The mode layer's process group exited unrequested; the base is untouched. |
| `LAYER_NO_READINESS` | error | The new software never reported ready | Press Recover on the Home page, then try the mode change again. | The layer produced no readiness signal at all: it probably died during entry. |
| `LAYER_START_TIMEOUT` | error | The new software did not start in time | Press Recover on the Home page, then try the mode change again. | The new layer did not report ready inside layer_start_s; see ~/.amr/logs/layer.log. |
| `LIFECYCLE_STARTUP` | error | The new software did not become ready | Press Recover on the Home page, then try the mode change again. | A lifecycle node failed to configure/activate during a transition. |
| `LOOP_ERROR` | error | Internal error in the vehicle software | Press Recover on the Home page. If it repeats, save a report and call the engineer. | The supervisor caught an exception in its loop and failed the running operation. |
| `MUX_ACK_TIMEOUT` | error | The mode change did not finish | Press Recover on the Home page. | The mux never acknowledged the new generation inside the barrier budget. |
| `SURVEY_RPC_TIMEOUT` | error | The survey command got no answer | Check the Mapping page for a new revision, then press Recover. | returned/abort/save RPC passed its deadline; a late answer is ignored. |
| `BASE_NOT_READY` | warn | Not ready: the vehicle's basics did not come up | Press the safety reset on the cabinet. If a drive is in fault, switch the drives off and on instead. | Boot budget expired with drives/panel/mux/wheel feedback missing. Since 2026-09-22 the supervisor leaves FAULT on its own once the base reports ready. |

### Cleared by: power cycle

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `CAN_TX_FAILED` | error | The PC cannot send on the drive bus | Switch the drives off and on, check the CAN adapter's USB cable, then the engineer presses Recover. | The CAN adapter refused frames (ENOBUFS/EAGAIN: TX queue full) for longer than timing.driver_timeout_s. Single failures are counted (can/bus diagnostics tx_errors) and never retried; the drives' own 1016h trips if the heartbeat stops getting out (unified plan WP-B2). |
| `DRIVE_ALARM` | error | Drive alarm | Switch the drives off and on, wait for them to boot, then the engineer presses Recover. | CANopen EMCY latched; 40C0h (alarm reset) is on the write deny-list, so only a power cycle clears it. See the code in the detail (e.g. 8130h = heartbeat lost). |
| `DRIVE_FAULT` | error | A drive is in fault | Switch the drives off and on, wait for them to boot, then the engineer presses Recover. | CiA-402 Fault state on a node while armed. |
| `DRIVE_LINK_FAULT` | error | Stopped: the drives' link failed | Says "standby": the drives were only powered down, press Start. Says "fault": switch the drives off and on, wait for them to boot, the engineer presses Recover, then Start. | Line hold cause 'drive_fault' (unified plan WP-A4): drive_node's link went FAULT, or let go of the drives under a running vehicle ("standby": power no longer wanted; base.log says why). Held at once: cached statuswords may still read 'Operation enabled'. A real driver fault has a DRIVE_* row beside it naming the node and the code. |
| `DRIVE_REBOOTED` | error | A drive restarted by itself | Switch the drives off and on, wait for them to boot, then the engineer presses Recover. | A boot-up frame (NMT 0x00) from a drive after link-up (canopen.decide, WP-B4): the drive lost everything prepare() wrote, including its 1016h heartbeat guard, until the next link-up. Look for a supply dip or a loose drive connector. |
| `DRIVE_SILENT` | error | A drive stopped answering | Switch the drives off and on, wait for them to boot, then the engineer presses Recover. | No TPDO/heartbeat from a node for driver_timeout_s while armed. Check CAN wiring and drive logic power before blaming the PC. |
| `DRIVE_STOP_UNCONFIRMED` | error | The vehicle cannot confirm it stopped | Stay clear. Switch the drives off and on, wait for them to boot, then the engineer presses Recover. | Fault stop without positive standstill evidence: the PC heartbeat is withheld on purpose so each drive's own 1016h trips. |
| `UNCLEAN_SHUTDOWN` | warn | The vehicle lost power last time | Switch the drives off and on, then press the safety reset on the cabinet. | A running.json marker survived from before this boot (amr_bringup/uptime.py). The drives lost the PC heartbeat, so 8130h is latched and only a power cycle clears it. A marker from the SAME boot is a service crash instead and needs no drive action. |

### Cleared by: restart service

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `BASE_EXITED` | error | Needs service: the vehicle software stopped | Switch the drives off and on, then press Restart on the Home page. | The base process group died. Recovery cannot rebuild it: the drives must be re-armed. |
| `BOOT_ERROR` | error | Needs service: the vehicle software failed to start | Press Restart on the Home page. If it repeats, call the engineer. | Exception while spawning the base/web groups; see journalctl -u amr.service. |
| `LAYER_NOT_EMPTY` | error | Needs service: old software would not go away | Press Restart on the Home page. | STOP_OLD found surviving members of the previous layer's process group. |
| `LAYER_STOP_TIMEOUT` | error | Needs service: software would not stop | Press Restart on the Home page. | The layer did not exit inside its stop budget. |
| `SPAWN_FAILED` | error | Needs service: a program would not start | Press Restart on the Home page. If it repeats, call the engineer. | Group.spawn failed (missing executable, bad environment). |
| `STOP_TIMEOUT` | error | Needs service: shutdown did not finish | Press Restart on the Home page. | Teardown exceeded its budget; systemd's TimeoutStopSec (55 s) is the backstop. |
| `SUPERVISOR_DOWN` | error | Needs service: the vehicle software is not running | Press Restart on the Home page. If it repeats, call the engineer. | No ModeState/lease reaching the web. systemd restarts on failure and on a watchdog timeout. |
| `WEB_DOWN` | error | Needs service: this page's server keeps stopping | Press Restart on the Home page. | The supervisor respawned the web group three times and gave up. |

### Cleared by: engineer

| Code | Level | Operator sees | Operator does | Engineer's note |
|---|---|---|---|---|
| `DISK_FULL` | error | No storage left: new maps cannot be saved | Call the engineer: the disk is full. A route already running is not affected. | Under 200 MB free. Survey start and map save are refused; navigation and LINE are deliberately NOT gated - a full disk must not stop a vehicle that is already moving. |
| `DISK_READONLY` | error | Storage is read-only: nothing can be saved | Call the engineer. A route already running is not affected. | A watched filesystem (state, maps or /) reports ST_RDONLY (agv_core/disk.py, unified plan WP-P4): the kernel remounted it read-only after an I/O error, or the disk is failing. Survey start and map save are refused; events, logs and the unclean-shutdown marker are not written until it is fixed. dmesg | grep -i 'EXT4-fs error\|remount'; fsck off-shift. |
| `ESTOP_RESET_FAILED` | error | Reset did not take | Check the E-stop is released and press Reset again. If it repeats, call the engineer. | Reset edge with DI09 clear, but the drives stayed in 'Switch on disabled' (STO held) for panel.estop_reset_timeout_s. DI09 active again is a new emergency, not this. |
| `LOC_GATE_FAILED` | error | The position check stopped running | Call the engineer: the map/scan check failed. | Scan-consistency gate or the transform it needs failed; no evidence either way, so LOST. |
| `LOC_STREAM_STALE` | error | A sensor the vehicle navigates by went quiet | Call the engineer: a sensor stopped (see the detail for which). | scan/wheels/imu/tf/amcl age over the spec 2.4 limits. |
| `PANEL_STALE` | error | The control panel is not answering | Call the engineer: the panel wiring or the I/O island is down. | No fresh, valid PanelState: Modbus DIO at dio.ip lost (the row's detail names the address), or panel_node down. No motion authority at all without it. |
| `SCANNER_CONFIG_UNVERIFIED` | error | The safety scanner's configuration is not verified | Do not run missions. Call the engineer. | StatusOverview config_state is not 5 (Verified); 3 = Not verified. A configuration was transferred without the verify step, or the scanner was replaced. Verify it in Safety Designer (safety-responsible person only), then restart the driver. |
| `SCANNER_ERROR` | error | The safety scanner reports a fault | Do not run missions. Call the engineer. | 'Device error' or 'Application error' True in the driver's State diagnostics, or the State at ERROR (invalid header or system state). A device error switches the OSSDs off. The detail adds StatusOverview error_info_code when it was read: its class gives the recovery (TI 8022708). Read it with ros2 service call /sick_safetyscanners2_node/status_overview. |
| `DISK_LOW` | warn | The vehicle is running out of storage | Call the engineer: old maps and reports need deleting. | Under 1 GB free on the state or maps filesystem. Surveys and saves still run; at 200 MB they are refused (DISK_FULL). |
| `EVENTLOG_WRITE_FAILED` | warn | The event record is not being saved | Call the engineer: the vehicle's storage may be full. | event_recorder could not append to <state_dir>/logs/recorded_events.jsonl (disk full, permissions). Raised once on the failing edge, cleared once on the next good write. Driving is not affected; the evidence for the next stop is. |
| `FIELD_UNKNOWN` | warn | Stopped: no safety-scanner field data | Check the scanner cable and that its driver is running (Home → More). | Supervised AUTO is zeroed with no fresh /output_paths: a field state nobody can see is not clear. The OSSD stop path does not depend on this data link. |
| `MLS_TEMP` | warn | The line sensor is outside its temperature range | Call the engineer: the line sensor is too hot or too cold. | 2070h:01 outside the sensor's own thresholds 2070h:07..2070h:06 (manual 8.7), read every 60 s and at once after a temperature event. Clears itself when back inside. |
| `SCANNER_SILENT` | warn | The safety scanner is not sending data | The vehicle can still be driven by hand. Call the engineer before running a mission. | No /scan at all: the nanoScan3 driver could not reach 192.168.3.2:6060 (cable, power, netplan) or AMR_LIDAR=false. The driver is an OPTIONAL launch member, so nothing faults and nothing else reports it - this row is the only place it shows. The vehicle's STOP is the scanner's OSSD pair into the FX3 and is unaffected by the data link; mapping, navigation and localisation are dead without it. |
| `SCANNER_STALE` | warn | The safety scanner stopped sending data | The vehicle can still be driven by hand. Call the engineer before running a mission. | /scan arrived and then stopped: driver died mid-run, or the Ethernet link dropped. Expected /scan rate is ~17 Hz (skip: 1, every 2nd of the scanner's ~34 Hz). |
| `TRACK_RATE_LOW` | warn | Stopped: the tape sensor is too slow | Call the engineer: the tape sensor is not keeping up. | Line hold cause 'rate': track_hz below the PID's rate gate (SDO fallback reads ~10 Hz). |

<!-- END GENERATED -->

### Notes that are not codes

- `8130h` on both drives: the drive lost the PC heartbeat. Stop the service,
  correct the PC/CAN cause, perform the required drive power-cycle procedure,
  then start to IDLE. The drive owner also withholds the heartbeat on purpose
  when it cannot confirm a fault stop (Monitor shows `stop_unconfirmed` and
  `heartbeat_withheld`); treat that as a drive/CAN fault, not a PC crash.
- A drive faults while its heartbeat is still arriving: check Monitor for
  `tpdo1_age_s` / `tpdo2_age_s`. Losing either feedback PDO alone faults the
  drive owner.
- Where to look: `~/.amr/logs/base.log` (drives, panel, mux, EKF),
  `~/.amr/logs/layer.log` (the current mapping or navigation layer),
  `~/.amr/logs/events.jsonl` (the operator event log, kept across restarts),
  `journalctl -u amr.service` (the supervisor itself). **Save report** on the
  Alarms page packages all of these.
- Panel invalid: check the DIO island at `192.168.1.30`. Reconnection must not
  create a Start edge or replay a jog.
- No ROS discovery in an engineering shell: source `env/vehicle.sh`. Hardware
  refuses any domain other than 10.

## 5. Install rehearsal and validation

Build a coherent overlay before installing unit files:

```bash
cd ~/agv_can/amr_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
./deploy/validate.sh
```

`validate.sh` checks script syntax, required paths and systemd unit syntax. It
does not touch service or hardware state. It also warns about units left `failed`
(`amr`, `amr-failed`, `canable@can0`, `agv-wifi-reconnect`, `cpu-power-limit`,
`cpu-freq-cap`), installed copies that differ from the repo, a CANable rule whose
serial is not the profile's, and an unfrozen platform (below). The installer backs up installed AMR
unit files, installs the source units and runs `daemon-reload`; it deliberately
does not enable, disable, start, stop or restart anything:

```bash
sudo ./deploy/install.sh
```

Record the printed `/var/backups/amr-units/<timestamp>` path. Confirm the
installer preserved current state with:

```bash
systemctl is-enabled amr
systemctl is-active amr
```

### Sudo rules the operator pages need (optional, install once)

Without them the vehicle runs exactly as before; the Home page's **Restart**
answers "not permitted" and a saved report carries a note where the journal
would be. With them, an operator can restart the service and collect evidence
without SSH. The file grants three exact commands and nothing else: restart
`amr.service`, the two-hour journal, and `reset-failed canable@can0.service`
(the CAN bridge after its restart limit, WP-P3). sudo matches the whole command
line, so `reset-failed amr.service` is **not** granted: an `amr.service` left
failed by the identity check (wrong `vehicle.env`) stays failed until the
engineer at the PC has fixed it. Reinstall the file after it changes:

```bash
sudo install -o root -g root -m 0440 \
  ~/agv_can/amr_ws/deploy/amr-web.sudoers /etc/sudoers.d/amr-web
sudo visudo -c
```

The **Restart** button is refused by the page while the wheels are turning or a
run is live; the sudo rule itself does not check that, which is why the command
list is kept this narrow.

### Power-loss hardening (optional, install once)

`sudo ./deploy/install.sh` now also installs two drop-ins and reports them:

| File | Where | What it does |
|---|---|---|
| `deploy/sysctl-amr.conf` | `/etc/sysctl.d/60-amr.conf` | dirty pages expire after 5 s instead of 30 s, `swappiness=0` |
| `deploy/journald-amr.conf` | `/etc/systemd/journald.conf.d/amr.conf` | journal capped at 300 M (it was uncapped, 896 M on 2026-09-22) |

Two manual steps the installer deliberately leaves alone:

```bash
sudo systemctl restart systemd-journald       # apply the cap
sudo journalctl --vacuum-size=300M            # shrink what is already there
sudo swapoff -a && sudo sed -i '/swap.img/d' /etc/fstab && sudo rm -f /swap.img
```

### Unclean death, CAN re-plug, ROS logs (WP-H5, WP-P3, WP-P4; install.sh)

`sudo ./deploy/install.sh` installs these with the units. None changes a running
service; `amr.service`'s new lines apply at its next start.

| File | Where | What it does |
|---|---|---|
| `amr.service` | `/etc/systemd/system/` | watchdog sends SIGINT (ordered teardown); `ExecStop` = `amr-orphan-stop.sh`; `ExecStopPost` = `amr-stop-post.sh`; `OOMPolicy=continue`, `OOMScoreAdjust=-500`; `OnFailure=amr-failed.service`; `WantedBy=canable@can0.service` |
| `amr-failed.service`, `amr-failed.py` | `/etc/systemd/system/`, `/usr/local/sbin/amr-failed` | when the restart limit leaves `amr.service` failed: writes `/run/amr/failed.html`, which the kiosk shows (call the engineer, the systemd result, the last journal lines). Names a wrong `vehicle.env` on its own |
| `canable@.service` | `/etc/systemd/system/` | the versioned CAN bridge: `Restart=on-failure`, `RestartSec=2` (was `Restart=no`) |
| `70-canable.rules.in` | `/etc/udev/rules.d/70-canable.rules` | rendered with this unit's `can.adapter_serial`; also USB `power/control=on`. **An empty serial refuses the whole install** (agv-02: read it, put it in the profile) |
| `tmpfiles-amr.conf` | `/etc/tmpfiles.d/amr.conf` | `~/.amr/ros_log` and `~/.ros/log` older than 7 days, `~/.amr/runs` older than 30 days are removed daily |

What each does when something dies:

- **Supervisor crashes or is killed** (main process gone, children still running):
  `ExecStop` SIGINTs the child groups, base first, for at most 12 s, so drive_node
  disarms the drives before systemd's final SIGKILL. A base that was itself
  SIGKILLed or OOM-killed cannot disarm: the drives may latch 8130h (power cycle).
- **Watchdog** (loop wedged 30 s): SIGINT, the normal teardown, then a restart.
- **Every stop**: `ExecStopPost` keeps systemd's result in `~/.amr/last_stop.json`;
  the next start's SERVICE_CRASHED text names it.
- **Restart limit hit** (3 failures in 60 s, or the identity check refusing): the
  unit stays failed, the kiosk shows "Call the engineer". Fix the cause, then
  `sudo systemctl reset-failed amr && sudo systemctl start amr`. The page disappears
  at the next start (`ExecStartPre`).
- **CAN adapter unplugged**: `amr.service` stops (`BindsTo`). Re-plugged: udev starts
  `canable@can0`, which pulls `amr.service` back up, but only once the unit has been
  re-enabled with the new `[Install]` line (witnessed, once per unit; validate.sh says
  when it is missing):

  ```bash
  sudo systemctl reenable amr.service
  ls /etc/systemd/system/canable@can0.service.wants/      # amr.service
  ```

  For bench work with the service stopped, note that a re-plug (or a `canable@can0`
  restart) now starts `amr.service` again: `sudo systemctl mask --runtime amr` first,
  `sudo systemctl unmask --runtime amr` after.
- ROS log files go to `~/.amr/ros_log` (`ROS_LOG_DIR`, set in `amr-supervisor.sh`),
  so the disk watch sees them. The supervisor writes no spdlog file
  (`--disable-external-lib-logs`); its log is the journal.

### Hardware watchdog (WP-P5; install.sh --watchdog, after the check)

If the PC hangs hard, the chipset watchdog resets it after 30 s; a kernel panic
reboots after 10 s (`kernel.panic = 10` in `sysctl-amr.conf`, installed always).
The drives have latched 8130h by then anyway (no heartbeat), and after the reboot
the boot report says "Power was lost, or the PC restarted" and asks for the power
cycle.

**Check `wdctl` first**, with no CAN needed (plan section 5, bench item 1):

```bash
wdctl                                   # a device, its identity (iTCO_wdt) and timeout range
lsmod | grep -i iTCO                    # loaded? the HWE kernel blacklists it by alias
ls /lib/modprobe.d/ | grep -i blacklist
```

If `wdctl` says no device, `sudo modprobe iTCO_wdt && wdctl` must show one before
going on (it loads by name despite the blacklist). Only then:

```bash
sudo ./deploy/install.sh --watchdog     # adds /etc/modules-load.d/iTCO_wdt.conf and
                                        # /etc/systemd/system.conf.d/60-amr-watchdog.conf
sudo reboot                             # off-shift; systemd arms it at boot
systemctl show -p RuntimeWatchdogUSec   # 30s
wdctl                                   # "Timeout: 30 seconds", device in use
```

To undo: delete the two files and reboot.

### Platform freeze (WP-P1, once per unit)

ROS comes from the dated snapshot `snapshots.ros.org/humble/2026-09-14`, the live
`packages.ros.org` is pinned to -1, the kernel metas, `linux-firmware` and
`intel-microcode` are held, every snap (the kiosk Chromium included) is held, and the
apt timers are masked. Freeze **both** units: unit 2 was installed from the live
repo and may carry newer packages than the snapshot (apt keeps them; it never
downgrades by itself). The files are in `deploy/platform/`; `freeze.sh` applies them:

```bash
./deploy/platform/freeze.sh             # read-only: current state
sudo ./deploy/platform/freeze.sh --go   # off-shift; needs the tether or Wi-Fi uplink
```

It imports the snapshot key (checked against its fingerprint, fails closed), installs
the source and the pin, purges `ros2-apt-source` (it rewrites `ros2.sources` to the
live repo on every upgrade), keeps the newest GA 5.15 kernel as the **GRUB fallback**
(`apt-mark manual`) before purging the GA metas, and writes
`/var/backups/amr-platform/<host>.txt`. Copy the GRUB fallback it prints into the
per-unit table in `alpha-setup.md`. After the freeze, `install.sh` keeps the
platform files in step, and `validate.sh` warns when `apt-cache policy` shows ROS
from anywhere else, when `apt-mark showhold` lacks the kernel metas, when snaps are
not held, or when the apt timers are enabled. An interactive `apt upgrade` no longer
offers to restart `amr.service` (needrestart drop-in). Moving the date is WP-P2, a
separate witnessed window; never move kernel and ROS in one step.

### Trim OS services (optional, install once)

Printing (cups snap), ModemManager, multipathd and unattended upgrades have no job
on the vehicle; unattended upgrades can replace ROS packages under a running stack.
`deploy/trim-services.sh` disables and masks them (nothing is uninstalled) and keeps
the pre-trim state in `/var/backups/amr-trim/original`:

```bash
./deploy/trim-services.sh               # read-only: current state
sudo ./deploy/trim-services.sh --go     # apply; amr.service is not touched
sudo ./deploy/trim-services.sh --revert # back to the pre-trim state
```

It refuses if a multipath device is active. Afterwards, update packages
deliberately at a service window: `sudo apt update && sudo apt upgrade`.

### Data on its own volume (W8, optional)

The VG has ~130 G unallocated, so `/` does not need resizing. With the service
**stopped**:

```bash
sudo lvcreate -L 40G -n amr-data ubuntu-vg
sudo mkfs.ext4 -L amr-data /dev/ubuntu-vg/amr-data
sudo mkdir -p /data/amr
echo 'LABEL=amr-data /data/amr ext4 defaults,data=journal,commit=5,nofail,x-systemd.device-timeout=10 0 2' \
  | sudo tee -a /etc/fstab
sudo mount /data/amr
sudo install -d -o $USER -g $USER /data/amr/state /data/amr/maps
rsync -a ~/.amr/ /data/amr/state/ && rsync -a ~/amr_maps/ /data/amr/maps/
mv ~/.amr ~/.amr.pre-volume && mv ~/amr_maps ~/amr_maps.pre-volume
ln -sfn /data/amr/state ~/.amr && ln -sfn /data/amr/maps ~/amr_maps
sudo install -o root -g root -m 0644 -D deploy/amr-data-volume.conf \
  /etc/systemd/system/amr.service.d/data-volume.conf
sudo systemctl daemon-reload && sudo systemctl start amr.service
findmnt -no OPTIONS /data/amr        # must contain data=journal
./deploy/validate.sh                 # prints "state on /data/amr with data=journal"
```

The drop-in is separate from `amr.service` on purpose: `RequiresMountsFor` on a
mount that does not exist stops the service from starting at all, so it must be
installed **after** the volume is mounted. To undo, delete the drop-in and
`daemon-reload`; the `~/.amr` and `~/amr_maps` symlinks keep every path working.

### Pull-the-plug acceptance (W9)

Three cuts at the wall switch, each followed by a boot and a read of the Home line
and the Alarms history. PASS means the operator can say what happened without help.

1. **Mid-mission** (NAVIGATION, moving in a clear aisle). Expect: drives stop within
   the heartbeat timeout; after boot Home says **Needs service / The vehicle lost
   power last time** naming the mission, the drives need an off/on, and Recover or
   Restart reaches IDLE.
2. **During a map save** (press Save, cut within 1 s). Expect: no revision directory
   without a manifest; the previous revision still loads on the Run page; a
   `.staging-` or `.draft-` directory is left behind, which is evidence, not damage.
3. **Idle with the web open.** Expect: boot to LINE (IDLE on a trackless-only profile) inside the budget with no operator
   action, and the Alarms history still holds the events from before the cut —
   including the last error, which is the one that is fsynced.

Record each in the acceptance file with the Home line quoted verbatim.

### After changing the alarm catalogue

Section 4 of this runbook is generated. Regenerate it and the operator card:

```bash
python3 -m agv_core.alarms --md     # paste between the GENERATED markers in section 4
python3 -m agv_core.alarms --card   # the laminated one-pager for the vehicle
pytest tests/test_alarms.py         # fails if the catalogue and this file disagree
```

## 6. Cutover history and retirement (U11, 2026-09-21)

The first witnessed cutover from the legacy `agv_controller` unit to
`amr.service` was done during U10, and the legacy controller (`main.py`,
`app/`, `canworker.py`) and the interim `amr_nav.service` / `amr_mapping.service`
units were deleted at U11 after the ported LINE mode was accepted on the vehicle
(`manuals/obsolete/vehicle-reports/2026-09-21-restructure-and-line-layer.md`). The last
deployable legacy revision is the git tag `legacy-final`.

On a vehicle that still carries the old units, retire them once:

```bash
sudo systemctl disable --now agv_controller.service amr_nav.service amr_mapping.service 2>/dev/null
sudo rm -f /etc/systemd/system/agv_controller.service /etc/systemd/system/amr_nav.service /etc/systemd/system/amr_mapping.service
sudo systemctl daemon-reload
systemctl list-unit-files 'agv_controller*' 'amr*'    # amr.service is the only one left
```

`amr.service` is the only AGV application boot service. Nothing else on the PC
opens `can0` or the I/O island; the bench tools take the owner lock and refuse
while the service runs.

The CANable (slcan) firmware never reports error frames or error counters, so
`ip -details -statistics link show can0` showing 0 bus errors means **unknown**,
not clean. The evidence for a sound bus is `bus_health`'s SDO soak (service
stopped): every transfer completes.

## 7. Rollback

There is no second controller to fall back to. A rollback is a rollback of the
*build*: engage E-stop, stop the service, check out the previous known-good
commit (tags and `manuals/obsolete/vehicle-reports/` record which builds were accepted),
rebuild, and start again:

```bash
sudo systemctl stop amr.service
cd ~/agv_can && git checkout <known-good>
cd amr_ws && rm -rf build install log && colcon build --symlink-install
sudo ./deploy/install.sh        # if the unit or env files changed
sudo systemctl start amr.service
```

If unit contents themselves must be restored, copy them from the backup path
printed by `install.sh`, then reload systemd:

```bash
sudo cp /var/backups/amr-units/<timestamp>/*.service /etc/systemd/system/
sudo systemctl daemon-reload
```

Re-run the boot check (section 2) before releasing E-stop. A rollback does not
authorize automatic motion or resume any interrupted job. `nav.launch.py` and
`mapping.launch.py` are diagnostics and simulation entry points only; the
unified web app needs the supervisor for any lease, mode or map context.

### Monthly maintenance window (platform, WP-P1)

Once a month, off-shift, service stopped, E-stop engaged. Ubuntu fixes only: ROS,
the kernel and nodejs stay where the freeze put them (snapshot pin, holds, and the
`52amr-unattended` blacklist as a second layer).

```bash
sudo systemctl stop amr.service
sudo apt-get update
sudo unattended-upgrade -v                # Ubuntu security/updates origins only
sudo snap refresh && sudo snap refresh --hold   # snaps once, then held again
./deploy/platform/freeze.sh               # still frozen: holds, pin, snap hold
./deploy/validate.sh
sudo systemctl start amr.service          # then the boot check (section 1)
```

If a kernel, ROS or chromium change is wanted, it is not this window: it is a
platform move (unified plan WP-P2), with `~/.amr` copied off first.
