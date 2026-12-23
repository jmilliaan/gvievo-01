"""The alarm catalogue: one code, two audiences.

Every stop, hold or fault in the stack carries a CODE. This module maps that
code to what the OPERATOR is told - a title in plain words, and the one action
that clears it - while the node's own `reason` string stays as the engineer's
detail. The operator surface (`/api/alarms`, the Home page, the Alarms page)
never shows a string this catalogue does not know.

`clears_by` is the load-bearing field: it decides which button the Home page
offers, so a code with the wrong `clears_by` sends the operator to the wrong
lever.

    auto            clears itself once the cause goes away; no button
    start_button    the physical Start button on the panel, after AUTO
    reset_button    the physical Reset button on the cabinet; never a web button (emergency plan §4)
    ack             Acknowledge on the Home page (an executor/line FAULT)
    recover         Recover on the Home page (a supervisor FAULT)
    operator        an operator act on a page (set the pose, pick a map)
    power_cycle     switch the drives off and on (a latched drive alarm)
    restart_service the service must be restarted (the base cannot be rebuilt)
    engineer        nothing on the panel clears it; call the engineer

Severity is the operator's urgency, not the log level: `info` = it will pass,
`warn` = it needs you but nothing is broken, `error` = it is stopped until acted on.

Deliberately dependency-free: the ROS nodes, the web app and the RUNBOOK
generator all import it, and none of them may pull in the others.

RUNBOOK section 4 is generated from these rows (`python3 -m agv_core.alarms --md`),
so the screen and the paper cannot drift apart. `--card` prints the laminated
one-page card for the vehicle.
"""

from __future__ import annotations

from dataclasses import dataclass

INFO, WARN, ERROR = "info", "warn", "error"
CLEARS = ("auto", "start_button", "reset_button", "ack", "operator", "recover", "power_cycle",
          "restart_service", "engineer")
# Worst first: the operator surface sorts standing alarms by this, so the one
# sentence on the Home page is the one that actually holds the vehicle.
SEVERITY_ORDER = {ERROR: 0, WARN: 1, INFO: 2}
# Severity -> amr_interfaces Event.level (INFO=0, WARN=1, ERROR=2; test_alarms pins it).
LEVEL = {INFO: 0, WARN: 1, ERROR: 2}


@dataclass(frozen=True)
class Alarm:
    code: str
    severity: str
    clears_by: str
    title: str  # what the operator reads first; a state, not a diagnosis
    action: str  # the ONE thing to do, in the imperative
    hint: str  # the engineer's note: where to look, what it means


def _rows() -> tuple[Alarm, ...]:
    a = Alarm
    return (
        # ---- safety stops and holds: the vehicle is fine, something is in the way ----
        a("FIELD_BLOCKED", INFO, "auto", "Stopped: something is in the safety field",
          "Clear the area. The vehicle starts again by itself.",
          "Scanner OSSD -> FX3 -> STO. Executor/line hold cause 'field'; auto-resume after the hold window."),
        a("ESTOP", ERROR, "reset_button", "EMERGENCY STOP",
          "Make the area safe. Release (twist) the E-stop button, then press the yellow Reset button "
          "on the cabinet.",
          "DI09 (panel.di_estop, Flexi Soft Q3) active - HIGH, owner 2026-11-16 - on a valid panel image "
          "(emergency plan Part B). A DIO gap is never this (PANEL_STALE). STO is the Flexi Soft's; "
          "the PC withholds power and the lease, inhibits the mux and holds any run as 'estop' (ESTOP_HOLD; an emergency never ends a run, owner O-3 2026-11-16)."),
        # Emergency suite Part B (2026-11-16, kyb contract): PanelState.emergency from DI09 (Q3).
        a("ESTOP_RESET_NEEDED", WARN, "reset_button", "E-stop released: press Reset",
          "Press the yellow Reset button on the cabinet.",
          "DI09 (panel.di_estop, Flexi Soft Q3) is clear again but no Reset edge has been seen "
          "since the emergency (amr_base/emergency.py RESET_NEEDED)."),
        a("ESTOP_RESET_FAILED", ERROR, "engineer", "Reset did not take",
          "Check the E-stop is released and press Reset again. If it repeats, call the engineer.",
          "Reset edge with DI09 clear, but the drives stayed in 'Switch on disabled' (STO held) "
          "for panel.estop_reset_timeout_s. DI09 active again is a new emergency, not this."),
        a("ESTOP_HOLD", WARN, "start_button", "Stopped by the E-stop: press Start to continue",
          "Make sure the area is clear, then press Start. The run continues where it stopped.",
          "The run's 'estop' hold (owner policy, emergency plan §4: an emergency never ends a run). "
          "Shown once the emergency is NORMAL again; never resumes by itself."),
        a("SAFETY_CHAIN_STOP", WARN, "start_button", "Stopped: the safety circuit removed the drive power",
          "Check around the vehicle (rear scanner, safety relay). Once it is clear, press Start.",
          "Hold cause 'chain' (2026-11-16): the drives lost torque with the E-stop NOT pressed (DI09 clear "
          "on a fresh panel) and the front protective field clear - a rear OSSD or another Flexi Soft "
          "input. Never resumes by itself (station-call O8); becomes 'field' if the front field shows "
          "violated within 0.5 s (reported late), 'estop' if DI09 goes active."),
        a("PATH_BLOCKED", WARN, "start_button", "Stopped: the way ahead is blocked",
          "Clear the route, then press Start.",
          "Nav2 controller aborted the step (hold cause 'controller'); bounded retries, then FAULT. "
          "Waits for Start since 2026-10-28: only the protective field resumes by itself "
          "(owner decision, unified plan WP-A2)."),
        a("WAITING_FOR_PREREQ", INFO, "auto", "Waiting: a sensor or the panel is not ready yet",
          "Wait a moment. If it stays, look at the Alarms page.",
          "Hold cause 'pending': a prerequisite went stale inside the grace window."),
        a("PANEL_LINK_LOST", WARN, "start_button", "Stopped: the control panel link dropped",
          "Check the panel and the I/O island; once the panel answers, press Start.",
          "Hold cause 'panel': the I/O island reported its image invalid while the vehicle was "
          "armed or moving, so selector, Start and E-stop state were unknown. Held at once, not "
          "after the grace, and never read as the protective field."),
        a("LINE_PREREQ_LOST", WARN, "start_button", "Stopped: a condition for driving lapsed",
          "Look at the reason shown; once it is fixed, press Start.",
          "Line hold cause 'prereq': a prerequisite (panel, lease, drive report, protective field "
          "state) failed for longer than prereq_grace_s while running. Never resumes by itself."),
        a("MLS_SILENT", WARN, "start_button", "Stopped: the tape sensor stopped reporting",
          "Check the tape sensor and its cable; once it reports again, check where the vehicle is, "
          "then press Start.",
          "Line hold cause 'sensor': no MLS sample for longer than SENSOR_TIMEOUT_S while running. "
          "A silent sensor used to end the run DONE wherever it stopped (unified plan WP-A3). On a "
          "marker run the resume names the distance driven blind."),
        a("TRACK_LOST", WARN, "start_button", "Stopped: the tape is not under the sensor",
          "Push the vehicle back onto the tape, then press Start.",
          "Line layer hold cause 'track': MLS reports no track for longer than the loss grace."),
        a("TRACK_RATE_LOW", WARN, "engineer", "Stopped: the tape sensor is too slow",
          "Call the engineer: the tape sensor is not keeping up.",
          "Line hold cause 'rate': track_hz below the PID's rate gate (SDO fallback reads ~10 Hz)."),
        a("TRIP_HELD_RESET", INFO, "start_button", "Stopped by Reset: the trip goes on",
          "Press Start to continue the trip. To end it instead, hold Reset for 1.2 s (or End trip on Run).",
          "Line layer hold cause 'operator' (manuals/trip-recovery-plan.md D1, 2026-12-09): a Reset during a "
          "trip holds it and never ends it; Reset held 1.2 s (AUTO or MANUAL), or Run -> End trip, ends it."),
        a("TRIP_HELD_MANUAL", WARN, "start_button", "Held: the selector went to MANUAL during the trip",
          "Jog as needed, back onto the trip's tape, then AUTO and press Start. If the screen names a place, check "
          "it first; if it says 'position needed', do what it says.",
          "Line layer hold cause 'manual' (trip-recovery D3): the trip is kept. After the spell the position "
          "is trusted for up to 2 m of wheel travel and 30 deg of turn; beyond that, or with the wheel counts lost, "
          "the map (AMCL) gives the place back in AUTO and Start takes it (map_position, 2026-12-22), or I am at."),
        a("TRIP_OFF_TAPE", WARN, "start_button",
          "Stopped: the tape is not under the sensor (the trip is kept)",
          "Put the vehicle back on the tape (MANUAL if needed), then AUTO and press Start.",
          "Line layer hold cause 'off_tape' (trip-recovery R3): tape lost, a corner or a post-U-turn search "
          "that did not find it. It was a FAULT that ended the trip."),
        a("TRIP_POSITION_NEEDED", WARN, "operator", "Held: tell it where it is on the trip",
          "MANUAL: put the vehicle back on the trip's tape, away from junctions. Then AUTO, check the place on the "
          "screen and press Start. Or use Run -> Position (I am at), or end the trip.",
          "Line layer hold cause 'relocate' (trip-recovery R3/R5): a wrong branch, a fork not seen, a U-turn "
          "that could not go on, or a MANUAL spell too long to trust. After a MANUAL spell the map gives the place "
          "(map_position); I am at restarts the locator at a picked point (checked against AMCL when READY)."),
        a("AUTHORITY_LOST", WARN, "start_button", "Stopped: the vehicle lost permission to drive",
          "Put the selector back to AUTO and press Start.",
          "Line hold cause 'authority': lease/permit withdrawn or the selector left AUTO."),
        a("DRIVES_NOT_READY", WARN, "start_button", "Stopped: the motors are not powered",
          "MANUAL: switch Manual Arm (DI08) on. AUTO: press Start (after the cabinet's safety "
          "reset if the E-stop was used).",
          "DriveStatus not operational while something wanted to move: the hold cause 'drives', "
          "or the mux gating a command. Since 2026-10-08 the drives are powered only on demand "
          "(DriveStatus.power_reason says why not)."),

        # ---- the drives ----
        a("SAFETY_RESET_NEEDED", WARN, "start_button", "Motors are off: the safety circuit needs a reset",
          "Press the yellow Reset button on the cabinet.",
          "Both drives in 'Switch on disabled' (statusword 0x1270): STO held by the FX3, arming retries "
          "every 2 s and succeeds the moment the chain closes."),
        a("DRIVE_ALARM", ERROR, "power_cycle", "Drive alarm",
          "Switch the drives off and on, wait for them to boot, then the engineer presses Recover.",
          "CANopen EMCY latched; 40C0h (alarm reset) is on the write deny-list, so only a power cycle "
          "clears it. See the code in the detail (e.g. 8130h = heartbeat lost)."),
        a("DRIVE_SILENT", ERROR, "power_cycle", "A drive stopped answering",
          "Switch the drives off and on, wait for them to boot, then the engineer presses Recover.",
          "No TPDO/heartbeat from a node for driver_timeout_s while armed. Check CAN wiring and drive "
          "logic power before blaming the PC."),
        a("DRIVE_STOP_UNCONFIRMED", ERROR, "power_cycle", "The vehicle cannot confirm it stopped",
          "Stay clear. Switch the drives off and on, wait for them to boot, then the engineer presses Recover.",
          "Fault stop without positive standstill evidence: the PC heartbeat is withheld on purpose so "
          "each drive's own 1016h trips."),
        a("DRIVE_FEEDBACK_IMPLAUSIBLE", WARN, "auto", "A wheel's speed reading does not match its position",
          "Nothing to do now. If it stays or comes back, call the engineer.",
          "drive_node (H-P2-2, unified plan WP-P8): while armed, a wheel's 6064h count travel and its "
          "606Ch velocity disagreed over two 0.5 s windows in a row (wheel_odom.FeedbackCheck; tolerance "
          "5 % of the rated wheel speed + 30 %). That wheel is reported invalid in /wheel_states, so "
          "odometry and the gyro reference stop using it; the drive link is not faulted. Clears after two "
          "agreeing windows or when the drives power down. Suspect a slipping encoder coupling or a "
          "frozen TPDO2. drive_node feedback_check:=false turns it off."),
        a("DRIVE_LINK_FAULT", ERROR, "power_cycle", "Stopped: the drives' link failed",
          "Says \"standby\": the drives were only powered down, press Start. Says \"fault\": switch the "
          "drives off and on, wait for them to boot, the engineer presses Recover, then Start.",
          "Line hold cause 'drive_fault' (unified plan WP-A4): drive_node's link went FAULT, or let go "
          "of the drives under a running vehicle (\"standby\": power no longer wanted; base.log says why). "
          "Held at once: cached statuswords may still read 'Operation enabled'. A real driver fault has "
          "a DRIVE_* row beside it naming the node and the code."),
        a("CAN_TX_FAILED", ERROR, "power_cycle", "The PC cannot send on the drive bus",
          "Switch the drives off and on, check the CAN adapter's USB cable, then the engineer presses Recover.",
          "The CAN adapter refused frames (ENOBUFS/EAGAIN: TX queue full) for longer than "
          "timing.driver_timeout_s. Single failures are counted (can/bus diagnostics tx_errors) "
          "and never retried; the drives' own 1016h trips if the heartbeat stops getting out "
          "(unified plan WP-B2)."),
        a("DRIVE_FAULT", ERROR, "power_cycle", "A drive is in fault",
          "Switch the drives off and on, wait for them to boot, then the engineer presses Recover.",
          "CiA-402 Fault state on a node while armed."),
        a("DRIVE_REBOOTED", ERROR, "power_cycle", "A drive restarted by itself",
          "Switch the drives off and on, wait for them to boot, then the engineer presses Recover.",
          "A boot-up frame (NMT 0x00) from a drive after link-up (canopen.decide, WP-B4): the drive "
          "lost everything prepare() wrote, including its 1016h heartbeat guard, until the next "
          "link-up. Look for a supply dip or a loose drive connector."),
        # Supply/brownout (unified plan WP-P7, 2026-11-16): drive_node edges from canmon.supply_event.
        a("SUPPLY_LOW", WARN, "auto", "The battery is getting low",
          "Finish the trip, then charge the battery.",
          "Drive main supply (40A4h) at or below monitor.bus_v_warn_low on a drive. Report only. "
          "Detection is slow: 40A4h is one object of the monitor round-robin, so a reading is up to "
          "22 slots old (about 6 s still, 22 s moving at the monitor_period_* defaults) plus the 1 s "
          "diagnostics period. A short sag under load can pass unseen."),
        a("SUPPLY_TOO_LOW", ERROR, "auto", "The battery is too low to start a run",
          "Charge the battery. A new run starts once the voltage is back above the limit.",
          "Drive main supply at or below monitor.bus_v_trip_low (a placeholder until set from the "
          "BMS cut-off): a NEW run is refused. A run already going is not stopped by it; the drives' "
          "own undervoltage alarm is the backstop. Same detection latency as SUPPLY_LOW."),
        a("SUPPLY_HIGH", WARN, "auto", "The drive supply voltage is high",
          "Nothing to do now. If it stays, call the engineer.",
          "Drive main supply at or above monitor.bus_v_warn_high: regeneration the battery is not "
          "taking, or a charger left connected. The drives trip on overvoltage at 63 V."),

        # ---- the laser scanner ----
        a("SCANNER_SILENT", WARN, "engineer", "The safety scanner is not sending data",
          "The vehicle can still be driven by hand. Call the engineer before running a mission.",
          "No /scan at all: the nanoScan3 driver could not reach 192.168.3.2:6060 (cable, power, "
          "netplan) or AMR_LIDAR=false. The driver is an OPTIONAL launch member, so nothing faults "
          "and nothing else reports it - this row is the only place it shows. The vehicle's STOP is "
          "the scanner's OSSD pair into the FX3 and is unaffected by the data link; mapping, "
          "navigation and localisation are dead without it."),
        a("SCANNER_STALE", WARN, "engineer", "The safety scanner stopped sending data",
          "The vehicle can still be driven by hand. Call the engineer before running a mission.",
          "/scan arrived and then stopped: driver died mid-run, or the Ethernet link dropped. "
          "Expected /scan rate is ~17 Hz (skip: 1, every 2nd of the scanner's ~34 Hz)."),
        # The scanner's own diagnosis (unified plan WP-E4, 2026-11-16): amr_base.scanner_health
        # maps the driver's "<node>: State" /diagnostics and status_overview to these rows, keyed
        # per scanner (front; rear only with rear.source "scanner"). ERROR so they sort above
        # FIELD_PROTECTIVE / FIELD_BLOCKED: they say why the field reads violated.
        a("SCANNER_CONTAMINATED", ERROR, "auto", "Stopped: the safety scanner's window is dirty",
          "Clean the scanner's front cover with a soft clean cloth, then press Reset if asked.",
          "The nanoScan3 reports a contamination ERROR ('Contamination error' True in the driver's State "
          "diagnostics): it has switched its OSSD pair off, so the protective field reads violated and the "
          "FX3 takes the torque. The detail names the scanner and its IP. If cleaning does not clear it, "
          "the optics cover may be scratched or the scanner needs its cover calibration: engineer."),
        a("SCANNER_DIRTY", WARN, "auto", "The safety scanner's window is getting dirty",
          "Clean the scanner's front cover at the next stop, before it stops the vehicle.",
          "Contamination WARNING in the driver's State diagnostics: the scanner still runs. Left alone it "
          "becomes SCANNER_CONTAMINATED, which stops the vehicle."),
        a("SCANNER_ERROR", ERROR, "engineer", "The safety scanner reports a fault",
          "Do not run missions. Call the engineer.",
          "'Device error' or 'Application error' True in the driver's State diagnostics, or the State at "
          "ERROR (invalid header or system state). A device error switches the OSSDs off. The detail adds "
          "StatusOverview error_info_code when it was read: its class gives the recovery (TI 8022708). "
          "Read it with ros2 service call /sick_safetyscanners2_node/status_overview."),
        a("SCANNER_CONFIG_UNVERIFIED", ERROR, "engineer",
          "The safety scanner's configuration is not verified",
          "Do not run missions. Call the engineer.",
          "StatusOverview config_state is not 5 (Verified); 3 = Not verified. A configuration was "
          "transferred without the verify step, or the scanner was replaced. Verify it in Safety Designer "
          "(safety-responsible person only), then restart the driver."),
        a("SURVEY_SCAN_GAP", WARN, "auto", "The map has a gap: no scan while surveying",
          "Drive back over that stretch once the scanner is sending again.",
          "scanner_health.ScanGap: the front /scan was older than 1.0 s during a survey, so slam_toolbox "
          "had nothing to add there. Reported once per gap; the text gives how long. Front scanner only."),
        a("SURVEY_IMU_GAP", WARN, "auto", "The IMU dropped out during the survey",
          "Check the map for bent walls before saving; if it looks wrong, survey again.",
          "amr_mission.survey_trace.ImuGaps (unified plan WP-E9): /imu/data gaps longer than "
          "imu_age_limit_s while SLAM took scans. One event per survey; MappingState.message carries "
          "the running total and the saved review's trace.imu_gap_s records it. Advisory only."),

        # ---- the line sensor (manuals/mls-diagnostics-plan.md) ----
        a("MLS_FIELD_WEAK", INFO, "auto", "Weak tape signal under the line sensor",
          "Nothing to do now; the engineer checks the tape where this keeps happening.",
          "The MLS raised its magnetic-field event (2080h:04 = 1, manual 8.8): the field fell below "
          "the critical strength, so the unfiltered LCP is not within data-sheet spec. Worn, lifted "
          "or dirty tape, or the sensor too high. Only counted with a track under the sensor on the "
          "sample before; at most one per 2 s (the text counts the rest). History only, no motion "
          "change. Per-position record: ~/.amr/reports/tape_health (tools/tape_health_report.py)."),
        a("MLS_TEMP", WARN, "engineer", "The line sensor is outside its temperature range",
          "Call the engineer: the line sensor is too hot or too cold.",
          "2070h:01 outside the sensor's own thresholds 2070h:07..2070h:06 (manual 8.7), read every "
          "60 s and at once after a temperature event. Clears itself when back inside."),

        # ---- device health (unified plan WP-H1, WP-H3): DeviceHealth rows and the correlator ----
        # Reporting only: nothing reads these to decide about motion. agv_core/health.py.
        a("CAN_BUS_LOST", ERROR, "auto", "No frames on the drive bus",
          "Check the CAN cable and the drives' power. It clears when the bus answers again.",
          "DeviceHealth can_bus LOST, or the correlator: both drives and the MLS track lost within 1 s "
          "(agv_core.health.classify), so the shared cause is the bus, its adapter or the 24 V to the "
          "drives, not three devices. The drive link itself faults on its own rules (DRIVE_SILENT)."),
        a("MLS_NO_STREAM", WARN, "auto", "The tape sensor answers but does not stream",
          "Nothing to do now. If it stays, call the engineer.",
          "DeviceHealth mls_track DEGRADED: the MLS answers SDO but sends no TPDO1, so the track is "
          "polled (slower). NMT state or 1800h on the sensor; drive_node keeps sending NMT Start."),
        a("MLS_OFFLINE", ERROR, "auto", "The tape sensor is offline",
          "Check the tape sensor's cable and power. It clears when the sensor answers again.",
          "Correlator: the MLS track and the MLS gyro lost within 1 s, so it is the sensor (node 10), "
          "its cable or its supply, not the two readings. drive_node probes it every 5 s."),
        a("IMU_STALE", WARN, "auto", "No yaw rate from the tape sensor",
          "Nothing to do now. If it stays, call the engineer.",
          "DeviceHealth mls_gyro STALE/LOST: no 2034h:03 sample (TPDO or SDO poll) within its limit "
          "while the track may still be alive. Odometry falls back to the wheels."),
        a("IO_ISLAND_LOST", ERROR, "auto", "No link to the I/O island",
          "Check the I/O island's power and its network cable to the PC. It clears when it answers.",
          "DeviceHealth dio LOST/STALE: no successful Modbus scan of the DIO module (dio.ip) within "
          "the panel's source age. DIO only since decision 23. The panel "
          "image is invalid meanwhile: no motion authority (PANEL_STALE, PANEL_LINK_LOST)."),
        a("DIO_SCAN_RETRIED", INFO, "auto", "The I/O island link is flaky",
          "Nothing to do now. If it keeps showing, have the I/O island cable checked.",
          "DeviceHealth dio DEGRADED: a scan failed and the immediate retry on a new socket saved it, or "
          "the link dropped, within the last 10 minutes (dio retries_10min / drops_10min). No stop came "
          "of it; a rising count is a connector going bad."),
        # panel_node's DIO link edges under their own codes (unified plan WP-H2, 2026-11-16): they were
        # PANEL events matched by substring. Events, not standing rows: IO_ISLAND_LOST stands.
        a("DIO_LINK_LOST", WARN, "auto", "The control panel link dropped",
          "Check the I/O island's power and its network cable to the PC. It clears when it answers.",
          "panel_node: the DIO image stopped being current input (no successful Modbus scan of dio.ip "
          "within panel.source_max_age_s, or the socket closed); the text has the driver's reason and "
          "the address. The panel image is invalid from this edge: no motion authority."),
        a("DIO_LINK_OK", INFO, "auto", "The control panel link is up",
          "Nothing to do.",
          "panel_node: DIO scans are current again; the panel re-baselines (no edge from a held "
          "button) before the image is valid."),
        a("EVENTLOG_WRITE_FAILED", WARN, "engineer", "The event record is not being saved",
          "Call the engineer: the vehicle's storage may be full.",
          "event_recorder could not append to <state_dir>/logs/recorded_events.jsonl (disk full, "
          "permissions). Raised once on the failing edge, cleared once on the next good write. "
          "Driving is not affected; the evidence for the next stop is."),
        a("DEVICE_HEALTH", INFO, "auto", "A device link changed",
          "Nothing to do.",
          "event_recorder: a DeviceHealth row reached OK or ABSENT with no code standing before it "
          "(the first row of each device at start)."),

        # ---- the panel and the command mux ----
        a("PANEL_STALE", ERROR, "engineer", "The control panel is not answering",
          "Call the engineer: the panel wiring or the I/O island is down.",
          "No fresh, valid PanelState: Modbus DIO at dio.ip lost (the row's detail names the address), "
          "or panel_node down. No motion authority at all without it."),
        a("NOT_LEASED", WARN, "auto", "Waiting for the supervisor",
          "Wait. If it stays, press Restart on the Home page.",
          "Mux has no fresh ControlLease (supervisor down, starting or in a transaction)."),
        a("INHIBITED", INFO, "auto", "Motion is held by the supervisor",
          "Wait for the mode change to finish.",
          "Lease allowed = 0: a transaction, a save, STARTING, FAULT or STOPPING."),
        a("GENERATION_MISMATCH", WARN, "auto", "Motion is held after a mode change",
          "Wait. If it stays, press Restart on the Home page.",
          "A command or permit carries a superseded generation; the mux drops it by design."),
        a("NO_SOURCE", INFO, "auto", "Nothing is asking the vehicle to move",
          "Nothing to do. Press Start, or jog from the Manual page.",
          "Selector position is fine but no fresh command stream is selected."),
        a("SOURCE_TIMED_OUT", WARN, "auto", "The command stopped arriving",
          "Press and hold again. If a page is jogging, check the Wi-Fi link.",
          "The selected stream went stale (cmd_timeout_s 0.2 s): closed tab, dropped Wi-Fi or a "
          "released button - indistinguishable to the vehicle, by design."),
        a("NO_PERMIT", INFO, "auto", "Waiting for a mission step",
          "Nothing to do; the executor drives this.",
          "AUTO with no MotionPermit, or a permit whose source has no fresh /cmd_vel."),
        a("FIELD_PROTECTIVE", WARN, "auto", "Stopped: something is in the protective field",
          "Clear the area in front of the vehicle; it continues by itself.",
          "The mux zeroes every AUTO source while /output_paths says the protective field is "
          "violated - the software side of a stop the scanner's OSSD pair already makes."),
        a("FIELD_WARNING", INFO, "auto", "Slowed or stopped: something is in a warning field",
          "Clear the area ahead; auto speed returns by itself when the warning fields clear.",
          "cmd_mux scales every AUTO source while a warning field is occupied: warning 1 "
          "(outer, 1.77 m ahead) x0.5, warning 2 (inner, 0.97 m) a deceleration stop within 0.40 m, the stricter winning; the "
          "slowdown and the recovery ramp over 1 s. Paths and factors: amr_bringup/config/scanner_fields.yaml. "
          "At high speed also the larger fields of the profile's lidar.fast_* keys, checked on /scan; the text says so."),
        a("FIELD_FAST_TRIAL", INFO, "auto", "Something was in a larger warning field at high speed",
          "Nothing to do: the vehicle does not react to this.",
          "lidar.fast_field_check warn (amr_base.front_fields): at high speed /scan showed something in the larger "
          "warning 1 or 2 that the scanner's own fields did not. With stop it slows or stops AUTO as FIELD_WARNING."),
        a("MARKERS_LOST", WARN, "start_button", "Stopped: the line sensor's markers are not reporting",
          "Check where the vehicle is (the home marker may have been passed), then press Start.",
          "Line layer hold cause 'markers': a marker run (mission marker_run) lost the MLS "
          "marker stream, or marker events, while driving, so the U-turn or home marker may have been "
          "driven past. Never resumes by itself; Start is refused while the stream is down."),
        a("LINE_DOUBLE_TRACK", WARN, "start_button", "Stopped: the line sensor reads the tape double",
          "Power-cycle the AGV (switch it off and on) with it standing on the tape: a service restart or "
          "a sensor reset does not clear this. Then check the line sensor shows ONE track on plain tape "
          "and press Start. Start re-checks and stops again at once while it still reads double.",
          "Line layer hold cause 'double_track' (2026-12-17, AGV-2 BTU4 turned towards STU at J-S): two "
          "or more tracks for 1 m of travel away from every taught junction, or any after such a stop "
          "until 0.5 m of one clean track. No junction order can be judged on a doubled tape. The MLS "
          "reads one tape as two after some power-ups; only a power cycle clears it, and the north "
          "polarity lock did not prevent it (AGV-2, 2026-12-17 14:17). manuals/mls-ghost-track/."),
        a("POSITION_UNSURE", WARN, "start_button", "Stopped: not sure enough where it is on the tape",
          "Check the AGV is clear of any released trolley, then press Start to pivot.",
          "Line layer hold cause 'position' (tracked plan 4, 2026-11-06): before a mid-line U-turn with "
          "the tape locator's sigma over sigma_junction_m, once, so the operator's Start decides; or no "
          "locator on this trip's route (At home). AMCL no longer holds stops, orders or the tape end."),
        a("PAYLOAD_UNCONFIRMED", WARN, "start_button", "Stopped before the U-turn: a release is not recorded",
          "Check the trolley is released, confirm it on Run → Calls, then press Start.",
          "Line layer hold cause 'payload' (tracked plan 4, site D9/D10): a trip reached its U-turn with a "
          "release stop not served, so a trolley may still be attached. No sensor sees the trolley: the "
          "confirmation on Run → Calls is the record. Start alone does not pivot."),
        a("ZONE_WAIT", INFO, "auto", "Waiting before the junctions for the other AGV",
          "Nothing to do: it goes on by itself, after the warning horn, once the station lets it in. "
          "If it waits long, check the station screen.",
          "Line layer hold cause 'traffic' (contract v1.6 section 13): a station trip waits before the RELEASE "
          "zone CLUSTER (the junctions from J-N to J-SPLIT) until the station grants it and the station link "
          "is up. At ATT after START the stop stays open (ATT RUNNING). A grant revoked while inside also holds "
          "here (ZONE_RELEASE_LOST): Reset ends that trip."),
        a("TROLLEY_AT_PIVOT", WARN, "start_button",
          "Stopped before the U-turn: a trolley is detected or unknown",
          "Check the trolley is off and clear, then press Start.",
          "Line layer hold cause 'trolley' (station call plan O7, station.enabled only): a trip about to "
          "pivot with the rear lidar reading present or unknown. Start checks it again. A person in the "
          "zone reads as a trolley: this is not personnel protection."),
        a("START_REFUSED_NO_TROLLEY", INFO, "start_button", "Start refused: no trolley detected",
          "Hitch the trolley, then press Start.",
          "station.enabled: a Start at ATT or ME-n needs the rear lidar to read a trolley. The press is "
          "dropped, not remembered. Check the zone calibration if a trolley is on (rear.* in the profile)."),
        a("START_REFUSED_TROLLEY_ON", INFO, "start_button", "Start refused: a trolley is still detected",
          "Unhitch the trolley and move it clear, then press Start.",
          "station.enabled: a Start at MW-n needs the rear lidar to read no trolley. Also refused while "
          "the trolley stands in the zone unhitched (plan O9). A person in the zone reads the same."),
        a("TROLLEY_UNKNOWN", WARN, "auto", "Trolley state unknown",
          "Call maintenance if it does not clear.",
          "station.enabled: /amr/rear/trolley is stale, UNKNOWN or the rear lidar is not fitted. Every "
          "order, hand trip from HOME and Start at a trolley stop is refused. No bypass on the vehicle."),
        a("HOME_TROLLEYS_CONFIRMED", INFO, "auto", "Trolleys off at HOME confirmed",
          "The next station call may now leave HOME.",
          "A physical START at HOME after a trip's arrival or a service start, with station calling on and no "
          "rear lidar (station.no_trolley_run): it clears NOT_READY TROLLEY_NOT_CONFIRMED and restarts "
          "SETTLING. It never moves the vehicle (manuals/home-start-confirm-plan.md)."),
        a("ORDER_DEPARTING", INFO, "auto", "Leaving HOME for a station call",
          "Stay clear of the vehicle.",
          "An accepted station order entered the pre-move warning (FollowJob._order_start). The only move "
          "with no physical Start, and only with station.enabled (plan section 3)."),
        a("ORDER_REFUSED", INFO, "auto", "A station order was refused",
          "Check the reason on the Run page.",
          "The event text carries the contract's errorType and reason. Nothing is stored or retried by the "
          "AGV: the station resends if it may."),
        a("DEPARTURE_CANCELLED", WARN, "auto", "Automatic departure cancelled",
          "Clear the cause. The station can send it again.",
          "The warning of a station order ended before motion (field, trolley, torque wait, selector, "
          "Reset). HOLDOFF and SETTLING follow; a torque-wait cancel also latches TORQUE_TIMEOUT until a "
          "physical Reset edge."),
        a("ORDER_ABORTED", WARN, "operator", "A station trip was aborted",
          "Bring the vehicle to HOME by hand.",
          "A station order ended after it left HOME (Reset, Clear, selector, tape loss, wrong branch). The "
          "station closes the call as aborted and does not retry; the AGV may be holding a trolley."),
        a("STATION_LINK_DOWN", INFO, "auto", "No link to the station",
          "Check Wi-Fi and the station PC. The vehicle keeps working.",
          "amr_station bridge: broker unreachable, wrong or too-open credentials "
          "(<state_dir>/station-mqtt.json, mode 600), or paho-mqtt missing. An order already running "
          "finishes: the job has no network input. The text gives the trip position."),
        a("STATION_LINK_UP", INFO, "auto", "Link to the station is back",
          "Nothing to do.",
          "amr_station bridge: connected again. The text gives how long it was down and the trip position."),
        a("STATION_LINK_HOME", WARN, "auto", "At home with no link to the station",
          "Machine calls cannot reach the AGV. Check Wi-Fi and the station PC. Driving is not affected.",
          "amr_station bridge: LineState.at_home and the link not ready (connected, subscribed) for over "
          "60 s. Nothing reads it to decide about motion. agv-wifi-reconnect is trying to repair the link: "
          "journalctl -u agv-wifi-reconnect."),
        a("REAR_SCANNER_SILENT", WARN, "auto", "No data from the rear scanner",
          "Call maintenance.",
          "trolley_node saw no /rear/scan within rear.stale_s, a malformed scan, or a repeated scan counter. "
          "The state goes UNKNOWN and needs a full debounce to leave. The stop path is the FX3, not this."),
        a("REAR_FIELD_STOP", WARN, "auto", "Stopped: something is beside or behind the AGV",
          "Clear the area beside and behind the AGV. It goes on by itself after 2 s of horn. If a trolley wheel is in the way, "
          "turn to MANUAL, drive clear, then AUTO and Start.",
          "rear.field_check stop: cmd_mux brings AUTO to zero like warning 2 (gating.RearStop, MuxState "
          "warning_level 3) while /amr/rear/field reads occupied and for 2 s after; it waits for the field that caused the stop "
          "too. A software check of Ethernet scan data with no PL (amr_base.rear_fields), never the safety stop."),
        a("REAR_DATA_LOST", WARN, "auto", "Stopped: no data from the rear lidar",
          "Check the rear lidar's power and network cable. In MANUAL the AGV can still be driven. If it stays, "
          "call maintenance.",
          "rear.field_check stop: /amr/rear/field is silent for 0.2 s or says data_ok false (the reason is in "
          "the detail). cmd_mux brings AUTO to zero as for REAR_FIELD_STOP and goes on once data is back."),
        a("REAR_FIELD_OCCUPIED", WARN, "auto", "Something is beside or behind the AGV",
          "Look beside and behind the AGV. It does not stop for this.",
          "rear.field_check warn: /amr/rear/field reads occupied on a running trip; lost data is REAR_SCANNER_SILENT. "
          "Trial of the rear fields; the trip log's `rear` rows have every change."),
        a("AT_STATION", INFO, "start_button", "Parked at a station",
          "Press Start when the station work is done; it moves after the start delay.",
          "A trip's station stop (amr_line.site_run): a measured stop over stop_distance_m, then a "
          "LineState HOLD with cause 'station'. The Home stop ends the run (DONE) instead."),
        a("LINE_MISSION", INFO, "auto", "Tape mission event",
          "Nothing to do; this records what the mission engine did.",
          "amr_line.tape_run events: stops, speed changes, branch orders, U-turns, the run's "
          "result at Home. The text names the cue and the action."),
        a("LINE_MARKER", INFO, "auto", "Track marker read",
          "Nothing to do; this records a marker code the line sensor read beside the tape.",
          "MLS marker codes (manuals/mls-marker-plan.md): the sensor decodes the code, drive_node "
          "publishes /amr/line_marker, the line follower logs it. The mission's high-zone codes "
          "also set the speed (2026-10-09); no marker changes the run's state. Also logged: the "
          "marker stream going up or down, and markers lost on the topic (warn)."),
        a("LINE_LOC", INFO, "auto", "Tape localization event",
          "Nothing to do in shadow mode; a LOST or unexpected-fork entry is worth a look on the Teach page.",
          "amr_line.tape_runtime (tracked plan 3, P1 shadow): where the locator would have stopped, "
          "ordered a junction or approached the U-turn, and whether its uncertainty allowed it; "
          "LOST and re-acquired; teach passes and stations. Nothing here changes motion yet."),
        a("FIELD_UNKNOWN", WARN, "engineer", "Stopped: no safety-scanner field data",
          "Check the scanner cable and that its driver is running (Home → More).",
          "Supervised AUTO is zeroed with no fresh /output_paths: a field state nobody can see "
          "is not clear. The OSSD stop path does not depend on this data link."),

        # ---- localisation ----
        a("LOC_LOST", ERROR, "operator", "The vehicle lost its position",
          "Set the position on the Mapping page and confirm the scans line up.",
          "Umbrella code for a LocalizationState LOST without a more specific cause."),
        a("LOC_SCAN_MISMATCH", ERROR, "operator", "The vehicle is not where it thinks it is",
          "Set the position on the Mapping page and confirm the scans line up.",
          "Too many beams pass THROUGH mapped obstacles (scan_long over the limit): the unambiguous "
          "wrong-pose signature."),
        a("LOC_COV_GREW", ERROR, "operator", "The vehicle is unsure where it is",
          "Set the position on the Mapping page and confirm the scans line up.",
          "AMCL covariance over the limit for longer than cov_hold_s."),
        a("LOC_STREAM_STALE", ERROR, "engineer", "A sensor the vehicle navigates by went quiet",
          "Call the engineer: a sensor stopped (see the detail for which).",
          "scan/wheels/imu/tf/amcl age over the spec 2.4 limits."),
        a("LOC_JUMP", ERROR, "operator", "The vehicle's position jumped",
          "Set the position on the Mapping page and confirm the scans line up.",
          "map->odom correction over the jump trigger since the last accepted pose."),
        a("LOC_GATE_FAILED", ERROR, "engineer", "The position check stopped running",
          "Call the engineer: the map/scan check failed.",
          "Scan-consistency gate or the transform it needs failed; no evidence either way, so LOST."),
        a("LOC_NOT_SET", WARN, "operator", "The vehicle does not know where it is yet",
          "On the Mapping page (Position): set the initial pose, then confirm.",
          "LocalizationState UNLOCALIZED: no accepted initial pose since the layer started."),
        a("LOC_NOT_CONFIRMED", INFO, "operator", "Waiting for you to confirm the position",
          "On the Mapping page (Position), check the scans line up with the map and press Confirm.",
          "LocalizationState CHECKING with can_confirm true."),

        # ---- the route executor ----
        a("EXEC_OFF_PATH", ERROR, "ack", "The vehicle drifted off its route",
          "Press Acknowledge on the Home page, then reload the mission.",
          "Cross-track over the route's allowance; the step was interrupted."),
        a("EXEC_OVERSHOOT", ERROR, "ack", "The vehicle went past the step's end",
          "Press Acknowledge on the Home page, then reload the mission.",
          "Travel past the straight's length, or a turn overshoot, beyond tolerance."),
        a("EXEC_TURN_FAILED", ERROR, "ack", "The turn did not come out right",
          "Press Acknowledge on the Home page, then reload the mission.",
          "Turn centre drift, wrong direction of rotation, or remaining angle out of tolerance."),
        a("EXEC_ENDPOINT_MISSED", ERROR, "ack", "The step finished in the wrong place",
          "Press Acknowledge on the Home page, then reload the mission.",
          "Endpoint position/heading error over tolerance at step completion."),
        a("EXEC_ACTION_FAILED", ERROR, "ack", "The navigation software refused a step",
          "Press Acknowledge on the Home page. If it repeats, call the engineer.",
          "Nav2 action aborted/rejected/lost, or its server was unavailable."),
        a("EXEC_PREREQ_LOST", ERROR, "ack", "A sensor or the panel dropped out mid-step",
          "Press Acknowledge on the Home page, then check the Alarms page.",
          "A prerequisite stayed bad past prereq_grace_s, or wheel feedback stopped without a safety stop."),
        a("EXEC_POSE_INJECTED", ERROR, "ack", "The position was changed while the vehicle was moving",
          "Press Acknowledge on the Home page, then reload the mission.",
          "An /initialpose arrived during EXECUTING: progress is no longer trustworthy."),

        # ---- mapping ----
        a("MAP_SAVE_FAILED", ERROR, "operator", "The map was not saved",
          "Try Save again on the Mapping page. If it fails twice, call the engineer.",
          "mapping_session save returned an error; the survey is still open."),
        a("SURVEY_NOT_READY", WARN, "operator", "The vehicle is not ready to survey",
          "Fix what the Alarms page lists, then start the survey again.",
          "mapping_session refused: sensor ages or mode preconditions not met."),

        # ---- the disk ----
        a("DISK_LOW", WARN, "engineer", "The vehicle is running out of storage",
          "Call the engineer: old maps and reports need deleting.",
          "Under 1 GB free on the state or maps filesystem. Surveys and saves still run; "
          "at 200 MB they are refused (DISK_FULL)."),
        a("DISK_FULL", ERROR, "engineer", "No storage left: new maps cannot be saved",
          "Call the engineer: the disk is full. A route already running is not affected.",
          "Under 200 MB free. Survey start and map save are refused; navigation and LINE are "
          "deliberately NOT gated - a full disk must not stop a vehicle that is already moving."),
        a("DISK_READONLY", ERROR, "engineer", "Storage is read-only: nothing can be saved",
          "Call the engineer. A route already running is not affected.",
          "A watched filesystem (state, maps or /) reports ST_RDONLY (agv_core/disk.py, unified plan "
          "WP-P4): the kernel remounted it read-only after an I/O error, or the disk is failing. "
          "Survey start and map save are refused; events, logs and the unclean-shutdown marker are "
          "not written until it is fixed. dmesg | grep -i 'EXT4-fs error\\|remount'; fsck off-shift."),

        # ---- the supervisor and the service ----
        a("BASE_NOT_READY", WARN, "recover", "Not ready: the vehicle's basics did not come up",
          "Press the safety reset on the cabinet. If a drive is in fault, switch the drives off and on instead.",
          "Boot budget expired with drives/panel/mux/wheel feedback missing. Since 2026-09-22 the "
          "supervisor leaves FAULT on its own once the base reports ready."),
        a("BASE_EXITED", ERROR, "restart_service", "Needs service: the vehicle software stopped",
          "Switch the drives off and on, then press Restart on the Home page.",
          "The base process group died. Recovery cannot rebuild it: the drives must be re-armed."),
        a("BOOT_ERROR", ERROR, "restart_service", "Needs service: the vehicle software failed to start",
          "Press Restart on the Home page. If it repeats, call the engineer.",
          "Exception while spawning the base/web groups; see journalctl -u amr.service."),
        a("SPAWN_FAILED", ERROR, "restart_service", "Needs service: a program would not start",
          "Press Restart on the Home page. If it repeats, call the engineer.",
          "Group.spawn failed (missing executable, bad environment)."),
        a("LAYER_EXITED", ERROR, "recover", "The mapping or navigation software stopped",
          "Press Recover on the Home page, then load the mission again.",
          "The mode layer's process group exited unrequested; the base is untouched."),
        a("LAYER_NOT_EMPTY", ERROR, "restart_service", "Needs service: old software would not go away",
          "Press Restart on the Home page.",
          "STOP_OLD found surviving members of the previous layer's process group."),
        a("LAYER_STOP_TIMEOUT", ERROR, "restart_service", "Needs service: software would not stop",
          "Press Restart on the Home page.",
          "The layer did not exit inside its stop budget."),
        a("STOP_TIMEOUT", ERROR, "restart_service", "Needs service: shutdown did not finish",
          "Press Restart on the Home page.",
          "Teardown exceeded its budget; systemd's TimeoutStopSec (55 s) is the backstop."),
        a("LAYER_START_TIMEOUT", ERROR, "recover", "The new software did not start in time",
          "Press Recover on the Home page, then try the mode change again.",
          "The new layer did not report ready inside layer_start_s; see ~/.amr/logs/layer.log."),
        a("LAYER_NO_READINESS", ERROR, "recover", "The new software never reported ready",
          "Press Recover on the Home page, then try the mode change again.",
          "The layer produced no readiness signal at all: it probably died during entry."),
        a("SAVE_UNKNOWN_OUTCOME", WARN, "operator", "The map may or may not have been saved",
          "Check the Mapping page for a new revision before saving again.",
          "The save RPC passed its deadline after the request was accepted; a late answer is ignored."),
        a("MUX_ACK_TIMEOUT", ERROR, "recover", "The mode change did not finish",
          "Press Recover on the Home page.",
          "The mux never acknowledged the new generation inside the barrier budget."),
        a("LIFECYCLE_STARTUP", ERROR, "recover", "The new software did not become ready",
          "Press Recover on the Home page, then try the mode change again.",
          "A lifecycle node failed to configure/activate during a transition."),
        a("COORDINATOR_UNAVAILABLE", ERROR, "recover", "The survey software is not answering",
          "Press Recover on the Home page, then start the survey again.",
          "mapping_session service missing when the supervisor needed it."),
        a("SURVEY_RPC_TIMEOUT", ERROR, "recover", "The survey command got no answer",
          "Check the Mapping page for a new revision, then press Recover.",
          "returned/abort/save RPC passed its deadline; a late answer is ignored."),
        a("SURVEY_START_REFUSED", WARN, "operator", "The survey would not start",
          "Fix what the Alarms page lists, then start the survey again.",
          "mapping_session refused the start request."),
        a("LOOP_ERROR", ERROR, "recover", "Internal error in the vehicle software",
          "Press Recover on the Home page. If it repeats, save a report and call the engineer.",
          "The supervisor caught an exception in its loop and failed the running operation."),
        a("UNCLEAN_SHUTDOWN", WARN, "power_cycle", "The vehicle lost power last time",
          "Switch the drives off and on, then press the safety reset on the cabinet.",
          "A running.json marker survived from before this boot (amr_bringup/uptime.py). The drives "
          "lost the PC heartbeat, so 8130h is latched and only a power cycle clears it. A marker from "
          "the SAME boot is a service crash instead and needs no drive action."),
        a("SERVICE_CRASHED", WARN, "auto", "The vehicle software restarted itself",
          "If the drives do not arm, switch them off and on. Tell the engineer if it keeps happening.",
          "A marker from THIS boot survived (same kernel boot_id): the supervisor died and systemd's "
          "Restart=on-failure or the 30 s watchdog (SIGINT, ordered teardown) brought it back; the text "
          "names systemd's $SERVICE_RESULT from last_stop.json. 8130h is possible: a base killed without "
          "its teardown (SIGKILL, OOM, a stop past the 12 s orphan budget) leaves the drives' 1016h to time "
          "out, and that latch needs a power cycle. journalctl -u amr.service -b has the reason."),
        a("SUPERVISOR_DOWN", ERROR, "restart_service", "Needs service: the vehicle software is not running",
          "Press Restart on the Home page. If it repeats, call the engineer.",
          "No ModeState/lease reaching the web. systemd restarts on failure and on a watchdog timeout."),
        a("WEB_DOWN", ERROR, "restart_service", "Needs service: this page's server keeps stopping",
          "Press Restart on the Home page.",
          "The supervisor respawned the web group three times and gave up."),
        # ---- informational events: not alarms, but they carry a code and the
        # operator surface refuses to show a code it does not know. ----
        a("MODE_CHANGE", INFO, "auto", "The vehicle changed mode",
          "Nothing to do.", "Supervisor FSM transition; the text carries from -> to."),
        a("MUX_SOURCE", INFO, "auto", "The vehicle is taking commands from somewhere else",
          "Nothing to do.", "Command-source edge in the mux (pendant, manual, follow, line...)."),
        a("PANEL", INFO, "auto", "The control panel changed",
          "Nothing to do.", "Selector, Start/Reset edge or pendant change from panel_node."),
        a("CALL_ALARM", INFO, "auto", "The vehicle is calling at a stop",
          "Attach or release the trolleys, then press Start.",
          "panel_node pulses the alarm horn (dio.alarm_on) while the line job holds for attach / "
          "release (hold_policy.CALL_CAUSES) under AUTO; on/off pair per stop, dio.call_alarm_on_s/off_s."),
        a("BOOT_READY", INFO, "auto", "The vehicle is ready",
          "Nothing to do.", "End-of-boot report from the supervisor; the text lists anything missing."),
        a("RUN_SUMMARY", INFO, "auto", "A mission finished",
          "Nothing to do.", "One line per run at DONE/ABORT/FAULT: duration, distance, holds by cause."),
        a("PP_START", INFO, "auto", "A blind move started",
          "Nothing to do.", "Profile-position (blind-run) move accepted by the drive owner."),
        a("PP_REFUSED", WARN, "auto", "A blind move was refused",
          "Nothing to do; ask the engineer if it was expected.",
          "Blind-run move refused by the drive owner."),
        a("PP_VETOED", WARN, "auto", "A blind move was stopped before it started",
          "Nothing to do; ask the engineer if it was expected.",
          "Blind-run move vetoed at start: authority re-read after the drive setup (audit R02) "
          "no longer allowed it; the veto's controlwords were sent."),
        a("PP_FAULTED", WARN, "ack", "A blind move failed",
          "Press Acknowledge on the Home page.", "Blind-run move faulted mid-flight."),
        a("PP_ABANDONED", WARN, "auto", "A blind move was abandoned",
          "Nothing to do.", "Blind-run move dropped (authority lost or the owner disarmed)."),
        a("WEB_BUG", WARN, "auto", "A page did not work",
          "Reload the page. Save a report if it keeps happening.",
          "Unhandled exception in the Flask app or the page script; the reference id is in the web log."),
    )


CATALOGUE: dict[str, Alarm] = {row.code: row for row in _rows()}

UNKNOWN = Alarm(
    "UNKNOWN", ERROR, "engineer", "Something stopped the vehicle",
    "Save a report from the Alarms page and call the engineer.",
    "A code no catalogue row knows: whoever emitted it must be given a row in agv_core/alarms.py.",
)


def get(code: str) -> Alarm:
    """The row for `code`, or a safe UNKNOWN row carrying it. Never raises: an
    unknown code must still reach the operator as words, not as a blank panel."""
    row = CATALOGUE.get((code or "").strip().upper())
    if row is not None:
        return row
    return UNKNOWN if not code else Alarm(code, UNKNOWN.severity, UNKNOWN.clears_by,
                                          UNKNOWN.title, UNKNOWN.action, UNKNOWN.hint)


def level(code: str) -> int:
    """The Event.level an event with this code carries: its catalogue severity."""
    return LEVEL[get(code).severity]


def describe(code: str, detail: str = "", since: float | None = None) -> dict:
    """One standing-alarm row for the operator surface / `/api/alarms`."""
    row = get(code)
    return {
        "code": row.code,
        "level": row.severity,
        "title": row.title,
        "action": row.action,
        "clears_by": row.clears_by,
        "detail": detail or "",
        "since": since,
        "hint": row.hint,
    }


# hold_cause (RunState / LineState) -> catalogue code. Both products share the hold
# vocabulary, so both products explain a stop with the same words.
HOLD_CODES = {
    "station": "AT_STATION",
    "field": "FIELD_BLOCKED",
    "estop": "ESTOP_HOLD",  # the run's hold; the emergency itself is ESTOP (2026-11-16, kyb)
    "chain": "SAFETY_CHAIN_STOP",
    "controller": "PATH_BLOCKED",
    "pending": "WAITING_FOR_PREREQ",
    "prereq": "LINE_PREREQ_LOST",
    "panel": "PANEL_LINK_LOST",
    "drives": "DRIVES_NOT_READY",
    "drive_fault": "DRIVE_LINK_FAULT",
    "track": "TRACK_LOST",
    "sensor": "MLS_SILENT",
    "rate": "TRACK_RATE_LOW",
    "authority": "AUTHORITY_LOST",
    "markers": "MARKERS_LOST",
    "position": "POSITION_UNSURE",
    "payload": "PAYLOAD_UNCONFIRMED",
    "trolley": "TROLLEY_AT_PIVOT",
    "traffic": "ZONE_WAIT",  # contract v1.6 section 13
    # trip recovery (manuals/trip-recovery-plan.md, 2026-12-09)
    "operator": "TRIP_HELD_RESET",
    "manual": "TRIP_HELD_MANUAL",
    "off_tape": "TRIP_OFF_TAPE",
    "relocate": "TRIP_POSITION_NEEDED",
    "double_track": "LINE_DOUBLE_TRACK",  # 2026-12-17: the MLS read one tape as two
}


def hold_code(cause: str) -> str:
    return HOLD_CODES.get((cause or "").strip().lower(), "WAITING_FOR_PREREQ")


# The buttons an operator surface may offer, keyed by clears_by. "" = no button.
BUTTON = {
    "auto": "",
    "start_button": "",
    "reset_button": "",  # physical Reset only, never a web button (emergency plan §4)
    "ack": "Acknowledge",
    "operator": "Set position",
    "recover": "Recover",
    "power_cycle": "Recover",
    "restart_service": "Restart",
    "engineer": "",
}

CARD_CODES = (
    "FIELD_BLOCKED", "ESTOP", "SAFETY_RESET_NEEDED", "BASE_NOT_READY",
    "DRIVE_ALARM", "LOC_LOST", "PANEL_STALE", "BASE_EXITED",
)


def markdown() -> str:
    """RUNBOOK section 4, generated. Grouped by what clears it, worst first."""
    out = ["<!-- generated by python3 -m agv_core.alarms --md; do not edit by hand -->",
           "Every code the vehicle can show, what the operator does about it, and the",
           "engineer's note. Generated from `agv_core/alarms.py`.", ""]
    for how in CLEARS:
        rows = [r for r in CATALOGUE.values() if r.clears_by == how]
        if not rows:
            continue
        rows.sort(key=lambda r: (SEVERITY_ORDER[r.severity], r.code))
        out += [f"### Cleared by: {how.replace('_', ' ')}", "",
                "| Code | Level | Operator sees | Operator does | Engineer's note |",
                "|---|---|---|---|---|"]
        out += [f"| `{r.code}` | {r.severity} | {r.title} | {r.action} | {r.hint} |" for r in rows]
        out.append("")
    return "\n".join(out)


def card() -> str:
    """The laminated one-pager: the eight codes most likely to meet an operator."""
    out = ["# If the vehicle stops", "",
           "| It says | Do this |", "|---|---|"]
    out += [f"| **{CATALOGUE[c].title}** | {CATALOGUE[c].action} |" for c in CARD_CODES if c in CATALOGUE]
    out += ["",
            "Buttons: **Restart** and **Recover** are on the Home page, "
            "**Acknowledge** on Run. Reset and Start are on the cabinet.",
            "", "Anything else: save a report from the Alarms page and call the engineer.", ""]
    return "\n".join(out)


def _main(argv: list[str]) -> int:
    if "--card" in argv:
        print(card())
    elif "--md" in argv:
        print(markdown())
    else:
        print(f"{len(CATALOGUE)} codes. Use --md (RUNBOOK section) or --card (operator card).")
    return 0


if __name__ == "__main__":  # pragma: no cover - a generator, exercised by tests
    import sys

    raise SystemExit(_main(sys.argv[1:]))
