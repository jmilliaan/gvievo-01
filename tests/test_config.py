"""The vehicle profile: loading, validation, and the derived constants."""
import math
import os

from helpers import check

from agv_core import config, kinematics


def rows_by_path(sections):
    """describe() rows addressed by their JSON path, not by where they display.

    describe() gathers the speed keys out of three sections into one at the top
    of the page, so a row's SECTION is a presentation choice while its path is
    the fact. Keying on the path lets these tests assert what they actually mean
    - this value reaches the page, with its note attached - without pinning the
    layout, which is free to change again.

    A gathered row already carries its full path; a row shown in its own section
    carries a bare key and gets the section prefixed back on.
    """
    out = {}
    for s in sections:
        for r in s["rows"]:
            key = r["key"]
            out[key if key.split(".")[0] in config._SCHEMA
                else f"{s['name']}.{key}"] = r
    return out


def test_config_profile():
    """The profile is the whole tuning surface, so a bad one must be refused
    loudly at boot rather than showing up as odd behaviour on a length of tape."""
    import copy
    import json
    import shutil
    import tempfile
    print("\nvehicle profile loading")

    base = json.load(open(config.profile_path()))

    def load_with(mutate, name="agv-01"):
        d = copy.deepcopy(base)
        mutate(d)
        # Written under its profile NAME, not a random temp name: the loader
        # requires profile_name to match the filename, so a tmpXXXX.json would
        # be refused for the wrong reason and every check below would pass
        # vacuously.
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, f"{name}.json")
        with open(path, "w") as fh:
            json.dump(d, fh)
        try:
            config.load(path)
            return None
        except config.ConfigError as e:
            return str(e)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
            config.load()          # always restore the real profile

    def refuses(name, mutate, expect=""):
        msg = load_with(mutate)
        check(name, msg is not None and expect in (msg or ""), msg or "accepted!")

    check("the real profile loads", config.PROFILE_NAME == "agv-01",
          config.PROFILE_NAME)
    refuses("a typo'd key is refused",
            lambda d: d["vehicle"].update({"track_mm": d["vehicle"].pop("track_m")}),
            "unknown key")
    refuses("a missing key is refused",
            lambda d: d["vehicle"].pop("gear_ratio"), "missing key")
    refuses("an unknown section is refused",
            lambda d: d.update({"extra": {}}), "unknown top-level")
    # *** A whole retired section must not come back by accident. *** The
    # autopilot block was deleted with tape following; a profile still carrying
    # it is a profile from before the retirement, and running it would mean
    # loading gains nothing reads.
    # The autopilot section came BACK on 2026-09-21 for the ROS LINE layer
    # (dual-product plan, Increment 1), so a profile carrying it is now valid.
    # What is still refused is a PARTIAL one: the loader demands every key,
    # because a half-restored gain set is how a vehicle ends up steering on a
    # default nobody chose.
    refuses("a partial autopilot section is refused",
            lambda d: d.update({"autopilot": {"k_ratio": 11.3}}),
            "missing key")
    # 2026-12-16: RFID removed. A profile still carrying the block is from before the removal.
    refuses("a leftover rfid section is refused (RFID removed)",
            lambda d: d.update({"rfid": {"enabled": False}}), "unknown top-level")
    refuses("a leftover branch_latch table is refused",
            lambda d: d.update({"branch_latch": []}), "unknown top-level")
    refuses("a leftover stop_until_start_button table is refused",
            lambda d: d.update({"stop_until_start_button": []}),
            "unknown top-level")
    refuses("a leftover auto watchdog is refused",
            lambda d: d["timing"].update(auto_watchdog_s=1.5), "unknown key")
    refuses("a blind-run speed above the motor limit is refused",
            lambda d: d["blind_run"].update(max_rpm=9000), "blind_run.max_rpm")
    refuses("a bool where a number belongs is refused",
            lambda d: d["vehicle"].update(gear_ratio=True), "expected a number")
    # 2026-10-02: manual.* (read only by the deleted motion.py) and drivers.ramp.manual
    # (drive_node always arms with "auto") were removed as dead speed parameters.
    refuses("the retired manual section is refused",
            lambda d: d.update({"manual": {"full_rpm": 1200, "half_ratio": 0.6}}),
            "unknown top-level")
    # *** Profile position is LOCKED until the vendor has answered. *** The
    # 400 W geared motor needs motion extension, which pp cannot select; a pp
    # section switched on without the verified drive values or the vendor
    # reference must not load.
    # Either locked, or unlocked with every drive value and the vendor reference
    # recorded - whichever state the vehicle's profile is in today.
    check("pp is locked, or fully configured with a vendor reference",
          config.PP_ENABLED is False
          or (all(v is not None for v in config.PP_EXPECT.values())
              and config.PP_VENDOR_REF.strip() != ""),
          f"enabled={config.PP_ENABLED} expect={config.PP_EXPECT}")
    # The vehicle's own profile may already carry every value (agv-01 does since
    # 2026-09-18), so the test unsets them itself rather than assume a locked base.
    def pp_unset(d):
        d["pp"]["expect"] = {k: None for k in d["pp"]["expect"]}
        d["pp"].update(enabled=True, vendor_ref="OM ticket 1")
    refuses("pp enabled with unset drive values is refused", pp_unset, "null value")

    def pp_all_set(d, ref):
        d["pp"]["expect"] = {k: 1 for k in d["pp"]["expect"]}
        d["pp"].update(enabled=True, vendor_ref=ref)
    refuses("pp enabled without a vendor reference is refused",
            lambda d: pp_all_set(d, " "), "vendor_ref")
    check("pp enabled with every value and a vendor reference loads",
          load_with(lambda d: pp_all_set(d, "OM ticket 1")) is None)
    refuses("a pp.expect key missing is refused",
            lambda d: d["pp"]["expect"].pop("halt_option"), "missing key")
    refuses("a pp speed above the blind-run cap is refused",
            lambda d: d["pp"].update(max_speed_mps=0.9), "pp.max_speed_mps")
    refuses("a blind-run speed above 0.8 m/s is refused",
            lambda d: d["blind_run"].update(max_speed_mps=1.0), "blind_run.max_speed_mps")
    # Kink pivot (2026-10-23): an edge at or past the sensor window never triggers, and a
    # search angle beyond 120 deg is a U-turn by another name.
    refuses("a kink edge outside the sensor window is refused",
            lambda d: d["autopilot"].update(kink_edge_mm=100.0), "autopilot.kink_edge_mm")
    refuses("a kink pivot wider than 120 deg is refused",
            lambda d: d["autopilot"].update(kink_max_deg=150.0), "autopilot.kink_max_deg")
    refuses("a kink stop band at or past the sensor window is refused",
            lambda d: d["autopilot"].update(kink_stop_mm=100.0), "autopilot.kink_stop_mm")
    # Rolling corner (2026-11-06): a yaw past a brisk turn, a corner speed above cruise, an exit
    # band outside the window, a lead that is no prediction.
    refuses("a rolling corner yaw above 60 deg/s is refused",
            lambda d: d["autopilot"].update(corner_yaw_deg_s=90.0), "autopilot.corner_yaw_deg_s")
    refuses("a rolling corner speed above auto_rpm is refused",
            lambda d: d["autopilot"].update(corner_rpm=5000.0), "autopilot.corner_rpm")
    refuses("a rolling corner exit band at the sensor window is refused",
            lambda d: d["autopilot"].update(corner_exit_mm=100.0), "autopilot.corner_exit_mm")
    refuses("a rolling corner lead past 1 s is refused",
            lambda d: d["autopilot"].update(corner_lead_s=2.0), "autopilot.corner_lead_s")
    # *** R16: nonfinite numbers. *** A positive-only check passes infinity, so
    # an infinite driver timeout would never declare a silent drive. Python's json
    # reader takes the non-standard Infinity/NaN tokens, and 1e999 reads as inf, so
    # each form is written as raw text and must be refused with the FIELD named.
    def refuses_raw(name, token, expect):
        def mutate(d):
            d["timing"]["driver_timeout_s"] = "@@TOKEN@@"
        d = copy.deepcopy(base)
        mutate(d)
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "agv-01.json")
        with open(path, "w") as fh:
            fh.write(json.dumps(d).replace('"@@TOKEN@@"', token))
        try:
            config.load(path)
            msg = None
        except config.ConfigError as e:
            msg = str(e)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
            config.load()
        check(name, msg is not None and expect in msg, msg or "accepted!")

    for token in ("Infinity", "-Infinity", "NaN", "1e999", "-1e999"):
        refuses_raw(f"a driver timeout of {token} is refused, naming the field",
                    token, "timing.driver_timeout_s")
    refuses_raw("an integer too large for a float is refused, naming the field",
                "1" + "0" * 400, "timing.driver_timeout_s")
    refuses("a finite wheel diameter that overflows a derived value is refused",
            lambda d: d["vehicle"].update(wheel_dia_m=1e308, gear_ratio=1e-300),
            "not finite")
    check("the live driver timeout is finite after the refusals",
          math.isfinite(config.DRIVER_TIMEOUT_S), config.DRIVER_TIMEOUT_S)

    refuses("duplicate CAN node IDs are refused",
            lambda d: d["can"].update(sensor_node=2), "distinct")
    refuses("a non-boolean dio.enabled is refused",
            lambda d: d["dio"].update(enabled=1), "true/false")

    refuses("a driver timeout inside two heartbeats is refused",
            lambda d: d["timing"].update(driver_timeout_s=0.1),
            "driver_timeout_s")

    # 2026-10-25 (lean plan D02): validated but never read; the ROS params rule instead
    # (drive_node cmd_timeout_s / imu_poll_hz / monitor_period_*, cmd_mux freshness).
    for sect, key, val in (("autopilot", "dry_run", False), ("can", "use_rpdo", False),
                           ("monitor", "poll_period_s", 0.1), ("imu", "poll_period_s", 0.04),
                           ("imu", "retry_period_s", 2.0), ("timing", "telemetry_period_s", 0.2),
                           ("timing", "manual_watchdog_s", 0.6)):
        refuses(f"a leftover {sect}.{key} is refused",
                lambda d, s=sect, k=key, v=val: d[s].update({k: v}), "unknown key")
    refuses("an empty can.channel is refused",
            lambda d: d["can"].update(channel=""), "can.channel")

    # dio.motion_on (2026-10-02, DO03 rotary lamp 2026-12-08): DO00, DO03 and DO08 on while the motors turn.
    check("DO00, DO03 and DO08 follow the motors", config.DIO_MOTION_ON == [0, 3, 8], str(config.DIO_MOTION_ON))
    check("DO01 is the alarm horn", config.DIO_ALARM_ON == [1], str(config.DIO_ALARM_ON))
    check("DO00 is the movement horn", config.DIO_MOVEMENT_HORN == [0], str(config.DIO_MOVEMENT_HORN))
    # Drive power (2026-10-08): under MANUAL the drives are powered only while DI08 is HIGH.
    check("DI08 is the Manual Arm input", config.PANEL_DI_MANUAL_ARM == 8, str(config.PANEL_DI_MANUAL_ARM))
    refuses("a Manual Arm input shared with a panel button is refused",
            lambda d: d["panel"].update(di_manual_arm=d["panel"]["di_start"]), "distinct")
    refuses("a Manual Arm input on a pendant channel is refused",
            lambda d: d["panel"].update(di_manual_arm=d["pendant"]["di_fwd"]), "pendant channel")
    refuses("the retired panel.manual_auto_arm is refused",
            lambda d: d["panel"].update(manual_auto_arm=True), "unknown key")
    # Emergency suite Part B E1 (2026-11-16): DI09 is the Flexi Soft's Q3, the E-stop signal, HIGH =
    # pressed (owner 2026-11-16, informational). COM1 only (DI09-DI0F): DI07 is COM0, DI08 Manual Arm.
    check("DI09 is the E-stop input, active HIGH",
          config.PANEL_DI_ESTOP == 9 and config.PANEL_ESTOP_ACTIVE_HIGH,
          f"{config.PANEL_DI_ESTOP} {config.PANEL_ESTOP_ACTIVE_HIGH}")
    for other in ("di_reset", "di_start", "di_auto", "di_manual_arm"):
        refuses(f"an E-stop input on panel.{other} is refused",
                lambda d, o=other: d["panel"].update(di_estop=d["panel"][o]), "distinct")
    refuses("an E-stop input on a pendant channel is refused",
            lambda d: d["panel"].update(di_estop=d["pendant"]["di_rvs"]), "pendant channel")
    refuses("an E-stop input on DI07 (COM0) is refused",
            lambda d: d["panel"].update(di_estop=7), "COM1")
    refuses("an E-stop input the module does not have is refused",
            lambda d: d["panel"].update(di_estop=99), "di_estop")
    refuses("a profile without panel.di_estop is refused",
            lambda d: d["panel"].pop("di_estop"), "missing key")
    # Emergency-suite plan §9 (owner 2026-11-17): the signal is bypassed on both units for now.
    check("the E-stop signal is bypassed (panel.estop_signal_enabled false)",
          config.PANEL_ESTOP_SIGNAL_ENABLED is False, str(config.PANEL_ESTOP_SIGNAL_ENABLED))
    refuses("a profile without panel.estop_signal_enabled is refused",
            lambda d: d["panel"].pop("estop_signal_enabled"), "missing key")
    refuses("panel.estop_signal_enabled as a string is refused",
            lambda d: d["panel"].update(estop_signal_enabled="false"), "estop_signal_enabled")
    refuses("panel.estop_signal_enabled as 0 is refused",
            lambda d: d["panel"].update(estop_signal_enabled=0), "estop_signal_enabled")
    check("panel.estop_signal_enabled true loads",
          load_with(lambda d: d["panel"].update(estop_signal_enabled=True)) is None, "refused")
    refuses("a profile without panel.estop_active_high is refused",
            lambda d: d["panel"].pop("estop_active_high"), "missing key")
    refuses("the retired panel.di_estop_ok is refused",
            lambda d: d["panel"].update(di_estop_ok=9), "unknown key")
    refuses("an E-stop confirm filter of 0 scans is refused",
            lambda d: d["panel"].update(estop_confirm_scans=0), "estop_confirm_scans")
    refuses("an E-stop confirm filter over 0.2 s of scans is refused",
            lambda d: d["panel"].update(estop_confirm_scans=5), "estop_confirm_scans")
    refuses("a reset timeout under 0.5 s is refused",
            lambda d: d["panel"].update(estop_reset_timeout_s=0.2), "estop_reset_timeout_s")
    refuses("a reset timeout over 30 s is refused",
            lambda d: d["panel"].update(estop_reset_timeout_s=31.0), "estop_reset_timeout_s")
    # Start hold (owner 2026-12-09): noise and mispresses never start a move.
    refuses("a profile without panel.start_hold_s is refused",
            lambda d: d["panel"].pop("start_hold_s"), "missing key")
    refuses("a negative Start hold is refused",
            lambda d: d["panel"].update(start_hold_s=-0.1), "start_hold_s")
    refuses("a Start hold over 1.2 s is refused",
            lambda d: d["panel"].update(start_hold_s=1.3), "start_hold_s")
    check("a Start hold of 0 (the edge alone) loads",
          load_with(lambda d: d["panel"].update(start_hold_s=0.0)) is None, "refused")
    # Line sensor (mls-marker-plan, 2026-10-09): markers off until the bench passes.
    # 2026-10-23: markers are always on; no profile switch, so no MLS_MARKERS name either.
    check("the MLS is expected on variant 3 with codes 1-3, markers always on",
          config.MLS_VARIANT == 3 and not hasattr(config, "MLS_MARKERS")
          and config.MLS_MARKER_CODES == [1, 2, 3] and config.MLS_POLARITY_LOCK is False,
          f"{config.MLS_VARIANT} {config.MLS_MARKER_CODES}")
    refuses("an MLS variant outside 2006h:01's 0..7 is refused",
            lambda d: d["mls"].update(variant=8), "mls.variant")
    for bad, why in (([], "at least one"), ([1, 1], "duplicate"), ([0], "1..7"), ([8], "1..7"),
                     (["2"], "integers"), ([True], "integers"), (2, "integers")):
        refuses(f"mls.marker_codes {bad!r} is refused",
                lambda d, bad=bad: d["mls"].update(marker_codes=bad), why)
    refuses("the retired mls.markers_enabled is refused (markers are always on)",
            lambda d: d["mls"].update(markers_enabled=True), "unknown key")
    refuses("the retired autopilot.high_margin_m is refused (no HIGH budget since 2026-10-24)",
            lambda d: d["autopilot"].update(high_margin_m=1.0), "unknown key")
    check("the MLS event-flag reset is off until the bench found its value (E0.5)",
          config.MLS_EVENT_CLEAR == -1, str(config.MLS_EVENT_CLEAR))
    refuses("an mls.event_clear other than -1, 0 or 1 is refused",
            lambda d: d["mls"].update(event_clear=2), "mls.event_clear")
    refuses("an unknown key in the mls block is refused",
            lambda d: d["mls"].update(marker_width_mm=15), "unknown key")
    refuses("a profile without the mls block is refused",
            lambda d: d.pop("mls"), "missing top-level")
    # Tape-graph localization (tracked plan 3): on for the P1 teach of site 103's C-MRU by guided
    # runs (2026-10-23); thresholds provisional until P0.
    # 2026-10-25 (operator): station limit loosened 0.025 -> 0.05 m (2 sigma = the whole +-10 cm) to
    # cut `position` holds; a stop's own error now comes on top, accepted.
    check("tape localization teaches site-103 C-MRU and its station limit fits +-10 cm",
          config.TAPE_LOC_ENABLED is True and config.TAPE_LOC_SITE_MISSION == "site-103"
          and 2 * config.TAPE_LOC_SIGMA_STATION_M <= 0.10
          and config.TAPE_LOC_AMCL_PARAMS in ("default", "lean"),
          f"{config.TAPE_LOC_ENABLED} {config.TAPE_LOC_SITE_MISSION} {config.TAPE_LOC_SIGMA_STATION_M}")
    refuses("a station sigma limit above 5 cm is refused",
            lambda d: d["tape_loc"].update(sigma_station_m=0.08), "+-10 cm")
    refuses("a junction sigma limit not above the station limit is refused",
            lambda d: d["tape_loc"].update(sigma_junction_m=0.02), "sigma_junction_m")
    refuses("an unknown AMCL parameter set is refused",
            lambda d: d["tape_loc"].update(amcl_params="fast"), "default or lean")
    refuses("a home-fork anchor that is not true or false is refused",
            lambda d: d["tape_loc"].update(home_fork_anchor=1), "home_fork_anchor")
    refuses("a LINE-layer jump trigger above 1 m is refused",
            lambda d: d["tape_loc"].update(monitor_jump_m=2.0), "monitor_jump_m")
    refuses("the live position engine without tape localization is refused",
            lambda d: d["tape_loc"].update(enabled=False, live=True), "tape_loc.live needs")
    refuses("tape localization on a trackless profile is refused",
            lambda d: (d.update(tracked=False), d["tape_loc"].update(enabled=True)), "trackless")
    refuses("a profile without the tape_loc block is refused",
            lambda d: d.pop("tape_loc"), "missing top-level")
    # Station calling (station call plan P1, 2026-11-06). Off by default: the job, node and web are
    # then the P0 baseline. settle_s and holdoff_s can only be lengthened from the contract's values.
    refuses("station calling without the live position engine is refused",
            lambda d: (d["station"].update(enabled=True), d["tape_loc"].update(live=False)), "tape_loc.live")
    refuses("automatic recovery without automatic confirm is refused",
            lambda d: d["tape_loc"].update(auto_confirm_home=False), "tape_loc.auto_recover_home")
    refuses("a recover settle time outside 1..30 s is refused",
            lambda d: d["tape_loc"].update(recover_settle_s=0.5), "tape_loc.recover_settle_s")
    refuses("a recover retry outside 30..600 s is refused",
            lambda d: d["tape_loc"].update(recover_retry_s=5.0), "tape_loc.recover_retry_s")
    refuses("a confirm hold outside 0.5..5 s is refused",
            lambda d: d["tape_loc"].update(confirm_hold_s=0.1), "tape_loc.confirm_hold_s")
    refuses("a confirm timeout outside 5..120 s is refused",
            lambda d: d["tape_loc"].update(confirm_timeout_s=2.0), "tape_loc.confirm_timeout_s")
    refuses("a confirm offset outside 0.2..2 m is refused",
            lambda d: d["tape_loc"].update(confirm_max_offset_m=5.0), "tape_loc.confirm_max_offset_m")
    refuses("a missing automatic confirm switch is refused",
            lambda d: d["tape_loc"].pop("auto_confirm_home"), "missing key")
    refuses("a no-trolley run without station calling is refused",
            lambda d: d["station"].update(enabled=False, no_trolley_run=True), "station.no_trolley_run")
    refuses("a no-trolley run that is not a boolean is refused",
            lambda d: d["station"].update(no_trolley_run="yes"), "no_trolley_run")
    refuses("a profile without the station block is refused",
            lambda d: d.pop("station"), "missing top-level")
    refuses("an unknown key in the station block is refused",
            lambda d: d["station"].update(keepalive_s=10), "unknown key")
    refuses("a settle time below the contract's 5 s is refused",
            lambda d: d["station"].update(settle_s=4.0), "station.settle_s")
    refuses("a hold-off below the contract's 15 s is refused",
            lambda d: d["station"].update(holdoff_s=14.0), "station.holdoff_s")
    refuses("a broker host that is not a dotted IPv4 address is refused",
            lambda d: d["station"].update(broker_host="station.local"), "station.broker_host")
    refuses("a broker port outside 1..65535 is refused",
            lambda d: d["station"].update(broker_port=70000), "station.broker_port")
    refuses("a manufacturer that is not one plain MQTT topic level is refused",
            lambda d: d["station"].update(manufacturer="gvi/x"), "station.manufacturer")
    refuses("a serial number that does not match the profile name is refused",
            lambda d: d["station"].update(serial_number="agv2"), "station.serial_number")
    check("the live profile runs station calling with no trolley (owner, 2026-11-06)",
          config.STATION_ENABLED is True and config.STATION_NO_TROLLEY_RUN is True)
    no_key = copy.deepcopy(base)
    no_key["station"].pop("no_trolley_run")
    tmp = tempfile.mkdtemp()
    path = os.path.join(tmp, "agv-01.json")
    with open(path, "w") as fh:
        json.dump(no_key, fh)
    try:
        config.load(path)
        check("station.no_trolley_run is false when the profile leaves it out",
              config.STATION_NO_TROLLEY_RUN is False)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
        config.load()
    # imu.max_bias_deg_s (2026-11-18): optional, 0.3 when absent; unit 2's MLS gyro sits at ~0.37.
    check("imu.max_bias_deg_s is 0.3 when the profile leaves it out (agv-01)",
          config.IMU_MAX_BIAS_DEG_S == 0.3, config.IMU_MAX_BIAS_DEG_S)
    refuses("a gyro bias limit outside 0.05..2.0 deg/s is refused",
            lambda d: d["imu"].update(max_bias_deg_s=5.0), "imu.max_bias_deg_s")
    refuses("a gyro bias limit that is not a number is refused",
            lambda d: d["imu"].update(max_bias_deg_s="0.6"), "max_bias_deg_s")
    refuses("an unknown key in the imu block is refused",
            lambda d: d["imu"].update(bias_deg_s=0.6), "unknown key")
    refuses("an order torque wait not above the warning is refused",
            lambda d: d["station"].update(order_torque_wait_s=d["timing"]["auto_start_delay_s"]),
            "station.order_torque_wait_s")
    # The rear lidar (station call plan P4): values are placeholders until calibration at P8.
    refuses("an unknown rear source is refused",
            lambda d: d["rear"].update(source="lidar"), "rear.source")
    refuses("an unknown rear.field_check is refused",
            lambda d: d["rear"].update(source="monitor", field_check="slow"), "rear.field_check")
    refuses("a rear field check without the rear lidar is refused",
            lambda d: d["rear"].update(source="none", field_check="warn"), "rear.field_check")
    refuses("a rear field_fast_mps of 0, the straight field at any speed, is refused",
            lambda d: d["rear"].update(field_fast_mps=0.0), "rear.field_fast_mps")
    refuses("a rear field_min_beams wider than a leg at 3 m is refused",
            lambda d: d["rear"].update(field_min_beams=9), "rear.field_min_beams")
    refuses("a no-trolley case of 0, the driver's value for no case data, is refused",
            lambda d: d["rear"].update(no_trolley_case=0), "rear.no_trolley_case")
    refuses("absent_points not below present_points is refused",
            lambda d: d["rear"].update(absent_points=d["rear"]["present_points"]), "rear.absent_points")
    refuses("a trolley zone with its x limits the wrong way round is refused",
            lambda d: d["rear"].update(roi_x_min_m=d["rear"]["roi_x_max_m"]), "rear.roi_x_min_m")
    refuses("a trolley debounce time of zero is refused",
            lambda d: d["rear"].update(present_s=0.0), "rear.present_s")
    refuses("a rear field index outside the scanner's output paths is refused",
            lambda d: d["rear"].update(field_output_index=8), "rear.field_output_index")
    refuses("a rear stale time above the field freshness is refused",
            lambda d: d["rear"].update(stale_s=d["freshness"]["field_s"] + 0.1), "rear.stale_s")
    # The rear driver's addresses (unified plan WP-P10, 2026-11-16): placeholders, still checked.
    refuses("a rear host UDP port equal to the front's lidar.port is refused",
            lambda d: d["rear"].update(port=d["lidar"]["port"]), "rear.port")
    refuses("a rear port outside 1..65535 is refused",
            lambda d: d["rear"].update(port=0), "rear.port")
    refuses("a rear sensor_ip that is not a dotted IPv4 address is refused",
            lambda d: d["rear"].update(sensor_ip="192.168.3.256"), "rear.sensor_ip")
    refuses("a rear host_ip that is not a dotted IPv4 address is refused",
            lambda d: d["rear"].update(host_ip="enp3s0"), "rear.host_ip")
    refuses("a rear scanner on the front scanner's address is refused",
            lambda d: d["rear"].update(sensor_ip=d["lidar"]["sensor_ip"]), "rear.sensor_ip")
    refuses("a front sensor_ip that is not a dotted IPv4 address is refused",
            lambda d: d["lidar"].update(sensor_ip="192.168.3"), "lidar.sensor_ip")
    # The larger front warning fields at high speed (owner, 2026-12-23).
    fast = dict(fast_field_check="stop", fast_mps=0.55, fast_warning_1_length_m=1.7, fast_warning_1_width_m=1.1,
                fast_warning_2_length_m=1.14, fast_warning_2_width_m=1.0)
    refuses("an unknown lidar.fast_field_check is refused",
            lambda d: d["lidar"].update(fast, fast_field_check="on"), "lidar.fast_field_check")
    refuses("a high-speed check without sizes is refused",
            lambda d: d["lidar"].update(fast_field_check="warn"), "lidar.fast_warning_2_length_m")
    refuses("a high-speed warning 2 too short for its stop is refused",
            lambda d: d["lidar"].update(fast, fast_warning_2_length_m=0.9), "lidar.fast_warning_2_length_m")
    refuses("a high-speed warning 2 wider than warning 1 is refused",
            lambda d: d["lidar"].update(fast, fast_warning_2_width_m=1.2), "lidar.fast_warning_2_width_m")
    refuses("a high-speed limit of 0 is refused",
            lambda d: d["lidar"].update(fast, fast_mps=0.0), "lidar.fast_mps")
    refuses("a missing rear.port is refused", lambda d: d["rear"].pop("port"), "missing key")
    # Supply/brownout (unified plan WP-P7, 2026-11-16).
    refuses("a supply trip at or above the supply warning is refused",
            lambda d: d["monitor"].update(bus_v_trip_low=d["monitor"]["bus_v_warn_low"]), "bus_v_trip_low")
    refuses("a supply trip of 0 V is refused",
            lambda d: d["monitor"].update(bus_v_trip_low=0.0), "bus_v_trip_low")
    refuses("a missing monitor.bus_v_trip_low is refused",
            lambda d: d["monitor"].pop("bus_v_trip_low"), "missing key")
    check("the supply trip reaches the monitor thresholds",
          config.MONITOR_THRESHOLDS["bus_v"]["trip_low"] == config.MON_BUS_V_TRIP_LOW
          < config.MONITOR_THRESHOLDS["bus_v"]["warn_low"], config.MONITOR_THRESHOLDS["bus_v"])
    refuses("a pre-move timeout not above the warning is refused",
            lambda d: d["timing"].update(premove_timeout_s=d["timing"]["auto_start_delay_s"]),
            "premove_timeout_s")
    refuses("a movement horn that is not a motion output is refused",
            lambda d: d["dio"].update(movement_horn=[2]), "among dio.motion_on")
    refuses("one channel as both a motion and an alarm output is refused",
            lambda d: d["dio"].update(motion_on=[0, 1], alarm_on=[1], call_lamp=[]), "share a channel")
    check("the rotary lamp flashes with the stop call and is a motion output",
          config.DIO_CALL_LAMP == [3] and 3 in config.DIO_MOTION_ON, str(config.DIO_CALL_LAMP))
    refuses("a call lamp that is not a motion output is refused",
            lambda d: d["dio"].update(call_lamp=[2]), "dio.call_lamp")
    refuses("a call lamp that is the movement horn is refused",
            lambda d: d["dio"].update(call_lamp=d["dio"]["movement_horn"]), "dio.call_lamp")
    refuses("a profile without dio.call_lamp is refused",
            lambda d: d["dio"].pop("call_lamp"), "missing key")
    # The stop call (manuals/stop-call-alarm-plan.md, 2026-11-13).
    refuses("a negative stop call on time is refused",
            lambda d: d["dio"].update(call_alarm_on_s=-1.0), "dio.call_alarm_on_s")
    refuses("a stop call off time above 10 s is refused",
            lambda d: d["dio"].update(call_alarm_off_s=11.0), "dio.call_alarm_off_s")
    refuses("a stop call with no alarm output to sound is refused",
            lambda d: d["dio"].update(alarm_on=[]), "no output to sound")
    refuses("a profile without the stop call keys is refused",
            lambda d: d["dio"].pop("call_alarm_on_s"), "call_alarm_on_s")
    refuses("a motion channel past the end of the module is refused",
            lambda d: d["dio"].update(motion_on=[0, d["dio"]["num_do"]]), "dio.motion_on")
    refuses("a motion channel listed twice is refused",
            lambda d: d["dio"].update(motion_on=[8, 8]), "listed twice")
    # Lean plan D16 (2026-11-16): the horn.* engine is gone, and so is its section.
    refuses("the retired horn section is refused",
            lambda d: d.update(horn={"enabled": False, "do_channel": 0}), "horn: section retired")
    check("HORN_HOLD_S outlasts both the tick and the DIO scan",
          config.HORN_HOLD_S >= 5 * config.LOOP_PERIOD_S
          and config.HORN_HOLD_S >= 2 * config.DIO_SCAN_PERIOD_S,
          f"HORN_HOLD_S={config.HORN_HOLD_S}")

    # The name in the file must match the file. A profile copied for a second
    # vehicle and not renamed would report the old identity in the event log
    # and in every run CSV header.
    msg = load_with(lambda d: None, name="agv-99")
    check("profile_name must match the filename", msg is not None
          and "agv-99" in (msg or ""), msg or "accepted!")
    check("wheel rad/s per motor r/min is 2 pi / 60 through the gearhead (one derived constant)",
          abs(config.WHEEL_RAD_S_PER_MOTOR_RPM * config.GEAR_RATIO * 60.0 / (2 * math.pi) - 1.0) < 1e-12)
    check("tracked true/false/null is the tape/slam/both product, the loaded one by default",
          [config.product(t) for t in (True, False, None)] == ["tape", "slam", "both"]
          and config.product() == config.product(config.TRACKED))

    # -- which vehicle this process is --------------------------------------
    check("the default profile resolves into profiles/",
          config.profile_path().endswith(os.path.join("profiles", "agv-01.json")),
          config.profile_path())
    before = os.environ.get(config.PROFILE_ENV_VAR)
    os.environ[config.PROFILE_ENV_VAR] = "agv-99"      # agv-02 exists since 2026-11-14: a name that doesn't
    try:
        check("AGV_PROFILE selects the profile",
              config.profile_path().endswith("agv-99.json"),
              config.profile_path())
        check("an explicit path still wins over the env var",
              config.profile_path("agv-03").endswith("agv-03.json"))
        try:
            config.load()
            check("a missing profile is fatal", False, "accepted!")
        except config.ConfigError as e:
            check("a missing profile names the env var and what exists",
                  config.PROFILE_ENV_VAR in str(e) and "agv-01" in str(e),
                  str(e)[:80])
    finally:
        if before is None:
            del os.environ[config.PROFILE_ENV_VAR]
        else:
            os.environ[config.PROFILE_ENV_VAR] = before
        config.load()

    # 2026-10-08: tag meanings moved to the mission's tag table (agv_core.mission v2).
    # A profile still carrying them is refused, not silently ignored: its toggle
    # tags would otherwise look configured and never fire.
    refuses("a leftover autopilot.speed_toggle_tags is refused",
            lambda d: d["autopilot"].update(speed_toggle_tags=["00A1"]), "unknown key")
    refuses("a leftover autopilot.speed_toggle_lockout_s is refused",
            lambda d: d["autopilot"].update(speed_toggle_lockout_s=4.0), "unknown key")
    refuses("a leftover autopilot.u_turn_stop_distance_m is refused",
            lambda d: d["autopilot"].update(u_turn_stop_distance_m=0.4), "unknown key")
    # 2026-10-08 (tracked-speed-plan-1): the slow zone's keys went with the toggle.
    for key, val in (("auto_slow_ratio", 0.5), ("slow_k_ratio", 25.0), ("slow_kd", 5.0),
                     ("gain_blend_s", 0.4)):
        refuses(f"a leftover autopilot.{key} is refused",
                lambda d, k=key, v=val: d["autopilot"].update({k: v}), "unknown key")
    refuses("HIGH at or below NORMAL is refused",
            lambda d: d["autopilot"].update(auto_high_ratio=1.0), "auto_high_ratio")
    refuses("HIGH above the motor limit is refused",
            lambda d: d["autopilot"].update(auto_rpm=3000, auto_high_ratio=1.7), "motor_max_rpm")
    refuses("NORMAL+ at or below NORMAL is refused",
            lambda d: d["autopilot"].update(auto_plus_ratio=1.0), "auto_plus_ratio")
    refuses("NORMAL+ at or above HIGH is refused",
            lambda d: d["autopilot"].update(auto_high_ratio=1.7, auto_plus_ratio=1.7), "auto_plus_ratio")
    refuses("a slow area above NORMAL is refused",
            lambda d: d["autopilot"].update(slow_area_ratio=1.1), "slow_area_ratio")
    refuses("a slow area too slow to track is refused",
            lambda d: d["autopilot"].update(slow_area_ratio=0.2), "slow_area_ratio")
    refuses("a curve guard error limit beyond the sensor range is refused",
            lambda d: d["autopilot"].update(curve_guard_e_mm=150.0), "curve_guard_e_mm")
    refuses("a zero high ramp is refused",
            lambda d: d["autopilot"].update(high_ramp_s=0.0), "high_ramp_s")
    refuses("a U-turn window with min >= max is refused",
            lambda d: d["autopilot"].update(u_turn_min_deg=230.0), "u_turn_min_deg")
    refuses("a gyro U-turn gate past 180 deg is refused",
            lambda d: d["autopilot"].update(u_turn_gyro_min_deg=200.0), "u_turn_gyro_min_deg")

    # freshness (unified plan WP-A10): hard ceilings, consumers at or above the gate, the
    # drive link's heartbeat inside its loss window.
    fr = lambda **kw: lambda d: d["freshness"].update(**kw)  # noqa: E731
    refuses("a command limit above the 0.2 s ceiling is refused", fr(cmd_s=0.25), "freshness.cmd_s")
    refuses("a lease limit above 0.3 s is refused", fr(lease_s=0.31), "freshness.lease_s")
    refuses("a permit limit above 0.3 s is refused", fr(permit_s=0.5), "freshness.permit_s")
    refuses("a line consumer tighter than the gate is refused", fr(line_panel_s=0.1), "line_panel_s")
    refuses("an executor consumer tighter than the gate is refused", fr(executor_drives_s=0.2),
            "executor_drives_s")
    refuses("pc_loss_ms 0 is refused (no drive-side response)", fr(pc_loss_ms=0), "pc_loss_ms")
    refuses("a PC heartbeat at half the loss window is refused", fr(pc_heartbeat_ms=250), "pc_heartbeat_ms")
    refuses("a driver timeout under three TPDO periods is refused", fr(feedback_hz=4.0), "three TPDO")
    refuses("a missing freshness key is refused", lambda d: d["freshness"].pop("field_s"), "missing key")

    # can.supply_pdo_ms (2026-12-17, supply-tpdo3-plan.md): 0 = off, else 20..60000 ms.
    refuses("a TPDO3 period under 20 ms is refused",
            lambda d: d["can"].update(supply_pdo_ms=10), "can.supply_pdo_ms")
    refuses("a negative TPDO3 period is refused",
            lambda d: d["can"].update(supply_pdo_ms=-1), "can.supply_pdo_ms")
    refuses("a TPDO3 period past the 16-bit event timer is refused",
            lambda d: d["can"].update(supply_pdo_ms=70000), "can.supply_pdo_ms")
    refuses("a missing can.supply_pdo_ms is refused", lambda d: d["can"].pop("supply_pdo_ms"), "missing key")
    check("can.supply_pdo_ms 100 loads", load_with(lambda d: d["can"].update(supply_pdo_ms=100)) is None)

    # A rejected profile must leave the live one untouched - this is what makes
    # load() safe to call again later from a reload endpoint.
    load_with(lambda d: d["blind_run"].update(max_rpm=9000))
    check("a rejected profile leaves the live one intact",
          config.BLIND_MAX_RPM != 9000,
          f"BLIND_MAX_RPM={config.BLIND_MAX_RPM}")


def test_derived_constants():
    """Values that used to be literals in .py files are now computed from the
    profile primitives.

    The geometry constants are checked against their former literals, because
    those come from a tape measure and must not drift. Everything else is
    checked as a RELATIONSHIP to its inputs - asserting a tuned number here
    would just break the suite every time someone edits the profile, which is
    the whole point of the profile existing."""
    print("\nderived constants follow their inputs")
    def close(a, b):
        return abs(a - b) < abs(b) * 1e-6
    check("MPS_PER_RPM", close(config.MPS_PER_RPM, 3.14159265e-4),
          f"{config.MPS_PER_RPM:.6e}")
    check("RPM_PER_MPS", close(config.RPM_PER_MPS, 3183.0989),
          f"{config.RPM_PER_MPS:.4f}")
    check("RAD_S_PER_RPM_DIFF",
          close(config.RAD_S_PER_RPM_DIFF, config.MPS_PER_RPM / config.TRACK_M),
          f"{config.RAD_S_PER_RPM_DIFF:.6e} (track {config.TRACK_M} m)")
    check("MAX_SPEED_MPS", close(config.MAX_SPEED_MPS, 1.2566371),
          f"{config.MAX_SPEED_MPS:.4f}")
    check("ACCEL/DECEL track the auto ramp block",
          config.ACCEL_RPM_S == config.RAMP["auto"]["accel"]
          and config.DECEL_RPM_S == config.RAMP["auto"]["decel"],
          f"{config.ACCEL_RPM_S} / {config.DECEL_RPM_S}")
    # *** 6083h is the ceiling on yaw acceleration, not just on forward ramp. ***
    # It caps how fast the wheel DIFFERENCE slews, so whatever produces
    # (v, omega) next must derive its limit from here rather than hardcode one.
    check("max yaw acceleration is derived from 6083h, not hardcoded",
          abs(kinematics.max_yaw_accel(config.ACCEL_RPM_S)
              - 2.0 * config.ACCEL_RPM_S * config.RAD_S_PER_RPM_DIFF) < 1e-12,
          f"{kinematics.max_yaw_accel(config.ACCEL_RPM_S):.3f} rad/s2")
    check("NODES maps the configured driver IDs",
          config.NODES == {config.LEFT: "left", config.RIGHT: "right"},
          str(config.NODES))


def test_params_view():
    """describe() is what /params renders, and it is generated from _SCHEMA.

    The failure this guards is silent and specific to a display page: a
    parameter the vehicle is running on that nobody can see. A hand-written
    page drifts the moment a key is added - so the page is generated, and this
    checks the generator covers the schema rather than checking a list.
    """
    print("\nthe parameters view covers the whole profile")

    sections = config.describe()
    rows = rows_by_path(sections)

    missing = [f"{sec}.{key}" for sec, fields in config._SCHEMA.items()
               for key in fields if f"{sec}.{key}" not in rows]
    check("every schema key is displayed", not missing, str(missing))

    # The three the flat schema cannot express, and the one top-level list.
    for sec, key in (("drivers", "ramp.auto.accel"), ("dio", "di_names"),
                     ("lidar", "zone_bytes")):
        check(f"the nested {sec}.{key} is displayed", f"{sec}.{key}" in rows)
    # The junction table moved into the "rfid rules" block, grouped with every
    # other kind of thing a tag can mean rather than standing on its own.
    # The RFID rule table went with tape following - see config.describe().
    check("no retired rule table is still rendered",
          not any(s["name"] == "rfid rules" for s in sections))

    derived = {r["key"] for s in sections if s["name"] == "derived"
               for r in s["rows"]}
    for const in ("MPS_PER_RPM", "MAX_SPEED_MPS",
                  "ACCEL_RPM_S", "RAD_S_PER_RPM_DIFF"):
        check(f"{const} is shown as derived", const in derived)
    # Derived values cannot be edited, so they must not be offered as if they
    # could: no JSON key, and the relation that produced them instead.
    check("a derived row names its relation, not a JSON key",
          all(r.get("from") and not r["const"]
              for s in sections if s["name"] == "derived" for r in s["rows"]))

    check("the profile's own values are shown",
          rows["vehicle.track_m"]["value"] == config._fmt(config.TRACK_M)
          and rows["can.channel"]["value"] == config.CAN_CHANNEL,
          rows["vehicle.track_m"]["value"])

    # Units are read off the exported name's suffix. The ones worth pinning are
    # the ones a naive suffix rule gets wrong.
    units = {r["const"]: r["unit"] for s in sections for r in s["rows"]}
    units.update({r["key"]: r["unit"] for s in sections
                  if s["name"] == "derived" for r in s["rows"]})
    for const, want in (("LOOP_PERIOD_S", "s"), ("CAN_HEARTBEAT_MS", "ms"),
                        ("TRACK_M", "m"),
                        ("MON_DRV_WARN_C", "\u00b0C"),
                        ("MON_BUS_V_WARN_LOW", "V"),
                        ("MPS_PER_RPM", "m/s per r/min")):
        check(f"{const} reads as {want}", units.get(const) == want,
              repr(units.get(const)))

    # true/false, not Python's True/False - the page is read next to the JSON
    # file it describes, and the two must be the same word.
    check("booleans render as JSON does",
          rows["dio.enabled"]["value"] in ("true", "false"),
          rows["dio.enabled"]["value"])
    check("a whole float drops its .0",
          rows["vehicle.motor_max_rpm"]["value"] == "4000",
          rows["vehicle.motor_max_rpm"]["value"])
    # An empty value is a SETTING here (an empty list means "none"), so it must
    # never render as a blank cell.
    check("no cell is blank", all(r["value"] for s in sections
                                  for r in s["rows"]))


def test_tuning_notes_are_parsed_not_restated():
    """The prose on /params is config.py's own docstring, parsed out of it.

    Every setting that is not self-evident is already explained at the top of
    this module - it is written there BECAUSE JSON cannot carry comments.
    Copying those paragraphs into a template makes two versions of one
    explanation, and the one that goes stale is the one on the screen.
    """
    print("\ntuning notes are parsed from the module docstring")

    notes = config.tuning_notes()
    # Was > 20 while the autopilot block was documented here. The threshold
    # tracks the docstring rather than being a round number, so it still fails
    # if the parser breaks - which is the only thing it is for.
    check("the notes parse at all", len(notes) > 12, f"{len(notes)} note(s)")
    check("no note is empty", all(v.strip() for v in notes.values()))

    # A heading naming several keys has to reach all of them, or the second and
    # third key look undocumented while their paragraph exists.
    for key in ("dio.call_alarm_on_s", "dio.call_alarm_off_s"):
        check(f"{key} carries the shared call-alarm note", key in notes)
    check("a key named without its section still resolves",
          "vehicle.invert_right" in notes)
    check("a section-wide note is kept as such", "station.*" in notes)

    # Attachment, not just parsing: the note has to land on the row.
    rows = rows_by_path(config.describe())
    check("the heartbeat note reaches its row",
          "1017h" in (rows["can.heartbeat_ms"]["note"] or ""))
    check("a nested ramp row inherits the drivers.ramp note",
          "6083h" in (rows["drivers.ramp.auto.accel"]["note"] or ""))
    check("a section note reaches a row that has none of its own",
          "MQTT" in (rows["station.broker_host"]["note"] or ""))

    # Parsing must never be able to take the page down: a docstring rewritten
    # into prose yields no notes, not an exception.
    doc, config.__doc__ = config.__doc__, "no headings here at all"
    try:
        check("a docstring with no notes yields none, quietly",
              config.tuning_notes() == {})
    finally:
        config.__doc__ = doc
    check("...and the notes come back", len(config.tuning_notes()) > 12)


def _yaml_scalars(path):
    """`key: value` lines of a driver yaml (no yaml import in the library suite); quotes and
    trailing comments dropped."""
    import re
    out = {}
    for line in open(path):
        m = re.match(r'\s+(\w+):\s*"?([^"#\s]+)"?\s*(#.*)?$', line)
        if m:
            out[m.group(1)] = m.group(2)
    return out


def test_scanner_driver_params():
    """unified plan WP-P10 (2026-11-16): both nanoScan3 driver addresses come from the profile.
    Today the yaml files carry the same values, so the generator changes nothing on agv-01."""
    from agv_core import scanner_config as sc
    print("\nscanner driver addresses from the profile")
    cfg_dir = os.path.join(os.path.dirname(config.PROFILE_DIR), "amr_ws", "src", "amr_bringup", "config")
    for which, yaml_name in ((sc.FRONT, "nanoscan3.yaml"), (sc.REAR, "nanoscan3_rear.yaml")):
        got = sc.driver_params(config, which)
        y = _yaml_scalars(os.path.join(cfg_dir, yaml_name))
        want = {"sensor_ip": y.get("sensor_ip"), "host_ip": y.get("host_ip"),
                "host_udp_port": int(y.get("host_udp_port", -1))}
        check(f"the {which} driver addresses match today's {yaml_name}", got == want, (got, want))
    check("the generator reads a raw profile block the same way",
          sc.scanner_driver_params({"sensor_ip": "10.0.0.2", "host_ip": "10.0.0.1", "port": "6062"})
          == {"sensor_ip": "10.0.0.2", "host_ip": "10.0.0.1", "host_udp_port": 6062})
    ns = config.load()
    check("a load() namespace gives what the module gives",
          sc.driver_params(ns, sc.REAR) == sc.driver_params(config, sc.REAR))
    check("front and rear never share a host UDP port",
          sc.driver_params(config, sc.FRONT)["host_udp_port"]
          != sc.driver_params(config, sc.REAR)["host_udp_port"])


TESTS = [
    test_config_profile,
    test_scanner_driver_params,
    test_derived_constants,
    test_params_view,
    test_tuning_notes_are_parsed_not_restated,
]
