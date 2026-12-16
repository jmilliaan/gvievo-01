"""One LINE run's mission state: branches, marker speed zone, stops, U-turn.

Schema v3 (2026-12-16, RFID removed): the mission is a branch rule, a speed rule and
optionally a marker run or a guided run (agv_core.mission). Pure: no ROS, no clock of its
own, no I/O. FollowJob owns one, feeds it the follower each tick, and acts on what it asks
for:

    stop          {"kind": "station", "tag", "where", "role", "distance_m"} while
                  a measured stop is in progress or parked at a stop (a marker run's home)
    uturn_req     {"tag", "direction", "approach_mps", "decel_m", "decel_rpm_s",
                  "max_approach_m", "phase", "travel_m", "level", "gone"} from the
                  U-turn cue until the turn ends. phase: approach (slow to the
                  creep within decel_m, follow until the tape is gone) -> stopping
                  (command zeroed at once) -> the pivot (self.uturn, amr_line.uturn).
                  A hold keeps it (hold_u_turn, owner 2026-11-16): a pivot under way
                  becomes phase "resume" with "resume" = uturn.carry() until the
                  wheels are still after the hold (resume_u_turn)
    fault         a mission error the run cannot continue from
    events        (level, text) pairs for the operator, drained by the node

Speed (tracked-speed-plan-1, 2026-10-08; MLS markers since 2026-10-09): NORMAL unless
the high zone (amr_line.speed_zone) grants HIGH. The
zone is a pair of MLS marker codes, fed by markers() and acted on only while driving,
on a clean read (line good, within MARKER_MAX_LCP2_MM of the tape centre - a pivot
over a marker reads a code off the tape, seen 2026-10-09). The marker stream going
down, or a marker event lost on the way, takes ARMED or HIGH away. Marker events are
always on (2026-10-23): a mission without a high_zone is the way to run NORMAL only.
A stop parks HIGH and the departure resumes it, a protective-field hold parks it and the
resume restores it (park_high/resume_high). The U-turn is the one exception: the pivot reverses the
vehicle, so the run goes on NORMAL until the markers grant HIGH again. A U-turn, any
other hold or a curve-guard trip takes HIGH away. Every distance it counts is WHEEL
travel handed in by the job (advance()).

The MLS fork readings are not honoured while held (2026-12-03): while held (steer(held=True))
the junction state - the branch ladder's ForkPassed contact, the track choice, and in a site run
the chain and the fork watches - is frozen, and the run resumes it as it stood. A stop is never a
junction event: stood still on a split, one flickering track consumed J-N and handed J-N's other
tape to J-S as a wrong fork (AGV-2, BTU5, a protective-field stop at S 27.93 m).

No mission (or "empty") is plain line following: nothing here ever asks for
anything, and the follower runs at AUTO_RPM with the default branch order.

Marker run (mission marker_run, 2026-10-18, tracked plan 3 section 7.5). Phase
"out" until the pivot: the first uturn_code starts the U-turn approach.
Phase "back" after it: the uturn_code re-passed within the approach distance is skipped,
the first home_code ends the run at home (role home), and any later uturn_code is the
BACKSTOP - the home marker was missed - and faults the run at once. With ONE code for both
(home_arm_m, 2026-10-23) there is no backstop: the shared code is ignored until home_arm_m
of wheel travel from EITHER end - since the Start out (the home strip and the bay corners
lie just past HOME-N: run 2026-10-23 16:13 took its own home strip for the U-turn 1 s
after Start), since the pivot back - and the first read after that is the U-turn or home.

Guided mission (2026-10-23): the engineer's branch orders (order()) drive the branch latch,
one shot, consumed by the next fork; the pivot clears any order still standing.
The follower's cruise is capped at the mission's cruise_mps outside HIGH. A guided mission
with a high_zone (2026-10-24) has a speed toggle (select_speed(), the guided page): NORMAL,
the default, ignores the zone codes; HIGH lets them act as in any mission - HIGH only from
an outer->inner pair read while it is on, out at the exit markers, a hold, the curve guard.
Switching to NORMAL takes HIGH away at once. A marker run feeds the zone too, on its own
codes (the loader keeps them apart). The marker stream
going down, or marker events lost, while driving outside a U-turn sets marker_lost: the
job holds for a person (a missed marker here is the home stop driven past). Reads are
acted on whether or not they are clean (lcp2, line_good): every action they start is a
slowdown or a stop.
"""

from agv_core import config as vehicle
from agv_core import kinematics
from agv_core import mission as missions

from amr_line import branch, speed_zone, uturn

INFO, WARN = "info", "warn"

# Consecutive ticks with no track under the sensor that mean "the tape ended" on a
# U-turn approach: 2 ticks at 50 Hz is 4 mm at 0.1 m/s - a flicker is not an end.
TAPE_GONE_TICKS = 2
# The tag name of a guided.uturn approach (it has no tag or strip of its own).
GUIDE_UTURN_TAG = "guide page"
# The approach slowdown stays below the drives' own deceleration (6084h) so the
# drive never reshapes it; arriving faster than planned it simply takes longer.
APPROACH_FRACTION_OF_DRIVE = 0.95
# A zone marker counts only this close to the tape centre (LCP2). A straight pass reads
# within a few mm (2026-10-09: +2, -3, -1 mm); a read during a pivot came at +121 mm.
MARKER_MAX_LCP2_MM = 30
# Junction guard for the marker run (2026-10-23 16:41): the MLS decodes a second tape
# running close beside the guide tape - a merge, a diverter, an oblique crossing - as a
# marker (code 2 at J-BMERGE, code 3 at X1 that started a U-turn approach, bursts of code
# 3 into J-ML). A strip never shows two tracks (all 11 recorded reads: #LCP 2 throughout).
# So a U-turn/home read acts only after MARKER_JUNCTION_M of travel with no multi-track
# #LCP before or after it; distances still count from the strip. Strips stay >= 1 m from
# any junction (runbook 2.2).
MARKER_JUNCTION_M = missions.MARKER_JUNCTION_M
MULTI_NLCP = branch.MULTI_NLCP  # more than one track under the MLS


def approach_rate(v_rpm, creep_rpm, decel_m):
    """r/min/s that takes v_rpm down to creep_rpm over decel_m (None: already there)."""
    if v_rpm <= creep_rpm or decel_m <= 0:
        return None
    rate = kinematics.approach_decel_rpm_s(v_rpm, creep_rpm, decel_m, vehicle.MPS_PER_RPM)
    return min(rate, APPROACH_FRACTION_OF_DRIVE * vehicle.DECEL_RPM_S)


def u_turn_error(sensor):
    """Nearest track's error in the follower's sign, and the MLS track level."""
    sensor = sensor or {}
    usable = [t for t in sensor.get("tracks") or () if abs(t["pos_mm"]) <= vehicle.SENSOR_MAX_MM]
    level = sensor.get("track_level")
    if not usable:
        return None, level
    pos = min(usable, key=lambda t: abs(t["pos_mm"]))["pos_mm"]
    return (-pos if vehicle.INVERT_ERROR else pos), level


class TapeRun:
    def __init__(self, mission=None):
        from agv_core import mission as missions  # noqa: PLC0415

        m = mission or missions.parse(missions.EMPTY)
        self.mission = m
        self.name = m["MISSION_NAME"]
        # No tag rows (RFID removed): the ladder is driven by guided orders and the default only.
        self.branch = branch.BranchEngine(
            [], positive_is_left=vehicle.BRANCH_POSITIVE_IS_LEFT, default=m["BRANCH_DEFAULT"]
        )
        self.events: list[tuple[str, str]] = []
        self.speed = speed_zone.SpeedZone(m["HIGH_ZONE"], normal_rpm=vehicle.AUTO_RPM,
                                          rpm_per_mps=vehicle.RPM_PER_MPS,
                                          drive_decel_rpm_s=vehicle.DECEL_RPM_S)
        self.guard = speed_zone.CurveGuard(vehicle.CURVE_GUARD_KAPPA, vehicle.CURVE_GUARD_E_MM)
        self.fault: str | None = None
        self.stop: dict | None = None
        self.uturn_req: dict | None = None
        self.uturn: uturn.UTurn | None = None
        self.uturn_last: dict | None = None
        self.mrun = m.get("MARKER_RUN")
        self.mrun_phase = "out" if self.mrun else None
        self.marker_lost: str | None = None
        self._mrun_skip_m = 0.0       # travel left in which the U-turn marker re-pass is ignored
        self._mrun_out_m = 0.0        # wheel travel since Start (shared-code U-turn arming)
        self._odo_m = 0.0             # wheel travel this run (the junction guard's ruler)
        self._multi_at = None         # _odo_m at the last multi-track #LCP
        self._mrun_pending = None     # a U-turn/home read waiting out the junction guard
        self._level = None            # the last tape level while following, for tape_ended()
        self.uturn_forced = False     # guide page: the NEXT tape end is the U-turn, strip or not
        self._follower = None         # for a home stop begun from advance()
        self._mrun_back_m = 0.0       # wheel travel since the pivot (shared-code home arming)
        self.hold_req = None          # (cause, why): a hold the job takes before the next point
        self.guided = m.get("GUIDED")
        # A guided mission's own tape-end U-turn (2026-11-18, no marker_run): the guide page
        # starts its approach at once; "out" until the pivot, "back" after it.
        self.g_uturn = (self.guided or {}).get("uturn") if self.mrun is None else None
        self.g_phase = "out" if self.g_uturn else None
        # The guided page's speed toggle: None = no toggle (the zone, if any, always acts);
        # False = NORMAL (zone codes ignored), True = HIGH allowed where the codes grant it.
        self.high_select = False if self.guided and self.speed.enabled else None

    @property
    def cruise_rpm(self):
        """The follower's ceiling: a guided (walked) run's cruise outside HIGH; None = the
        profile's cruise for the zone state."""
        if not self.guided or self.speed.high:
            return None
        return self.guided["cruise_rpm"]

    @property
    def urgent_rate(self):
        """r/min/s for a late drop from HIGH (the follower's urgent_rate), None without one."""
        return self.speed.exit_rate

    def locate(self, loc, v_rpm=0.0):
        """The tape locator's state: only a position engine (site_run) acts on it."""

    def at_rest(self):
        """A measured stop has come to rest: "home" ends the run, "station" parks."""
        return "home" if (self.stop or {}).get("role") == "home" else "station"

    def result(self):
        return "run complete"

    @property
    def speed_select(self):
        """LineState.speed_select: "" without a toggle, else "normal" / "high"."""
        if self.high_select is None:
            return ""
        return "high" if self.high_select else "normal"

    def scan(self, now, driving, follower):
        """A per-tick hook the job calls before steer(); nothing to consume without RFID."""
        return None

    def depart(self, now, resumed_tag=None):
        """Start (or resume from a stop) committed."""
        self.stop = None
        ev = self.speed.resume()
        if ev:
            self.events.append(ev)

    @property
    def needs_markers(self):
        """Must the marker stream be up to start and keep driving? A marker run's U-turn
        and home stop are markers."""
        return self.mrun is not None

    def advance(self, distance_m):
        """Wheel travel since the last tick (encoder; commanded only as a fallback)."""
        ev = self.speed.travel(distance_m)
        if ev:
            self.events.append(ev)
        self._odo_m += max(0.0, distance_m or 0.0)
        if self._mrun_skip_m > 0.0:
            self._mrun_skip_m = max(0.0, self._mrun_skip_m - max(0.0, distance_m))
        if self.mrun_phase == "out":
            self._mrun_out_m += max(0.0, distance_m)
        elif self.mrun_phase == "back":
            self._mrun_back_m += max(0.0, distance_m)
        if self._mrun_pending is not None:
            self._mrun_release()

    # -- stops ---------------------------------------------------------------
    def _begin_stop(self, row, follower):
        dist = row["stop_distance_m"]
        # Every stop parks HIGH the same way, Home included. A run from Home is a new run and
        # starts NORMAL anyway.
        if self.speed.park(f"stop {row['label']}"):
            self.events.append((INFO, f"speed NORMAL: {self.speed.reason}"))
        rate = follower.begin_measured_stop(dist)
        self.stop = {"kind": "station", "tag": row["tag"], "where": row["label"], "role": row["role"],
                     "distance_m": dist}
        then = "run complete" if row["role"] == "home" else "press Start to go on"
        self.events.append((INFO, f"{row['label']} ({row['tag']}) - stopping over {dist:.2f} m"
                            + (f" ({rate:.0f} r/min/s)" if rate else "") + f", {then}"))

    # -- speed ------------------------------------------------------------------
    def markers(self, reads, ok, driving, follower=None):
        """This tick's new MLS markers, [(code, direction, lcp2_mm, gap, line_good)] in
        order (amr_line.marker_reader), and whether the stream is up.

        Only the zone's two codes act, and only a clean read while driving. Anything
        that may have hidden a zone marker - the stream down, events lost - takes ARMED
        and HIGH away: every failure ends at NORMAL. A marker run routes them to
        _marker_run first (follower is needed there for the home stop); its codes are not the
        zone's. A guided run's toggle at NORMAL ignores the zone codes.
        """
        if self.mrun is not None:
            self._marker_run(reads, ok, driving, follower)
        z = self.speed
        if not z.enabled or self.high_select is False:
            return
        zone = (z.cfg["outer"], z.cfg["inner"])
        if not ok:
            if z.state != speed_zone.NORMAL:
                self.drop_high("MLS markers down: a zone marker could be missed")
            return
        for code, _direction, lcp2, gap, line_good in reads:
            if gap and z.state != speed_zone.NORMAL:
                what = "TPDO1 hole(s)" if not code else "marker event(s) lost"
                self.drop_high(f"{gap} {what}: a zone marker may have been missed")
            if code not in zone:
                continue
            if not driving or self.stop is not None or self.uturn_req is not None:
                continue
            if not line_good or abs(lcp2) > MARKER_MAX_LCP2_MM:
                why = ("line not good" if not line_good
                       else f"{lcp2:+d} mm off the tape centre (> {MARKER_MAX_LCP2_MM} mm)")
                self.events.append((WARN, f"zone marker {code} ignored: {why}"))
                continue
            ev = z.cue(code)
            if ev:
                self.events.append(ev)

    def _marker_run(self, reads, ok, driving, follower):
        mr = self.mrun
        self._follower = follower
        busy = self.stop is not None or self.uturn_req is not None or self._mrun_pending is not None
        if driving and not busy and self.marker_lost is None:
            if not ok:
                self.marker_lost = "MLS markers down: the U-turn or home marker could be missed"
            elif any(gap for _c, _d, _l, gap, _g in reads):
                # code 0: a TPDO1 hole on the bus (marker_reader, WP-E8), not a topic loss
                what = ("TPDO1 hole" if any(gap and not c for c, _d, _l, gap, _g in reads)
                        else "marker events lost")
                self.marker_lost = f"{what}: the U-turn or home marker may have been missed"
        for code, _direction, lcp2, _gap, line_good in reads:
            if code not in (mr["uturn_code"], mr["home_code"]):
                continue
            where = f"marker {code} at {lcp2:+d} mm" + ("" if line_good else ", line not good")
            pend = self._mrun_pending
            if driving and pend is not None and code == pend["code"] and self.stop is None \
                    and self.uturn_req is None:
                # A strip is read once; a junction tape under the sensor is read again and
                # again (2026-10-24: X1 3 reads, J-ML 5, J-STEM 5 - the last one turned the
                # AGV 11 m from home). The pending read is a junction's: _mrun_release drops it.
                pend["burst"] = pend.get("burst", 1) + 1
                continue
            if not driving or busy:
                why = "held" if not driving else "stopping or turning"
                self.events.append((INFO, f"{where} ignored: {why}"))
                continue
            shared = mr["uturn_code"] == mr["home_code"]
            if self.mrun_phase == "out":
                if code == mr["uturn_code"] and shared and self._mrun_out_m < mr["home_arm_m"]:
                    self.events.append((WARN, f"{where} {self._mrun_out_m:.1f} m after Start: the U-turn "
                                              f"is armed after {mr['home_arm_m']:g} m - ignored"))
                    continue
                if code == mr["uturn_code"]:
                    busy = self._mrun_hold_read("uturn", where)
                # the home marker on the way out: the departure passes it again
                continue
            if code == mr["uturn_code"]:
                if self._mrun_skip_m > 0.0:
                    self.events.append((INFO, f"{where}: own U-turn marker passed after turning"))
                    continue
                if code != mr["home_code"]:
                    self.fault = (f"home marker missed: {where} read on the way back (the backstop "
                                  f"strip past {mr['label']}); check the home marker, jog back, Reset")
                    return
                if self._mrun_back_m < mr["home_arm_m"]:
                    self.events.append((WARN, f"{where} {self._mrun_back_m:.1f} m after the pivot: home "
                                              f"is armed after {mr['home_arm_m']:g} m - ignored"))
                    continue
            if follower is None:
                continue
            busy = self._mrun_hold_read("home", where)

    def _mrun_hold_read(self, role, where):
        """A U-turn/home read: wait out the junction guard before acting. True (busy)."""
        if self._multi_at is not None and self._odo_m - self._multi_at <= MARKER_JUNCTION_M:
            self.events.append((WARN, f"{where} ignored: a junction - two tapes under the sensor "
                                      f"{self._odo_m - self._multi_at:.2f} m before it"))
            return False
        mr = self.mrun
        self._mrun_pending = {"role": role, "where": where, "at": self._odo_m,
                              "code": mr["uturn_code"] if role == "uturn" else mr["home_code"]}
        return True

    def _mrun_release(self):
        """advance(): act on the pending read once MARKER_JUNCTION_M passed with one tape."""
        p, mr = self._mrun_pending, self.mrun
        if self._multi_at is not None and self._multi_at >= p["at"] and "multi_m" not in p:
            p["multi_m"] = self._multi_at - p["at"]
        past = self._odo_m - p["at"]
        if past < MARKER_JUNCTION_M:
            return
        self._mrun_pending = None
        if p.get("burst"):
            self.events.append((WARN, f"{p['where']} ignored: read {p['burst']} times within "
                                      f"{MARKER_JUNCTION_M:g} m - a junction tape, not a strip"))
            return
        if "multi_m" in p:
            # Dropped only once the tape went on: two tapes right at the U-turn strip and then
            # the tape END is the MRU end itself (2026-10-24 11:26) - tape_ended() takes that.
            self.events.append((WARN, f"{p['where']} ignored: a junction - two tapes under the sensor "
                                      f"{p['multi_m']:.2f} m after it"))
            return
        if self.stop is not None or self.uturn_req is not None:
            return
        if p["role"] == "uturn":
            self._mrun_uturn(p, past, f"{past:.2f} m back")
            return
        if self._follower is None:
            return
        self._begin_stop({"tag": f"marker {mr['home_code']}", "label": mr["label"], "role": "home",
                          "stop_distance_m": max(0.05, mr["stop_distance_m"] - past)}, self._follower)

    def _mrun_uturn(self, p, past, how):
        mr = self.mrun
        self._start_u_turn({"tag": f"marker {mr['uturn_code']}", "direction": mr["direction"],
                            "approach_mps": mr["approach_mps"], "decel_m": mr["decel_m"],
                            "max_approach_m": mr["max_approach_m"]},
                           f"U-turn marker ({p['where']}, {how})")
        self.uturn_req["travel_m"] = past           # the tape end is measured from the strip

    def tape_ended(self):
        """The job saw the tape end (gone near the centre, not a kink) while a U-turn read
        waits out the junction guard: the strip lies closer to the tape end than
        MARKER_JUNCTION_M (2026-10-24 10:57: read 0.12 m before the MRU end, the run ended
        "track lost"). A tape end is no junction - the U-turn starts at once, already
        stopping. True when it did; the job zeroes the command."""
        if self.stop is not None or self.uturn_req is not None:
            return False
        p = self._mrun_pending
        if p is not None and p["role"] == "uturn":
            # Two tapes after the read do not matter here: a junction's tape goes on, and the
            # MRU end has shown two tracks right at the strip (2026-10-24 11:26).
            self._mrun_pending = None
            past = self._odo_m - p["at"]
            self._turn_at_end(p, past, f"the tape ended {past:.2f} m after it", "the U-turn strip")
            return True
        if self.uturn_forced:
            self._turn_at_end({"where": "guide page"}, 0.0, "forced", "the forced U-turn order")
            return True
        return False

    def continue_run(self):
        """The job continues this run after a stop off the tape: nothing half-done carries
        over (a pending strip read, a forced U-turn), the phase and distances do."""
        self._mrun_pending = None
        self.uturn_forced = False
        self.uturn = self.uturn_req = None
        self.events.append((INFO, f"run continued on Start: {self.mrun_phase} phase, "
                                  f"{self._mrun_out_m:.1f} m out, {self._mrun_back_m:.1f} m back"))

    def turn_here(self):
        """The run ended at the tape end on the way out and the guide page then forced the
        U-turn: the job's next physical Start pivots here (already stopped) and drives back."""
        if not self.uturn_forced or self.mrun_phase != "out" or self.uturn_req is not None:
            return False
        self._mrun_pending = None
        self._turn_at_end({"where": "guide page, after the run ended"}, 0.0, "forced", "the run ended")
        return True

    def _turn_at_end(self, p, past, how, what):
        self._mrun_uturn(p, past, how)
        self.uturn_req["phase"] = "stopping"
        self.uturn_req["level"] = self._level       # the spin's reacquire reference, as approach()
        self.events.append((INFO, f"tape ended {past:.2f} m after {what} - stopping now "
                                  f"to pivot {self.uturn_req['direction']}"))

    def force_u_turn(self, on):
        """The guide page's fallback (2026-10-24): the NEXT tape end is the U-turn, whether or
        not the strip was read - instead of ending the run "track lost". One shot, consumed by
        any U-turn. It never starts, resumes or speeds anything: the run is already moving on
        AUTO + Start, and a tape end stops it either way. Returns (ok, message)."""
        if self.guided and self.g_uturn:
            return self._guided_u_turn(on)
        if not self.guided or not self.mrun:
            return False, ("a forced U-turn only in a guided mission with a U-turn "
                           "(marker_run, or guided.uturn)")
        if on and self.mrun_phase != "out":
            return False, "already past the U-turn: the forced U-turn is only on the way out"
        if on and self.uturn_req is not None:
            return False, "a U-turn is already under way"
        self.uturn_forced = bool(on)
        msg = (f"U-turn forced: the NEXT tape end is the U-turn (pivot {self.mrun['direction']}), "
               f"strip or not" if on else "forced U-turn cancelled: a tape end ends the run again")
        self.events.append((INFO, msg))
        return True, msg

    def _guided_u_turn(self, on):
        """guided.uturn (no marker_run): "U-turn at tape end" starts the approach now - slow
        to the creep within decel_m, stop where the tape ends (max_approach_m), pivot. Cancel
        takes it back only while still creeping. Returns (ok, message)."""
        gu, req = self.g_uturn, self.uturn_req
        if not on:
            if req is None:
                return True, "no U-turn armed"
            if req["tag"] != GUIDE_UTURN_TAG or req["phase"] != "approach" or self.uturn is not None:
                return False, "the U-turn is already stopping or turning: it cannot be cancelled now"
            self.uturn_req = None
            self.events.append((INFO, "U-turn cancelled on the guide page: back to cruise, a tape "
                                      "end ends the run again"))
            return True, "U-turn cancelled: back to cruise; a tape end ends the run again"
        if self.g_phase != "out":
            return False, "already past the U-turn: one U-turn a run, on the way out"
        if req is not None:
            return False, "a U-turn is already under way"
        self._start_u_turn({"tag": GUIDE_UTURN_TAG, "direction": gu["direction"],
                            "approach_mps": gu["approach_mps"], "decel_m": gu["decel_m"],
                            "max_approach_m": gu["max_approach_m"]}, "U-turn at tape end (guide page)")
        return True, (f"U-turn: slowing to {gu['approach_mps']:.2f} m/s, stopping where the tape ends "
                      f"(within {gu['max_approach_m']:g} m), then pivot {gu['direction']}")

    def parked(self, distance_m):
        """Wheel travel while parked at a station. Without counts the kept HIGH cannot be
        trusted any more: the vehicle may have been moved past the exit markers."""
        if not self.speed.parked_high:
            return
        if distance_m is None:
            self.speed.drop("wheel travel unavailable while stopped")
            self.events.append((INFO, "departs NORMAL: wheel travel unavailable while stopped"))
        else:
            self.speed.travel(distance_m)

    def park_high(self, reason):
        """A protective-field hold while running (operator, 2026-10-09): HIGH comes back on
        the resume, like a station departure. A measured station stop in progress already
        parked HIGH: left alone."""
        if self.stop is not None:
            return
        if self.speed.park(reason):
            self.events.append((INFO, f"speed NORMAL: {self.speed.reason}"))

    def resume_high(self):
        """The hold park_high() began is over. Not mid-stop: a station departs on Start."""
        if self.stop is not None:
            return
        ev = self.speed.resume()
        if ev:
            self.events.append(ev)

    def drop_high(self, reason, urgent=False):
        why = self.speed.drop(reason, urgent=urgent)
        if why:
            self.events.append((WARN if urgent else INFO, f"speed NORMAL: {why}"))

    @property
    def high(self):
        """HIGH granted by the marker zone."""
        return self.speed.high

    def change_rate(self):
        """r/min/s between NORMAL and HIGH (high_ramp_s), None without a high zone."""
        if not self.speed.enabled:
            return None
        return abs(vehicle.AUTO_HIGH_RPM - vehicle.AUTO_RPM) / vehicle.HIGH_RAMP_S

    # -- branches ------------------------------------------------------------
    def order(self, side):
        """The engineer's branch order in a guided mission. Returns (ok, message)."""
        if not self.guided:
            return False, "branch orders by hand only in a guided mission"
        if side not in (branch.STRAIGHT,) + branch.DIRECTIONS:
            return False, f"unknown branch order {side!r}: left, straight or right"
        intent = self.branch.order(side)
        if intent == branch.STRAIGHT:
            msg = "branch order cleared: straight on at the next fork"
        else:
            msg = (f"branch {intent} armed: used at the NEXT fork or merge, then straight again - "
                   f"set it after the previous junction")
        self.events.append((INFO, msg))
        return True, msg

    def select_speed(self, high):
        """The guided page's speed toggle. Returns (ok, message). HIGH never raises the speed
        by itself: the next outer->inner marker pair does. NORMAL drops HIGH at once."""
        if not self.guided:
            return False, "the speed toggle is only in a guided mission"
        if self.high_select is None:
            return False, "this guided mission has no high zone: NORMAL only"
        self.high_select = bool(high)
        z = self.speed.cfg
        if self.high_select:
            msg = (f"speed HIGH selected: HIGH from the next zone entry (marker {z['outer']} then "
                   f"{z['inner']}), NORMAL again at the exit markers")
        else:
            msg = f"speed NORMAL selected: zone markers ignored, {self.guided['cruise_mps']:g} m/s"
            self.drop_high("speed NORMAL selected on the guided page")
        self.events.append((INFO, msg))
        return True, msg

    def steer(self, sensor, followed_mm, held=False):
        """The fork scan, then the track choice. Returns (choice, high).

        held: the vehicle is held (HOLD, or the warning before a resume): the MLS does not touch the
        junction state - no ForkPassed from #LCP, no track choice - so a
        stop on a split decides nothing there (2026-12-03)."""
        nlcp = (sensor or {}).get("nlcp")
        if nlcp in MULTI_NLCP:
            self._multi_at = self._odo_m
        if (sensor or {}).get("has_track") and sensor.get("track_level") is not None:
            self._level = sensor["track_level"]
        if held:
            return self.branch.ladder.intent(), self.high
        self._branch_scan(nlcp)
        was = self.branch.unhonoured
        _, choice = self.branch.choose(nlcp, (sensor or {}).get("tracks"), followed_mm)
        if self.branch.unhonoured and not was:
            self.events.append((WARN, f"branch {choice} ordered, but that side is not in this "
                                      f"diverter - carrying straight on"))
        return choice, self.high

    def _branch_scan(self, nlcp):
        was, was_forks = self.branch.ladder.intent(), self.branch.forks
        intent = self.branch.scan(None, nlcp)
        if intent != was:
            if intent != branch.STRAIGHT:
                self.events.append((INFO, f"branch {intent}"))
            elif self.branch.forks != was_forks:
                self.events.append((INFO, f"branch {was} taken - order consumed at the fork"))
            else:
                self.events.append((INFO, "branch cleared"))

    # -- U-turn ----------------------------------------------------------------
    def _start_u_turn(self, row, what):
        """The U-turn approach, from a marker or the guide page: slow to the creep, stop at the tape end."""
        self.drop_high("U-turn")
        self.uturn_forced = False                   # any U-turn consumes the guide page's order
        self.uturn_req = {"tag": row["tag"], "direction": row["direction"],
                          "approach_mps": row["approach_mps"],
                          "decel_m": row["decel_m"], "decel_rpm_s": None,
                          "max_approach_m": row["max_approach_m"], "phase": "approach",
                          "travel_m": 0.0, "level": None, "gone": 0}
        self.uturn = None
        self.uturn_last = None
        self.events.append((INFO, f"{what} - slowing to {row['approach_mps']:.2f} m/s within "
                                  f"{row['decel_m']:.2f} m, stopping where the tape ends"))

    def approach(self, sensor, has_track, distance_m):
        """One tick of the approach to the tape end. Returns a fault reason or None.

        The tape is gone after TAPE_GONE_TICKS ticks without a track: phase
        'stopping', and the job zeroes the command that same tick - whether or
        not the creep speed was reached (no line-loss grace, no ramp).
        """
        req = self.uturn_req
        if req["phase"] != "approach":
            return None
        req["travel_m"] += max(0.0, distance_m)
        if has_track:
            req["gone"] = 0
            level = (sensor or {}).get("track_level")
            if level is not None:
                req["level"] = level
        else:
            req["gone"] += 1
            if req["gone"] >= TAPE_GONE_TICKS:
                req["phase"] = "stopping"
                self.events.append((INFO, f"tape ended {req['travel_m']:.2f} m after the U-turn cue - "
                                          f"stopping now to pivot {req['direction']}"))
                return None
        if req["travel_m"] > req["max_approach_m"]:
            return (f"U-turn: the tape did not end within {req['max_approach_m']:.1f} m of "
                    f"{req['tag']}")
        return None

    def begin_spin(self, counts, counts_per_rev):
        """Stopped past the tape end: start the pivot. Returns why not, or None.

        No tape is under the sensor here - that is the trigger - so the start
        level is the last one seen on the approach, and the spin begins 'lost':
        the sensor ahead of the axle meets the tape again only near 180 deg.
        """
        req = self.uturn_req
        if not counts_per_rev:
            return "U-turn needs the drive encoder scale (counts_per_wheel_rev on /wheel_states)"
        if req["level"] is None:
            return "no tape level recorded on the approach to the U-turn"
        if counts is None:
            return "U-turn encoder position (/wheel_states counts) unavailable"
        self.uturn = uturn.UTurn(req["direction"], counts_per_rev, counts, req["level"],
                                 gyro_min_deg=vehicle.U_TURN_GYRO_MIN_DEG)
        req["phase"] = "spin"
        self.events.append((INFO, f"U-turn {req['direction']} - pivoting at "
                                  f"{vehicle.AUTO_U_TURN_RPM:.0f} r/min, track level {req['level']}"))
        return None

    def finish_u_turn(self):
        req, angle = self.uturn_req, self.uturn.angle_deg
        gyro = (f", {self.uturn.gyro_deg:.0f} by gyro" if self.uturn.gyro_ok
                else ", gyro stale: encoder gate only")
        self.uturn_last = dict(self.uturn_snapshot() or {}, active=False)
        self.uturn = self.uturn_req = None
        if self.g_phase == "out":
            self.g_phase = "back"
        if self.mrun is not None:
            # Back: the U-turn marker is re-passed within the approach distance; after that it
            # is the backstop (two codes) or, past home_arm_m, home (one shared code).
            self.mrun_phase = "back"
            self._mrun_skip_m = req["travel_m"] + uturn.REARM_MARGIN_M
            self._mrun_back_m = 0.0
        if self.guided and self.branch.ladder.latched():
            # an order given before the pivot faced the other way: it must not outlive it
            self.branch.order(branch.STRAIGHT)
            self.events.append((INFO, "branch order cleared by the U-turn"))
        self.events.append((INFO, f"U-turn {req['direction']} complete at {angle:.0f} deg by encoder"
                                  f"{gyro}, centred - resuming"))

    def abort_u_turn(self):
        self.uturn = self.uturn_req = None

    def hold_u_turn(self):
        """A hold during the U-turn (job._hold; owner 2026-11-16: an E-stop does not end it).
        The approach starts again from rest and finds the tape end itself; a stop at the tape
        end pivots once the wheels are still, as before; a pivot under way is kept as
        uturn.carry() and continues as a fresh turn after the hold (phase "resume")."""
        req = self.uturn_req
        if req["phase"] == "approach":
            req["decel_rpm_s"], req["gone"] = None, 0   # re-solved from rest at the next tick
        elif self.uturn is not None:
            req["resume"] = self.uturn.carry()
            req["phase"] = "resume"
            self.uturn = None
        self.events.append((INFO, f"U-turn {req['direction']} held in phase {req['phase']}: "
                                  f"it continues after the hold"))

    def resume_u_turn(self, counts, counts_per_rev):
        """Phase "resume", wheels still: the turn continues (uturn.resume). Returns why not, or None."""
        req = self.uturn_req
        turn, why = uturn.resume(req["resume"], counts, counts_per_rev)
        if why:
            return why
        done = req.pop("resume")["angle_deg"]
        self.uturn, req["phase"] = turn, "spin"
        self.events.append((INFO, f"U-turn {req['direction']} continues after the hold "
                                  f"({done:.0f} deg turned by encoder, {turn.phase})"))
        return None

    def uturn_snapshot(self):
        req = self.uturn_req
        if req is None:
            return self.uturn_last
        snap = {"active": True, "phase": req["phase"], "direction": req["direction"],
                "angle_deg": (req.get("resume") or {}).get("angle_deg", 0.0), "tape_lost": False,
                "reason": None}
        if self.uturn is not None:
            snap.update(self.uturn.snapshot())
        snap["tag"] = req["tag"]
        return snap

    def drain_events(self):
        out, self.events = self.events, []
        return out
