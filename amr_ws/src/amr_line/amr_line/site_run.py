"""The position engine: one trip driven from the tape locator (tracked plan 4, section 3). Pure.

SiteRun is a TapeRun (same surface for FollowJob: scan, steer, advance, stop, uturn_req and the
U-turn calls, speed, events, fault), so the job's measured stop, U-turn pivot, kink pivot,
post-U-turn search, holds and pre-move warning are the ones every run uses. What changes is
WHO decides: not marker strips, but the distance S along the trip's route
(amr_line.trip_route) from the locator, handed in each tick (locate()).

    stop       at S_stop - stop_distance_m: the measured stop over what is left (F1, F2), at any
               sigma: the best estimate, logged with its sigma. At rest: HOLD "station"; the
               panel Start serves it (trip.serve) and departs. HOME ends the run (DONE, the
               trip's result)
    order      left/right for the next diverge. An order acts at the next fork the MLS sees, so S
               only has to get it standing in time, and AMCL is not needed: armed at
               S_fork - max(junction_lead_m, 3 sigma), or at once on a fork seen before that, never
               before the previous node is passed (F3, site D15). Used up by a fork well before
               its own: armed again, and if no other fork comes that one was it. Still standing
               max(1 m, 3 sigma) past the node with no fork seen at all: FAULT. ForkWatch says from
               the MLS alone whether the ordered tape was kept: the other tape left: FAULT
    U-turn     mid-line: a measured stop at the point, then trip.may_pivot() (else HOLD
               "payload"), then the pivot from the tape (UTurn: leave it, reacquire it past the
               gyro gate). Over sigma_junction_m it holds once before the point: a released
               trolley may be close, and the operator's Start is the word to go on. Tape end:
               may_pivot() at S_end - lead_m, then the usual approach to where the tape ends (F5)
    speed      NORMAL = the site's cruise_mps. HIGH (or NORMAL+, 2026-11-11) inside a zone [S_a, S_b)
               - where the route runs inside a speed area drawn on the map (trip_route.area_ranges) -
               only while sigma is within sigma_junction_m (F4, no latching), under an envelope that
               is back at the cruise by every stop, U-turn and junction fork ahead (but a junction
               its circuit item marks keep_speed, 2026-11-24: passed at the zone's speed, the order
               and its ForkWatch as ever), and at a zone's end at the speed of what follows it (the
               cruise, or NORMAL+ after HIGH) (F6). BELOW the cruise only around a junction its circuit
               item gives a slow_mps (2026-12-22, J-SPLIT), under the same envelope
    wrong      the locator's wrong-branch latch: FAULT

AMCL corrects S and has no veto (tape_locator): doubt widens an order's window and is logged at a
stop; it is never motion. Nothing here starts, resumes or speeds the vehicle on its own: the run
is moving on AUTO + the physical Start, or an accepted station order at HOME
(manuals/station-call-plan.md section 3), and every decision is a slowdown, a stop or a refusal.
Not in the safety path (plan section 6).
"""

import math

from agv_core import config as vehicle

from amr_line import branch, trip_route
from amr_line.tape_run import INFO, WARN, TapeRun

# The envelope is back at the cruise this far before each point it protects.
ENVELOPE_MARGIN_M = 0.3
# A junction its circuit item gives a slow_mps is met at that speed from this far before its fork to
# this far past its node: the kink pivot there, and its correction pivot, come within it (J-SPLIT).
SLOW_LEAD_M = 1.0
SLOW_PAST_M = 1.0
# A stop or U-turn reached below CREEP_FRACTION of the cruise - from rest after a hold or a
# resume - creeps at CREEP_MPS to within CREEP_STOP_M and stops measured over that: a measured
# stop solved at (near) 0 m/s, with the ramp still accelerating, runs on past the point
# (0.23 m in the closed-loop test). Within STOP_SNAP_M of the point it stops where it is.
CREEP_MPS = 0.1
CREEP_FRACTION = 0.8
CREEP_STOP_M = 0.05
STOP_SNAP_M = 0.03
# An armed order still standing this far past its node: the fork was not seen there.
ORDER_UNUSED_M = 1.0
# A fork seen this far past the previous node is not that node's own (more with sigma), and an order
# used up this far before its own fork was used up by another one.
FORK_CLEAR_M = 0.3
# A chained order (trip_route.decision_points: J-N then J-S, 0.15 m of one tape between their forks) is
# armed when the order before it is taken, and from there odometry is the ruler, not S: its fork must
# show two tracks within CHAIN_FORK_MAX_M and take the order within CHAIN_TAKE_MAX_M, else FAULT. On the
# 2026-11-07 lap J-S opened after 0.15 m and was through at 0.49 m; X2, whose crossing tape shows on
# the right first, came at 1.27 m, which a RIGHT still standing would follow.
CHAIN_FORK_MAX_M = 0.5
CHAIN_TAKE_MAX_M = 0.8
# The chain's first order is taken by the MLS wherever S is, but not by a fork this far (more with sigma)
# before its own: it stands again. 2026-11-25, AGV-2: a ghost second track from J-BMERGE past ATT armed
# J-N's order at ATT and its end used it 5.3 m early; J-S's order then faulted 0.80 m on.
CHAIN_EARLY_M = 1.0
# A chain's first order still standing at its own node: the next fork is right there (J-N's node S 27.98,
# J-S's fork S 28.11 on site 103), and the standing order would steer at it. 2026-12-17, AGV-2, BTU4: J-N's
# LEFT was never taken (the MLS read the tape double) and turned the AGV left at J-S, towards STU; the
# 1 m ORDER_UNUSED_M check fired 0.5 m past J-S. Now it stops at the node, before the next fork opens.
CHAIN_HEAD_LATE_M = 0.10  # good trips took J-N up to S 28.03 (node 27.98), 2026-12-10..16
# The line sensor reading one tape as two (the MLS "ghost" track, ~20-25 mm apart: 2026-11-25 and
# 2026-12-17, AGV-2). Two or more tracks for DOUBLE_TRACK_M of wheel travel away from every taught
# junction (JUNCTION_BEFORE_M before its fork to JUNCTION_AFTER_M past its node, wider with sigma) hold
# the trip: no fork can be judged on a doubled tape. Once seen, the trip stays suspicious until
# DOUBLE_CLEAR_M of one clean track: until then ANY multi-track reading holds, junctions included.
DOUBLE_TRACK_M = 1.0
# Only tracks at least this far apart count: the ghost reads ~20-25 mm apart, while worn or patched tape
# reads 6-9 mm apart for about a metre on good trips (ROW3 S 38.3-38.9, STU S 31.8-32.4). Replayed on
# every stored AGV-2 trip (2026-12-10..17): 12 mm holds the three ghost trips (11, 14, 17 Dec) and no other.
DOUBLE_MIN_SEP_MM = 12.0
DOUBLE_CLEAR_M = 0.5
JUNCTION_BEFORE_M = 0.5
JUNCTION_AFTER_M = 1.0
# How close to the taught U-turn a tape end may come and still be it.
TAPE_END_MARGIN_M = 0.5
# A trip starts at HOME: the locator within this of HOME's taught S (job._site_at_home).
HOME_START_M = 0.5
# No HIGH for this far after a U-turn: the AGV leaves the pivot a few degrees off the tape, and accelerating
# while it straightens reads as a tight curve to the curve guard (2026-11-07: 0.30 1/m at S +0.3 m, which
# then took HIGH away for the rest of the zone).
UTURN_SETTLE_M = 2.0


class ForkWatch:
    """One order through its fork, from the MLS alone (2026-11-06: J-SPLIT, ordered left, ended on
    the right tape with the order "taken": a fork ending says nothing about which tape is left).

    Each two-track tick notes the ordered side's track and the other. When one track remains and
    stays, it is one of the two: nearer the other means the ordered tape left the sensor. Only a
    clear separation at the end can say so: at a merge the tapes close up, and a single tape that
    reads double is a few millimetres wide; those are "unjudged".

    Nor can a single track in the middle of the two: that is the MLS reading both tapes as one hump,
    not one tape left (2026-12-14, AGV-2, J-N four times: kept 0, other +32, then one track at +19,
    called "other" and held on the right tape; J-R3E on every STU trip: 5 / -62, then -23)."""

    MIN_SEP_MM = 30.0
    # The middle this share of the gap between the last two tracks is neither tape.
    MIDDLE_SHARE = 0.5
    SETTLE_TICKS = 3

    def __init__(self, event, positive_is_left):
        self.event, self.positive_is_left = event, positive_is_left
        self.kept = self.other = None
        self.ticks = self._single = 0
        self.crossing = False

    def tick(self, nlcp, tracks):
        """A finished report, once, else None."""
        usable = [t for t in tracks or () if t.get("pos_mm") is not None]
        if nlcp in branch.MULTI_NLCP:
            # The last reading decides: a split can open with three tracks for a tick or two
            # (2026-11-06, the real J-SPLIT: [-1, 7, 16], then [-21, 42] ... [-56, 105]).
            self.crossing = nlcp == branch.CROSSING_NLCP
            self._single = 0
            if len(usable) >= 2:
                kept = branch.select_track(usable, self.event["order"], self.positive_is_left)["pos_mm"]
                self.kept = kept
                self.other = max((t["pos_mm"] for t in usable), key=lambda v: abs(v - kept))
                self.ticks += 1
            return None
        if nlcp != branch.SINGLE_NLCP or not self.ticks or not usable:
            return None
        self._single += 1
        if self._single < self.SETTLE_TICKS:
            return None
        single = usable[0]["pos_mm"]
        sep = abs(self.kept - self.other)
        merged = abs(single - (self.kept + self.other) / 2) < sep * self.MIDDLE_SHARE / 2
        verdict = ("unjudged" if self.crossing or sep < self.MIN_SEP_MM or merged
                   else "other" if abs(single - self.other) < abs(single - self.kept) else "ordered")
        return {"id": self.event["id"], "order": self.event["order"], "verdict": verdict,
                "kept": self.kept, "other": self.other, "single": single, "ticks": self.ticks}


# The display calls it turning this close before a U-turn point (a release stop is 0.02 m before its own).
UTURN_NEAR_M = 0.5


class SiteRun(TapeRun):
    def __init__(self, site, trip, route, params, stop_distance_m=None, zones=None, order_id=""):
        super().__init__(None)                      # no marker zone, no marker run
        self.site, self.trip, self.route, self.p = site, trip, route, params
        # RELEASE zones (contract v1.6 section 13): only on a station order (zones and order_id given);
        # local trips never ask (owner, F). zc is the job's ZoneClient: it outlives this trip.
        self.zc = zones if (zones is not None and order_id) else None
        self.order_id = order_id
        self.rz = [dict(z, rid=None, done=False) for z in getattr(route, "release_zones", ())] \
            if self.zc is not None else []
        self._now = 0.0
        self.name = site["MISSION_NAME"]
        self.stop_distance_m = site["STOP_DISTANCE_M"] if stop_distance_m is None else stop_distance_m
        self.cruise = site["CRUISE_MPS"] * vehicle.RPM_PER_MPS
        self.creep = min(CREEP_MPS, site["CRUISE_MPS"]) * vehicle.RPM_PER_MPS
        # The envelope's deceleration: the HIGH<->NORMAL comfort rate (high_ramp_s).
        self.a_rpm_s = abs(vehicle.AUTO_HIGH_RPM - vehicle.AUTO_RPM) / vehicle.HIGH_RAMP_S
        self.loc = None
        self.v_rpm = 0.0
        self.hold_req = None                        # (cause, why) for the job, once
        self.trolley = None                         # station calling: the lidar's word; None = off
        self.phase = "out"
        self._next = 0                              # route.events cursor
        self._attach_seen = False                   # ATT was reached before a reseat put it ahead again
        self._skip = set()                          # event indices I am at put behind the AGV (reseat)
        self._ceiling = self.cruise
        self.high_why = ""                          # why not HIGH inside a zone, for the log
        self._high = False
        self._blocked = None                        # zone id HIGH was taken away in
        self._creeping = None                       # the event a creep-up is for
        self._armed = None                          # the order event standing in the ladder
        self._pivot_held = None                     # the U-turn point already held for, once
        self._early_fork = False                    # the standing order was used once, early
        self._watches = []                          # ForkWatch: orders on their way through a fork
        self._fork_last = None                      # chain: (kept, other) mm at the armed order's fork
        self._fork_sep = 0.0                        # chain: the widest two-track reading since armed
        self._fork_codes = set()                    # chain: the #LCP values seen at it
        self._chain_odo = None                      # chain: odometry when the chained order was armed
        self.fork_log = []                          # finished ForkWatch reports, for the logs
        self.forks_kept = []                        # node ids the MLS judged "ordered": for the locator
        self._overruled = None                      # the wrong-branch text already logged as overruled
        self._step_ok = False
        self._multi_now = False
        self._dbl_m = 0.0                           # multi-track travel away from junctions (DOUBLE_TRACK_M)
        self._dbl_clean_m = 0.0                     # one-track travel since the last multi-track reading
        self._dbl_seen = False                      # a doubled tape held this trip, not yet cleared
        self._dbl_odo = None                        # _odo_m at the last steer, for the per-tick travel
        # The job's doubt about the position (a MANUAL spell past its trust, a relocate hold), set every
        # tick: no RELEASE zone is let go on a position it doubts (2026-12-17, AGV-1 BTU17).
        self.position_needed = ""
        self.decisions = []                         # (S, sigma, text): the trip's log
        # (S, r/min): where the envelope must be down to what speed. A zone's end is a point only
        # down to the zone that starts there, if any (HIGH -> NORMAL+ on one straight). A junction
        # its circuit item marks keep_speed is no point at all (2026-11-24, agv_core.mission).
        keep = set((site["CIRCUITS"].get(route.circuit) or {}).get("keep_speed", ()))
        self._slow = sorted(
            [(e["S"] - self.stop_distance_m, self.cruise) for e in route.events if e["kind"] == "stop"]
            + [(self._trigger(e), self.cruise) for e in route.events if e["kind"] == "uturn"]
            + [(n["S_fork"], self.cruise) for n in route.nodes
               if n["kind"] == "junction" and f"{n['id']}:{n['order']}" not in keep]
            # A RELEASE zone's edge: the cruise there, so a gate stop is a measured one (13.6).
            + [(z["S_in"] - trip_route.GATE_MARGIN_M, self.cruise) for z in self.rz]
            + [(b, self._after_zone(b)) for _a, b, _z, _k in route.zones])
        # (S_a, S_b, r/min): below the cruise around a junction (agv_core.mission slow_mps).
        slow = (site["CIRCUITS"].get(route.circuit) or {}).get("slow", {})
        self._slow_spans = [(n["S_fork"] - SLOW_LEAD_M, n["S"] + SLOW_PAST_M,
                             slow[f"{n['id']}:{n['order']}"] * vehicle.RPM_PER_MPS)
                            for n in route.nodes
                            if n["kind"] == "junction" and f"{n['id']}:{n['order']}" in slow]
        self.events.append((INFO, f"trip {trip.describe()}: {len(route.stops) - 1} stops, "
                                  f"{sum(1 for e in route.events if e['kind'] == 'order')} orders"
                                  + (f"; {'; '.join(route.notes)}" if route.notes else "")))

    # -- inputs ------------------------------------------------------------------------
    def locate(self, loc, v_rpm=0.0):
        """This tick's locator state (the node's TapeRuntime.loc_state()) and last base speed."""
        self.loc = loc
        self.v_rpm = float(v_rpm or 0.0)

    @property
    def S(self):
        loc = self.loc
        return loc["S"] if loc and loc.get("started") and loc.get("route") == self.route.ident else None

    def _loc_why(self, limit):
        loc = self.loc
        if not loc or not loc.get("started"):
            return f"the tape locator is not running (At home at {self.site['HOME']})"
        if loc.get("route") != self.route.ident:
            return "the tape locator is not on this trip's route"
        if loc.get("lost"):
            return f"localization LOST ({loc['lost']})"
        if loc["sigma"] > limit:
            return f"position uncertain: sigma {loc['sigma']:.3f} m > {limit:g} m"
        return ""

    def _decide(self, text, level=INFO):
        loc = self.loc or {}
        S, sigma = loc.get("S", 0.0), loc.get("sigma", 0.0)
        self.decisions.append((S, sigma, text))
        self.events.append((level, f"{text} (S {S:.2f} m, sigma {sigma:.3f} m)"))

    def _hold(self, cause, why):
        if self.hold_req is None:
            self.hold_req = (cause, why)
            self._decide(f"HOLD {cause}: {why}", WARN)

    # -- surface FollowJob reads -----------------------------------------------------------
    @property
    def cruise_rpm(self):
        return self._ceiling

    @property
    def high(self):
        """Above the cruise in a zone: HIGH or NORMAL+ (the ceiling says which speed)."""
        return self._high

    @property
    def speed_tier(self):
        """"normal", "plus" or "high": the zone kind while above the cruise, for LineState."""
        return (self._zone_kind(self.S) or "normal") if self._high else "normal"

    @property
    def urgent_rate(self):
        return self.a_rpm_s if self.route.zones else None

    def change_rate(self):
        return self.a_rpm_s if self.route.zones else None

    def drop_high(self, reason, urgent=False):
        """A hold, the curve guard, stale inputs: no HIGH for the rest of this pass through this zone."""
        z = self._zone_at(self.S)
        if z is not None and self._blocked != z:
            self._blocked = z
            self.events.append((WARN if urgent else INFO, f"speed NORMAL for the rest of zone {z}: {reason}"))
        self._high = False

    def park_high(self, reason):
        pass                    # HIGH is where the AGV is, not a state to keep across a hold

    def resume_high(self):
        pass

    def parked(self, distance_m):
        pass

    def markers(self, reads, ok, driving, follower=None):
        pass                    # positions, not strips: no marker acts in a trip

    def order(self, side):
        return False, "a trip takes its branch orders from its route, not by hand"

    def force_u_turn(self, on):
        return False, "a trip turns where its route says (the U-turn point or the tape end)"

    def select_speed(self, high):
        return False, "a trip's speed comes from its zones"

    def result(self):
        return self.trip.result()

    # -- I am at (manuals/trip-recovery-plan.md R5/R6, owner 2026-12-09) -----------------------
    def relocate_targets(self):
        """[{"id", "S", "kind"}] in route order: the trip's stops (HOME only as the end), its junctions and
        its U-turn. A name the route meets twice (a junction out and back) gets " (out)" / " (back)"."""
        r = self.route
        pts = [(s["id"], s["S"], "stop") for s in r.stops[1:]]
        pts += [(n["id"], n["S"], n["kind"]) for n in r.nodes]
        if r.uturn is not None:
            pts.append((r.uturn["id"], r.uturn["S"], "uturn"))
        seen, uniq = set(), []
        for ident, S, kind in sorted(pts, key=lambda p: p[1]):
            key = (ident, round(S, 3))
            if key not in seen:
                seen.add(key)
                uniq.append((ident, S, kind))
        u_S = r.uturn["S"] if r.uturn is not None else None
        count = {}
        for ident, _S, _k in uniq:
            count[ident] = count.get(ident, 0) + 1
        out, k_of = [], {}
        for ident, S, kind in uniq:
            label = ident
            if count[ident] > 1:
                k_of[ident] = k_of.get(ident, 0) + 1
                label = (f"{ident} ({'out' if S <= u_S else 'back'})" if u_S is not None
                         else f"{ident} #{k_of[ident]}")
            out.append({"id": label, "S": float(S), "kind": kind})
        return out

    def attach_reached(self):
        """Has the trip arrived at its attach stop once? From then on a trolley may be on."""
        return self._attach_seen or any(e["kind"] == "stop" and e["role"] == "attach"
                                        for e in self.route.events[:self._next])

    def zone_granted(self, z):
        return bool(self.zc is not None and z["rid"] and self.zc.granted(z["rid"]))

    def reseat(self, S):
        """Carry on from S (I am at): what lies behind S is never acted on, what lies ahead is met as
        if driven up to it. Nothing is served: a stop the AGV stands at is met again (its measured stop
        snaps there) and its Start serves it. Half-done orders, fork watches, a stop or a U-turn in
        progress are dropped; the phase follows S against the U-turn."""
        self._attach_seen = self.attach_reached()
        r = self.route
        u = r.uturn
        self.phase = "back" if (u is not None and S > u["S"] + STOP_SNAP_M) else "out"

        def behind(e):
            return e["S_fork"] <= S if e["kind"] == "order" else e["S"] < S - STOP_SNAP_M

        events = r.events
        k = next((n for n, e in enumerate(events) if not behind(e)), len(events))
        missed = [e["id"] for e in events[self._next:k] if e["kind"] == "stop"
                  and e["id"] not in self.trip.served]
        self._next = k
        self._skip = {n for n in range(k, len(events)) if behind(events[n])}
        self.stop = None
        self.uturn = self.uturn_req = None
        self.fault = None
        self.hold_req = None
        self._creeping = self._armed = self._pivot_held = None
        self._early_fork = False
        self._watches = []
        self._fork_last, self._fork_codes, self._chain_odo, self._fork_sep = None, set(), None, 0.0
        self._overruled = None
        self._blocked, self._high = None, False
        self.branch.order(branch.STRAIGHT)
        self._decide(f"I am at: carried on from S {S:.2f} m ({self.phase})"
                     + (f"; passed, not served: {', '.join(missed)}" if missed else ""),
                     WARN if missed else INFO)

    # -- the tick ------------------------------------------------------------------------------
    def depart(self, now, resumed_tag=None):
        st = self.stop
        if st is not None and st.get("role") in ("station", "attach"):
            self.trip.serve(st["tag"])
            work = ", ".join(f"{kind} {mc}" for mc, kind in self.trip.work(st["tag"]))
            work = work or st.get("plan_role", "stop")
            self._decide(f"left {st['tag']}: {work} done")
        self.stop = None
        nxt = next((e for e in self.route.events[self._next:] if e["kind"] in ("stop", "uturn")), None)
        if nxt is not None:
            self.events.append((INFO, f"next: {nxt['kind']} {nxt['id']} at S {nxt['S']:.2f} m"))

    def scan(self, now, driving, follower):
        self._now = now
        self._zone_tick()
        loc = self.loc or {}
        wb = loc.get("wrong_branch")
        if wb and self.fault is None:
            if loc.get("wrong_node") in {r["id"] for r in self.fork_log if r["verdict"] == "ordered"}:
                # The MLS saw the ordered tape kept there; the node hands it to the locator, which
                # clears the latch. Until it has, it is not a fault (2026-11-11, J-SPLIT twice).
                if self._overruled != wb:
                    self._overruled = wb
                    self._decide(f"AMCL overruled: {wb}, but the MLS kept the ordered tape at "
                                 f"{loc['wrong_node']}", WARN)
            else:
                self.fault = f"{wb}; MANUAL, jog back to the junction, Reset, Start"
                return
        self._speed()
        if driving and self.stop is None and self.uturn_req is None and self.hold_req is None:
            self._order_check()
            if self.fault is None:
                self._events(follower)

    def steer(self, sensor, followed_mm, held=False):
        s = sensor or {}
        self._multi_now = s.get("nlcp") in branch.MULTI_NLCP
        out = super().steer(sensor, followed_mm, held=held)
        if held:
            # Frozen while held (2026-12-03): no chain order taken or armed, no fork judged.
            self._dbl_odo = self._odo_m
            return out
        self._double_tick(s.get("nlcp"), s.get("tracks"), s.get("polarity"))
        e = self._armed
        if e is not None and ("then" in e or "after" in e) and self.fault is None:
            self._chain_tick(e, s.get("nlcp"), s.get("tracks"))
        for w in list(self._watches):
            report = w.tick(s.get("nlcp"), s.get("tracks"))
            if report is not None:
                self._watches.remove(w)
                self._fork_done(report)
        return out

    def _near_junction(self, S):
        """Inside a taught junction's own stretch, where two tracks are the junction."""
        if S is None:
            return True             # no ruler: the double-track check cannot place itself, it waits
        pad = 3.0 * self._sigma()
        return any(n["S_fork"] - max(JUNCTION_BEFORE_M, pad) <= S <= n["S"] + max(JUNCTION_AFTER_M, pad)
                   for n in self.route.nodes if n["kind"] == "junction")

    def _double_tick(self, nlcp, tracks, polarity=None):
        """The doubled-tape guard (DOUBLE_TRACK_M). Only ever holds."""
        step = 0.0 if self._dbl_odo is None else max(0.0, self._odo_m - self._dbl_odo)
        self._dbl_odo = self._odo_m
        pos = [t["pos_mm"] for t in tracks or () if t.get("pos_mm") is not None]
        if nlcp in branch.MULTI_NLCP and len(pos) >= 2 and max(pos) - min(pos) >= DOUBLE_MIN_SEP_MM:
            self._dbl_clean_m = 0.0
            if self._dbl_seen:
                if step > 0.0 and self.hold_req is None and self.fault is None:
                    self._hold("double_track", "the line sensor still reads the tape double since the last "
                                               "stop for it")
                return
            if not self._near_junction(self.S):
                self._dbl_m += step
                if self._dbl_m >= DOUBLE_TRACK_M and self.hold_req is None and self.fault is None:
                    self._dbl_seen = True
                    self._hold("double_track", f"the line sensor read two tracks for {self._dbl_m:.1f} m "
                                               f"where no junction is taught (S {self.S:.2f} m): it reads "
                                               f"the tape double, so no junction can be trusted"
                                               + (f" (sensor polarity {polarity})" if polarity else ""))
            return
        if nlcp == branch.SINGLE_NLCP or nlcp in branch.MULTI_NLCP:     # one track, or a few mm split
            self._dbl_clean_m += step
            if self._dbl_clean_m >= DOUBLE_CLEAR_M:
                if self._dbl_seen:
                    self._decide(f"line sensor reads one track again for {DOUBLE_CLEAR_M:g} m")
                self._dbl_m, self._dbl_seen = 0.0, False

    def _fork_done(self, r):
        r["S"], r["sigma"] = self.S, self._sigma()
        self.fork_log.append(r)
        if r["verdict"] == "ordered":
            self.forks_kept.append(r["id"])
        text = (f"fork {r['id']}: ordered {r['order']}, kept {r['kept']:+.0f} mm, "
                f"other {r['other']:+.0f} mm, then one track at {r['single']:+.0f} mm: {r['verdict']}")
        self._decide(text, WARN if r["verdict"] == "other" else INFO)
        if r["verdict"] == "other" and self.fault is None:
            self.fault = (f"wrong tape at {r['id']}: ordered {r['order']}, that tape left the sensor at "
                          f"{r['kept']:+.0f} mm and the AGV is on the other; MANUAL, jog back to the "
                          f"junction, Reset, Start")

    # -- a chain of orders: armed and judged by the MLS, not by S ----------------------------
    def _chain_tick(self, e, nlcp, tracks):
        """One tick of an order that heads or ends a chain, after the ladder's scan. It is taken only
        once its fork has opened (a two-track reading since it was armed at least ForkWatch.MIN_SEP_MM
        apart): a single track before that is the two tapes still reading as one, and the order stands
        again.
        Taken, the next order of the chain is armed on this tick, wherever S is."""
        pil = vehicle.BRANCH_POSITIVE_IS_LEFT
        usable = [t for t in tracks or () if t.get("pos_mm") is not None]
        if nlcp in branch.MULTI_NLCP and len(usable) >= 2:
            kept = branch.select_track(usable, e["order"], pil)["pos_mm"]
            self._fork_last = (kept, max((t["pos_mm"] for t in usable), key=lambda v: abs(v - kept)))
            self._fork_sep = max(self._fork_sep, abs(self._fork_last[0] - self._fork_last[1]))
            self._fork_codes.add(nlcp)
        if "after" in e:
            gone = self._odo_m - self._chain_odo
            if not self._fork_codes and gone > CHAIN_FORK_MAX_M:
                self.fault = (f"no fork within {CHAIN_FORK_MAX_M} m after {e['after']}, where {e['id']} "
                              f"is: check the AGV's branch, MANUAL, jog back, Reset")
                return
            if gone > CHAIN_TAKE_MAX_M and self.branch.ladder.intent() != branch.STRAIGHT:
                self.fault = (f"order {e['order']} for {e['id']} still standing {gone:.2f} m after "
                              f"{e['after']}: its fork did not open; MANUAL, jog back, Reset")
                return
        if self.branch.ladder.intent() != branch.STRAIGHT:
            return
        S = self.S
        early = max(CHAIN_EARLY_M, 3.0 * self._sigma())
        if "after" not in e and S is not None and S < e["S_fork"] - early:
            # The chain's first order used up by a fork well before its own: not this junction (a fork
            # in view arms it early, _order_due). It stands again and the chain waits for the real one.
            self.branch.order(e["order"])
            self._fork_last, self._fork_codes, self._fork_sep = None, set(), 0.0
            self._watch(e)
            self._early_fork = True
            self._decide(f"a fork {e['S_fork'] - S:.2f} m before {e['id']} used the order, more than "
                         f"{early:.1f} m early for a chain: {e['order'].upper()} armed again", WARN)
            return
        last = self._fork_last
        # Opened means opened once: the widest reading, not the last. 2026-11-25, AGV-2 at J-S: the left tape
        # left at -118 mm, then one tick read +2/+10 just before one track, and RIGHT stood again.
        if last is None or self._fork_sep < ForkWatch.MIN_SEP_MM:
            self.branch.order(e["order"])
            self._decide(f"{e['id']}: one track again before the fork opened"
                         + (f" ({abs(last[0] - last[1]):.0f} mm apart)" if last else "")
                         + f": {e['order'].upper()} stands again", WARN)
            return
        if e["held"]:
            # Straight on, holding a side: the other tape leaves on the far side, which is where
            # the MLS puts the extra track (#LCP 3 negative, 6 positive; 7 says neither).
            far_positive = (e["order"] == "right") == pil
            want, wrong = (6, 3) if far_positive else (3, 6)
            if wrong in self._fork_codes and want not in self._fork_codes:
                self.fault = (f"wrong fork at {e['id']}: its other tape should leave on the "
                              f"{'left' if (far_positive == pil) else 'right'}, the MLS saw it on the "
                              f"other side; MANUAL, jog back to the junction, Reset")
                return
        self._armed, self._early_fork = None, False
        self._decide(f"order {e['order']} taken at {e['id']}")
        if "then" not in e:
            return
        nxt = self.route.events[self._next] if self._next < len(self.route.events) else None
        if nxt is None or nxt.get("after") != e["id"]:
            self.fault = f"order for {e['then']} not next after {e['id']}: route events out of order"
            return
        if self._arm(nxt, chained=True):
            self._next += 1

    def _watch(self, e):
        self._watches.append(ForkWatch(e, vehicle.BRANCH_POSITIVE_IS_LEFT))

    def advance(self, distance_m):
        self._step_ok = distance_m is not None
        super().advance(distance_m)

    def _events(self, follower):
        S = self.S
        if S is None:
            self._hold("position", self._loc_why(self.p.sigma_junction_m))
            return
        # A RELEASE zone ahead that may not be entered: a measured stop before its edge (13.6). Checked
        # before the events: it is a stop like any other, one at a time.
        g = self.zone_ahead(self._now, trip_route.GATE_MARGIN_M + self.stop_distance_m + 0.05)
        if g is not None:
            self._begin_stop_at({"id": f"zone {g['zone']}", "S": g["S_in"] - trip_route.GATE_MARGIN_M,
                                 "role": "traffic"}, follower, "traffic")
            return
        while self._next < len(self.route.events):
            e = self.route.events[self._next]
            if self._next in self._skip:
                self._next += 1                     # behind the AGV since I am at: never acted on
                continue
            if e["kind"] == "order":
                if not self._order_due(e, S) or not self._arm(e):
                    return
                self._next += 1
                continue
            if S < self._trigger(e):
                return
            if e["kind"] == "stop":
                if not self._begin_stop_at(e, follower, "home" if e["role"] == "home" else "station"):
                    return
            elif e["mode"] == "midline":
                if not self._begin_stop_at(e, follower, "uturn"):
                    return
            elif not self._tape_end_approach(e, follower):
                return
            self._next += 1
            # One stop at a time: the next event, however close, waits for this one to be left
            # (2026-11-11: a take-back within the stop distance of a U-turn point replaced its stop).
            return

    def _trigger(self, e):
        return trip_route.trigger_S(e, self.stop_distance_m)

    # -- orders ----------------------------------------------------------------------------
    def _sigma(self):
        return (self.loc or {}).get("sigma", 0.0)

    def _order_due(self, e, S):
        """A fork in view past the previous node is this order's, wherever S says it is. Without
        one, the window before the fork grows with the doubt in S."""
        sigma = self._sigma()
        if self._multi_now:
            return S >= e["S_prev"] + max(FORK_CLEAR_M, 3.0 * sigma)
        return S >= min(e["S"], max(e["S_prev"], e["S_fork"] - 3.0 * sigma))

    def _arm(self, e, chained=False):
        S = self.S
        if self._armed is not None:
            return False        # the order before it still stands: one order, one fork
        if "after" in e and not chained:
            return False        # armed by the MLS when the order before it is taken (_chain_tick)
        if S is not None and S >= e["S_node"] + 3.0 * self._sigma() and not self._multi_now:
            self.fault = (f"order {e['order']} for {e['id']} came due past its fork (S {S:.2f} m, fork at "
                          f"{e['S_fork']:.2f} m): the position jumped; check the AGV's branch, Reset")
            return False
        self.branch.order(e["order"])
        self._armed = e
        self._fork_last, self._fork_codes, self._fork_sep = None, set(), 0.0
        self._chain_odo = self._odo_m
        self._watch(e)
        where = f"fork in {e['S_fork'] - S:.2f} m" if S is not None else "S unknown"
        self._decide(f"order {e['order'].upper()} armed for {e['id']}, "
                     + (f"{e['after']} taken, " if chained else "") + where)
        return True

    def _order_check(self):
        e = self._armed
        if e is None or "after" in e:
            return              # none, or chained: _chain_tick judges it by odometry
        if "then" in e and self.branch.ladder.intent() == branch.STRAIGHT:
            return              # taken: _chain_tick has it this tick (no re-arm by S in a chain)
        S = self.S
        sigma = self._sigma()
        if self.branch.ladder.intent() == branch.STRAIGHT:
            if S is not None and S < e["S_fork"] - max(FORK_CLEAR_M, 3.0 * sigma):
                self.branch.order(e["order"])
                self._watch(e)
                self._early_fork = True
                self._decide(f"a fork {e['S_fork'] - S:.2f} m before {e['id']} used the order: "
                             f"{e['order'].upper()} armed again", WARN)
                return
            self._armed, self._early_fork = None, False
            self._decide(f"order {e['order']} taken at {e['id']}")
            return
        if "then" in e and S is not None and S > e["S_node"] + max(CHAIN_HEAD_LATE_M, 3.0 * sigma):
            nxt = self.route.events[self._next] if self._next < len(self.route.events) else {}
            self.fault = (f"order {e['order']} for {e['id']} not taken by its node (S {S:.2f} m) with "
                          f"{e['then']}'s fork next at S {nxt.get('S_fork', float('nan')):.2f} m: stopped "
                          f"before {e['then']} would follow the wrong order; check the line sensor, MANUAL, "
                          f"jog back, Reset")
            return
        if S is None or S <= e["S_node"] + max(ORDER_UNUSED_M, 3.0 * sigma):
            return
        if self._early_fork and "then" in e:
            # A chain cannot take its first order late: the next one is armed only when it is taken.
            self.fault = (f"order {e['order']} for {e['id']} not used at its fork: the only fork came "
                          f"more than {max(CHAIN_EARLY_M, 3.0 * sigma):.1f} m before it; check the "
                          f"AGV's branch and line sensor, MANUAL, jog back, Reset")
        elif self._early_fork:
            # One fork in the whole window, where S did not expect it: that one was the junction.
            self.branch.order(branch.STRAIGHT)
            self._armed, self._early_fork = None, False
            self._decide(f"order {e['order']} taken at {e['id']}, at the fork seen before it: "
                         f"S was behind the tape", WARN)
        else:
            self.fault = (f"order {e['order']} for {e['id']} not used: no fork seen within "
                          f"{max(ORDER_UNUSED_M, 3.0 * sigma):.1f} m of where {e['id']} is taught; "
                          f"check the AGV's branch, Reset")

    # -- stops -----------------------------------------------------------------------------
    def _begin_stop_at(self, e, follower, role):
        S = self.S
        sigma = self._sigma()
        why = self._loc_why(math.inf)
        if not why and role == "uturn" and sigma > self.p.sigma_junction_m and self._pivot_held != e["id"]:
            self._pivot_held = e["id"]      # a Start after this hold is the operator's word
            why = (f"position uncertain: sigma {sigma:.3f} m > {self.p.sigma_junction_m:g} m; check the "
                   f"AGV is clear of the released trolley, Start pivots at this point")
        if why:
            self._hold("position", f"before {e['id']}: {why}")
            return False
        left = e["S"] - S
        if self._creeping is not e and left > CREEP_STOP_M and self.v_rpm < CREEP_FRACTION * self.cruise:
            self._creeping = e      # from rest: creep up first
        if self._creeping is e and left > CREEP_STOP_M:
            return False
        rate = follower.begin_measured_stop(max(left, 0.01))
        if rate is None and left > STOP_SNAP_M:
            self._creeping = e      # the follower is at rest after all (a hold zeroed it)
            return False
        self._creeping = None
        self.stop = {"kind": "station", "tag": e["id"], "where": e["id"], "role": role,
                     "distance_m": left, "S_stop": e["S"], "plan_role": e.get("role", role)}
        what = {"home": "end of the trip", "uturn": "U-turn point"}.get(role, e.get("role", "stop"))
        unsure = sigma > self.p.sigma_station_m
        self._decide(f"stopping at {e['id']} ({what}) over {left:.2f} m"
                     + (f" ({rate:.0f} r/min/s)" if rate else "")
                     + (f": best estimate, position uncertain by {100 * sigma:.0f} cm" if unsure else ""),
                     WARN if unsure else INFO)
        return True

    def at_rest(self):
        """The measured stop has come to rest: "home", "station", "pivot" (the job carries on
        into the U-turn) or ("payload", why) - a hold."""
        st = self.stop
        S = self.S
        if S is not None and "S_stop" in st:
            self._decide(f"at rest at {st['tag']}, {100 * (S - st['S_stop']):+.0f} cm from it")
        role = st["role"]
        if role in ("home", "station"):
            return role
        if role == "traffic":
            z = self.zone_ahead(self._now, trip_route.GATE_MARGIN_M + 1.0)
            if z is None:
                self.stop = None
                return "go"                     # granted while stopping: the job warns, then goes
            return ("traffic", self.zone_why(z))
        ok, why = self.trip.may_pivot()
        if not ok:
            return ("payload", f"{why}: no U-turn; confirm the release on Run → Calls or go back "
                               f"to the release stop")
        if self._trolley_blocks():
            return ("trolley", f"a trolley is {self.trolley}: no U-turn; move it clear, then press Start")
        e = self.route.uturn
        self.stop = None
        if role == "uturn":
            self._turn(e, stopping=True)
        else:
            self._turn(e, stopping=False)
        return "pivot"

    # -- RELEASE zones (contract v1.6 section 13) -----------------------------------------------
    def _zone_tick(self):
        """Ask on the move at S_ask; release a crossing once the last trolley is out (S_out). A home-bound
        crossing is released by the job, when the trolleys are off at HOME (13.5)."""
        S = self.S
        if self.zc is None or S is None:
            return
        for z in self.rz:
            if z["done"]:
                continue
            if z["rid"] is None and z["ask_at"] is None and S >= z["S_ask"]:
                self._zone_ask(z)
            if z["rid"] and not z["home"] and S >= z["S_out"] and self.zc.granted(z["rid"]):
                # 2026-12-17, AGV-1 BTU17: with the locator LOST, a MANUAL jog moved S on wheel travel past
                # S_out and CLUSTER was released with the AGV still inside. S says "clear" only when it is
                # trusted; a held release goes the moment it is again (I am at, the locator back).
                doubt = self.position_needed or self._loc_why(self.p.sigma_junction_m)
                if doubt:
                    if not z.get("kept"):              # once per hold: sigma in the text varies by tick
                        z["kept"] = True
                        self._decide(f"zone {z['zone']}: past its end by S {S:.2f} m, but the position is "
                                     f"not trusted ({doubt}): kept until it is ({z['rid']})", WARN)
                    continue
                self.zc.release(z["rid"], "tail_clear")
                z["done"] = True
                self._decide(f"left zone {z['zone']}: the last trolley is clear, released ({z['rid']})")

    def _zone_ask(self, z):
        z["rid"] = self.zc.request(self.order_id, z["zone"], z["home"])
        self._decide(f"asked for zone {z['zone']} ({z['rid']})" + (", home-bound" if z["home"] else ""))

    def zone_ask_at(self, tag):
        """START at a stop: ask for each zone its departure leads into ("the first START at ATT", 13.2)."""
        for z in self.rz:
            if not z["done"] and z["rid"] is None and z["ask_at"] == tag:
                self._zone_ask(z)

    def zone_ahead(self, now, reach):
        """The first crossing still ahead whose edge is within `reach` m and that may not be entered now
        (not GRANTED, or the station link down: 13.6), or None. Asks at once if it has not asked yet."""
        S = self.S
        if self.zc is None or S is None:
            return None
        for z in self.rz:
            if z["done"] or S > z["S_in"]:
                continue                        # behind us, or already entered
            if z["S_in"] - S > reach:
                return None                     # in route order: nothing closer
            if z["rid"] is None:
                self._zone_ask(z)
            return None if self.zc.may_enter(z["rid"], now) else z
        return None

    def zone_why(self, z):
        rid = z["rid"]
        st = self.zc.status(rid) if rid else ""
        if self.zc.error[1] == rid and rid:
            return f"zone {z['zone']}: the station REJECTED the request ({rid}); Reset ends the trip"
        if st == "GRANTED":
            return f"zone {z['zone']} granted, but the station link is down: waiting for it"
        if not self.zc.link_up(self._now):
            # 2026-12-18 and 12-21: the Wi-Fi was gone and this read "no answer from the station" for minutes.
            return f"waiting for zone {z['zone']}: no link to the station (Wi-Fi)"
        if rid and self.zc.queued(rid):
            return f"waiting for zone {z['zone']}: queued (the other AGV is in it)"
        return f"waiting for zone {z['zone']}: asked, no answer from the station yet"

    def zone_where(self, rid):
        """"inside", "outside" or "none" (not this trip's), for a REVOKED (13.7)."""
        z = next((z for z in self.rz if z["rid"] == rid), None)
        S = self.S
        if z is None or z["done"]:
            return "none"
        if S is None:
            return "inside"                     # not knowing where it is, take the careful case
        return "inside" if S >= z["S_in"] and (z["home"] or S <= z["S_out"]) else "outside"

    def zone_rerequest(self, rid):
        """REVOKED before entering: drop the id; the next tick asks again with the next n (13.7)."""
        for z in self.rz:
            if z["rid"] == rid:
                z["rid"] = None
                if z["ask_at"] is not None:
                    z["ask_at"] = None
                    z["S_ask"] = -math.inf      # it already left that stop: ask now

    # -- U-turns -----------------------------------------------------------------------------
    def _tape_end_approach(self, e, follower):
        why = self._loc_why(math.inf)       # the tape end is on the floor: any sigma will find it
        if why:
            self._hold("position", f"before the U-turn {e['id']}: {why}")
            return False
        ok, _why = self.trip.may_pivot()
        if not ok or self._trolley_blocks():
            # Stop here and hold: at rest at_rest() asks again and approaches once it may.
            follower.begin_measured_stop(0.3)
            self.stop = {"kind": "station", "tag": e["id"], "where": e["id"], "role": "payload",
                         "distance_m": 0.3}
            return True
        self._turn(e, stopping=False)
        return True

    def _turn(self, e, stopping):
        sigma = (self.loc or {}).get("sigma", 0.0)
        row = {"tag": e["id"], "direction": e["direction"],
               "approach_mps": e.get("approach_mps", CREEP_MPS), "decel_m": e.get("decel_m", 0.3),
               "max_approach_m": e.get("lead_m", 0.0) + max(TAPE_END_MARGIN_M, 3.0 * sigma)}
        how = "here, from the tape" if stopping else "at the tape end"
        self._start_u_turn(row, f"U-turn {e['id']} ({how})")
        if stopping:
            self.uturn_req["phase"] = "stopping"
            self.uturn_req["level"] = self._level
        self._decide(f"U-turn {e['id']} {e['direction']}: "
                     + ("pivoting here" if stopping else "approaching the tape end"))

    def tape_ended(self):
        """The tape ended under a following AGV: the U-turn when it is the taught tape end."""
        if self.stop is not None or self.uturn_req is not None or self.phase != "out":
            return False
        e, S = self.route.uturn, self.S
        if e is None or e["mode"] != "tapeend" or S is None:
            return False
        sigma = (self.loc or {}).get("sigma", 0.0)
        if abs(e["S"] - S) > e["lead_m"] + max(TAPE_END_MARGIN_M, 3.0 * sigma):
            return False
        ok, why = self.trip.may_pivot()
        if not ok:
            self.fault = f"the tape ended before the U-turn approach and {why}; align, Reset"
            return False
        if self._trolley_blocks():
            self.fault = (f"the tape ended before the U-turn approach and a trolley is "
                          f"{self.trolley}; align, Reset")
            return False
        k = next(k for k, ev in enumerate(self.route.events) if ev["kind"] == "uturn")
        self._next = max(self._next, k + 1)
        self._turn(e, stopping=True)
        return True

    def _trolley_blocks(self):
        """Station calling (plan O7): unknown or present means no pivot. None = calling off."""
        return self.trolley is not None and self.trolley != "absent"

    def turn_here(self):
        return False

    def continue_run(self):
        pass

    def finish_u_turn(self):
        super().finish_u_turn()
        self.phase = "back"
        # The return is a new pass through the zone, under the same id. A live reason says so again.
        self._blocked = None
        self._decide("U-turn complete: inbound")

    # -- speed -------------------------------------------------------------------------------
    def _zone_at(self, S):
        if S is None:
            return None
        return next((z for a, b, z, _k in self.route.zones if a <= S < b), None)

    def _zone_kind(self, S):
        if S is None:
            return None
        return next((k for a, b, _z, k in self.route.zones if a <= S < b), None)

    @staticmethod
    def _top_rpm(kind):
        return vehicle.AUTO_PLUS_RPM if kind == "plus" else vehicle.AUTO_HIGH_RPM

    def _after_zone(self, b):
        """The speed the envelope must be down to at a zone's end b: the zone starting there, else
        the cruise."""
        k = next((k for a, _b, _z, k in self.route.zones if abs(a - b) < 1e-6), None)
        return self.cruise if k is None else max(self.cruise, self._top_rpm(k))

    def _speed(self):
        S = self.S
        cruise, ceiling = self.cruise, self.cruise
        if self._blocked is not None and self._zone_at(S) != self._blocked:
            self._blocked = None
        z = self._zone_at(S)
        why = self._loc_why(self.p.sigma_junction_m)     # sigma says it; AMCL being out is no veto here
        healthy = not why
        u = self.route.uturn
        settling = self.phase == "back" and u is not None and S is not None and S < u["S"] + UTURN_SETTLE_M
        self.high_why = "" if z is None else ("HIGH taken away in this zone" if z == self._blocked
                                              else why or ("no step yet" if not self._step_ok
                                                           else "stopping" if self.stop is not None
                                                           or self.uturn_req is not None
                                                           else "settling after the U-turn" if settling
                                                           else ""))
        if z is not None and z != self._blocked and healthy and self._step_ok and self.stop is None \
                and self.uturn_req is None and not settling:
            top = self._top_rpm(self._zone_kind(S))
            ceiling = top
            a = self.a_rpm_s * vehicle.MPS_PER_RPM
            v_c = cruise * vehicle.MPS_PER_RPM
            for p, v_p in self._slow:
                if p < S:
                    continue
                d = max(0.0, p - S - ENVELOPE_MARGIN_M)
                v_p *= vehicle.MPS_PER_RPM
                ceiling = min(ceiling, math.sqrt(v_p * v_p + 2.0 * a * d) * vehicle.RPM_PER_MPS)
                # Every point further on is at least the cruise, further away: none can bind.
                if math.sqrt(v_c * v_c + 2.0 * a * d) * vehicle.RPM_PER_MPS >= top:
                    break
        ceiling = min(self._slow_area(S, ceiling), self._slow_ceiling(S))
        if self._creeping is not None:
            ceiling = min(ceiling, self.creep)
        self._ceiling = ceiling
        self._high = ceiling > cruise + 1.0

    def _slow_area(self, S, ceiling):
        """The ceiling, down to AUTO_SLOW_RPM inside a slow area and by the time it starts (2026-12-22).
        Whatever the position's health: it only takes speed away."""
        slow = min(self.cruise, vehicle.AUTO_SLOW_RPM)
        a = self.a_rpm_s * vehicle.MPS_PER_RPM
        v = slow * vehicle.MPS_PER_RPM
        for lo, hi, _id in getattr(self.route, "slow", ()):
            if S is None or S >= hi:
                continue
            d = max(0.0, lo - S - ENVELOPE_MARGIN_M)
            ceiling = min(ceiling, math.sqrt(v * v + 2.0 * a * d) * vehicle.RPM_PER_MPS)
        return ceiling

    def _slow_ceiling(self, S):
        """r/min: the slow_mps of a junction being passed, the braking curve down to one ahead, or inf.
        At any sigma: a doubted position only moves where it slows, by that doubt."""
        top = math.inf
        if S is None:
            return top
        a = self.a_rpm_s * vehicle.MPS_PER_RPM
        for S_a, S_b, rpm in self._slow_spans:
            if S < S_b:
                d = max(0.0, S_a - S - ENVELOPE_MARGIN_M)
                v = rpm * vehicle.MPS_PER_RPM
                top = min(top, math.sqrt(v * v + 2.0 * a * d) * vehicle.RPM_PER_MPS)
        return top

    # -- display ---------------------------------------------------------------------------
    def serving(self):
        """(stop id, at it, U-turn) for the machine operator's view: the stop being made or left, else
        the next one; whether it is being made; and the U-turn's direction when it comes straight after
        that stop, or (not at a stop) when the AGV is turning. "" for none."""
        st = self.stop or {}
        ahead = [e for n, e in enumerate(self.route.events)
                 if n >= self._next and n not in self._skip and e["kind"] in ("stop", "uturn")]
        at = st.get("role") == "station"
        sid = st["tag"] if at else next((e["id"] for e in ahead if e["kind"] == "stop"), "")
        turns_next = bool(ahead) and ahead[0]["kind"] == "uturn"
        if at:
            turn = turns_next
        else:
            turn = bool((self.uturn_snapshot() or {}).get("active")) or st.get("role") == "uturn" or (
                turns_next and self.S is not None and ahead[0]["S"] - self.S < UTURN_NEAR_M)
        u = self.trip.uturn() if turn else None
        return sid, at, (u["direction"] if u else "")

    def where(self):
        S = self.S
        return f"S {S:.2f} m ({self.route.where(S)})" if S is not None else "an unknown position"

    def next_event(self):
        """What comes next, for LineState: 'stop MW-1 in 3.2 m'."""
        S = self.S
        for e in self.route.events[self._next:]:
            what = f"{e['order']} at {e['id']}" if e["kind"] == "order" else f"{e['kind']} {e['id']}"
            return what.replace("uturn ", "U-turn ") + (f" in {e['S'] - S:.1f} m" if S is not None else "")
        return ""
