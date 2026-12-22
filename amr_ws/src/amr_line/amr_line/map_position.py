"""Where a held trip stands, from the map (owner, 2026-12-22; manuals/trip-recovery-plan.md R5b). Pure.

After a MANUAL spell the trip often no longer knows its distance S: the wheel counts drop out for a
moment at the selector, or the AGV was driven further than MANUAL_TRUST_M. AMCL still knows the pose.

    places(route, pose)     every S of the route the pose fits: near the tape, facing its way
    choose(...)             the one place the trip may go on from, "end" at HOME, or why not

Checked on AGV-2's logs (3,663 poses of finished trips): 95 % within 0.11 m along the route, worst 0.37 m.
The two directions of one tape differ by heading. Only HOME is met twice the same way: the start and
the end of the trip, which the trip's own progress tells apart.

It never decides to move: the job asks for a Start, and the usual warning follows."""
import math
from dataclasses import dataclass

from amr_line.site_run import HOME_START_M, STOP_SNAP_M

LATERAL_M = 0.3             # the pose this close to the tape
HEADING_DEG = 20.0          # and facing the route's way within this
SAME_PLACE_M = 1.0          # hits closer than this along S are one place
OTHER_TAPE_M = 0.1          # another taught tape this much closer or as close: which one is unknown
FORK_BEFORE_M = 0.6         # no pick from here before a junction's fork ...
FORK_AFTER_M = 1.0          # ... to here past its node: its order, and which tape, are not known
UTURN_AFTER_M = 0.5         # nor just past the U-turn: it could be made twice
STOP_PAST_M = 0.15          # this little past an unserved stop still counts as standing at it
BACK_ATTACH_M = 1.0         # with ATT served, no further back than this before ATT
POSE_SIGMA_MAX_M = 0.15     # AMCL's own spread
FORK_SEEN_MM = 40.0         # two tapes this far apart under the sensor are a fork
SIGMA_SURE_M = 0.15         # the locator restarts with this when READY (worst logged difference 0.37 m)
# LOST but placed, on a second Start: over sigma_junction_m, so no RELEASE zone is let go on it and a
# mid-line U-turn asks once more, until a junction or AMCL has confirmed the place.
SIGMA_UNSURE_M = 0.25
PLAUSIBLE_M = 1.0           # beyond the hand travel, before the place needs a second Start
CONFIRM_S = 10.0            # the second Start comes within this


@dataclass(frozen=True)
class Fix:
    """What the map says: places [(S, distance to the tape)], sure (localization READY), or why none."""
    places: tuple = ()
    sure: bool = False
    why: str = ""
    note: str = ""          # why it is not sure
    other_m: tuple = ()     # per place: the nearest other taught tape facing the same way (inf: none)


@dataclass(frozen=True)
class Choice:
    kind: str               # "go", "end" or "no"
    text: str
    S: float = 0.0


def _turn(a, b):
    return abs(math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))))


def _hits(line, lo, hi, pose, reach):
    """[(s, distance)] on line[lo, hi] within reach of the pose and facing its way, one per piece."""
    x, y, yaw = pose
    out = []
    for i in range(line._seg(lo), line._seg(hi) + 1):
        (x0, y0), (x1, y1) = line.pts[i], line.pts[i + 1]
        dx, dy = x1 - x0, y1 - y0
        seg = line.s[i + 1] - line.s[i]
        if abs(x0 - x) > reach + seg or abs(y0 - y) > reach + seg or seg <= 0.0:
            continue
        f = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / (seg * seg)))
        s = min(max(line.s[i] + f * seg, lo), hi)
        f = (s - line.s[i]) / seg
        d = math.hypot(x - x0 - f * dx, y - y0 - f * dy)
        if d <= reach and _turn(yaw, math.atan2(dy, dx)) <= HEADING_DEG:
            out.append((s, d))
    return out


def places(route, pose):
    """[(S, distance)] in S order, one per place, inside the trip (HOME to HOME, HOME_START_M over)."""
    hits = []
    for s0, leg, lo, hi in route.segments:
        hits += [(s0 + s - lo, d) for s, d in _hits(leg.line, lo, hi, pose, LATERAL_M)]
    out = []
    for S, d in sorted(hits):
        if out and S - out[-1][-1][0] <= SAME_PLACE_M:
            out[-1].append((S, d))
        else:
            out.append([(S, d)])
    best = (min(group, key=lambda h: h[1]) for group in out)
    return [(S, d) for S, d in best if route.S_start - HOME_START_M <= S <= route.S_end + HOME_START_M]


def other_tape(graph, route, S, pose):
    """The distance to the nearest taught tape facing the same way that is not the route's own at S."""
    own = route.at(S)[1].id
    return min((d for leg in graph.legs.values() if leg.id != own
                for _s, d in _hits(leg.line, 0.0, leg.length, pose, LATERAL_M + OTHER_TAPE_M)),
               default=math.inf)


def _dead(route, S):
    """The stretch around S with no pick, (from, to, ids), or None. Junctions close together are one."""
    spans = sorted((n["S_fork"] - FORK_BEFORE_M, n["S"] + FORK_AFTER_M, n["id"])
                   for n in route.nodes if n["kind"] == "junction")
    merged = []
    for a, b, ident in spans:
        if merged and a <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], b), merged[-1][2] + [ident])
        else:
            merged.append((a, b, [ident]))
    return next((m for m in merged if m[0] < S < m[1]), None)


def where(route, trip_stops, S):
    """"13.5 m, 7.2 m before ATT" for the panel."""
    ahead = next((p for p in trip_stops if p["S"] > S - STOP_SNAP_M), None)
    if ahead is None:
        return f"{S:.1f} m"
    left = ahead["S"] - S
    return f"{S:.1f} m, at {ahead['id']}" if left < 0.2 else f"{S:.1f} m, {left:.1f} m before {ahead['id']}"


def _home(route, trip, reached, trolley, S_start, S_end, zones=()):
    """HOME, met at both ends: nothing picked up starts the trip again, all served finishes it (owner)."""
    if S_end is not None and not trip.missed():
        return Choice("go", "HOME: all stops are done, Start ends the trip there", min(S_end, route.S_end))
    if S_start is not None and not reached and not trip.served and trolley != "present" \
            and not any(z["done"] for z in zones):      # a zone given back is not asked for again
        return Choice("go", "HOME: nothing picked up yet, the trip starts again", S_start)
    return Choice("end", "HOME with the trip half done: Start ends the trip")


def choose(fix, route, trip, *, reached, back, zones=(), granted=lambda z: False, trolley="", tracks=()):
    """The Choice. reached: the trip has arrived at ATT once (a trolley may be on). back: it has made its
    U-turn. zones: the trip's RELEASE zone crossings; granted(z): may it be in that one."""
    if fix.why:
        return Choice("no", fix.why)
    if not fix.places:
        return Choice("no", "the map has the AGV off this trip's tape, or facing the wrong way")
    S_start = next((S for S, _d in fix.places if abs(S - route.S_start) <= HOME_START_M), None)
    S_end = next((S for S, _d in fix.places if abs(S - route.S_end) <= HOME_START_M), None)
    if S_start is not None or S_end is not None:
        return _home(route, trip, reached, trolley, S_start, S_end, zones)
    if len(fix.places) > 1:
        at = " or ".join(f"{S:.1f} m" for S, _d in fix.places)
        return Choice("no", f"the map fits more than one place of the trip ({at})")
    S, d = fix.places[0]
    dead = _dead(route, S)
    if dead is not None:
        return Choice("no", f"too close to {', '.join(dead[2])} to know which tape it is on: move back "
                            f"{S - dead[0] + 0.1:.1f} m or on {dead[1] - S + 0.1:.1f} m")
    if fix.other_m and fix.other_m[0] < d + OTHER_TAPE_M:
        return Choice("no", "another tape is as close as this trip's: move the AGV along the trip's tape")
    pos = [t["pos_mm"] for t in tracks or () if t.get("pos_mm") is not None]
    if len(pos) > 1 and max(pos) - min(pos) >= FORK_SEEN_MM:
        return Choice("no", "two tapes are under the sensor: move the AGV to where there is one")
    # -- what the trip has done, against where it stands --
    stops = [e for e in route.events if e["kind"] == "stop" and e["role"] != "home"]
    skipped = [e for e in stops if e["S"] < S - STOP_SNAP_M and e["id"] not in trip.served]
    if skipped and skipped[0]["S"] >= S - STOP_PAST_M:
        S, skipped = skipped[0]["S"], []            # it stands at that stop
    if skipped:
        return Choice("no", f"{skipped[0]['id']} is not done yet and lies "
                            f"{S - skipped[0]['S']:.1f} m behind: "
                            f"bring the AGV back to it")
    u = route.uturn
    if u is not None:
        if back and S <= u["S"] + STOP_SNAP_M:
            return Choice("no", f"the trip has made its U-turn at {u['id']}, but the AGV stands before it: a "
                                f"trolley may be on")
        if u["S"] + STOP_SNAP_M < S < u["S"] + UTURN_AFTER_M:
            return Choice("no", f"just past the U-turn {u['id']}: "
                                f"move on {u['S'] + UTURN_AFTER_M - S + 0.1:.1f} m")
        if S >= u["S"] + UTURN_AFTER_M and not trip.may_pivot()[0]:
            return Choice("no", f"past the U-turn {u['id']}, but {trip.may_pivot()[1]}")
    attach = next((e for e in stops if e["role"] == "attach"), None)
    if attach is not None and attach["id"] in trip.served and S < attach["S"] - BACK_ATTACH_M:
        return Choice("no", f"the trolley was picked up at {attach['id']}, but the AGV stands "
                            f"{attach['S'] - S:.1f} m before it")
    for z in zones:
        if z["done"] and S < z["S_out"]:
            return Choice("no", f"zone {z['zone']} was already given back: "
                                "the AGV may not go through it again")
        if z["S_in"] < S < z["S_out"] and not granted(z):
            return Choice("no", f"inside zone {z['zone']} without the station's release")
    return Choice("go", where(route, stops, S), S)

