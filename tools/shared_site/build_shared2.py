#!/usr/bin/env python3
"""Shared site-103 graphs on rev8, one per vehicle, its own geometry winning (2026-12-09, v2).

    python3 tools/shared_site/build_shared2.py --vehicle agv2 --out ~/shared-site/build-agv2
    python3 tools/shared_site/build_shared2.py --vehicle agv1 --out ~/shared-site/build-agv1

AGV-1's rev4 files (copied 2026-12-09) are read from ~/shared-site/agv1 (--agv1 to change):
.amr/teach/rev-boiacca-map-01-rev4 and amr_maps/rev-boiacca-map-01/{rev4,tapegraph/g13}.
warp2.json (the rev4 -> rev8 warp) and ctrl.json (its 63 control offsets) are made by dense_fit.py.

Writes ONLY under --out (a staging state dir and maps dir). Never touches /data/amr or AGV-1.

- Frames: AGV-2's g4 is on rev8 already; AGV-1's g13 (rev4) is moved by the polynomial warp (warp2.json).
- base = the vehicle's own graph and teach data; every leg id both graphs have keeps the base geometry.
- import = the other vehicle's legs and stations that base lacks.
- Junction alignment, the point of v2: the two vehicles put a junction's node at different distances
  after the same fork (J-LV: the fork start agrees to 5 mm, the node is 1.36 m after it turning left,
  0.62 m turning right). Where a circuit goes from a base leg into an imported one, the imported
  leg's start is cut (or extended) so that every distance after the fork start is the importing
  vehicle's own; where it goes from an imported leg into a base leg, the imported leg's end is
  cut or extended to the base leg's start. Stations and marks on a cut leg move with it.
- Checks: base routes and trips unchanged; join gaps; distance from fork start to each imported stop
  equal to the teaching vehicle's; every trip of the vehicle's shared mission compiles.
"""

import argparse
import copy
import json
import math
import os
import re
import shutil
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [REPO, os.path.join(REPO, "amr_ws/src/amr_line")]

from agv_core import mission as missions  # noqa: E402
from amr_line import tape_graph as tg  # noqa: E402
from amr_line import tape_graph_store as store  # noqa: E402
from amr_line import tape_merge, trip_route  # noqa: E402
from amr_line import trip as tripmod  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_ID = "rev-boiacca-map-01"
LIVE_STATE, LIVE_MAPS = "/data/amr/state", "/data/amr/maps"
AGV1 = os.path.expanduser("~/shared-site/agv1")
MISSIONS = os.path.join(REPO, "missions")


def jload(p):
    with open(p) as fh:
        return json.load(fh)


def jsave(p, doc):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w") as fh:
        json.dump(doc, fh, indent=1)
        fh.write("\n")


class Ident:
    desc = "none (already rev8)"

    def xy(self, x, y):
        return [round(x, 4), round(y, 4)]

    def pose(self, p):
        return [round(p[0], 4), round(p[1], 4), round(p[2], 4)]


class Warp(Ident):
    def __init__(self, w):
        self.deg, self.kx, self.ky = w["deg"], w["kx"], w["ky"]
        self.desc = f"AGV-1 rev4 -> rev8 polynomial warp, degree {self.deg}"

    def _f(self, x, y):
        cols = [1.0]
        for d in range(1, self.deg + 1):
            for i in range(d + 1):
                cols.append(x ** (d - i) * y ** i)
        return cols

    def xy(self, x, y):
        f = self._f(x, y)
        return [round(x + sum(a * b for a, b in zip(f, self.kx)), 4),
                round(y + sum(a * b for a, b in zip(f, self.ky)), 4)]

    def pose(self, p):
        x, y = self.xy(p[0], p[1])
        x2, y2 = self.xy(p[0] + math.cos(p[2]), p[1] + math.sin(p[2]))
        return [x, y, round(math.atan2(y2 - y, x2 - x), 4)]


def moved_graph(doc, xf, label):
    """A graph document moved by xf: leg points moved, station s re-projected near its old s."""
    doc = copy.deepcopy(doc)
    old_len = {lg["id"]: tg.Polyline(lg["points"]).length for lg in doc["legs"]}
    for lg in doc["legs"]:
        lg["points"] = [xf.xy(*p) for p in lg["points"]]
    lines = {lg["id"]: tg.Polyline(lg["points"]) for lg in doc["legs"]}
    for st in doc["stations"]:
        st["pose"] = xf.pose(st["pose"])
        line = lines[st["leg"]]
        hint = st["s"] * line.length / old_len[st["leg"]]
        s, d = line.project(st["pose"][0], st["pose"][1], hint - 2.0, hint + 2.0, hint=hint)
        st["s"], st["d"] = round(s, 4), round(d, 4)
    return doc


def vehicle_data(which):
    """(graph doc in rev8, teach {marks, stations, areas, anchors, passes_dir}, xf, own mission, label)."""
    if which == "agv2":
        g, _ = store.load(LIVE_MAPS, MAP_ID, 4)
        t = store.teach_dir(LIVE_STATE, MAP_ID, 8)
        pre = t + ".bak-pre-shared-20261209"   # since the switch the live dir holds the merged data
        if os.path.isdir(pre):
            t = pre
        xf, mission, label = Ident(), "site-103-agv2", "AGV-2 g4"
        doc = g.to_dict()
    else:
        doc = jload(os.path.join(AGV1, "amr_maps", MAP_ID, "tapegraph/g13/graph.json"))
        t = os.path.join(AGV1, ".amr/teach", f"{MAP_ID}-rev4")
        xf, mission, label = Warp(jload(os.path.join(HERE, "warp2.json"))), "site-103", "AGV-1 g13"
        doc = moved_graph(doc, xf, label)
    teach = {k: jload(os.path.join(t, f"{k}.json")) for k in ("marks", "stations", "areas", "anchors")}
    teach["dir"] = t
    return doc, teach, xf, mission, label


def along(line, p, at_start):
    """Signed distance of point p along line's tangent from its start (or end)."""
    if at_start:
        (x0, y0), (x1, y1) = line.pts[0], line.pts[min(4, len(line.pts) - 1)]
    else:
        (x1, y1), (x0, y0) = line.pts[-1], line.pts[max(-5, -len(line.pts))]
    n = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / n, (y1 - y0) / n
    bx, by = line.pts[0] if at_start else line.pts[-1]
    return (p[0] - bx) * ux + (p[1] - by) * uy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vehicle", choices=("agv1", "agv2"), required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--agv1", default=None, help="the copied AGV-1 tree (default ~/shared-site/agv1)")
    a = ap.parse_args()
    global AGV1
    if a.agv1:
        AGV1 = os.path.expanduser(a.agv1)
    out = os.path.realpath(os.path.expanduser(a.out))
    if out.startswith("/data/amr"):
        sys.exit("refusing to write under /data/amr")
    other = "agv1" if a.vehicle == "agv2" else "agv2"
    bdoc, bteach, bxf, bmission, blabel = vehicle_data(a.vehicle)
    idoc, iteach, ixf, imission, ilabel = vehicle_data(other)
    shared_name = f"site-103-shared-{a.vehicle}"
    rep = [f"vehicle {a.vehicle}: base {blabel} (move: {bxf.desc}), import {ilabel} (move: {ixf.desc})",
           f"mission {shared_name}"]

    blegs = {lg["id"]: lg for lg in bdoc["legs"]}
    ilegs = {lg["id"]: lg for lg in idoc["legs"]}
    bst = {s["id"] for s in bdoc["stations"]}
    imported = [k for k in ilegs if k not in blegs]
    shared_ids = [k for k in ilegs if k in blegs]

    # Leg pairs the circuits drive, from the shared mission on a provisional union graph
    doc = copy.deepcopy(bdoc)
    doc["legs"] += [copy.deepcopy(ilegs[k]) for k in imported]
    doc["stations"] += [copy.deepcopy(s) for s in idoc["stations"] if s["id"] not in bst]
    m_shared = missions.load_site(shared_name, directory=MISSIONS)
    prov = tg.Graph.from_dict(doc)
    pairs = set()
    for cid, c in m_shared["CIRCUITS"].items():
        r = tg.compile_route(cid, c, prov)
        ids = [seg[1].id for seg in r.segments]
        pairs |= set(zip(ids, ids[1:]))

    blines = {k: tg.Polyline(v["points"]) for k, v in blegs.items()}
    ilines = {k: tg.Polyline(v["points"]) for k, v in ilegs.items()}
    cut_start, cut_end = {}, {}
    for p, n in sorted(pairs):
        if n in imported and p in shared_ids:
            # distance from the fork start of the shared leg p to the base node, minus the import's
            bl, il = blines[p], ilines[p]
            fork_i = il.point(il.length - ilegs[p]["fork_back_m"])
            s_fi = bl.project(fork_i[0], fork_i[1])[0]
            t = (bl.length - s_fi) - ilegs[p]["fork_back_m"]
            cut_start.setdefault(n, []).append((p, t))
        if p in imported and n in shared_ids:
            # where the import's version of n starts, along the base version of n
            d = along(blines[n], ilines[n].pts[0], at_start=True)
            cut_end.setdefault(p, []).append((n, d))

    new_legs = {}
    shift = {}                       # imported leg -> s shift for its stations and marks
    for k in imported:
        lg = copy.deepcopy(ilegs[k])
        line = ilines[k]
        t = 0.0
        for row in cut_start.get(k, []):
            rep.append(f"  start of {k}: after {row[0]} the base node is {row[1]:+.3f} m from the import's")
        ts = {round(r[1], 3) for r in cut_start.get(k, [])}
        if len(ts) > 1:
            rep.append(f"  CONFLICT {k}: different starts from different legs {cut_start[k]}; left as is")
        elif ts:
            t = cut_start[k][0][1]
        pts = [list(q) for q in line.pts]
        if t > 0.005:
            pts = [list(q) for q in line.cut(t, line.length)]
        elif t < -0.005:
            node = blines[cut_start[k][0][0]].pts[-1]
            pts = [list(node)] + pts
        shift[k] = -t if abs(t) > 0.005 else 0.0
        d_end = [r[1] for r in cut_end.get(k, [])]
        for row in cut_end.get(k, []):
            rep.append(f"  end of {k}: {row[0]} (base) starts {row[1]:+.3f} m before the import's start of it")
        if len(set(round(x, 3) for x in d_end)) > 1:
            rep.append(f"  CONFLICT {k}: different ends {cut_end[k]}; left as is")
        elif d_end:
            d = d_end[0]
            nxt = cut_end[k][0][0]
            tmp = tg.Polyline(pts)
            if d > 0.005:
                pts = [list(q) for q in tmp.cut(0, tmp.length - d)]
                lg["fork_back_m"] = max(0.0, lg["fork_back_m"] - d)
            elif d < -0.005:
                pts = pts + [list(blines[nxt].pts[0])]
                lg["fork_back_m"] = lg["fork_back_m"] - d
        lg["points"] = [[round(x, 4), round(y, 4)] for x, y in pts]
        new_legs[k] = lg
        if abs(shift[k]) > 0.005 or d_end:
            what = []
            if abs(shift[k]) > 0.005:
                what.append(f"start {'cut' if shift[k] < 0 else 'extended'} {abs(shift[k]):.3f} m")
            if d_end and abs(d_end[0]) > 0.005:
                what.append(f"end {'cut' if d_end[0] > 0 else 'extended'} {abs(d_end[0]):.3f} m")
            rep.append(f"  -> {k}: {', '.join(what)}, length {line.length:.3f} -> {tg.Polyline(pts).length:.3f} m")

    # Final graph
    doc = copy.deepcopy(bdoc)
    doc["legs"] += [new_legs[k] for k in imported]
    imp_st = []
    for s in idoc["stations"]:
        if s["id"] in bst:
            continue
        s = copy.deepcopy(s)
        if s["leg"] in shift:
            s["s"] = round(s["s"] + shift[s["leg"]], 4)
        doc["stations"].append(s)
        imp_st.append(s["id"])
    doc["mission"] = shared_name
    doc["binding"] = {"map_id": MAP_ID, "map_revision": 8,
                      "map_sha256": store.load(LIVE_MAPS, MAP_ID, 4)[0].binding["map_sha256"]}
    doc["notes"] = list(doc.get("notes") or []) + [
        f"shared site v2 (2026-12-09): {blabel} + {ilabel} legs {imported}, stations {imp_st}; "
        f"junction nodes aligned by fork start"]
    graph = tg.Graph.from_dict(doc)
    rep.append(f"legs: {len(blegs)} base + {len(imported)} imported; stations: {len(bst)} base + {len(imp_st)} imported")

    # Check: distance from each junction's fork start / route start to every imported stop equals the
    # teaching vehicle's own (compile the other vehicle's own circuits on its graph and on this one)
    iown = missions.load_site(imission, directory=MISSIONS)
    igraph = tg.Graph.from_dict(idoc)
    worst = 0.0
    for cid, c in m_shared["CIRCUITS"].items():
        if cid not in iown["CIRCUITS"]:
            continue
        r_own = tg.compile_route(cid, iown["CIRCUITS"][cid], igraph)
        r_new = tg.compile_route(cid, c, graph)
        s_own = {s["id"]: s["S"] for s in r_own.stops}
        s_new = {s["id"]: s["S"] for s in r_new.stops}
        rows = []
        # each stop against the last junction fork before it, on both routes
        for sid in s_own:
            if sid not in s_new or sid in (iown["HOME"], m_shared["HOME"], "ATT"):
                continue
            jo = max((x for x in r_own.nodes if x["S_fork"] <= s_own[sid]), key=lambda x: x["S_fork"])
            jn = [x for x in r_new.nodes if x["id"] == jo["id"] and x["leg_out"] == jo["leg_out"]]
            if not jn:
                continue
            e = (s_new[sid] - jn[0]["S_fork"]) - (s_own[sid] - jo["S_fork"])
            worst = max(worst, abs(e))
            rows.append(f"{sid}:{e:+.3f}")
        rep.append(f"  {cid} stop distance from its last fork start, new minus {ilabel}: " + " ".join(rows))
    rep.append(f"worst imported-stop error from its fork start: {worst:.3f} m")

    # join gaps along the driven pairs (geometry only: a T junction node is direction dependent)
    gaps = []
    for p, n in sorted(pairs):
        if (p in imported) == (n in imported):
            continue
        a_ = graph.legs[p].line.pts[-1]
        b_ = graph.legs[n].line.pts[0]
        gaps.append((math.hypot(a_[0] - b_[0], a_[1] - b_[1]), p, n))
    for g_, p, n in sorted(gaps, reverse=True):
        rep.append(f"  join {p} -> {n}: {g_:.3f} m")

    # base unchanged: every base circuit, and every base trip incl. areas
    bown = missions.load_site(bmission, directory=MISSIONS)
    bgraph = tg.Graph.from_dict(bdoc)
    for cid, c in bown["CIRCUITS"].items():
        r0, r1 = tg.compile_route(cid, c, bgraph), tg.compile_route(cid, m_shared["CIRCUITS"][cid], graph)
        same = r0.stops == r1.stops and abs(r0.length - r1.length) < 1e-9 and \
            [(n["id"], n["S"], n["S_fork"]) for n in r0.nodes] == [(n["id"], n["S"], n["S_fork"]) for n in r1.nodes]
        rep.append(f"base {cid}: identical route on the shared graph: {same} ({r0.length:.2f} m)")

    # teach data
    marks = copy.deepcopy(bteach["marks"])
    for mk in marks.values():
        mk["pose"] = bxf.pose(mk["pose"])
    n = 1 + max(int(k[1:]) for k in marks if k[1:].isdigit())
    renum = {}
    for k in sorted(iteach["marks"], key=lambda m: int(m[1:]) if m[1:].isdigit() else 0):
        mk = copy.deepcopy(iteach["marks"][k])
        if mk.get("role") in bst:
            continue
        mk["pose"] = ixf.pose(mk["pose"])
        mk["label"] = (f"{ilabel.split()[0]} {k} " + mk.get("label", "")).strip()
        if mk.get("leg") in new_legs:
            line = graph.legs[mk["leg"]].line
            hint = mk.get("s", 0.0) + shift.get(mk["leg"], 0.0)
            hit = line.project(mk["pose"][0], mk["pose"][1], hint - 3.0, hint + 3.0, hint=hint)
            if hit:
                mk["s"] = round(hit[0], 3)
        renum[k] = f"M{n}"
        marks[f"M{n}"] = mk
        n += 1
    stations = {}
    for k, s in bteach["stations"].items():
        if k == "HOME-N" and a.vehicle == "agv1":
            continue                      # AGV-1's stale teach-only HOME-N; AGV-2's is the real one
        stations[k] = {**s, "pose": bxf.pose(s["pose"])}
    for k, s in iteach["stations"].items():
        if k in stations or (k == "HOME-N" and other == "agv1"):
            continue
        s = {**s, "pose": ixf.pose(s["pose"])}
        if s.get("mark") in renum:
            s["mark"] = renum[s["mark"]]
        stations[k] = s
    pts_base = [p for lg in bdoc["legs"] for p in lg["points"]]

    def inside(poly, x, y):
        hit = False
        for i in range(len(poly)):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                hit = not hit
        return hit

    areas = {k: {**v, "polygon": [bxf.xy(*p) for p in v["polygon"]]} for k, v in bteach["areas"].items()}
    for k, v in iteach["areas"].items():
        poly = [ixf.xy(*p) for p in v["polygon"]]
        crossing = sum(1 for p in pts_base if inside(poly, *p))
        if k in areas or crossing:
            rep.append(f"area {k} ({v.get('kind', 'high')}) NOT added: "
                       + ("has one of that name" if k in areas else f"{crossing} of its own tape points inside"))
            continue
        areas[k] = {**v, "polygon": poly}
        rep.append(f"area {k} ({v.get('kind', 'high')}) added")
    anchors = {k: bxf.xy(*p) for k, p in bteach["anchors"].items()}
    for k, p in iteach["anchors"].items():
        anchors.setdefault(k, ixf.xy(*p))

    # write staging
    if os.path.exists(out):
        shutil.rmtree(out)
    st_dir, mp_dir = os.path.join(out, "state"), os.path.join(out, "maps")
    tdir = store.teach_dir(st_dir, MAP_ID, 8)
    os.makedirs(tdir)
    for name, d in (("marks", marks), ("stations", stations), ("areas", areas), ("anchors", anchors)):
        jsave(os.path.join(tdir, f"{name}.json"), d)
    if a.vehicle == "agv2":
        shutil.copytree(os.path.join(store.teach_dir(LIVE_STATE, MAP_ID, 8), "passes"), os.path.join(tdir, "passes"))
    root = store.graph_root(mp_dir, MAP_ID)
    os.makedirs(root)
    last = 4 if a.vehicle == "agv2" else 13
    os.makedirs(os.path.join(root, f"g{last}"))     # numbering placeholder: the next is the vehicle's next
    nrev = store.publish(mp_dir, graph, summary=f"shared site v2: {blabel} + {ilabel}, nodes aligned")
    os.rmdir(os.path.join(root, f"g{last}"))
    graph, _ = store.load(mp_dir, MAP_ID, nrev)
    if a.vehicle == "agv1":
        shutil.copytree(os.path.join(LIVE_MAPS, MAP_ID, "rev8"), os.path.join(mp_dir, MAP_ID, "rev8"))
    rep.append(f"staged g{nrev} + teach dir under {out}")

    # every trip of the shared mission; and the base trips identical incl. areas
    sareas = store.load_areas(st_dir, MAP_ID, 8)
    bad = tape_merge.check_trips(graph, m_shared, sareas)
    n_all = sum(len(g["machines"]) for g in m_shared["GROUPS"].values())
    rep.append(f"{shared_name}: {n_all - len(bad)}/{n_all} machine trips compile"
               + "".join(f"\n    {mc}: {why}" for mc, why in bad))
    norm = lambda x: re.sub(r'"ident": "[^"]*"', "", json.dumps(
        x, default=lambda o: getattr(o, "__dict__", str(o)), sort_keys=True))
    own_cut = missions.only_groups(m_shared, list(bown["GROUPS"]))
    full_base_areas = {k: {"polygon": [tuple(p) for p in v["polygon"]], "kind": v.get("kind", "high")}
                       for k, v in areas.items() if k in bteach["areas"]}
    diff = 0
    for gname, row in bown["GROUPS"].items():
        for mc in row["machines"]:
            x = trip_route.compile_trip(tripmod.Trip(bown, gname, [mc]), bown, bgraph, areas=full_base_areas)
            y = trip_route.compile_trip(tripmod.Trip(own_cut, gname, [mc]), own_cut, graph, areas=sareas)
            diff += norm(x) != norm(y)
    rep.append(f"base trips identical on the shared graph with the shared areas: "
               f"{sum(len(g['machines']) for g in bown['GROUPS'].values()) - diff} of "
               f"{sum(len(g['machines']) for g in bown['GROUPS'].values())}")
    print("\n".join(rep))
    with open(os.path.join(out, "REPORT.txt"), "w") as fh:
        fh.write("\n".join(rep) + "\n")


if __name__ == "__main__":
    main()
