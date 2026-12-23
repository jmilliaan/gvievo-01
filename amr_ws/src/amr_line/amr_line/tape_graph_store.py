"""Tape graph files (tracked plan 3, section 2.2). Filesystem only; no ROS.

    <maps_dir>/<map_id>/tapegraph/g<N>/graph.json      a published graph, never rewritten
                                       manifest.json   sha256 of graph.json, binding, summary
    <maps_dir>/<map_id>/tapegraph/.lock               writer lock (flock)
    <state_dir>/teach/<map_id>-rev<R>/passes/*.json    recorded passes (the teach workspace)
                                      stations.json    taught station poses
    <state_dir>/line_graph.json                        the ACTIVE pointer: map, revision, graph

Published like a map revision (amr_mission.map_bundle): staged in a unique directory,
fsynced, renamed under the lock, refused if g<N> exists. The teach workspace is the
mutable part: passes and stations are added and deleted there, and a graph is BUILT from
it and published as the next g<N>. The pointer is read once when the LINE layer starts.
"""

import json
import os
import re
import tempfile

from agv_core import fsio, fsutil

from amr_line import tape_graph as tg

GRAPH_DIR = "tapegraph"
REV_RE = re.compile(r"^g(\d+)$")
POINTER = "line_graph.json"
# Speed area kinds, slowest first (trip_route.area_ranges: where areas overlap the slower wins).
AREA_KINDS = ("plus", "high")
# Below the cruise, bends included (2026-12-22, the S-bend before J-N): its own list, because a speed area
# is cut out of every curve (trip_route.curved) and this one is for them.
SLOW_KINDS = ("slow",)
# Traffic zones drawn in the same file (contract v1.6 section 13): never a speed area.
ZONE_KINDS = ("release",)


class StoreError(RuntimeError):
    pass


def _plain(name, what):
    if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_.-]+", name) or name.startswith("."):
        raise StoreError(f"not a {what}: {name!r}")
    return name


def graph_root(maps_dir, map_id):
    return os.path.join(maps_dir, _plain(map_id, "map id"), GRAPH_DIR)


def list_revisions(maps_dir, map_id):
    try:
        names = os.listdir(graph_root(maps_dir, map_id))
    except OSError:
        return []
    return sorted(int(m.group(1)) for m in map(REV_RE.match, names) if m)


def publish(maps_dir, graph, summary=""):
    """Write `graph` as the next g<N> of its map. Returns N."""
    map_id = graph.binding["map_id"]
    root = graph_root(maps_dir, map_id)
    with fsio.writer_lock(root):
        revs = list_revisions(maps_dir, map_id)
        n = (revs[-1] + 1) if revs else 1
        graph.revision = n
        dest = os.path.join(root, f"g{n}")
        if os.path.lexists(dest):
            raise StoreError(f"graph revision already exists: {dest}")
        stage = tempfile.mkdtemp(prefix=f".staging-g{n}-", dir=root)
        try:
            gpath = os.path.join(stage, "graph.json")
            with open(gpath, "w") as fh:
                json.dump(graph.to_dict(), fh, indent=1)
            manifest = {"graph_revision": n, "sha256": fsio.sha256_file(gpath), **graph.binding,
                        "mission": graph.mission, "legs": sorted(graph.legs),
                        "stations": sorted(graph.stations), "summary": summary}
            with open(os.path.join(stage, "manifest.json"), "w") as fh:
                json.dump(manifest, fh, indent=1)
            fsio.publish_dir(stage, dest)
        except BaseException:
            if os.path.isdir(stage):
                for name in os.listdir(stage):
                    os.unlink(os.path.join(stage, name))
                os.rmdir(stage)
            raise
    return n


def load(maps_dir, map_id, revision):
    """g<N> -> Graph, its file hash verified against the manifest."""
    d = os.path.join(graph_root(maps_dir, map_id), f"g{int(revision)}")
    try:
        with open(os.path.join(d, "manifest.json")) as fh:
            manifest = json.load(fh)
        gpath = os.path.join(d, "graph.json")
        sha = fsio.sha256_file(gpath)
        with open(gpath) as fh:
            doc = json.load(fh)
    except (OSError, ValueError) as e:
        raise StoreError(f"graph {map_id} g{revision}: {e}") from None
    if sha != manifest.get("sha256"):
        raise StoreError(f"graph {map_id} g{revision}: graph.json does not match its manifest hash")
    g = tg.Graph.from_dict(doc)
    if g.revision != int(revision) or g.binding["map_id"] != map_id:
        raise StoreError(f"graph {map_id} g{revision}: the file says {g.binding['map_id']} g{g.revision}")
    return g, sha


# -- the active pointer --------------------------------------------------------------

def _atomic_json(path, doc):
    fsutil.atomic_write_json(path, doc, indent=1, mkstemp=True)


def read_active(state_dir):
    """{"map_id", "map_revision", "graph_revision" (int | None), "sha256"} or None."""
    try:
        with open(os.path.join(state_dir, POINTER)) as fh:
            doc = json.load(fh)
    except (OSError, ValueError):
        return None
    if not isinstance(doc, dict) or not {"map_id", "map_revision", "graph_revision"} <= set(doc):
        return None
    return doc


def write_active(state_dir, map_id, map_revision, graph_revision=None, sha256=""):
    """Select the map (and graph) the LINE layer localises on at its next start. A map
    with no graph yet (graph_revision None) is the teaching state."""
    _atomic_json(os.path.join(state_dir, POINTER),
                 {"map_id": _plain(map_id, "map id"), "map_revision": int(map_revision),
                  "graph_revision": None if graph_revision is None else int(graph_revision),
                  "sha256": sha256})


# -- the teach workspace -------------------------------------------------------------

def teach_dir(state_dir, map_id, map_revision):
    return os.path.join(state_dir, "teach", f"{_plain(map_id, 'map id')}-rev{int(map_revision)}")


def save_pass(state_dir, map_id, map_revision, rec):
    d = os.path.join(teach_dir(state_dir, map_id, map_revision), "passes")
    name = f"{_plain(rec['circuit'], 'circuit')}-{rec['started'].replace(':', '')}.json"
    _atomic_json(os.path.join(d, _plain(name, "pass name")), rec)
    return name[:-5]


def list_passes(state_dir, map_id, map_revision):
    d = os.path.join(teach_dir(state_dir, map_id, map_revision), "passes")
    try:
        return sorted(f[:-5] for f in os.listdir(d) if f.endswith(".json"))
    except OSError:
        return []


def load_passes(state_dir, map_id, map_revision):
    d = os.path.join(teach_dir(state_dir, map_id, map_revision), "passes")
    out = []
    for name in list_passes(state_dir, map_id, map_revision):
        with open(os.path.join(d, f"{name}.json")) as fh:
            out.append(json.load(fh))
    return out


def delete_pass(state_dir, map_id, map_revision, name):
    path = os.path.join(teach_dir(state_dir, map_id, map_revision), "passes", f"{_plain(name, 'pass')}.json")
    try:
        os.unlink(path)
        return True
    except FileNotFoundError:
        return False


def load_anchors(state_dir, map_id, map_revision):
    """{junction id: [x, y]} on this map revision: where each junction's MLS fork episode
    ends, for matching passes by position (tape_teach.ANCHOR_R_M). {} when none."""
    try:
        with open(os.path.join(teach_dir(state_dir, map_id, map_revision), "anchors.json")) as fh:
            doc = json.load(fh)
        return {str(k): (float(v[0]), float(v[1])) for k, v in doc.items()}
    except (OSError, ValueError, TypeError, IndexError):
        return {}


def save_anchors(state_dir, map_id, map_revision, anchors):
    _atomic_json(os.path.join(teach_dir(state_dir, map_id, map_revision), "anchors.json"),
                 {k: [round(float(x), 3), round(float(y), 3)] for k, (x, y) in anchors.items()})


def load_marks(state_dir, map_id, map_revision):
    """{mark id: record} - positions marked from the moving vehicle (2026-10-24); their role
    (station, zone edge, ...) is given later."""
    try:
        with open(os.path.join(teach_dir(state_dir, map_id, map_revision), "marks.json")) as fh:
            doc = json.load(fh)
        return doc if isinstance(doc, dict) else {}
    except (OSError, ValueError):
        return {}


def save_marks(state_dir, map_id, map_revision, marks):
    _atomic_json(os.path.join(teach_dir(state_dir, map_id, map_revision), "marks.json"), marks)


def load_stations(state_dir, map_id, map_revision):
    try:
        with open(os.path.join(teach_dir(state_dir, map_id, map_revision), "stations.json")) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def save_station(state_dir, map_id, map_revision, record):
    """record: {"id", "pose": [x, y, yaw], "taught", "samples"}; replaces that station."""
    st = load_stations(state_dir, map_id, map_revision)
    st[record["id"]] = record
    _atomic_json(os.path.join(teach_dir(state_dir, map_id, map_revision), "stations.json"), st)


def save_stations(state_dir, map_id, map_revision, stations):
    """The whole station table ({id: record}): mark_role replaces and removes entries."""
    _atomic_json(os.path.join(teach_dir(state_dir, map_id, map_revision), "stations.json"), stations)


def load_areas(state_dir, map_id, map_revision):
    """{area id: {"polygon": [[x, y], ...], "kind": "high"|"plus"}} - speed areas drawn on this map
    revision (tracked plan 4, 2026-10-25; the /tape-areas page writes them). kind "plus" is NORMAL+
    (2026-11-11); a missing kind is "high"; an unknown kind is skipped (no area: NORMAL). {} when none."""
    try:
        with open(os.path.join(teach_dir(state_dir, map_id, map_revision), "areas.json")) as fh:
            doc = json.load(fh)
    except (OSError, ValueError):
        return {}
    if not isinstance(doc, dict):
        return {}
    out = {}
    for k, v in doc.items():
        try:
            poly = [(float(p[0]), float(p[1])) for p in v["polygon"]]
        except (KeyError, TypeError, ValueError, IndexError):
            continue
        kind = v.get("kind", "high")
        if len(poly) >= 3 and kind in AREA_KINDS:
            out[str(k)] = {"polygon": poly, "kind": kind}
    return out


def load_slow(state_dir, map_id, map_revision):
    """{area id: polygon} - the slow areas (kind "slow") of this map revision, {} when none."""
    return _polygons(state_dir, map_id, map_revision, SLOW_KINDS)


def load_zones(state_dir, map_id, map_revision):
    """{zone id: polygon [(x, y), ...]} - the RELEASE zones (kind "release") drawn in areas.json on this
    map revision (contract v1.6 section 13: the polygon lives on each AGV's own map). {} when none, when
    the file is missing or unreadable: the job then refuses station orders (ZONES_MISSING), so a
    missing zone fails closed."""
    return _polygons(state_dir, map_id, map_revision, ZONE_KINDS)


def _polygons(state_dir, map_id, map_revision, kinds):
    """{id: polygon} of the areas.json entries of these kinds; a broken entry is skipped."""
    try:
        with open(os.path.join(teach_dir(state_dir, map_id, map_revision), "areas.json")) as fh:
            doc = json.load(fh)
    except (OSError, ValueError):
        return {}
    if not isinstance(doc, dict):
        return {}
    out = {}
    for k, v in doc.items():
        try:
            poly = [(float(p[0]), float(p[1])) for p in v["polygon"]]
        except (KeyError, TypeError, ValueError, IndexError):
            continue
        if len(poly) >= 3 and v.get("kind") in kinds:
            out[str(k)] = poly
    return out


def save_areas(state_dir, map_id, map_revision, areas):
    _atomic_json(os.path.join(teach_dir(state_dir, map_id, map_revision), "areas.json"),
                 {k: {"polygon": [[round(float(x), 3), round(float(y), 3)] for x, y in v["polygon"]],
                      "kind": v.get("kind", "high")} for k, v in areas.items()})
