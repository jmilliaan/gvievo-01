"""Tape readings through J-N, J-S and J-MR as one HTML page. Reads logs only.
usage: python3 tools/tape_plot/tape_plot.py RUN.jsonl.gz OUT.html
It loads three whole trips (a few hundred MB): run it only while the AGV is not on a trip.
The two reference trips (21 Dec 14:56 and 15:33) are read from ~/trip-log-evidence."""
import glob, html, json, os, sys, time, zlib
E = os.path.expanduser("~/trip-log-evidence/")
LO, HI = 26.0, 31.0

def rows(p):                                   # also reads a log that is still open or was cut short
    d, out = zlib.decompressobj(31), b""
    try: out = d.decompress(open(p, "rb").read())
    except zlib.error: pass
    r = []
    for l in out.split(b"\n"):
        try: r.append(json.loads(l))
        except ValueError: pass
    return r

def load(p):
    r = rows(p)
    route = [x for x in r if x["k"] == "route"]
    T, off, blind = [], None, 0
    for x in r:
        if x["k"] != "tick": continue
        S = x.get("S")
        if S is not None: off = S - x["travel"]
        elif off is not None: S = x["travel"] + off; blind += 1
        if S is not None: T.append((S, x))
    end = [x for x in r if x["k"] == "end"]
    pts = [[round(S, 3), x["tracks"] or [], x["followed"] if x["tracks"] else None, x["job"], round(x["t"], 2)] for S, x in T if LO <= S <= HI]
    return dict(r=r, T=T, pts=pts, head=r[0], route=route[0] if route else None, end=end[-1] if end else None, blind=blind)

def verdict(d):
    """From the tape only: the tape we LEAVE at J-S goes right (+) if we turned left, left (-) if we did not."""
    w = [t for S, t, *_ in d["pts"] if 28.28 <= S <= 28.62]
    if not w: return "NOT REACHED", None, []
    R = [max(t) for t in w if len(t) > 1 and max(t) >= 60]
    L = [min(t) for t in w if len(t) > 1 and min(t) <= -60]
    why = [f"At J-S the tape being left behind moved out to the {'RIGHT, to +%d mm' % max(R) if len(R) >= len(L) and R else 'LEFT, to %d mm' % min(L) if L else 'side by less than 60 mm'}."]
    v = "LEFT" if len(R) >= 3 and len(R) > 2 * len(L) else "NOT LEFT" if len(L) >= 3 and len(L) > 2 * len(R) else "UNCLEAR"
    if d["T"][-1][0] >= 29.75:
        m = [t for S, t, *_ in d["pts"] if 29.45 <= S <= 29.8]
        c = sum(1 for t in m if len(t) > 1 and max(t) - min(t) >= 40)
        why.append(f"At J-MR a second tape {'came in from the right, as it does only on the STU side' if c >= 3 else 'did not appear, so this is not the STU side'}.")
    return v, max(R) if v == "LEFT" else min(L) if v == "NOT LEFT" else None, why

def ghost(d):                                  # one tape read as two, on plain tape only
    w = [x["tracks"] for S, x in d["T"] if (9.5 <= S <= 21.5 or 25.5 <= S <= 27.3) and x["job"] == "RUNNING" and x["tracks"]]
    return sum(1 for t in w if len(t) > 1 and min(b - a for a, b in zip(t, t[1:])) <= 26), len(w)

if __name__ == "__main__":
    run = load(sys.argv[1]); good = load(glob.glob(E + "20261221-145614*")[0]); other = load(glob.glob(E + "20261221-153308*")[0])
    v, _, why = verdict(run); g, n = ghost(run); S1, last = run["T"][-1]
    ev = [x for x in run["r"] if x["k"] == "event"]
    t0 = next((x["t"] for x in run["r"] if x["k"] == "tick"), 0)
    print("verdict:", v, "|", " ".join(why)); print(f"double reading on plain tape: {g}/{n}")
    print("last tick S %.3f job %s tracks %s followed %s" % (S1, last["job"], last["tracks"], last["followed"]), "| end:", run["end"], "| ticks placed by wheel travel:", run["blind"])
    for f in run["r"]:
        if f["k"] == "fork" and LO <= f["S"] <= HI: print({k: f[k] for k in ("id", "order", "verdict", "kept", "other", "single", "S")})
    for x in ev[-8:]: print(round(x["t"] - t0, 1), x["code"], x["text"][:200])
    nodes = [[m["id"], round(m["S_fork"], 2), round(m["S"], 2)] for m in good["route"]["nodes"] if LO < m["S"] < HI]
    esc = lambda s: html.escape(str(s))
    tone = {"LEFT": "ok", "NOT LEFT": "stop"}.get(v, "amber")
    title = {"LEFT": "AGV-2 took the left branch", "NOT LEFT": "AGV-2 did not take the left branch", "NOT REACHED": "Stopped before J-S", "UNCLEAR": "The branch is unclear from the tape"}[v]
    forks = "".join(f"<tr><td>{esc(f['id'])}</td><td>{f['S']:.2f}</td><td>{esc(f['order'])}</td><td>{esc(f['verdict'])}</td><td>{f['kept']} / {f['other']}</td></tr>" for f in run["r"] if f["k"] == "fork" and 27 <= f["S"] <= HI) or "<tr><td colspan=5>No branch recorded in this part</td></tr>"
    evs = "".join(f"<tr><td>{x['t']-t0:.1f} s</td><td>{esc(x['text'])}</td></tr>" for x in ev[-6:])
    tab, seen = "", -1
    for S, t, f, job, tt in run["pts"]:
        if S - seen >= .05: seen = S; tab += f"<tr><td>{S:.2f}</td><td>{' , '.join('%+d' % a for a in t) or 'none'}</td><td>{'' if f is None else '%+d' % f}</td><td>{esc(job)}</td></tr>"
    data = json.dumps(dict(nodes=nodes, lo=LO, hi=HI, panels=[
        dict(name="This run", sub=time.strftime("%d %b %H:%M", time.localtime(run["head"]["wall"])), pts=run["pts"], stop=S1 if LO <= S1 <= HI else None),
        dict(name="Known good: left at J-S", sub="21 Dec 14:56, STU7 + STU8", pts=good["pts"], stop=None),
        dict(name="Other way: on to X2", sub="21 Dec 15:33, ROW3 trip", pts=other["pts"], stop=None)]), separators=(",", ":")).replace("</", "<\\/")
    page = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "page.html")).read()
    for k, x in dict(TITLE=esc(title), TONE=tone, LABEL=esc(run["head"]["label"]), WHEN=time.strftime("%d %b %Y %H:%M:%S", time.localtime(run["head"]["wall"])), WHY=esc(" ".join(why)) or "The run ended before the branch.",
                     GHOST=f"{100*g/n:.1f} %" if n else "no data", GN=f"{g} of {n} readings", STOP=f"{S1:.2f} m", STOPT=esc(", ".join("%+d mm" % a for a in last["tracks"] or []) or "no tape"), FORKS=forks, EVS=evs, TAB=tab, DATA=data).items():
        page = page.replace("{{" + k + "}}", x)
    open(sys.argv[2], "w").write(page)
