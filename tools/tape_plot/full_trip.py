"""The whole trip's tape readings, start to stop, as one PNG. Reads one log, line by line.
usage: python3 tools/tape_plot/full_trip.py RUN.jsonl.gz OUT.png      (only while the AGV is not on a trip)"""
import gzip, html, json, math, os, shutil, subprocess, sys, time

R_WHEEL = 0.09
P, EV, nodes, stops, head = [], [], [], [], {}
try:
    with gzip.open(sys.argv[1], "rt") as f:
        for l in f:
            x = json.loads(l); k = x["k"]
            if k == "tick" and x["S"] is not None:
                P.append((x["S"], x["tracks"] or [], x["followed"], ((x["wl"] or 0) + (x["wr"] or 0)) / 2 * R_WHEEL, x["t"], x["job"], x["kink"]))
            elif k == "event": EV.append((x["t"], x["code"], x["text"]))
            elif k == "route": nodes, stops = x["nodes"], x["stops"]
            elif k == "head": head = x
except (EOFError, ValueError): pass                      # a log cut short gives what it has
Smin, Smax = min(p[0] for p in P), max(p[0] for p in P)
att = next((s["S"] for s in stops if s["id"] == "ATT"), None)
cut = att if att and Smin + 3 < att < Smax - 3 else (Smin + Smax) / 2
VM = max(.5, math.ceil(max(p[3] for p in P) * 4) / 4)      # speed axis, whole 0.25 steps
rows = [(Smin - .3, cut + .3), (cut - .3, Smax + .4)]
W, L, Rm, HT, HS, GAP = 1800, 74, 24, 330, 96, 42
ROW = 58 + HT + GAP + HS + 48; TOP = 150; H = TOP + 2 * ROW + 8
def S_at(t): return min(P, key=lambda p: abs(p[4] - t))[0]
marks = [(S_at(t), "pivot " + ("right" if " cw " in s else "left") + s.split("pivoted")[1].split(",")[0].replace(" ccw", "").replace(" cw", "")) for t, c, s in EV if "kink: pivoted" in s]
marks += [(S_at(t), "switched to MANUAL") for t, c, s in EV if "selector left AUTO during" in s]
o = []; T = lambda x, y, s, a="start", c="", st="": o.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{a}" class="{c}" style="{st}">{html.escape(str(s))}</text>')
line = lambda x1, y1, x2, y2, c, w=1, d="": o.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{c}" stroke-width="{w}" stroke-dasharray="{d}"/>')
rect = lambda x, y, w, h, c, s="none": o.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{c}" stroke="{s}"/>')
rect(0, 0, W, H, "#eff1f5"); rect(0, 0, W, 84, "#fff"); rect(0, 84, W, 9, "#a32218")
T(24, 42, "AGV-2 tape reading, whole trip", c="h"); T(24, 70, f"{head.get('label','')}   |   {time.strftime('%d %b %Y %H:%M', time.localtime(head['wall']))}   |   from {Smin:.2f} m to {Smax:.2f} m, {P[-1][4]-P[0][4]:.0f} s", c="m")
x = 24
for c, s, kind in (("#1b3a5c", "tape the AGV followed", "l"), ("#d08a00", "other tape seen", "d"), ("#f0b8b1", "no tape seen", "r"), ("#e8eff8", "branch or merge", "r")):
    if kind == "l": line(x, 120, x + 26, 120, c, 3)
    elif kind == "d": o.append(f'<circle cx="{x+13}" cy="120" r="5" fill="{c}"/>')
    else: rect(x + 4, 112, 20, 16, c, "#688ab0" if s[0] == "b" else "none")
    T(x + 34, 125, s, c="m"); x += 60 + 9.2 * len(s)
for i, (a, b) in enumerate(rows):
    y0 = TOP + i * ROW; yt = y0 + 58; ys = yt + HT + GAP
    X = lambda S: L + (S - a) / (b - a) * (W - L - Rm)
    Y = lambda mm: yt + (max(-130, min(130, mm)) + 130) / 260 * HT        # left (negative) is up
    V = lambda v: ys + HS - max(0, min(VM, v)) / VM * HS
    rect(L, yt, W - L - Rm, HT, "#fff", "#666e7f"); rect(L, ys, W - L - Rm, HS, "#fff", "#666e7f")
    for n in nodes:
        lo, hi = n.get("S_fork") or n["S"], n["S"]
        if a < hi < b and lo > a: rect(X(lo), yt, max(3, X(hi) - X(lo)), HT, "#e8eff8", "#688ab0")
    for S in range(math.ceil(a), int(b) + 1): line(X(S), yt, X(S), yt + HT, "#dde2eb"); line(X(S), ys, X(S), ys + HS, "#dde2eb"); T(X(S), ys + HS + 18, f"{S} m", "middle")
    for mm in (-100, -50, 0, 50, 100): line(L, Y(mm), W - Rm, Y(mm), "#8792a2" if mm == 0 else "#dde2eb"); T(L - 8, Y(mm) + 5, f"{mm:+d}" if mm else "0", "end")
    T(L + 6, yt + 18, "AGV's left"); T(L + 6, yt + HT - 8, "AGV's right, mm")
    for v in [q * .25 for q in range(round(VM * 4) + 1)]:
        line(L, V(v), W - Rm, V(v), "#dde2eb")
        if v * 2 % 1 == 0: T(L - 8, V(v) + 5, f"{v:g}", "end")
    T(L, ys - 8, "speed, m/s")
    path, sp, dots, pen, prev = "", "", [], False, None
    for S, tr, f, v, t, job, kink in P:
        if not a <= S <= b: pen = False; continue
        if tr and (f is None or min(abs(q - f) for q in tr) > 5): f = tr[0] if len(tr) == 1 else None    # not following: the value is old
        if not tr: rect(X(S) - 1, yt, 2, HT, "#f0b8b1"); pen = False
        elif f is None: pen = False; dots += [f'<circle cx="{X(S):.1f}" cy="{Y(q):.1f}" r="2.6"/>' for q in tr]
        else:
            path += ("L" if pen and prev is not None and abs(f - prev) < 70 else "M") + f"{X(S):.1f} {Y(f):.1f}"; pen, prev = True, f
            dots += [f'<circle cx="{X(S):.1f}" cy="{Y(q):.1f}" r="2.6"/>' for q in tr if abs(q - f) > 1.5]
        sp += ("L" if sp else "M") + f"{X(S):.1f} {V(v):.1f}"
    o.append(f'<g fill="#d08a00">{"".join(dots)}</g><path d="{path}" fill="none" stroke="#1b3a5c" stroke-width="2.4"/><path d="{sp}" fill="none" stroke="#2f5f94" stroke-width="1.8"/>')
    lab = [(X(n["S"]) - 4, n["id"], "b") for n in nodes if a < n["S"] < b] + [(X(s["S"]), s["id"], "b") for s in stops if a < s["S"] < b] + [(X(S), s, "s") for S, s in marks if a < S < b]
    if i: lab.append((X(P[-1][0]), "last reading", "s"))
    last = [-999, -999]
    for px, s, c in sorted(lab):
        w = 9.2 * len(s) + 14; k = 0 if px - w / 2 > last[0] else 1; last[k] = px + w / 2
        line(px, y0 + (32 if k == 0 else 50), px, yt + HT, "#a32218" if c == "s" else "#3d4553", 1.2, "4 4")
        T(min(max(px, w / 2 + 4), W - w / 2), y0 + (28 if k == 0 else 48), s, "middle", c)
css = "text{font:15px 'IBM Plex Mono',monospace;fill:#3d4553}.h{font:700 32px Archivo,sans-serif;fill:#14171d}.m{font-size:16px}.b{font-weight:700;fill:#14171d;font-size:16px}.s{fill:#a32218;font-weight:600}"
page = f'<!DOCTYPE html><meta charset="utf-8"><link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Archivo:wght@700&family=IBM+Plex+Mono:wght@400;600;700&display=swap"><style>body{{margin:0}}svg{{display:block}}{css}</style><svg width="{W}" height="{H}" xmlns="http://www.w3.org/2000/svg">{"".join(o)}</svg>'
C = os.path.expanduser("~/snap/chromium/common/tape_plot"); os.makedirs(C, exist_ok=True)       # snap chromium may write here
open(C + "/p.html", "w").write(page)
subprocess.run(["nice", "-n", "19", "chromium", "--headless", "--disable-gpu", "--hide-scrollbars", f"--window-size={W},{H}", "--force-device-scale-factor=2", "--virtual-time-budget=4000", f"--screenshot={C}/p.png", f"file://{C}/p.html"], capture_output=True, timeout=60, check=True)
shutil.move(C + "/p.png", sys.argv[2]); shutil.rmtree(C)
print(f"{len(P)} readings, S {Smin:.2f} to {Smax:.2f} m, no tape in {sum(not p[1] for p in P)}; marks {[(round(a,2),b) for a,b in marks]}")
