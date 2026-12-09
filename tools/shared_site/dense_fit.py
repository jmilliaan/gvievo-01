"""Map fit for the shared site (2026-12-09): grid correlation of AGV-1 rev4 against AGV-2 rev8.

local_fit4.py: offsets at 13 named points + one rigid fit (it showed one rotation is not enough).
dense_fit.py: python3 dense_fit.py local_fit4.py ctrl.json - offsets every ~10 m along g13; warp2.json
is the degree-2 polynomial fitted to them (see the shared-site memory / commit message).
"""
import json, numpy as np, sys
exec(open(sys.argv[1]).read().split("pts={")[0])   # loaders + fit() from local_fit4
g=json.load(open('/home/gvipc-evo-01/shared-site/agv1/amr_maps/rev-boiacca-map-01/tapegraph/g13/graph.json'))
ctrl=[]
for lg in g['legs']:
    pts=lg['points']
    for p in pts[::200]+[pts[-1]]:   # ~every 10 m
        ctrl.append((lg['id'],p[0],p[1]))
out=[]
for k,x,y in ctrl:
    r=fit(x,y,half=6.0,search=1.0)
    if r is None: continue
    (sc,dx,dy,dt),n=r
    out.append([x,y,dx,dy,sc/n])
    print(f'{k:28s} ({x:7.2f},{y:7.2f}) dx={dx:+.2f} dy={dy:+.2f} match={sc/n:.2f}', flush=True)
json.dump(out,open(sys.argv[2],'w'))
