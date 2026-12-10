"""Stage AGV-2's g6: g5 with the BTU8 kink in J-LV:left>J-R3E straightened, + the STR-TO-ATT NORMAL+ area. --live writes."""
import sys, json, math, copy, shutil, time, os
R=os.path.expanduser('~/agv_can'); sys.path[:0]=[R,R+'/amr_ws/src/amr_line']
os.environ.setdefault('AGV_PROFILE','agv-02')
from agv_core import mission as missions
from amr_line import tape_graph as tg, tape_graph_store as store, trip_route, trip as tripmod
MID='rev-boiacca-map-01'; ST,MP='/data/amr/state','/data/amr/maps'
LEG,A,B='J-LV:left>J-R3E',22.8,25.0
g5,_=store.load(MP,MID,5); d5=g5.to_dict(); doc=copy.deepcopy(d5)
lg=next(l for l in doc['legs'] if l['id']==LEG); P=lg['points']
s=[0.0]
for a,b in zip(P,P[1:]): s.append(s[-1]+math.dist(a,b))
i=min(k for k in range(len(s)) if s[k]>=A); j=max(k for k in range(len(s)) if s[k]<=B)
mv=0
for k in range(i+1,j):
    f=(s[k]-s[i])/(s[j]-s[i]); n=[round(P[i][c]+f*(P[j][c]-P[i][c]),4) for c in (0,1)]
    mv=max(mv,math.dist(n,P[k])); P[k]=n
new=tg.Polyline(P).length; dl=new-s[-1]
for st in doc['stations']:
    if st['leg']==LEG and st['s']>s[j]: st['s']=round(st['s']+dl,4)
doc['notes'].append('g6 (2026-12-10): J-LV:left>J-R3E straightened over s 22.8-25.0, a false curve by R3-1 (BTU8)')
g6=tg.Graph.from_dict(doc)
print('max point move %.4f m, leg length change %.4f m'%(mv,dl))
m=missions.load_site('site-103-shared-agv2',directory=R+'/missions'); m=missions.only_groups(m,['ROW3','STU'])
ar=store.load_areas(ST,MID,8)
src=json.load(open(os.path.expanduser('~/shared-site/build-agv1/state/teach/rev-boiacca-map-01-rev8/areas.json')))['STR-TO-ATT']
W=[[-3.5,-2.31],[-3.5,-3.37]]
src['polygon']=W+[p for p in src['polygon'] if p[0]>0]
print('polygon',src['polygon'])
new_ar={**ar,'STR-TO-ATT':{'polygon':src['polygon'],'kind':'plus'}}
rel=store.load_zones(ST,MID,8) if hasattr(store,'load_zones') else None
def comp(g,a,gr,mc):
    return trip_route.compile_trip(tripmod.Trip(m,gr,mc),m,g,areas=a,release=rel)
z=lambda r:[(round(a,2),round(b,2),i,k) for a,b,i,k in r.zones]
shown=set()
for gr,row in m['GROUPS'].items():
    ms=list(row['machines'])
    for mcs in [[x] for x in ms]+[ms[-3:-1]]:
        mc='+'.join(mcs)
        o,n=comp(g5,ar,gr,mcs),comp(g6,new_ar,gr,mcs)
        assert o.release_zones and len(o.release_zones)==len(n.release_zones) and all(abs(x[k]-y[k])<0.002 for x,y in zip(o.release_zones,n.release_zones) for k in ('S_in','S_out') if k in x)
        assert [x['id'] for x in o.stops]==[x['id'] for x in n.stops]
        assert len(o.nodes)==len(n.nodes) and [x['id'] for x in o.nodes]==[x['id'] for x in n.nodes]
        ds=max(abs(x['S']-y['S']) for x,y in zip(o.stops,n.stops)); dn=max(abs(x['S_fork']-y['S_fork']) for x,y in zip(o.nodes,n.nodes))
        print(gr,mc,'max stop shift %.4f fork shift %.4f'%(ds,dn))
        if gr not in shown:
            shown.add(gr); print(' before',z(o)); print(' after ',z(n)); print(' stops',[(x['id'],round(x['S'],2)) for x in n.stops])
from amr_line import tape_merge
full=missions.load_site('site-103-shared-agv2',directory=R+'/missions')
bad=tape_merge.check_trips(g6,full,new_ar); print('38-machine compile failures:',bad); assert not bad
if '--live' in sys.argv:
    td=store.teach_dir(ST,MID,8); bk=td+'.bak-pre-g6-20261210'; os.makedirs(bk)
    shutil.copy2(td+'/areas.json',bk); shutil.copy2(ST+'/line_graph.json',bk)
    ra=json.load(open(td+'/areas.json')); ra['STR-TO-ATT']={'polygon':src['polygon'],'kind':'plus'}
    n=store.publish(MP,g6,summary='g5 + the false curve at R3-1 (BTU8) straightened'); assert n==6
    _,sha=store.load(MP,MID,n); store.write_active(ST,MID,8,n,sha)
    store._atomic_json(td+'/areas.json',ra)
    print('LIVE',store.read_active(ST),sorted(store.load_areas(ST,MID,8)), bk)
