"""Map fit for the shared site (2026-12-09): grid correlation of AGV-1 rev4 against AGV-2 rev8.

local_fit4.py: offsets at 13 named points + one rigid fit (it showed one rotation is not enough).
dense_fit.py: python3 dense_fit.py local_fit4.py ctrl.json - offsets every ~10 m along g13; warp2.json
is the degree-2 polynomial fitted to them (see the shared-site memory / commit message).
"""
import numpy as np
M='/data/amr/maps/rev-boiacca-map-01/'
def load4():
    import yaml
    D='/home/gvipc-evo-01/shared-site/agv1/amr_maps/rev-boiacca-map-01/rev4/'
    y=yaml.safe_load(open(D+'map.yaml')); d=open(D+'map.pgm','rb').read()
    parts=d.split(b'\n',3); w,h=map(int,parts[1].split()); img=np.frombuffer(parts[3],np.uint8)[:w*h].reshape(h,w)
    return img, y['origin'][:2], y['resolution']
def load(r):
    import yaml
    y=yaml.safe_load(open(M+r+'/map.yaml'))
    d=open(M+r+'/map.pgm','rb').read()
    parts=d.split(b'\n',3); w,h=map(int,parts[1].split()); img=np.frombuffer(parts[3],np.uint8)[:w*h].reshape(h,w)
    return img, y['origin'][:2], y['resolution']
A,oA,res=load4(); B,oB,_=load('rev8')
occA=(A<50).astype(float); occB=(B<50).astype(float)
def cell(o,x,y,img): return int(round((x-o[0])/res)), img.shape[0]-1-int(round((y-o[1])/res))
def fit(x,y,half=8.0,search=1.2):
    h=int(half/res); s=int(search/res)
    best=None
    ca,ra=cell(oA,x,y,A); cb,rb=cell(oB,x,y,B)
    pa=occA[ra-h:ra+h, ca-h:ca+h]
    if pa.sum()<50: return None
    for dt in np.radians(np.arange(-1.0,1.01,0.1)):
        # rotate patch A about its center by dt (nearest-neighbour)
        yy,xx=np.mgrid[-h:h,-h:h]; c,sn=np.cos(dt),np.sin(dt)
        # image rows point down -> y=-row
        xr=c*xx - sn*(-yy); yr=sn*xx + c*(-yy)
        src_c=np.clip(np.round(xx*c+(-yy)*sn).astype(int)+h,0,2*h-1)  # inverse
        src_r=np.clip(np.round(-(-xx*sn+(-yy)*c)).astype(int)+h,0,2*h-1)
        pr=pa[src_r,src_c]
        for dr in range(-s,s+1):
            for dc in range(-s,s+1):
                pb=occB[rb-h+dr:rb+h+dr, cb-h+dc:cb+h+dc]
                if pb.shape!=pr.shape: continue
                sc=(pr*pb).sum()
                if best is None or sc>best[0]: best=(sc,dc*res,-dr*res,np.degrees(dt))
    return best, pa.sum()
pts={'HOME/ATT':(-3.56,-2.73),'J-N cluster':(-10.6,-1.4),'J-ML':(-10.56,12.45),'HS-BOIAC mid':(-10.3,25),'MRU east ME-1':(-22.1,43.3),'MRU mid MW-2':(-35.1,44.1),'MRU west U-MRU':(-55.2,45.3),'row2 east R2-8':(-12.4,13.55),'row2 mid R2-4':(-40.5,15.55),'row2 west R2-0':(-69.3,17.6),'J-LV':(-75.85,3.14),'center mid':(-45,1.0),'NW straight':(-77.7,11)}
for k,(x,y) in pts.items():
    r=fit(x,y)
    if r is None: print(k,'too empty'); continue
    (sc,dx,dy,dt),n=r
    print(f'{k:16s} rev4/5->rev8 dx={dx:+.2f} dy={dy:+.2f} rot={dt:+.1f}deg  match={sc/n:.2f}')
P=[];Q=[]
for k,(x,y) in pts.items():
    r=fit(x,y)
    if r is None: continue
    (sc,dx,dy,dt),n=r; P.append((x,y)); Q.append((x+dx,y+dy))
P=np.array(P);Q=np.array(Q);pc,qc=P.mean(0),Q.mean(0);H=(P-pc).T@(Q-qc);U,_,Vt=np.linalg.svd(H);R=Vt.T@U.T;t=qc-R@pc
print(f'FIT rot {np.degrees(np.arctan2(R[1,0],R[0,0])):+.3f} deg t=({t[0]:+.3f},{t[1]:+.3f})')
res=Q-(P@R.T+t); print('resid cm', [int(round(np.hypot(*r)*100)) for r in res])
