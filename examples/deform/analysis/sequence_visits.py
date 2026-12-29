#!/usr/bin/env python3
"""T-092: what pushes from the side and presses from above do to T^2 [mm^2] and
to the mean width of the piece [mm], summed over the visits (stretches of
contact mode of at least 0.2 s) of each target of a sequence.  A visit is from
the side if the tool starts below the top of the dough and outside its box.

Usage: sequence_visits.py <run_dir> [...]   (after score_sequence.py)
"""
import sys,json,glob,multiprocessing as mp
import os.path as op
sys.path.insert(0,op.dirname(op.abspath(__file__)))
import numpy as np, shape_distance as sd, shape_metrics as sm, score_runs as sr
from skin_cost_study import lcm,lcmt_c3_state,lcmt_sampling_c3_debug
def f(r):
    s=json.load(open(r+'/score_sequence.json')); log=glob.glob(r+'/simlog-*')[0]
    m=[];ee={}
    for e in lcm.EventLog(log,'r'):
        if e.channel=='ELASTOPLASTIC_SC3_DEBUG':
            x=lcmt_sampling_c3_debug.decode(e.data); m.append((x.utime*1e-6,bool(x.is_c3_mode)))
        elif e.channel=='C3_ACTUAL':
            x=lcmt_c3_state.decode(e.data); ee[x.utime*1e-6]=x.state[:3]
    te=np.array(sorted(ee)); E=np.array([ee[t] for t in te])
    t=np.array([a for a,_ in m]); c=np.array([b for _,b in m])
    on=np.flatnonzero(c[1:]&~c[:-1])+1; off=[next((j for j in range(i,len(c)) if not c[j]),len(c)-1) for i in on]
    vis=[(t[i],t[j]) for i,j in zip(on,off) if t[j]-t[i]>.2]
    fr=dict(); times=sorted({round(x,2) for v in vis for x in v})
    F=sm.particle_frames(log,times); ft=np.array([a for a,_ in F])
    P=lambda q:F[int(np.argmin(abs(ft-q)))][1]
    out=[]
    ms=[sd.MeshTarget(sd.load_obj(f"{sr.TARGET_DIR}/{p['target']}.obj")) for p in s['phases']]
    for a,b in vis:
        k=min(int(a//60),3); dt=a-60*k
        if b>60*(k+1): continue
        A,B=P(a),P(b); g=(te>=a)&(te<=b); X=E[g]
        if len(X)<3: continue
        lo,hi=np.percentile(A[:,:2],[1,99],axis=0)
        # first moment close to dough
        side=X[0][2]<np.percentile(A[:,2],97)+.005 and (np.any(X[0][:2]<lo) or np.any(X[0][:2]>hi))
        w=lambda Q:1e3*np.mean(np.subtract(*np.percentile(Q[:,:2],[99,1],axis=0)))
        T=lambda Q:1e6*ms[k].particle_distance(Q)
        out.append((k,dt,side,T(B)-T(A),w(B)-w(A),b-a))
    return r.rstrip('/')[-6:],[p['target'] for p in s['phases']],out
R=sys.argv[1:]
with mp.Pool(4) as p:
    for r,tg,o in p.imap(f,R):
        o=np.array(o,float); print(r)
        for k in range(4):
            for lab,l,h in(('0-15 s',0,15),('15-60 s',15,60)):
                q=o[(o[:,0]==k)&(o[:,1]>=l)&(o[:,1]<h)]
                g=lambda z:f"{len(z):3d} visits dT2 {z[:,3].sum():+7.1f} dwidth {z[:,4].sum():+6.1f} | improved {np.mean(z[:,3]<0) if len(z) else 0:.2f}"
                print(f"  {k+1} {tg[k]:14} {lab:8} side {g(q[q[:,2]==1])}  ||  top {g(q[q[:,2]==0])}")
