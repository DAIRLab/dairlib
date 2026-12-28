"""T-091: mean top height [mm] of the dough in the parts of the cross: arm along y,
arm along x, centre, corners.  Needs score.json (score_runs.py) in each run.
Usage (from ~/dairlib): python3 examples/deform/analysis/arm_heights.py <run dirs>
"""
import sys,glob,os.path as op,json
HERE=op.dirname(op.abspath(__file__)); sys.path.insert(0,HERE)
import numpy as np, shape_metrics as sm, shape_distance as sd
from height_map import top_height
M=sd.MeshTarget(sd.load_obj(op.join(HERE,'../targets/cross_d20_y3.obj')))
c=(M.lo+M.hi)/2; z0=M.lo[2]
g=np.arange(-0.04,0.0401,0.005)
Zt=np.array([[top_height(M,c[0]+x,c[1]+y)-z0 for y in g] for x in g])
X,Y=np.meshgrid(g,g,indexing='ij')
low=Zt<0.024
if __name__=='__main__':
    ay=low&(abs(Y)>0.012)&(abs(X)<0.012); ax=low&(abs(X)>0.012)&(abs(Y)<0.012)
    ce=low&(abs(X)<=0.012)&(abs(Y)<=0.012); co=Zt>0.036
    print('target',[round(1e3*Zt[m].mean(),1) for m in (ay,ax,ce,co)])
    for r in sys.argv[1:]:
        log=glob.glob(op.join(r,'simlog-*'))[0]
        (t,P),=sm.particle_frames(log,[-1])
        H=np.full(g.shape*2,np.nan)
        for i,x in enumerate(g):
            for j,y in enumerate(g):
                k=np.hypot(P[:,0]-c[0]-x,P[:,1]-c[1]-y)<0.006
                H[i,j]=P[k,2].max()-z0 if k.any() else 0
        s=json.load(open(op.join(r,'score.json')))
        print(op.basename(r),s['exp'],s['seed'],f"T {s['Tf']:.2f} C {s['C']:.2f}",'arm y %.1f  arm x %.1f  centre %.1f  corners %.1f'%tuple(1e3*H[m].mean() for m in (ay,ax,ce,co)))
