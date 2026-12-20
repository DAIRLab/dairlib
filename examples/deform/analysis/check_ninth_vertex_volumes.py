"""T-005 check: signed volumes of the 2 extra tetrahedra for a 9th vertex p near the top face.

Shape volume = sum |V| of the 5 hex tets + signed V of (p, T) for each top-face triangle T
(positive if p is outside the face, negative for a dent). Compares with the divergence-theorem
volume of the closed surface with the top face replaced by a fan through p.
"""
import numpy as np
dirs=np.array([[1,1,1],[-1,1,1],[-1,-1,1],[1,-1,1],[1,1,-1],[-1,1,-1],[-1,-1,-1],[1,-1,-1]],float)
X=0.03*dirs
tets=np.array([[2,5,6,7],[0,2,3,7],[0,2,5,7],[0,1,2,5],[0,4,5,7]])
def sv(P,t): a,b,c,d=P[t]; return np.dot(b-a,np.cross(c-a,d-a))/6
vols=[sv(X,t) for t in tets]; print("hex tet signed vols",np.round(np.array(vols)*1e6,2),"sum cm^3",sum(vols)*1e6)
# boundary triangles: faces appearing in exactly one tet, oriented outward
from itertools import combinations
cnt={}
for t in tets:
    for f in combinations(t,3): cnt.setdefault(tuple(sorted(f)),[]).append(t)
bnd=[]
cen=X.mean(0)
for f,ts in cnt.items():
    if len(ts)==1:
        a,b,c=X[list(f)]; n=np.cross(b-a,c-a)
        bnd.append(f if np.dot(n,a-cen)>0 else (f[0],f[2],f[1]))
print("boundary triangles",len(bnd))
top=[f for f in bnd if all(X[i,2]>0 for i in f)]; print("top-face triangles",top)
def with9(p):
    P=np.vstack([X,p]); extra=[ (8,)+f for f in top]
    # orientation: tet (p,a,b,c) with outward-oriented (a,b,c): volume of pyramid on outer side positive if p outside
    v=[ -sv(P,np.array(e)) for e in extra]   # sign so that outside -> +
    return v
for z,name in [(0.045,'bulge 1.5cm'),(0.03,'on face'),(0.01,'dent 2cm'),(-0.02,'dent 5cm (past centroid)')]:
    p=np.array([0.005,-0.004,z]); v=with9(p)
    tent=sum(abs(np.array(vols)))+sum(v)  # hex tets in the yaml are not consistently oriented
    # check by divergence theorem on the modified closed surface
    P=np.vstack([X,p]); tris=[f for f in bnd if f not in top]
    # replace top face by fan through p: edges of the top quad boundary
    quad=[0,1,2,3]
    tris+= [(8,quad[i],quad[(i+1)%4]) for i in range(4)]
    vol_div=sum(np.dot(P[a],np.cross(P[b],P[c]))/6 for a,b,c in tris)
    print(f"{name}: extra tet vols cm^3 {np.round(np.array(v)*1e6,2)}, total {tent*1e6:.2f}, divergence-thm {vol_div*1e6:.2f}")
# Lloyd spring constant with negative volume
E=2e4; V=-1e-6
print("Lloyd l_equiv with negative V:", np.power(12/np.sqrt(2)*V,1/3))
