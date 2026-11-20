"""Collision-checked cubic Hermite smoothing; falls back to original path on any collision."""
import numpy as np

def smooth_path_collision_checked(points, collision_fn, samples_per_segment=12, iterations=2, alpha=0.18):
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[0]<3 or p.shape[1]!=2:return p.copy(),False
    q=p.copy()
    for _ in range(max(0,int(iterations))):
        nxt=q.copy()
        for i in range(1,len(q)-1):nxt[i]=q[i]+alpha*(0.5*(q[i-1]+q[i+1])-q[i])
        q=nxt
    dense=[]
    for i in range(len(q)-1):
        p0,p1=q[i],q[i+1]
        m0=(q[i+1]-q[i-1])*0.5 if i>0 else (p1-p0)
        m1=(q[i+2]-q[i])*0.5 if i+2<len(q) else (p1-p0)
        for t in np.linspace(0,1,int(samples_per_segment),endpoint=False):
            t2=t*t;t3=t2*t
            pt=(2*t3-3*t2+1)*p0+(t3-2*t2+t)*m0+(-2*t3+3*t2)*p1+(t3-t2)*m1
            dense.append(pt)
    dense.append(q[-1]);dense=np.asarray(dense)
    if any(collision_fn(float(x),float(y)) for x,y in dense):return p.copy(),False
    return dense,True
