"""Small 2-D LiDAR helpers; call only after a real scan decoder is verified."""
import math
import numpy as np

def filter_scan(angles_rad,ranges_m,min_range=0.08,max_range=8.0):
    a=np.asarray(angles_rad,dtype=float);r=np.asarray(ranges_m,dtype=float)
    if a.shape!=r.shape:raise ValueError('angle/range array length mismatch')
    ok=np.isfinite(a)&np.isfinite(r)&(r>=min_range)&(r<=max_range)
    return a[ok],r[ok]

def cluster_scan(angles_rad,ranges_m,break_distance_m=0.25):
    a,r=filter_scan(angles_rad,ranges_m);x=r*np.cos(a);y=r*np.sin(a);clusters=[];cur=[]
    for px,py in zip(x,y):
        p=np.array([px,py])
        if cur and np.linalg.norm(p-cur[-1])>break_distance_m:
            if len(cur)>=2:clusters.append(np.asarray(cur))
            cur=[]
        cur.append(p)
    if len(cur)>=2:clusters.append(np.asarray(cur))
    return clusters

def fit_wall_segments(clusters,min_length_m=0.5,max_rms_m=0.08):
    walls=[]
    for c in clusters:
        if len(c)<3:continue
        center=c.mean(0);_,_,vt=np.linalg.svd(c-center,full_matrices=False);axis=vt[0]
        proj=(c-center)@axis;res=(c-center)-np.outer(proj,axis);rms=float(np.sqrt(np.mean(np.sum(res*res,axis=1))))
        length=float(proj.max()-proj.min())
        if length>=min_length_m and rms<=max_rms_m:walls.append({'center':center,'axis':axis,'length_m':length,'rms_m':rms})
    return walls

class ConstantVelocityTracker:
    """Greedy centroid tracker with bounded dt; not a multi-object identity solver."""
    def __init__(self,max_match_m=0.8,stale_s=1.5):self.max_match=float(max_match_m);self.stale=float(stale_s);self.tracks={};self.next_id=1
    def update(self,centroids,now_s):
        now=float(now_s);assigned=set()
        for c in centroids:
            p=np.asarray(c,dtype=float).reshape(2);best=None;bd=self.max_match
            for tid,t in self.tracks.items():
                if tid in assigned:continue
                dt=max(1e-3,now-t['time']);pred=t['p']+t['v']*dt;d=float(np.linalg.norm(p-pred))
                if d<bd:best=tid;bd=d
            if best is None:self.tracks[self.next_id]={'p':p,'v':np.zeros(2),'time':now};assigned.add(self.next_id);self.next_id+=1
            else:
                t=self.tracks[best];dt=max(1e-3,now-t['time']);v=0.5*t['v']+0.5*(p-t['p'])/dt
                self.tracks[best]={'p':p,'v':v,'time':now};assigned.add(best)
        self.tracks={i:t for i,t in self.tracks.items() if now-t['time']<=self.stale}
        return [{'id':i,'position':t['p'].copy(),'velocity':t['v'].copy(),'age_s':now-t['time']} for i,t in self.tracks.items()]
    def predict(self,track,horizon_s):return track['position']+track['velocity']*float(horizon_s)
