"""Experimental 2-D NDT cell statistics and bounded scan alignment. Disabled by default."""
import math
import numpy as np

class NDTMap:
    def __init__(self,cell_size=0.5,min_points=5,eigen_floor=1e-3):
        self.cell=float(cell_size);self.min_points=int(min_points);self.eigen_floor=float(eigen_floor);self.cells={}
    def build(self,points_xy):
        bins={}
        for p in np.asarray(points_xy,dtype=float).reshape(-1,2):bins.setdefault(tuple(np.floor(p/self.cell).astype(int)),[]).append(p)
        self.cells={}
        for k,v in bins.items():
            if len(v)<self.min_points:continue
            a=np.asarray(v);mu=a.mean(0);cov=np.cov(a.T)
            eig,vec=np.linalg.eigh(cov);cov=vec@np.diag(np.maximum(eig,self.eigen_floor))@vec.T
            self.cells[k]=(mu,np.linalg.inv(cov))
    def score(self,points_xy,pose=(0,0,0)):
        x,y,yaw=map(float,pose);c,s=math.cos(yaw),math.sin(yaw);R=np.array([[c,-s],[s,c]])
        pts=np.asarray(points_xy,dtype=float).reshape(-1,2)@R.T+np.array([x,y]);vals=[]
        for p in pts:
            cell=tuple(np.floor(p/self.cell).astype(int));entry=self.cells.get(cell)
            if entry:
                mu,icov=entry;d=p-mu;vals.append(float(d.T@icov@d))
        return float(np.mean(vals)) if vals else float('inf')
    def align(self,points_xy,initial=(0,0,0),iterations=30,step_xy=0.03,step_yaw=0.03):
        pose=np.asarray(initial,dtype=float);score=self.score(points_xy,pose)
        if not math.isfinite(score):return tuple(pose),False,score
        steps=np.array([step_xy,step_xy,step_yaw])
        for _ in range(int(iterations)):
            improved=False
            for j in range(3):
                for sign in (-1,1):
                    trial=pose.copy();trial[j]+=sign*steps[j];v=self.score(points_xy,trial)
                    if v<score:pose,score=trial,v;improved=True
            if not improved:steps*=0.5
            if float(np.max(steps))<1e-4:break
        return tuple(map(float,pose)),True,score
