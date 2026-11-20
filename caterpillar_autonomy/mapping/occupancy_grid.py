"""Persistent 2-D log-odds occupancy grid. Unknown is kept distinct from free."""
from pathlib import Path
import math, os
import numpy as np

class OccupancyGrid:
    def __init__(self,resolution=0.10,width=400,height=400,origin=(-20.0,-20.0),
                 occupied_threshold=1.2,free_threshold=-0.7,logodds_clip=5.0):
        self.res=float(resolution); self.width=int(width); self.height=int(height)
        self.origin=tuple(map(float,origin)); self.logodds=np.zeros((self.height,self.width),np.float32)
        self.occupied_threshold=float(occupied_threshold); self.free_threshold=float(free_threshold)
        self.clip=float(logodds_clip); self.version=1
    def world_to_cell(self,x,y):
        c=int(math.floor((float(x)-self.origin[0])/self.res)); r=int(math.floor((float(y)-self.origin[1])/self.res))
        return r,c
    def cell_to_world(self,r,c):return self.origin[0]+(c+0.5)*self.res,self.origin[1]+(r+0.5)*self.res
    def _add(self,r,c,delta):
        if 0<=r<self.height and 0<=c<self.width:self.logodds[r,c]=np.clip(self.logodds[r,c]+delta,-self.clip,self.clip)
    @staticmethod
    def _bresenham(r0,c0,r1,c1):
        dc=abs(c1-c0); dr=-abs(r1-r0); sc=1 if c0<c1 else -1; sr=1 if r0<r1 else -1; err=dc+dr
        r,c=r0,c0
        while True:
            yield r,c
            if r==r1 and c==c1:break
            e2=2*err
            if e2>=dr:err+=dr;c+=sc
            if e2<=dc:err+=dc;r+=sr
    def update_rays(self,robot_xy,angles_rad,ranges_m,max_range_m=8.0,free_delta=-0.35,occupied_delta=0.85):
        rr,rc=self.world_to_cell(*robot_xy)
        for angle,rng in zip(angles_rad,ranges_m):
            rng=float(rng); angle=float(angle)
            if not math.isfinite(rng) or rng<=0:continue
            hit=rng<=max_range_m
            d=min(rng,float(max_range_m))
            ex=robot_xy[0]+d*math.cos(angle); ey=robot_xy[1]+d*math.sin(angle)
            er,ec=self.world_to_cell(ex,ey)
            cells=list(self._bresenham(rr,rc,er,ec))
            for r,c in cells[:-1]:self._add(r,c,free_delta)
            if hit:self._add(er,ec,occupied_delta)
    def binary(self):
        out=np.zeros_like(self.logodds,dtype=np.uint8)
        out[self.logodds<=self.free_threshold]=1
        out[self.logodds>=self.occupied_threshold]=2
        return out # 0 unknown, 1 free, 2 occupied
    def is_occupied_world(self,x,y,unknown_is_occupied=True):
        r,c=self.world_to_cell(x,y)
        if not (0<=r<self.height and 0<=c<self.width):return True
        value=float(self.logodds[r,c])
        if value>=self.occupied_threshold:return True
        if unknown_is_occupied and abs(value)<1e-5:return True
        return False
    def save(self,path):
        p=Path(path);p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+'.tmp')
        with open(tmp,'wb') as f:
            np.savez_compressed(f,logodds=self.logodds,resolution=self.res,width=self.width,height=self.height,
                origin=np.asarray(self.origin),version=self.version,occupied_threshold=self.occupied_threshold,
                free_threshold=self.free_threshold)
            f.flush();os.fsync(f.fileno())
        os.replace(tmp,p)
    @classmethod
    def load(cls,path):
        with np.load(path,allow_pickle=False) as d:
            g=cls(float(d['resolution']),int(d['width']),int(d['height']),tuple(d['origin']))
            g.logodds=np.asarray(d['logodds'],dtype=np.float32);g.version=int(d['version'])
            g.occupied_threshold=float(d['occupied_threshold']);g.free_threshold=float(d['free_threshold'])
            return g
