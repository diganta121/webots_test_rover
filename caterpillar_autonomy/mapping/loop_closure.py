"""Conservative known-fiducial revisit detector. Not a general pose-graph SLAM solver."""
import math

class FiducialLoopClosure:
    def __init__(self,min_revisit_s=20.0,position_gate_m=0.6,yaw_gate_rad=0.5):
        self.min_dt=float(min_revisit_s);self.pos_gate=float(position_gate_m);self.yaw_gate=float(yaw_gate_rad)
        self.last_seen={};self.events=[]
    def observe(self,tag_id,pose,now_s):
        p=tuple(map(float,pose));old=self.last_seen.get(int(tag_id));self.last_seen[int(tag_id)]=(float(now_s),p)
        if old is None:return None
        dt=float(now_s)-old[0];d=math.hypot(p[0]-old[1][0],p[1]-old[1][1]);dy=abs((p[2]-old[1][2]+math.pi)%(2*math.pi)-math.pi)
        if dt>=self.min_dt and d<=self.pos_gate and dy<=self.yaw_gate:
            event={'tag_id':int(tag_id),'dt_s':dt,'position_residual_m':d,'yaw_residual_rad':dy,'verified':True}
            self.events.append(event);return event
        return None
