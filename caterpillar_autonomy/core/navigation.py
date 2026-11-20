"""Low-speed camera-relative AprilTag navigation with bounded stop-and-observe search."""
import math, time

class MarkerNavigator:
    def __init__(self,cfg):
        m=cfg['mission']; c=cfg['control']
        self.arrive=float(m.get('arrival_tolerance_m',0.15)); self.slowdown=float(m.get('slowdown_distance_m',1.5))
        self.max_linear=float(c.get('max_linear_fraction',0.12)); self.min_linear=float(c.get('min_linear_fraction',0.035))
        self.max_turn=float(c.get('max_turn_fraction',0.10)); self.kp=float(c.get('kp_bearing',0.9))
        self.search_turn=float(c.get('search_turn_fraction',0.025)); self.search_forward=float(c.get('search_forward_fraction',0.0)); self.search_style=str(m.get('search_style','pivot')).lower(); self.step_deg=float(m.get('search_step_deg',35.0))
        self.settle_s=float(m.get('search_settle_s',0.35)); self.sector_deg=float(m.get('search_sector_deg',175.0))
        self.yaw_rate_deg_s=float(m.get('search_yaw_rate_deg_s',18.0)); self.search_timeout=float(m.get('search_timeout_s',45.0))
        self.loss_timeout=float(m.get('marker_loss_timeout_s',0.5)); self.dropout_stop=True
        self.marker_offsets={int(k):v for k,v in m.get('marker_offsets',{}).items()}
        self.target_id=None; self.standoff=float(m.get('target_clearance_m',1.0)); self.offset_deg=0.0
        self.state='IDLE'; self.last_seen=0.0; self.last_bearing=0.0; self.distance=0.0; self.bearing=0.0
        self.search_started=0.0; self.step_started=0.0; self.step_index=0; self.search_direction=1.0
        self.search_phase='ROTATE'; self.last_command=(0.0,0.0); self.last_detection={}
        self.finished=False
    def set_target(self,tag_id,standoff_m=None,offset_deg=None):
        self.target_id=int(tag_id)
        if standoff_m is not None:self.standoff=float(standoff_m)
        if offset_deg is not None:self.offset_deg=float(offset_deg)
        self.state='SEARCH'; self.search_started=time.monotonic(); self.step_started=self.search_started; self.step_index=0; self.search_phase='ROTATE'
        self.last_seen=0.0; self.last_command=(0.0,0.0); self.finished=False
    def _target_point(self,det):
        tag=det['tag']; import numpy as np
        d=self.standoff; angle=math.radians(self.offset_deg)
        p_tag=np.array([d*math.sin(angle),0.0,d*math.cos(angle)])
        pose_t=np.asarray(tag.pose_t,dtype=float).reshape(3); pose_R=np.asarray(tag.pose_R,dtype=float).reshape(3,3)
        p_cam=pose_R@p_tag+pose_t
        return float(p_cam[0]),float(p_cam[2])
    def update(self,detections,now=None,enabled=True):
        now=time.monotonic() if now is None else float(now)
        if not enabled:
            self.last_command=(0,0);self.state='PAUSED';return 0.0,0.0,self.status()
        det=detections.get(self.target_id) if self.target_id is not None else None
        fresh=bool(det and det.get('fresh',True) and not det.get('held',False))
        if fresh:
            try:
                tx,tz=self._target_point(det)
                if not (math.isfinite(tx) and math.isfinite(tz)) or tz<=0.02:raise ValueError('tag behind/invalid')
                self.distance=math.hypot(tx,tz);self.bearing=math.atan2(tx,tz);self.last_bearing=self.bearing
                self.last_seen=now;self.last_detection=det;self.state='APPROACH'
            except Exception:
                fresh=False
        if not fresh and self.state=='APPROACH' and now-self.last_seen>self.loss_timeout:
            self.state='SEARCH';self.search_started=now;self.step_started=now;self.step_index=0;self.search_phase='ROTATE'
        left=right=0.0
        if self.state=='APPROACH':
            if self.distance<=self.arrive:
                self.state='ARRIVED';left=right=0.0
            else:
                ratio=max(0.0,min(1.0,(self.distance-self.arrive)/max(0.1,self.slowdown-self.arrive)))
                speed=self.min_linear+(self.max_linear-self.min_linear)*ratio
                turn=max(-self.max_turn,min(self.max_turn,self.kp*self.bearing))
                # Pivot only as needed for a large bearing; otherwise arc toward the target.
                if abs(self.bearing)>math.radians(55):speed=0.0
                left=max(-self.max_linear,min(self.max_linear,speed+turn))
                right=max(-self.max_linear,min(self.max_linear,speed-turn))
        elif self.state=='SEARCH':
            if now-self.search_started>self.search_timeout:
                self.state='TARGET_NOT_FOUND'
            else:
                n=max(1,int(math.ceil(self.sector_deg/max(1.0,self.step_deg))))
                step_duration=math.radians(self.step_deg)/math.radians(max(1.0,self.yaw_rate_deg_s))
                if self.search_phase=='ROTATE':
                    if now-self.step_started<step_duration:
                        if self.search_style=='arc':
                            left=max(-self.max_linear,min(self.max_linear,self.search_forward+self.search_turn*self.search_direction))
                            right=max(-self.max_linear,min(self.max_linear,self.search_forward-self.search_turn*self.search_direction))
                        else:
                            left=self.search_turn*self.search_direction;right=-self.search_turn*self.search_direction
                    else:
                        self.search_phase='SETTLE';self.step_started=now
                elif now-self.step_started>=self.settle_s:
                    self.step_index+=1;self.search_direction *= -1.0 if self.step_index==n else 1.0
                    if self.step_index>=2*n:
                        self.state='TARGET_NOT_FOUND'
                    else:
                        if self.step_index==n:self.search_direction=-1.0
                        self.search_phase='ROTATE';self.step_started=now
        elif self.state in ('ARRIVED','TARGET_NOT_FOUND','PAUSED','IDLE','COMPLETE'):
            left=right=0.0
        self.last_command=(left,right)
        return left,right,self.status()
    def reset_arrival(self):
        if self.state=='ARRIVED':self.state='SEARCH';self.search_started=time.monotonic();self.step_started=self.search_started;self.step_index=0;self.search_phase='ROTATE';self.last_seen=0.0
    def retry_search(self):
        self.state='SEARCH';self.search_started=time.monotonic();self.step_started=self.search_started;self.step_index=0;self.search_phase='ROTATE';self.search_direction *= -1.0
    def status(self):
        return {'state':self.state,'active_id':self.target_id,'distance_m':float(self.distance),'bearing_deg':math.degrees(self.bearing),
                'last_seen_age_s':None if not self.last_seen else max(0.0,time.monotonic()-self.last_seen),
                'search_step':self.step_index,'search_phase':self.search_phase,'left_command':self.last_command[0],
                'right_command':self.last_command[1]}
