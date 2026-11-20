"""Low-latency AprilTag detector: one grayscale pass first, fallbacks only on a miss.
Camera-relative poses are never averaged across frames or preprocessing variants.
"""
from collections import defaultdict
from types import SimpleNamespace
import cv2
import numpy as np

class AprilTagVision:
    def __init__(self,family,tag_size_m,camera_params,min_votes=1,max_disagreement=0.25,
                 confirm_frames=1,average_frames=1,dropout_hold_frames=0,
                 fallback_on_miss=True,min_decision_margin=0.0):
        try:
            from pupil_apriltags import Detector
        except ImportError as exc:
            raise RuntimeError("Missing dependency pupil-apriltags; install requirements.txt") from exc
        self.detector=Detector(families=family,nthreads=2,quad_decimate=1.0,quad_sigma=0.0,
            refine_edges=1,decode_sharpening=0.25)
        self.tag_size=float(tag_size_m);self.camera_params=tuple(float(x) for x in camera_params)
        self.dropout_hold_frames=max(0,int(dropout_hold_frames));self.fallback_on_miss=bool(fallback_on_miss)
        self.min_decision_margin=float(min_decision_margin);self.last_result={};self.misses=defaultdict(int)
        self.last_seen_ids=[];self.last_passes=0;self.last_error=None
    @staticmethod
    def _gray(frame):
        if frame.ndim==3 and frame.shape[2]==4:return cv2.cvtColor(frame,cv2.COLOR_BGRA2GRAY)
        if frame.ndim==3:return cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        return frame.copy()
    @staticmethod
    def _fallbacks(gray):
        clahe=cv2.createCLAHE(clipLimit=2.0,tileGridSize=(8,8)).apply(gray)
        blur=cv2.GaussianBlur(gray,(0,0),1.0)
        sharpen=cv2.addWeighted(gray,1.5,blur,-0.5,0)
        bright=cv2.convertScaleAbs(gray,alpha=1.12,beta=10)
        return [('clahe',clahe),('sharpen',sharpen),('bright',bright)]
    def _run(self,image,name):
        return self.detector.detect(image,estimate_tag_pose=True,camera_params=self.camera_params,tag_size=self.tag_size)
    def detect(self,frame):
        gray=self._gray(frame);seen=set();candidates=defaultdict(list);self.last_error=None;self.last_passes=0
        passes=[('gray',gray)]
        try:
            found=self._run(gray,'gray')
            self.last_passes=1
            for d in found:
                seen.add(int(d.tag_id));
                if d.pose_t is not None and d.pose_R is not None:
                    margin=float(getattr(d,'decision_margin',0.0))
                    if margin>=self.min_decision_margin:candidates[int(d.tag_id)].append((margin,d,'gray'))
        except Exception as e:self.last_error=str(e)
        if not candidates and self.fallback_on_miss:
            for name,image in self._fallbacks(gray):
                self.last_passes+=1
                try:
                    for d in self._run(image,name):
                        seen.add(int(d.tag_id))
                        if d.pose_t is not None and d.pose_R is not None:
                            margin=float(getattr(d,'decision_margin',0.0))
                            if margin>=self.min_decision_margin:candidates[int(d.tag_id)].append((margin,d,name))
                except Exception as e:self.last_error=str(e)
                if seen:break
        self.last_seen_ids=sorted(seen);result={}
        for tid,items in candidates.items():
            items.sort(key=lambda x:x[0],reverse=True);margin,d,name=items[0]
            pt=np.asarray(d.pose_t,dtype=float).reshape(3);pr=np.asarray(d.pose_R,dtype=float).reshape(3,3)
            if not np.all(np.isfinite(pt)) or not np.all(np.isfinite(pr)):continue
            tag=SimpleNamespace(tag_id=tid,pose_t=pt.reshape(3,1),pose_R=pr,corners=np.asarray(d.corners))
            result[tid]={'tag':tag,'pose_t':pt,'pose_R':pr,'corners':np.asarray(d.corners),
                'votes':len(items),'passes':self.last_passes,'average_frames':1,'decision_margin':margin,
                'best_pass':name,'confirmed':True,'fresh':True,'held':False}
            self.last_result[tid]=result[tid];self.misses[tid]=0
        for tid,last in list(self.last_result.items()):
            if tid in result:continue
            self.misses[tid]+=1
            if self.misses[tid]<=self.dropout_hold_frames:
                held=dict(last);held['held']=True;held['fresh']=False
                held['tag']=SimpleNamespace(tag_id=tid,pose_t=np.asarray(held['pose_t']).reshape(3,1),
                    pose_R=held['pose_R'],corners=held['corners'])
                result[tid]=held
        return result
