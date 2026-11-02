"""AprilTag multi-pass detection with temporal averaging and short dropout hold."""
from collections import defaultdict, deque
from types import SimpleNamespace
import cv2
import numpy as np
from pupil_apriltags import Detector

class AprilTagVision:
    def __init__(self, family, tag_size_m, camera_params, min_votes=1,
                 max_disagreement=0.25, confirm_frames=1, average_frames=5,
                 dropout_hold_frames=2):
        self.detector = Detector(families=family, nthreads=2, quad_decimate=1.0,
            quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
        self.tag_size=float(tag_size_m)
        self.camera_params=tuple(float(x) for x in camera_params)
        self.max_disagreement=float(max_disagreement)
        self.history_len=max(1,int(average_frames))
        self.dropout_hold_frames=max(0,int(dropout_hold_frames))
        self.history=defaultdict(lambda: deque(maxlen=self.history_len))
        self.last_result={}
        self.misses=defaultdict(int)

    @staticmethod
    def variants(frame):
        if frame.ndim==3 and frame.shape[2]==4:
            gray=cv2.cvtColor(frame,cv2.COLOR_BGRA2GRAY)
        elif frame.ndim==3:
            gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        else:
            gray=frame.copy()
        clahe=cv2.createCLAHE(clipLimit=2.0,tileGridSize=(8,8)).apply(gray)
        adaptive=cv2.adaptiveThreshold(clahe,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                       cv2.THRESH_BINARY,31,5)
        blur=cv2.GaussianBlur(gray,(0,0),1.2)
        sharpen=cv2.addWeighted(gray,1.7,blur,-0.7,0)
        bright=cv2.convertScaleAbs(gray,alpha=1.15,beta=12)
        return {"grayscale":gray,"clahe":clahe,"adaptive":adaptive,
                "sharpen":sharpen,"bright":bright}

    @staticmethod
    def avg_rotation(rotations):
        u,_,vt=np.linalg.svd(np.mean(np.stack(rotations),axis=0))
        r=u@vt
        if np.linalg.det(r)<0:
            u[:,-1]*=-1
            r=u@vt
        return r

    def detect(self, frame):
        variants=self.variants(frame)
        grouped=defaultdict(list)
        for name,img in variants.items():
            try:
                found=self.detector.detect(img,estimate_tag_pose=True,
                    camera_params=self.camera_params,tag_size=self.tag_size)
            except Exception:
                found=[]
            for d in found:
                if d.pose_t is not None and d.pose_R is not None:
                    grouped[int(d.tag_id)].append(d)

        result={}
        for tag_id,ds in grouped.items():
            # A single successful filter pass is sufficient. If multiple passes
            # disagree badly, retain the cluster around the median pose.
            poses=np.stack([np.asarray(d.pose_t).reshape(3) for d in ds])
            if len(ds)>2:
                med=np.median(poses,axis=0)
                keep=np.linalg.norm(poses-med,axis=1)<=self.max_disagreement
                cluster=[d for d,k in zip(ds,keep) if k]
                if cluster:
                    ds=cluster
            frame_t=np.mean(np.stack([np.asarray(d.pose_t).reshape(3) for d in ds]),axis=0)
            frame_R=self.avg_rotation([np.asarray(d.pose_R).reshape(3,3) for d in ds])
            frame_corners=np.mean(np.stack([np.asarray(d.corners) for d in ds]),axis=0)
            margin=float(np.mean([getattr(d,"decision_margin",0.0) for d in ds]))
            self.history[tag_id].append((frame_t,frame_R,frame_corners,margin))
            hist=list(self.history[tag_id])
            avg_t=np.mean(np.stack([x[0] for x in hist]),axis=0)
            avg_R=self.avg_rotation([x[1] for x in hist])
            avg_corners=np.mean(np.stack([x[2] for x in hist]),axis=0)
            avg_margin=float(np.mean([x[3] for x in hist]))
            tag=SimpleNamespace(tag_id=tag_id,pose_t=avg_t.reshape(3,1),
                                pose_R=avg_R,corners=avg_corners)
            result[tag_id]={"tag":tag,"pose_t":avg_t,"pose_R":avg_R,
                "corners":avg_corners,"votes":len(ds),"passes":len(variants),
                "average_frames":len(hist),"decision_margin":avg_margin,
                "confirmed":True,"fresh":True,"held":False}
            self.last_result[tag_id]=result[tag_id]
            self.misses[tag_id]=0

        # Bridge up to N missing frames to prevent one-frame detection flicker.
        for tag_id,last in list(self.last_result.items()):
            if tag_id in grouped:
                continue
            self.misses[tag_id]+=1
            if self.misses[tag_id]<=self.dropout_hold_frames:
                held=dict(last)
                held["held"]=True
                held["fresh"]=False
                held["tag"]=SimpleNamespace(tag_id=tag_id,
                    pose_t=np.asarray(held["pose_t"]).reshape(3,1),
                    pose_R=held["pose_R"],corners=held["corners"])
                result[tag_id]=held
        return result
