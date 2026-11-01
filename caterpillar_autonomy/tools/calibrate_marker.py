"""Measure/check AprilTag pose range using a known tag side length and camera intrinsics."""
import cv2, yaml, argparse, numpy as np
from pupil_apriltags import Detector
p=argparse.ArgumentParser(); p.add_argument('--camera',type=int,default=0); p.add_argument('--tag-id',type=int,default=0); p.add_argument('--size-m',type=float,default=.40); p.add_argument('--family',default='tag36h11'); p.add_argument('--calibration',default='config/camera_calibration.yaml'); a=p.parse_args()
with open(a.calibration) as f: c=yaml.safe_load(f)
K=np.asarray(c['camera_matrix']); fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2]
d=Detector(families=a.family)
cap=cv2.VideoCapture(a.camera)
print('ESC exits. Compare pose distance with a tape-measured camera-to-tag distance.')
while True:
    ok,im=cap.read()
    if not ok: break
    gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
    tags=d.detect(gray,estimate_tag_pose=True,camera_params=(fx,fy,cx,cy),tag_size=a.size_m)
    for t in tags:
        x,y,z=np.asarray(t.pose_t).ravel(); dist=float(np.linalg.norm([x,y,z]))
        pts=np.asarray(t.corners,dtype=int); cv2.polylines(im,[pts],True,(0,255,0),2)
        cv2.putText(im,f'ID {t.tag_id} xyz=({x:.2f},{y:.2f},{z:.2f})m range={dist:.2f}m',tuple(pts[0]),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),2)
    cv2.imshow('AprilTag calibration',im)
    if cv2.waitKey(1)&0xff==27: break
cap.release(); cv2.destroyAllWindows()
