"""Chessboard camera calibration. Print/use a 9x6 inner-corner board."""
import cv2, numpy as np, yaml, argparse
from pathlib import Path
p=argparse.ArgumentParser(); p.add_argument('--camera',type=int,default=0); p.add_argument('--cols',type=int,default=9); p.add_argument('--rows',type=int,default=6); p.add_argument('--square-m',type=float,default=0.025); p.add_argument('--output',default='config/camera_calibration.yaml'); a=p.parse_args()
cap=cv2.VideoCapture(a.camera)
objp=np.zeros((a.rows*a.cols,3),np.float32); objp[:,:2]=np.mgrid[0:a.cols,0:a.rows].T.reshape(-1,2)*a.square_m
objpoints=[]; imgpoints=[]; image_size=None
print('Show the full chessboard. Press SPACE to capture a valid view; ESC to finish (need 12+ views).')
while True:
    ok,frame=cap.read()
    if not ok: break
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY); image_size=(gray.shape[1],gray.shape[0])
    found,corners=cv2.findChessboardCorners(gray,(a.cols,a.rows),None)
    view=frame.copy()
    if found:
        corners=cv2.cornerSubPix(gray,corners,(11,11),(-1,-1),(cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,30,.001))
        cv2.drawChessboardCorners(view,(a.cols,a.rows),corners,found)
    cv2.putText(view,f'Views: {len(objpoints)}  SPACE capture / ESC finish',(10,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
    cv2.imshow('Camera calibration',view); key=cv2.waitKey(1)&0xff
    if key==27: break
    if key==32 and found: objpoints.append(objp.copy()); imgpoints.append(corners)
cap.release(); cv2.destroyAllWindows()
if len(objpoints)<8: raise SystemExit('Need at least 8 valid views; 12-20 recommended.')
rms,K,D,_,_=cv2.calibrateCamera(objpoints,imgpoints,image_size,None,None)
out={'image_width':image_size[0],'image_height':image_size[1],'camera_matrix':K.tolist(),'dist_coeffs':D.ravel().tolist(),'rms_reprojection_error_px':float(rms)}
Path(a.output).parent.mkdir(parents=True,exist_ok=True)
with open(a.output,'w') as f: yaml.safe_dump(out,f,sort_keys=False)
print('Saved',a.output,'RMS px=',rms,'K=',K)
