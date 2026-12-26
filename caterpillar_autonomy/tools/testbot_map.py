"""Picture of the map the test bot's real LiDAR builds in 20 s (motors not connected): python tools/testbot_map.py -> logs/testbot/first_map.png"""
import os,sys,time,threading,tempfile,math
os.environ["CATERPILLAR_BOT"]="testbot"; os.environ["CATERPILLAR_DATA_DIR"]=tempfile.mkdtemp()
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.config import load_config
from adapters.hardware import HardwareIO
from autonomy.app import App
import numpy as np,cv2
ov={"dashboard":{"enabled":False},"hardware":{"pwm_max":0}}
cfg=load_config(profile="hardware",overrides=ov); io=HardwareIO(cfg); io.connect_sensor("auto")
app=App(cfg,io,profile="hardware",overrides=ov); threading.Thread(target=app.run_forever,daemon=True).start()
time.sleep(20); c=app.core; g=c.grid
with app.lock:
    L=g.L.copy(); xy=c.last_scan.xy.copy(); p=c.ekf.x.copy(); sl=dict(c.slam.stats); last=dict(c.slam_last)
occ=L>float(cfg["lidar"]["occ_thresh"]); free=L<-0.3
print("cells mapped: occupied",int(occ.sum()),"free",int(free.sum()),"unknown",int((np.abs(L)<1e-6).sum()),"scans",g.scans,"pose",p.round(3),"slam",sl,last)
im=np.full((*L.shape,3),128,np.uint8); im[free]=(255,255,255); im[occ]=(0,0,0)
S=6; im=cv2.resize(im,None,fx=S,fy=S,interpolation=cv2.INTER_NEAREST)
def px(x,y): return int((x-g.ox)/g.res*S),int((y-g.oy)/g.res*S)
ct,st=math.cos(p[2]),math.sin(p[2])
for x,y in xy: cv2.circle(im,px(p[0]+ct*x-st*y,p[1]+st*x+ct*y),2,(0,0,255),-1)
body=[px(p[0]+ct*a-st*b,p[1]+st*a+ct*b) for a,b in ((.15,.075),(.15,-.075),(-.15,-.075),(-.15,.075))]; cv2.polylines(im,[np.array(body)],True,(255,0,0),2)
cv2.arrowedLine(im,px(p[0],p[1]),px(p[0]+.4*ct,p[1]+.4*st),(255,0,0),2)
im=im[::-1]; h=im.shape[0]; cx,cy=px(p[0],p[1]); cy=h-cy; R=int(4.3/g.res*S); im=im[max(cy-R,0):cy+R,max(cx-R,0):cx+R].copy()
cv2.line(im,(20,im.shape[0]-20),(20+int(1/g.res*S),im.shape[0]-20),(0,120,0),4); cv2.putText(im,"1 m",(20,im.shape[0]-30),0,.8,(0,120,0),2)
os.makedirs("logs/testbot",exist_ok=True); cv2.imwrite("logs/testbot/first_map.png",im); print(im.shape); sys.stdout.flush(); app.shutdown(); os._exit(0)
