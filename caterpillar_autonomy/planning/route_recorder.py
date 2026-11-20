"""CSV route recorder and replay input for later smoothing after a completed trial."""
import csv
from pathlib import Path

class RouteRecorder:
    def __init__(self,path):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True);self.file=None;self.writer=None
    def start(self):
        self.file=self.path.open('w',newline='',encoding='utf-8');self.writer=csv.writer(self.file)
        self.writer.writerow(['time_s','x_m','y_m','yaw_rad','left_cmd','right_cmd']);self.file.flush()
    def add(self,time_s,pose,left,right):
        if self.writer is None:return
        self.writer.writerow([float(time_s),float(pose[0]),float(pose[1]),float(pose[2]),float(left),float(right)])
    def close(self):
        if self.file:self.file.flush();self.file.close();self.file=None;self.writer=None
    @staticmethod
    def load(path):
        with open(path,newline='',encoding='utf-8') as f:
            rows=list(csv.DictReader(f))
        return [(float(r['x_m']),float(r['y_m'])) for r in rows]
