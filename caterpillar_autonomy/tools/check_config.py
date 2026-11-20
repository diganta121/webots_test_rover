"""Validate the YAML profile and print explicit blockers before field testing."""
import argparse,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from core.config import load_config

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',default='config/robot.yaml');args=ap.parse_args()
    c=load_config(args.config);print('Config syntax/required fields: OK')
    blockers=[]
    if not c['safety'].get('allow_physical_motion',False):blockers.append('physical motion disarmed in config')
    if c['mission']['tag_size_m']==0.190:print('NOTE: verify actual printed black-square size is 190 mm')
    if c['physical_drive'].get('track_width_m') is None and c.get('estimation',{}).get('enabled'):blockers.append('track_width_m required for pose filter')
    if c.get('sensors',{}).get('lidar',{}).get('enabled') and not c.get('sensors',{}).get('lidar',{}).get('port'):blockers.append('LiDAR enabled without explicit port')
    if c.get('sensors',{}).get('lidar',{}).get('enabled') and not c.get('sensors',{}).get('lidar',{}).get('point_parser'):blockers.append('LiDAR raw point grammar is not configured; mapping decoder unavailable')
    if c.get('mechanism',{}).get('enabled'):blockers.append('servo pins and mechanical endpoints must be physically calibrated')
    if blockers:
        print('Review blockers:')
        for b in blockers:print(' -',b)
    else:print('No config-level blockers detected. This is not a hardware safety approval.')
if __name__=='__main__':main()
