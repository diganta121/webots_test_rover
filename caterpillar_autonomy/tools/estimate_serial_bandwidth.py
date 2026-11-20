"""Estimate 8N1 UART utilization from actual captured LiDAR lines + IMU format."""
import argparse, pathlib

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--sample',required=True,help='Raw ESP32 serial capture file')
    ap.add_argument('--baud',type=int,default=115200);ap.add_argument('--lidar-hz',type=float,default=7.4)
    ap.add_argument('--imu-hz',type=float,default=50.0);args=ap.parse_args()
    data=pathlib.Path(args.sample).read_bytes();lines=data.splitlines(keepends=True)
    lidar=[x for x in lines if not x.startswith(b'IMU,')];imu=[x for x in lines if x.startswith(b'IMU,')]
    avg_lidar=sum(map(len,lidar))/len(lidar) if lidar else 0.0;avg_imu=sum(map(len,imu))/len(imu) if imu else len(b'IMU,1250000,0.998000,0.010000,0.020000,0.030000,3,3,3,3\n')
    bps=avg_lidar*args.lidar_hz+avg_imu*args.imu_hz;capacity=args.baud/10.0
    print(f'lines: lidar={len(lidar)} imu={len(imu)}')
    print(f'average bytes/line: lidar={avg_lidar:.1f} imu={avg_imu:.1f}')
    print(f'estimated throughput={bps:.1f} B/s; 8N1 capacity={capacity:.1f} B/s; utilization={100*bps/capacity:.1f}%')
    if bps>capacity*0.70:print('WARNING: utilization exceeds 70%; increase baud/reduce output rate or compact the protocol.')
    elif bps>capacity*0.50:print('CAUTION: headroom is limited; capture long-duration logs and check for dropped lines.')
    else:print('Nominal UART headroom looks adequate; still verify with a long raw capture.')
if __name__=='__main__':main()
