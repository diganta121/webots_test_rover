"""Read IMU records from an explicitly supplied serial port; no port auto-probing."""
import argparse,time,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from sensors.lidar_imu import IMURecordParser
from estimation.pose_filter import quaternion_to_yaw

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--port',required=True);ap.add_argument('--baud',type=int,default=115200);args=ap.parse_args()
    import serial
    ser=serial.Serial(args.port,args.baud,timeout=0.2);parser=IMURecordParser()
    print('Listening. Ctrl+C to stop. Check status values against BNO055 firmware.')
    try:
        while True:
            line=ser.readline().decode('ascii','replace').strip()
            if not line.startswith('IMU,'):continue
            try:
                x=parser.parse(line);yaw=quaternion_to_yaw(x.quaternion_wxyz)
                print(f't={x.timestamp_s:.3f}s yaw={yaw:+.3f}rad cal(sys,gyro,accel,mag)={x.calibration}')
            except Exception as e:print('[BAD]',e,line)
    except KeyboardInterrupt:pass
    finally:ser.close()
if __name__=='__main__':main()
