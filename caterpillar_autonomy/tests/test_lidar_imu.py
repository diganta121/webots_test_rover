import math
import pytest
from sensors.lidar_imu import IMURecordParser,MicrosClock

def test_imu_record_parser():
    p=IMURecordParser();x=p.parse('IMU,1250000,0.998000,0.010000,0.020000,0.030000,3,3,3,3')
    assert x.calibration==(3,3,3,3);assert abs(sum(v*v for v in x.quaternion_wxyz)-1)<1e-6

def test_reject_bad_imu():
    with pytest.raises(ValueError):IMURecordParser().parse('IMU,1,0,0,0,0,3,3,3,3')

def test_micros_rollover():
    c=MicrosClock();a=c.extend(0xFFFFFFF0);b=c.extend(20)
    assert b>a
