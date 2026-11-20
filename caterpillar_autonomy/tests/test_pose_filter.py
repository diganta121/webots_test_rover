import math
import numpy as np
from estimation.pose_filter import PoseEKF,PoseUKF,quaternion_to_yaw

def test_ekf_straight_prediction():
    f=PoseEKF();f.predict(0.5,0.5,0.4,0.4)
    assert abs(f.x[0]-0.2)<1e-6 and abs(f.x[1])<1e-6

def test_ukf_straight_prediction():
    f=PoseUKF();f.predict(0.5,0.5,0.4,0.4)
    assert 0.17 < f.x[0] < 0.21

def test_yaw_update_wraps():
    f=PoseEKF(initial=(0,0,math.radians(179)))
    assert f.update_yaw(math.radians(-179))
    assert abs(abs(f.x[2])-math.pi)<math.radians(2)

def test_quaternion_yaw():
    h=math.pi/2;q=(math.cos(h/2),0,0,math.sin(h/2))
    assert abs(quaternion_to_yaw(q)-h)<1e-6
