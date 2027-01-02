import math

import pytest

from rover_control import protocol as P


# ---------------------------------------------------------------- parsing

def test_parse_enc():
    assert P.parse_enc('ENC,1234,10,-20,30,40') == (1234, (10, -20, 30, 40))
    assert P.parse_enc('ENC,1234,10,-20,30') is None            # too short
    assert P.parse_enc('ENC,x,1,2,3,4') is None                 # not a number
    assert P.parse_enc('ENC,-5,1,2,3,4') is None                # negative timestamp
    assert P.parse_enc('RC,1,2,3,4,5') is None


def test_parse_rc_and_drive_ack():
    assert P.parse_rc('RC,1800,120,-120') == (1800, 120, -120)
    assert P.parse_rc('RC,0,0,0') == (0, 0, 0)
    assert P.parse_rc('RC,1,2') is None
    assert P.parse_drive_ack('ACK,DRIVE,4,60,-60') == (4, 60, -60)
    assert P.parse_drive_ack('ACK,STOP,4') is None
    assert P.parse_drive_ack('ACK,DRIVE,4,x,1') is None


def test_parse_err_and_caps():
    assert P.parse_err('ERR,DRIVE_RANGE') == 'DRIVE_RANGE'
    assert P.parse_err('ACK,STOP,1') is None
    assert P.parse_caps('CAPS,hw=v2,enc=1,enc_hz=50,pcnt=4') == {'hw': 'v2', 'enc': '1', 'enc_hz': '50', 'pcnt': '4'}
    assert P.parse_caps('CAPS,hw=v2,enc=0')['enc'] == '0'
    assert P.parse_caps('ENC,1,2,3,4,5') is None


def test_parse_hello_ack():
    assert P.parse_hello_ack('HELLO_ACK,1,ESP32_ROVER,1') == ('1', 'ESP32_ROVER', '1')
    assert P.parse_hello_ack('HELLO_ACK,1,ESP32_MECHANISM,2')[1] == P.MECH_IDENT
    assert P.parse_hello_ack('ID:MOTOR') is None


def test_parse_cur():
    cur = P.parse_cur('CUR,500,250,-1500,2000,12300')
    assert cur['ts_ms'] == 500
    assert cur['left_a'] == pytest.approx(0.25) and cur['right_a'] == pytest.approx(-1.5)
    assert cur['total_a'] == pytest.approx(2.0)
    assert cur['arm_a'] == pytest.approx(3.25)                 # total - left - right, as the board computes it
    assert cur['volts'] == pytest.approx(12.3)
    assert P.parse_cur('CUR,1,100,100,50,12000')['arm_a'] == 0.0     # never negative
    assert P.parse_cur('CUR,500,1,2,3') is None
    assert P.parse_cur('CUR,500,a,2,3,4') is None


def test_parse_arm():
    jseq, state, angles = P.parse_arm('ARM,7,MOVING,900,400,1700,1600,905')
    assert (jseq, state) == (7, 'MOVING')
    assert angles == (90.0, 40.0, 170.0, 160.0, 90.5)
    assert P.parse_arm('ARM,0,LOCKED,900,400,1700,1600,900')[1] == 'LOCKED'
    assert P.parse_arm('ARM,0,SLEEPING,900,400,1700,1600,900') is None      # unknown state
    assert P.parse_arm('ARM,0,IDLE,900,400') is None


def test_parse_ovl_and_nackj():
    assert P.parse_ovl('OVL,ARM_HARD,5200') == ('ARM_HARD', 5.2)
    assert P.parse_ovl('OVL,ARM_HARD') is None
    assert P.parse_nackj('NACKJ,12,LIMITS_NOT_CONFIRMED') == (12, 'LIMITS_NOT_CONFIRMED')
    assert P.parse_nackj('NACKJ,0,FORMAT') == (0, 'FORMAT')
    assert P.parse_nackj('NACKJ,x,FORMAT') is None


# ---------------------------------------------------------------- commands

def test_command_builders():
    assert P.cmd_drive(5, 60, -60) == 'DRIVE,5,60,-60'
    assert P.cmd_drive(5, 999, -999) == 'DRIVE,5,255,-255'      # clamped to the firmware range
    assert P.cmd_stop(7) == 'STOP,7'
    assert P.cmd_hold(3) == 'HOLD,3'
    assert P.cmd_relax(4) == 'RELAX,4'
    assert P.cmd_speed(5, 40) == 'SPEED,5,400'                  # degrees per second x10


def test_cmd_joints_sends_tenths_of_a_degree_and_clamps():
    assert P.cmd_joints(9, [135, 135, 88, 135, 90]) == 'JOINTS,9,1350,1350,880,1350,900'
    assert P.cmd_joints(9, [90.04, 40.06, 0, 250, 90]) == 'JOINTS,9,900,401,0,2500,900'
    assert P.cmd_joints(9, [-5, 999, 0, 0, 0]) == 'JOINTS,9,0,2700,0,0,0'      # 270-degree servos: never above 2700
    with pytest.raises(ValueError):
        P.cmd_joints(1, [90, 90])


# ---------------------------------------------------------------- drive maths

def test_ticks_per_meter_matches_the_team_number():
    # Rover_Esp32/to_test_encoders/README.md: 0.175 m wheel -> 5092.96 ticks/m
    assert P.ticks_per_meter(7, 100, 0.175) == pytest.approx(5092.96, abs=0.01)
    with pytest.raises(ValueError):
        P.ticks_per_meter(7, 100, 0.0)


def test_twist_to_pwm_basic():
    assert P.twist_to_pwm(0.0, 0.0) == (0, 0)
    left, right = P.twist_to_pwm(0.3, 0.0)
    assert left == right and 80 <= left <= 120                  # straight, inside dead band .. cap
    left, right = P.twist_to_pwm(-0.3, 0.0)
    assert left == right and left < 0
    left, right = P.twist_to_pwm(0.0, 0.5)                      # spin left: left wheel back, right forward
    assert left < 0 < right and left == -right
    left, right = P.twist_to_pwm(0.0, -0.5)
    assert right < 0 < left


def test_twist_to_pwm_limits_and_bad_input():
    left, right = P.twist_to_pwm(5.0, 0.0, max_pwm=100)
    assert (left, right) == (100, 100)
    assert P.twist_to_pwm(float('nan'), 0.0) == (0, 0)
    assert P.twist_to_pwm(0.3, float('inf')) == (0, 0)
    assert P.twist_to_pwm(0.3, 0.0, track_width=0.0) == (0, 0)
    assert P.twist_to_pwm(0.3, 0.0, max_pwm=0) == (0, 0)
    # a gentle arc keeps its curvature (outer wheel faster than inner) instead of going straight
    left, right = P.twist_to_pwm(0.3, 0.2)
    assert right > left > 0


# ---------------------------------------------------------------- odometry

def feed(odom, samples):
    results = []
    for ts, counts in samples:
        results.append(odom.update(ts, counts))
    return results


def test_odometry_straight_line():
    tpm = P.ticks_per_meter(7, 100, 0.175)
    odom = P.DiffDriveOdom(tpm, 0.66)
    steps = 20
    per_step = int(0.05 * tpm)                      # 5 cm per 50 ms = 1 m/s
    samples = [(i * 50, (i * per_step,) * 4) for i in range(steps + 1)]
    results = feed(odom, samples)
    assert results[0] is False and all(results[1:])
    assert odom.x == pytest.approx(steps * per_step / tpm, rel=1e-6)
    assert odom.y == pytest.approx(0.0, abs=1e-9)
    assert odom.yaw == pytest.approx(0.0, abs=1e-9)
    assert odom.vx == pytest.approx(1.0, rel=0.02)


def test_odometry_spin_in_place():
    tpm = 1000.0
    odom = P.DiffDriveOdom(tpm, 0.5)
    # left side backwards, right side forwards: counter-clockwise (+yaw). Order FL, FR, RL, RR.
    samples = [(i * 50, (-i * 20, i * 20, -i * 20, i * 20)) for i in range(11)]
    feed(odom, samples)
    assert odom.x == pytest.approx(0.0, abs=1e-9)
    assert odom.yaw > 0.0
    expected = (10 * 20 / tpm * 2) / 0.5            # (right - left) / track
    assert odom.yaw == pytest.approx(expected, rel=1e-6)


def test_odometry_encoder_signs_flip_a_backwards_channel():
    tpm = 1000.0
    odom = P.DiffDriveOdom(tpm, 0.5, signs=(1, 1, 1, -1))       # RR counts backwards
    feed(odom, [(0, (0, 0, 0, 0)), (50, (100, 100, 100, -100))])
    assert odom.x == pytest.approx(0.1, rel=1e-6)
    assert odom.yaw == pytest.approx(0.0, abs=1e-9)


def test_odometry_ignores_resets_gaps_and_spikes():
    odom = P.DiffDriveOdom(1000.0, 0.5)
    feed(odom, [(0, (0,) * 4), (50, (100,) * 4)])
    x = odom.x
    assert odom.update(10, (0,) * 4) is False            # board rebooted: time went backwards
    assert odom.update(60, (50,) * 4) is True            # and it recovers on the next sample
    assert odom.update(2000, (60,) * 4) is False         # >1 s gap
    assert odom.update(2050, (999999,) * 4) is False     # impossible jump
    assert odom.x != x                                    # pose kept, nothing exploded
    assert math.isfinite(odom.x) and math.isfinite(odom.yaw)


def test_odometry_reset_reference_keeps_the_pose():
    odom = P.DiffDriveOdom(1000.0, 0.5)
    feed(odom, [(0, (0,) * 4), (50, (100,) * 4)])
    x = odom.x
    odom.reset_reference()
    assert odom.update(0, (0,) * 4) is False             # first sample after a reconnect only primes
    assert odom.x == x
    assert odom.update(50, (100,) * 4) is True
    assert odom.x == pytest.approx(2 * x)


def test_odometry_wheel_order_is_fl_fr_rl_rr():
    # Only the two LEFT wheels (FL = index 0, RL = index 2) move forward: the rover turns clockwise (-yaw).
    odom = P.DiffDriveOdom(1000.0, 0.5)
    feed(odom, [(0, (0, 0, 0, 0)), (50, (100, 0, 100, 0))])
    assert odom.yaw < 0.0 and odom.x > 0.0
    # Only the two RIGHT wheels (FR = 1, RR = 3): counter-clockwise.
    odom = P.DiffDriveOdom(1000.0, 0.5)
    feed(odom, [(0, (0, 0, 0, 0)), (50, (0, 100, 0, 100))])
    assert odom.yaw > 0.0
