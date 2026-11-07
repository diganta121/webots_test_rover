"""Safe, manual SmartElex 10D serial test.

The vendor protocol does not provide an identity handshake or feedback in the supplied
manual. This utility opens only the explicitly selected port, sends STOP first, and
requires the operator to type RUN before any nonzero motor command is sent.
"""
import argparse
import time
from hardware.serial_devices import Smartelex10D


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', required=True, help='Explicit COM port, e.g. COM7')
    p.add_argument('--baud', type=int, choices=[9600, 115200], default=115200)
    p.add_argument('--invert-left', action='store_true')
    p.add_argument('--invert-right', action='store_true')
    a = p.parse_args()
    motor = Smartelex10D(a.port, a.baud, a.invert_left, a.invert_right,
                         max_fraction=0.45, deadband=0.025)
    try:
        print('STOP sent. Ensure wheels are raised before testing.')
        if input('Type RUN to test both motors at low speed: ').strip() != 'RUN':
            return
        # 1/9 of configured output range, forward on both channels.
        motor.drive(0.05, 0.05)
        print('Low forward command sent for 0.5 s.')
        time.sleep(0.5)
        motor.stop()
        print('STOP sent.')
        if input('Type REVERSE to test low reverse: ').strip() == 'REVERSE':
            motor.drive(-0.05, -0.05)
            time.sleep(0.5)
            motor.stop()
        print('Test complete.')
    finally:
        motor.close()

if __name__ == '__main__':
    main()
