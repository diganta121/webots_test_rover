"""Laptop-coordinated excavation: arm down -> 0.30 m drive -> arm up.

The mechanism ESP controls only servos. The motor ESP controls chassis movement.
With encoders disabled, the 30 cm move is estimated from wheel diameter, max RPM,
command fraction and a load-calibration factor. It is approximate, not closed-loop.
"""
import math
import time

class ExcavationSequence:
    def __init__(self, cfg, devices):
        self.cfg = cfg
        self.devices = devices
        d = cfg['physical_drive']
        self.wheel_diameter = float(d['wheel_diameter_m'])
        self.max_rpm = float(d['max_wheel_rpm'])
        self.speed_fraction = float(d['open_loop_speed_fraction'])
        self.rpm_cal = float(d.get('open_loop_rpm_calibration', 1.0))
        self.distance = float(d.get('excavation_advance_m', 0.30))
        self.seq = 8000
        self.state = 'IDLE'
        self.started = 0.0
        self.drive_duration = 0.0
        self.error = None

    def _next(self):
        self.seq += 1
        return self.seq

    def start(self):
        if not self.devices.mechanism:
            self.state = 'SKIPPED'
            return
        seq = self._next()
        self.devices.action('ARM_DOWN', seq)
        self.active_seq = seq
        self.state = 'WAIT_ARM_DOWN'
        self.started = time.monotonic()
        print('[MISSION] Arm down requested')

    def _start_drive(self):
        circumference = math.pi * self.wheel_diameter
        estimated_mps = circumference * (self.max_rpm / 60.0) * self.speed_fraction * self.rpm_cal
        if estimated_mps <= 0:
            self.state = 'ERROR'
            self.error = 'Invalid open-loop speed configuration'
            return
        self.drive_duration = self.distance / estimated_mps
        self.started = time.monotonic()
        self.state = 'DRIVE_30CM'
        print(f'[MISSION] Open-loop advance {self.distance:.2f} m for {self.drive_duration:.2f} s '
              f'(estimated {estimated_mps:.3f} m/s)')

    def update(self, manual=False):
        if self.state in ('IDLE', 'DONE', 'ERROR', 'SKIPPED'):
            return self.state
        if manual:
            self.devices.cancel_action(self.active_seq if hasattr(self, 'active_seq') else 0)
            self.state = 'ERROR'
            self.error = 'Manual override interrupted excavation; inspect robot before restart'
            print('[SAFETY]', self.error)
            return self.state

        if self.state == 'WAIT_ARM_DOWN':
            event = self.devices.pop_action_event(self.active_seq)
            if event:
                kind, _, detail = event
                if kind == 'DONE':
                    self._start_drive()
                elif kind == 'NACK':
                    self.state, self.error = 'ERROR', detail
            elif time.monotonic()-self.started > 20:
                self.state, self.error = 'ERROR', 'ARM_DOWN timeout'

        elif self.state == 'DRIVE_30CM':
            if time.monotonic()-self.started < self.drive_duration:
                frac = self.speed_fraction
                self.devices.drive(frac, frac, self._next())
            else:
                self.devices.stop(self._next())
                seq = self._next()
                self.devices.action('ARM_UP', seq)
                self.active_seq = seq
                self.started = time.monotonic()
                self.state = 'WAIT_ARM_UP'
                print('[MISSION] Arm up requested')

        elif self.state == 'WAIT_ARM_UP':
            event = self.devices.pop_action_event(self.active_seq)
            if event:
                kind, _, detail = event
                if kind == 'DONE':
                    self.state = 'DONE'
                    self.devices.stop(self._next())
                    print('[MISSION] Excavation sequence complete')
                elif kind == 'NACK':
                    self.state, self.error = 'ERROR', detail
            elif time.monotonic()-self.started > 20:
                self.state, self.error = 'ERROR', 'ARM_UP timeout'
        return self.state


class DumpSequence:
    """Command the mechanism ESP32 dump servo and wait for its completion ACK."""
    def __init__(self, devices):
        self.devices = devices
        self.seq = 12000
        self.state = 'IDLE'
        self.started = 0.0
        self.active_seq = None
        self.error = None

    def start(self):
        if not self.devices.mechanism:
            self.state = 'SKIPPED'
            return
        self.seq += 1
        self.active_seq = self.seq
        self.devices.action('DUMP', self.active_seq)
        self.started = time.monotonic()
        self.state = 'WAIT_DUMP'
        print('[MISSION] Dump servo command sent')

    def update(self, manual=False):
        if self.state in ('IDLE', 'DONE', 'ERROR', 'SKIPPED'):
            return self.state
        if manual:
            self.devices.cancel_action(self.active_seq or 0)
            self.state = 'ERROR'
            self.error = 'Manual override interrupted dump'
            return self.state
        event = self.devices.pop_action_event(self.active_seq)
        if event:
            kind, _, detail = event
            if kind == 'DONE':
                self.state = 'DONE'
                print('[MISSION] Dump complete')
            elif kind == 'NACK':
                self.state, self.error = 'ERROR', detail
        elif time.monotonic()-self.started > 20:
            self.state, self.error = 'ERROR', 'DUMP timeout'
        return self.state
