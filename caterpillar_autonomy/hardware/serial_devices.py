import time
import threading

class SerialDevice:
    def __init__(self, port, baud, expected_role, timeout=0.7):
        import serial
        self.port_name, self.expected_role = port, expected_role
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05, write_timeout=0.2)
        time.sleep(1.8)  # ESP32 USB CDC/UART may reset when port opens.
        self.ser.reset_input_buffer()
        self.ser.write(b'HELLO,1\n')
        deadline = time.monotonic() + timeout
        self.identity = None
        while time.monotonic() < deadline:
            line = self.ser.readline().decode(errors='ignore').strip()
            if line.startswith('HELLO_ACK,'):
                fields = line.split(',')
                if len(fields) >= 4 and fields[2] == expected_role:
                    self.identity = fields
                    break
        if self.identity is None:
            self.ser.close()
            raise RuntimeError(f'{port}: did not identify as {expected_role}')
        self.lock = threading.Lock()

    def send(self, line):
        with self.lock:
            self.ser.write((line.strip()+'\n').encode())

    def close(self):
        try: self.ser.close()
        except Exception: pass

class DeviceManager:
    def __init__(self, cfg):
        self.cfg = cfg
        self.motor = None
        self.mechanism = None
        self.last_scan = 0
        self.rc_ch5 = None
        self.rc_left = 0
        self.rc_right = 0
        self.rc_last_seen = 0.0

    def scan(self, force=False):
        import serial.tools.list_ports
        h = self.cfg['hardware']
        if not force and time.monotonic()-self.last_scan < h.get('discovery_interval_s', 3): return
        self.last_scan = time.monotonic()
        for p in serial.tools.list_ports.comports():
            if self.motor is None:
                try: self.motor = SerialDevice(p.device, h['serial_baud'], h['motor_role'], h['serial_timeout_s'])
                except Exception: pass
            if self.mechanism is None and self.cfg.get('optional', {}).get('use_mechanism_esp', True):
                try: self.mechanism = SerialDevice(p.device, h['serial_baud'], h['mechanism_role'], h['serial_timeout_s'])
                except Exception: pass

    def poll(self):
        if not self.motor: return
        try:
            while self.motor.ser.in_waiting:
                line = self.motor.ser.readline().decode(errors='ignore').strip()
                fields = line.split(',')
                if len(fields) == 4 and fields[0] == 'RC':
                    self.rc_ch5 = int(fields[1]); self.rc_left = int(fields[2]); self.rc_right = int(fields[3])
                    self.rc_last_seen = time.monotonic()
        except Exception:
            pass

    def rc_state(self):
        self.poll()
        if self.rc_ch5 is None or time.monotonic()-self.rc_last_seen > 0.5:
            return 'NO_RECEIVER', 0.0, 0.0
        if self.rc_ch5 > 1500:
            return 'MANUAL', self.rc_left/255.0, self.rc_right/255.0
        return 'AUTONOMOUS', 0.0, 0.0

    def drive(self, left, right, seq):
        if self.motor:
            self.motor.send(f'DRIVE,{seq},{int(left*255)},{int(right*255)}')

    def stop(self, seq=0):
        if self.motor: self.motor.send(f'STOP,{seq}')

    def action(self, name, seq):
        if self.mechanism: self.mechanism.send(f'ACTION,{seq},{name}')
        else: raise RuntimeError('Mechanism controller unavailable')

    def close(self):
        for d in (self.motor, self.mechanism):
            if d: d.close()
