"""Auto-discovery and protocol handling for the two ESP32 controllers."""
import time
import threading

class SerialDevice:
    def __init__(self, port, baud, expected_role, timeout=0.7):
        import serial
        self.port_name, self.expected_role = port, expected_role
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.03, write_timeout=0.2)
        time.sleep(1.8)  # Opening USB serial may reset ESP32.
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
            raise RuntimeError(f'{port}: not {expected_role}')
        self.lock = threading.Lock()

    def send(self, line):
        with self.lock:
            self.ser.write((line.strip()+'\n').encode())

    def read_lines(self):
        lines = []
        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode(errors='ignore').strip()
                if line:
                    lines.append(line)
        except Exception:
            pass
        return lines

    def close(self):
        try: self.ser.close()
        except Exception: pass


class DeviceManager:
    def __init__(self, cfg):
        self.cfg = cfg
        self.motor = None
        self.mechanism = None
        self.last_scan = 0.0
        self.rc_ch5 = None
        self.rc_left = self.rc_right = 0
        self.rc_last_seen = 0.0
        self.action_events = []
        self._seen_ports = set()
        self._discovery_stop = threading.Event()
        self._discovery_thread = None

    def start_discovery(self):
        if self._discovery_thread and self._discovery_thread.is_alive():
            return
        def worker():
            while not self._discovery_stop.is_set():
                self.scan(force=True)
                self._discovery_stop.wait(self.cfg['hardware'].get('discovery_interval_s', 3.0))
        self._discovery_thread = threading.Thread(target=worker, daemon=True)
        self._discovery_thread.start()

    def scan(self, force=False):
        import serial.tools.list_ports
        h = self.cfg['hardware']
        if not force and time.monotonic()-self.last_scan < h.get('discovery_interval_s', 3):
            return
        self.last_scan = time.monotonic()
        for p in serial.tools.list_ports.comports():
            if p.device in self._seen_ports:
                continue
            # Probe once for each role. A wrong-role HELLO response is ignored.
            for role, attr in ((h['motor_role'], 'motor'), (h['mechanism_role'], 'mechanism')):
                if getattr(self, attr) is not None:
                    continue
                try:
                    dev = SerialDevice(p.device, h['serial_baud'], role, h['serial_timeout_s'])
                    setattr(self, attr, dev)
                    self._seen_ports.add(p.device)
                    print(f'[DEVICE] {role} discovered on {p.device}')
                    break
                except Exception:
                    continue

    def poll(self):
        if self.motor:
            for line in self.motor.read_lines():
                f = line.split(',')
                if len(f) == 4 and f[0] == 'RC':
                    try:
                        self.rc_ch5, self.rc_left, self.rc_right = map(int, f[1:])
                        self.rc_last_seen = time.monotonic()
                    except ValueError:
                        pass
        if self.mechanism:
            for line in self.mechanism.read_lines():
                f = line.split(',')
                if len(f) >= 3 and f[0] in ('ACK', 'DONE', 'NACK'):
                    try:
                        self.action_events.append((f[0], int(f[1]), ','.join(f[2:])))
                    except ValueError:
                        pass

    def pop_action_event(self, sequence):
        self.poll()
        for i, event in enumerate(self.action_events):
            if event[1] == sequence:
                return self.action_events.pop(i)
        return None

    def rc_state(self):
        self.poll()
        if self.rc_ch5 is None or time.monotonic()-self.rc_last_seen > 0.5:
            return 'NO_RECEIVER', 0.0, 0.0
        if self.rc_ch5 > 1500:
            return 'MANUAL', self.rc_left/255.0, self.rc_right/255.0
        return 'AUTONOMOUS', 0.0, 0.0

    def drive(self, left, right, seq):
        if self.motor:
            limit = float(self.cfg.get('physical_drive', {}).get('max_command_fraction', 0.45))
            left = max(-limit, min(limit, float(left)))
            right = max(-limit, min(limit, float(right)))
            self.motor.send(f'DRIVE,{seq},{int(left*255)},{int(right*255)}')

    def stop(self, seq=0):
        if self.motor:
            self.motor.send(f'STOP,{seq}')

    def action(self, name, seq):
        if not self.mechanism:
            raise RuntimeError('Mechanism ESP32 unavailable')
        self.mechanism.send(f'ACTION,{seq},{name}')

    def cancel_action(self, seq):
        if self.mechanism:
            self.mechanism.send(f'CANCEL,{seq}')
        self.stop(seq)

    def close(self):
        self._discovery_stop.set()
        if self._discovery_thread and self._discovery_thread.is_alive():
            self._discovery_thread.join(timeout=2.0)
        for d in (self.motor, self.mechanism):
            if d: d.close()
