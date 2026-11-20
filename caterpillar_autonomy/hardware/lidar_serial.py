"""Explicit-port LiDAR/IMU serial reader. Never probes arbitrary COM ports."""
import threading, time
from sensors.lidar_imu import IMURecordParser, RawLidarPassthrough

class LidarSerialReader:
    def __init__(self, port, baud=115200, timeout=0.05, max_line_bytes=4096, on_scan_record=None):
        import serial
        self.port_name=port; self.baud=int(baud); self.timeout=float(timeout)
        self.ser=serial.Serial(port, self.baud, timeout=self.timeout, write_timeout=0.1)
        self.imu_parser=IMURecordParser(); self.raw=RawLidarPassthrough(max_line_bytes)
        self.on_scan_record=on_scan_record; self.last_imu=None; self.last_rx=time.monotonic()
        self.error_count=0; self.byte_count=0; self.buffer=bytearray(); self._stop=threading.Event()
        self.thread=threading.Thread(target=self._run,daemon=True); self.thread.start()
    def _dispatch(self,line):
        self.last_rx=time.monotonic()
        try:
            if line.startswith(b'IMU,'):
                self.last_imu=self.imu_parser.parse(line.decode('ascii','strict'))
            else:
                kept=self.raw.accept(line)
                if self.on_scan_record and kept is not None:self.on_scan_record(kept)
        except Exception as e:
            self.error_count+=1
    def _run(self):
        while not self._stop.is_set():
            try:
                chunk=self.ser.read(512)
                if not chunk:continue
                self.byte_count+=len(chunk); self.buffer.extend(chunk)
                while b'\n' in self.buffer:
                    line,_,rest=self.buffer.partition(b'\n'); self.buffer=bytearray(rest)
                    self._dispatch(line.rstrip(b'\r'))
                if len(self.buffer)>self.raw.max_line_bytes:
                    self.buffer.clear(); self.error_count+=1
            except Exception:
                self.error_count+=1; time.sleep(.1)
    def status(self):
        return {'online':bool(self.ser.is_open),'age_s':None if not self.last_imu else time.monotonic()-self.last_imu.receive_time_s,
                'imu_errors':self.imu_parser.errors,'serial_errors':self.error_count,'bytes_received':self.byte_count,
                'raw_lidar_records':self.raw.raw_records}
    def close(self):
        self._stop.set()
        if self.thread.is_alive():self.thread.join(timeout=1.0)
        try:self.ser.close()
        except Exception:pass
