"""Line dispatcher for the additive IMU record and unchanged legacy LiDAR records.

The legacy LiDAR point grammar is intentionally a plugin boundary: it was not supplied.
Raw lines are retained and forwarded to a configured decoder; no guessed grammar is enabled.
"""
from dataclasses import dataclass
import math
import time

@dataclass
class ParsedIMU:
    timestamp_s: float
    quaternion_wxyz: tuple
    calibration: tuple
    receive_time_s: float
    valid: bool = True

class MicrosClock:
    """Extends unsigned 32-bit ESP32 micros() over wrap; detects MCU reboot/reset."""
    MOD=1<<32
    def __init__(self): self.last=None; self.epoch=0; self.last_host=None
    def extend(self, raw_us, host_time=None):
        raw=int(raw_us)&0xFFFFFFFF; host=time.monotonic() if host_time is None else float(host_time)
        if self.last is not None:
            if raw < self.last and (self.last-raw) > self.MOD//2: self.epoch += self.MOD
            elif raw < self.last and (self.last-raw) < 5_000_000:
                # Small backwards jump is likely an MCU restart; reset epoch.
                self.epoch=0
            elif raw > self.last and (raw-self.last)>self.MOD//2:
                # Late pre-wrap packet: reject by returning None.
                return None
        self.last=raw; self.last_host=host
        return (self.epoch+raw)*1e-6

class IMURecordParser:
    def __init__(self, quaternion_norm_tolerance=0.25):
        self.clock=MicrosClock(); self.tolerance=float(quaternion_norm_tolerance); self.last=None; self.errors=0
    def parse(self,line,receive_time_s=None):
        f=line.strip().split(',')
        if not f or f[0] != 'IMU': return None
        if len(f)!=10:
            self.errors+=1; raise ValueError(f'IMU field count {len(f)}, expected 10')
        try:
            t=int(f[1]); q=tuple(float(x) for x in f[2:6]); cal=tuple(int(x) for x in f[6:10])
        except Exception as e:
            self.errors+=1; raise ValueError(f'Invalid IMU record: {e}')
        if not all(math.isfinite(x) for x in q):
            self.errors+=1; raise ValueError('Non-finite quaternion')
        norm=math.sqrt(sum(x*x for x in q))
        if norm < 1e-8 or abs(norm-1.0)>self.tolerance:
            self.errors+=1; raise ValueError(f'Quaternion norm outside tolerance: {norm:.4f}')
        q=tuple(x/norm for x in q)
        rt=time.monotonic() if receive_time_s is None else float(receive_time_s)
        ts=self.clock.extend(t,rt)
        if ts is None:
            self.errors+=1; raise ValueError('Out-of-order pre-wrap IMU sample')
        sample=ParsedIMU(ts,q,cal,rt); self.last=sample; return sample

class RawLidarPassthrough:
    def __init__(self, max_line_bytes=4096):
        self.max_line_bytes=int(max_line_bytes); self.raw_records=0; self.oversize=0
    def accept(self,line):
        b=line if isinstance(line,bytes) else str(line).encode('utf-8','replace')
        if len(b)>self.max_line_bytes:
            self.oversize+=1; return None
        self.raw_records+=1
        return b.rstrip(b'\r\n')

def parse_common_csv_scan(line, *, prefix='SCAN', angle_unit='deg', range_unit='mm'):
    """Optional adapter for a user-confirmed `SCAN,angle,range,...` CSV grammar.

    This is NOT auto-selected. Only enable after matching it to actual ESP32 records.
    One point per line: SCAN,<angle>,<range>[,<quality>].
    """
    f=str(line).strip().split(',')
    if len(f) not in (3,4) or f[0]!=prefix:return None
    a=float(f[1]); r=float(f[2]); q=float(f[3]) if len(f)==4 else None
    if angle_unit=='deg':a=math.radians(a)
    if range_unit=='mm':r/=1000.0
    if not math.isfinite(a) or not math.isfinite(r) or r<=0:return None
    return a,r,q
