"""Bounded ESP32 serial protocol, role discovery and strict RC safety gating."""
import threading, time

class SerialDevice:
    def __init__(self,port,baud,timeout=0.8):
        import serial
        self.serial_mod=serial;self.port_name=port;self.lock=threading.RLock()
        self.ser=serial.Serial(port,baudrate=int(baud),timeout=0.025,write_timeout=0.2)
        time.sleep(1.6);self.ser.reset_input_buffer();self.ser.write(b'HELLO,1\n')
        self.roles=set();self.firmware_version=None;deadline=time.monotonic()+float(timeout)
        while time.monotonic()<deadline:
            line=self.ser.readline().decode('ascii','replace').strip()
            if line.startswith('HELLO_ACK,'):
                f=line.split(',')
                if len(f)>=4:
                    self.roles.add(f[2]);self.firmware_version=f[3]
        if not self.roles:
            self.ser.close();raise RuntimeError(f'No ESP32 role handshake on {port}')
        self.online=True;self.last_rx=time.monotonic();self.last_error=None
    def send(self,line):
        data=(str(line).strip()+'\n').encode('ascii','strict')
        if len(data)>160:raise ValueError('Serial command too long')
        with self.lock:
            if not self.online or not self.ser.is_open:return False
            try:
                n=self.ser.write(data)
                if n!=len(data):raise self.serial_mod.SerialTimeoutException(f'partial write {n}/{len(data)}')
                return True
            except Exception as e:
                self.last_error=str(e);self.online=False
                try:self.ser.close()
                except Exception:pass
                return False
    def read_lines(self,max_lines=100):
        out=[]
        if not self.online:return out
        with self.lock:
            try:
                for _ in range(max_lines):
                    if not self.ser.in_waiting:break
                    line=self.ser.readline().decode('ascii','replace').strip()
                    if line:out.append(line);self.last_rx=time.monotonic()
            except Exception as e:
                self.last_error=str(e);self.online=False
        return out
    def close(self):
        with self.lock:
            try:
                if self.ser.is_open:self.ser.close()
            except Exception:pass
            self.online=False

class DeviceManager:
    def __init__(self,cfg):
        self.cfg=cfg;h=cfg.get('hardware',{})
        self.baud=int(h.get('serial_baud',115200));self.timeout=float(h.get('serial_timeout_s',0.8))
        self.motor_role=h.get('motor_role','ESP32_ROVER');self.mechanism_role=h.get('mechanism_role','ESP32_MECHANISM')
        self.motor=None;self.mechanism=None;self._devices={};self._stop=threading.Event();self._thread=None
        self._last_scan=0.0;self._seq=0;self._events=[];self._rc={'mode':'UNKNOWN','ch5':None,'left':0,'right':0,'ch6':None,'ch7':None,'time':0.0}
        self._rc_lock=threading.Lock();self.last_motor_line=None;self.telemetry_errors=0
        self.enabled=h.get('motor_backend','esp32')!='none'
    def start_discovery(self):
        if not self.enabled:return
        def run():
            while not self._stop.is_set():
                self.scan();self._stop.wait(float(self.cfg['hardware'].get('discovery_interval_s',2.0)))
        self._thread=threading.Thread(target=run,name='esp32-discovery',daemon=True);self._thread.start()
    def scan(self):
        if not self.enabled:return
        # Drop stale handles so a later scan can reopen a reconnected ESP32.
        for port, dev in list(self._devices.items()):
            if not dev.online:
                if self.motor is dev:self.motor=None
                if self.mechanism is dev:self.mechanism=None
                dev.close();self._devices.pop(port,None)
        try:from serial.tools import list_ports
        except Exception as e:print('[SERIAL][WARN] pyserial port listing unavailable:',e);return
        lidar_port = (self.cfg.get('sensors', {}).get('lidar', {}).get('port')
                      or self.cfg.get('lidar', {}).get('port'))
        for p in list_ports.comports():
            if p.device in self._devices:continue
            # Never probe the LiDAR stream as though it were a drive-controller port.
            if lidar_port and p.device == lidar_port:continue
            try:
                dev=SerialDevice(p.device,self.baud,self.timeout);self._devices[p.device]=dev
                if self.motor_role in dev.roles and self.motor is None:self.motor=dev;print(f'[DEVICE] {self.motor_role} on {p.device} fw={dev.firmware_version}')
                if self.mechanism_role in dev.roles and self.mechanism is None:self.mechanism=dev;print(f'[DEVICE] {self.mechanism_role} on {p.device} fw={dev.firmware_version}')
            except Exception:continue
    @property
    def motor_online(self):return bool(self.motor and self.motor.online)
    @property
    def mechanism_online(self):return bool(self.mechanism and self.mechanism.online)
    def poll(self):
        # Read each physical port once; integrated motor/mechanism boards share an object.
        unique={id(d):d for d in (self.motor,self.mechanism) if d is not None}
        for dev in unique.values():
            for line in dev.read_lines():
                f=line.split(',')
                if f[0]=='RC' and len(f)>=9:
                    try:
                        mode=f[1].upper();ch5=int(f[2]);left=int(f[5]);right=int(f[6]);ch6=int(f[7]);ch7=int(f[8])
                        with self._rc_lock:self._rc={'mode':mode,'ch5':ch5,'left':left,'right':right,'ch6':ch6,'ch7':ch7,'time':time.monotonic()}
                    except Exception:self.telemetry_errors+=1
                elif f[0]=='RC' and len(f)==4:
                    # Old firmware's ambiguous CH5 policy is intentionally not accepted as safe AUTO.
                    try:
                        with self._rc_lock:self._rc={'mode':'LEGACY_UNSAFE','ch5':int(f[1]),'left':int(f[2]),'right':int(f[3]),'ch6':None,'ch7':None,'time':time.monotonic()}
                    except Exception:self.telemetry_errors+=1
                elif f[0] in ('ACK','DONE','NACK','ERR') and len(f)>=2:
                    try:self._events.append((f[0],int(f[1]),','.join(f[2:])))
                    except ValueError:self.telemetry_errors+=1
    def rc_state(self):
        self.poll()
        with self._rc_lock:
            r=dict(self._rc)
        if time.monotonic()-r['time']>0.35:return 'FAILSAFE_STOP',0.0,0.0
        return r['mode'],r['left']/255.0,r['right']/255.0
    def rc_details(self):
        self.poll()
        with self._rc_lock:return dict(self._rc)
    def _next_seq(self):self._seq=(self._seq+1)&0x7fffffff;return self._seq
    def drive(self,left,right,seq=None):
        if not self.motor_online:return False
        mode,_,_=self.rc_state()
        if mode!='AUTO':return False
        limit=float(self.cfg.get('safety',{}).get('max_command_fraction',0.20))
        l=int(max(-limit,min(limit,float(left)))*255);r=int(max(-limit,min(limit,float(right)))*255)
        return self.motor.send(f'DRIVE,{self._next_seq() if seq is None else int(seq)},{l},{r}')
    def hold(self,seq=None):
        """Refresh host watchdog with zero output without requesting an emergency stop."""
        if not self.motor_online:return False
        return self.motor.send(f'DRIVE,{self._next_seq() if seq is None else int(seq)},0,0')
    def stop(self,seq=None):
        if not self.motor_online:return False
        return self.motor.send(f'STOP,{self._next_seq() if seq is None else int(seq)}')
    def action(self,name,seq=None):
        if not self.mechanism_online:return False
        return self.mechanism.send(f'ACTION,{self._next_seq() if seq is None else int(seq)},{str(name).upper()}')
    def servo(self,servo,angle_deg,slew_deg_s,dwell_ms,seq=None):
        if not self.mechanism_online:return False
        angle=max(0.0,min(180.0,float(angle_deg)));slew=max(1.0,min(120.0,float(slew_deg_s)));dwell=max(0,min(10000,int(dwell_ms)))
        return self.mechanism.send(f'SERVO,{self._next_seq() if seq is None else int(seq)},{str(servo).upper()},{angle:.1f},{slew:.1f},{dwell}')
    def pop_action_event(self,sequence):
        self.poll()
        for i,e in enumerate(self._events):
            if e[1]==int(sequence):return self._events.pop(i)
        return None
    def cancel_action(self,seq=None):
        if self.mechanism_online:self.mechanism.send(f'CANCEL,{self._next_seq() if seq is None else int(seq)}')
        self.stop()
    def close(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():self._thread.join(timeout=1.5)
        self.stop()
        for d in set(self._devices.values()):d.close()
