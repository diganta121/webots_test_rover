"""Config-driven arm/dump step runner; movement and servo operations remain bounded."""
import time

class MechanismSequencer:
    def __init__(self,cfg,devices,drive_callback,stop_callback):
        self.cfg=cfg;self.devices=devices;self.drive=drive_callback;self.stop=stop_callback
        self.actions=cfg.get('mechanism',{}).get('sequences',{})
        self.kind=None;self.steps=[];self.index=0;self.state='IDLE';self.started=0.0;self.active_seq=None;self.error=None
        self.seq=10000;self.wait_deadline=0.0;self.wait_type=None
    def start(self,kind):
        if kind not in self.actions:raise ValueError(f'No mechanism sequence configured for {kind}')
        if not self.cfg.get('mechanism',{}).get('enabled',False):raise RuntimeError('Mechanism is disabled in config')
        if not self.devices.mechanism_online:raise RuntimeError('Mechanism ESP32 is not available')
        self.kind=kind;self.steps=list(self.actions[kind]);self.index=0;self.error=None;self.state='RUNNING'
        try:
            self._begin_step()
        except Exception as exc:
            self.fail(exc)
            raise
    def _next_seq(self):self.seq+=1;return self.seq
    def _begin_step(self):
        if self.index>=len(self.steps):self.stop();self.state='DONE';return
        step=self.steps[self.index];typ=step.get('type')
        self.stop()
        if typ=='servo':
            seq=self._next_seq();self.active_seq=seq
            ok=self.devices.servo(str(step['servo']),float(step['angle_deg']),float(step.get('slew_deg_s',30)),int(step.get('dwell_ms',300)),seq)
            if not ok: raise RuntimeError('mechanism serial write failed')
            self.wait_type='SERVO';self.started=time.monotonic();self.state='WAIT_SERVO'
        elif typ=='drive':
            direction=str(step.get('direction','forward')).lower();duration=float(step.get('duration_s',0));speed=float(step.get('speed_fraction',0.05))
            if direction=='reverse' and not self.cfg.get('safety',{}).get('allow_reverse_without_rear_sensor',False):
                raise RuntimeError('Reverse step blocked: rear clearance is not configured/verified')
            if duration<=0 or duration>float(self.cfg.get('mechanism',{}).get('max_drive_step_s',4.0)):
                raise ValueError('Mechanism drive duration outside configured safety bound')
            if speed<=0 or speed>float(self.cfg.get('safety',{}).get('max_command_fraction',0.20)):
                raise ValueError('Mechanism drive speed outside configured safety bound')
            sign=-1 if direction=='reverse' else 1
            if not self.drive(sign*speed,sign*speed): raise RuntimeError('motor drive command was not accepted')
            self.wait_deadline=time.monotonic()+duration;self.state='DRIVE_STEP'
        elif typ=='wait':
            d=float(step.get('duration_s',0));self.wait_deadline=time.monotonic()+max(0,d);self.state='WAIT_DELAY'
        else:raise ValueError(f'Unknown mechanism step type: {typ}')
    def update(self):
        if self.state in ('IDLE','DONE','ERROR'):return self.state
        now=time.monotonic()
        if self.state=='WAIT_SERVO':
            ev=self.devices.pop_action_event(self.active_seq)
            if ev:
                kind,_,detail=ev
                if kind=='DONE':
                    self.index+=1
                    try:self._begin_step()
                    except Exception as exc:self.fail(exc)
                elif kind in ('NACK','ERR'):self.fail(detail)
            elif now-self.started>float(self.cfg.get('mechanism',{}).get('action_timeout_s',15.0)):self.fail('servo action timeout')
        elif self.state=='DRIVE_STEP':
            step=self.steps[self.index]
            direction=-1.0 if str(step.get('direction','forward')).lower()=='reverse' else 1.0
            speed=float(step.get('speed_fraction',0.05))*direction
            self.drive(speed,speed)  # refresh the motor ESP watchdog throughout the timed pulse
            if now>=self.wait_deadline:
                self.stop();self.index+=1
                try:self._begin_step()
                except Exception as exc:self.fail(exc)
        elif self.state=='WAIT_DELAY':
            if now>=self.wait_deadline:
                self.index+=1
                try:self._begin_step()
                except Exception as exc:self.fail(exc)
        return self.state
    def fail(self,reason):
        if self.state=='WAIT_SERVO' and self.active_seq is not None:
            try:self.devices.cancel_action(self.active_seq)
            except Exception:pass
        self.stop();self.state='ERROR';self.error=str(reason)
    def abort(self):
        if self.active_seq is not None:self.devices.cancel_action(self.active_seq)
        self.stop();self.state='ERROR';self.error='aborted by operator'
