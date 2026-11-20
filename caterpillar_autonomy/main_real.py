"""Stage-gated real rover runtime: USB camera + ESP32 motor/mechanism + optional LiDAR/IMU."""
import argparse, logging, math, time
from pathlib import Path
import cv2
import numpy as np
from core.config import load_config
from core.navigation import MarkerNavigator
from core.safety import SafetySupervisor
from estimation.pose_filter import PoseEKF, PoseUKF, quaternion_to_yaw, wrap_angle
from dynamics import SandModel
from vision.apriltag_vision import AprilTagVision
from hardware.serial_devices import DeviceManager
from hardware.lidar_serial import LidarSerialReader
from mission.manager import MissionManager
from mission.sequencer import MechanismSequencer


def camera_params(cfg,width,height):
    p=Path(cfg['camera'].get('calibration_file','config/camera_calibration.yaml'))
    if not p.is_absolute():p=(Path.cwd()/p).resolve()
    try:
        import yaml
        data=yaml.safe_load(p.read_text(encoding='utf-8'))
        K=np.asarray(data['camera_matrix'],dtype=float)
        if K.shape==(3,3):return (float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]))
    except Exception as e:logging.warning('Camera calibration unavailable (%s); using approximate intrinsics. Metric range will be unreliable.',e)
    f=0.9*width;return (f,f,width/2.0,height/2.0)


def main():
    ap=argparse.ArgumentParser(description='Caterpillar GPS-denied rover - staged autonomy runtime')
    ap.add_argument('--config',default='config/robot.yaml');ap.add_argument('--camera',type=int,default=None)
    ap.add_argument('--headless',action='store_true');ap.add_argument('--arm',action='store_true',help='explicit operator acknowledgement; config safety.allow_physical_motion must also be true')
    ap.add_argument('--no-drive',action='store_true',help='camera/telemetry only')
    args=ap.parse_args();cfg=load_config(args.config)
    log_path=Path('logs');log_path.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(levelname)s %(message)s',handlers=[logging.FileHandler(log_path/'real_runtime.log',encoding='utf-8'),logging.StreamHandler()])

    camera_index=int(cfg['camera'].get('index',0) if args.camera is None else args.camera)
    cap=cv2.VideoCapture(camera_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,int(cfg['camera'].get('width',640)));cap.set(cv2.CAP_PROP_FRAME_HEIGHT,int(cfg['camera'].get('height',480)))
    if not cap.isOpened():raise RuntimeError(f'Cannot open camera index {camera_index}')
    ok,first=cap.read()
    if not ok:cap.release();raise RuntimeError('Camera opened but no first frame received')
    h,w=first.shape[:2];params=camera_params(cfg,w,h)
    m=cfg['mission'];v=m.get('vision',{})
    vision=AprilTagVision(m['tag_family'],m['tag_size_m'],params,dropout_hold_frames=v.get('dropout_hold_frames',0),
                          fallback_on_miss=v.get('fallback_on_miss',True),min_decision_margin=v.get('min_decision_margin',0.0))
    nav=MarkerNavigator(cfg);mission=MissionManager(cfg);devices=DeviceManager(cfg);safety=SafetySupervisor(cfg)
    dashboard_cfg=cfg.get('dashboard',{});dashboard=None
    if dashboard_cfg.get('enabled',True):
        try:
            from dashboard.server import Dashboard
            dashboard=Dashboard(dashboard_cfg.get('host','127.0.0.1'),dashboard_cfg.get('port',8765))
        except ImportError as exc:
            logging.warning('Dashboard disabled because Flask is unavailable: %s',exc)
    if dashboard:dashboard.start()

    lidar_cfg=cfg.get('sensors',{}).get('lidar',{});lidar=None
    if lidar_cfg.get('enabled',False):
        port=lidar_cfg.get('port') or cfg.get('lidar',{}).get('port')
        if not port:logging.error('LiDAR enabled but no explicit sensors.lidar.port is configured')
        else:
            try:lidar=LidarSerialReader(port,lidar_cfg.get('baud',115200),max_line_bytes=lidar_cfg.get('max_line_bytes',4096),on_scan_record=lambda raw:None)
            except Exception as e:logging.exception('LiDAR serial open failed: %s',e)

    estimator_cfg=cfg.get('estimation',{});estimator=None;model=None;last_estimator_time=time.monotonic();last_imu_timestamp=None;imu_zero=None
    if estimator_cfg.get('enabled',False):
        track=cfg['physical_drive'].get('track_width_m')
        if not track or float(track)<=0:raise RuntimeError('Set measured physical_drive.track_width_m before enabling estimation')
        cls=PoseUKF if estimator_cfg.get('filter','ekf').lower()=='ukf' else PoseEKF
        estimator=cls(initial=estimator_cfg.get('initial_pose',[0,0,0]),process_noise=estimator_cfg.get('process_noise',[0.02,0.02,0.04]))
        d=cfg['physical_drive'];max_mps=math.pi*float(d['wheel_diameter_m'])*float(d['max_wheel_rpm'])/60.0*float(d.get('motor_response_calibration',0.75))
        model=SandModel(max_linear_speed_mps=max_mps,slip_scale_prior=float(estimator_cfg.get('slip',{}).get('prior_scale',0.75)),process_noise_scale=float(estimator_cfg.get('command_noise_scale',3.0)))
    else:max_mps=0.0

    devices.start_discovery();discovery_end=time.monotonic()+4.0
    while time.monotonic()<discovery_end and not devices.motor_online:time.sleep(0.05)
    logging.info('Devices motor=%s mechanism=%s',devices.motor_online,devices.mechanism_online)
    if devices.motor and devices.motor.firmware_version=='1':logging.error('Old motor firmware v1 detected; CH5 policy is ambiguous. Host motion remains inhibited.')

    if m.get('enabled',True):mission.start()
    current=mission.waypoint
    if current:nav.set_target(current['tag_id'],current.get('standoff_m'),current.get('offset_deg'))
    sequencer=MechanismSequencer(cfg,devices,lambda l,r:devices.drive(l,r),lambda:devices.hold())
    mechanism_state='IDLE';errors=[];seq=0;last_cmd=(0.0,0.0);last_frame=first;last_print=0.0
    physical_arm=bool(cfg.get('safety',{}).get('allow_physical_motion',False) and args.arm and not args.no_drive)
    if not physical_arm:logging.warning('Physical drive DISARMED. Set safety.allow_physical_motion=true and restart with --arm after Stage 0.')

    try:
        while True:
            ok,frame=cap.read()
            if not ok:
                devices.hold();time.sleep(0.02);continue
            now=time.monotonic();last_frame=frame
            try:detections=vision.detect(frame)
            except Exception as e:
                errors.append(f'VISION: {e}');errors=errors[-20:];logging.exception('Vision processing failed');detections={}
            rc_mode,rc_left,rc_right=devices.rc_state() if devices.motor_online else ('NO_MOTOR',0.0,0.0)
            if dashboard and dashboard.consume_retry() and nav.state=='TARGET_NOT_FOUND' and not safety.latched:
                nav.retry_search()
            if dashboard and dashboard.consume_stop():
                safety.latch('REMOTE_DASHBOARD_STOP')
                if sequencer.state not in ('IDLE','DONE','ERROR'): sequencer.abort(); mechanism_state='ABORTED'
            imu_sample=lidar.last_imu if lidar else None;imu_age=None if not imu_sample else now-imu_sample.receive_time_s
            lidar_age=None if not lidar else now-lidar.last_rx

            if rc_mode in ('STOP','MANUAL'):
                if sequencer.state not in ('IDLE','DONE','ERROR'):sequencer.abort();mechanism_state='ABORTED'
                mission.pause()
            elif rc_mode=='AUTO' and mission.state=='PAUSED' and not safety.latched:
                mission.resume();nav.retry_search()

            if estimator is not None:
                dt=max(0.0,min(0.25,now-last_estimator_time));last_estimator_time=now
                l,r=last_cmd;vl=l*max_mps;vr=r*max_mps
                slip=float(estimator_cfg.get('slip',{}).get('prior_scale',0.75)) if estimator_cfg.get('slip',{}).get('enabled',False) else 1.0
                estimator.predict(vl,vr,dt,float(cfg['physical_drive']['track_width_m']),slip_scale=slip,noise_scale=float(estimator_cfg.get('command_noise_scale',3.0)))
                if imu_sample and cfg.get('sensors',{}).get('imu',{}).get('enabled',False):
                    try:
                        yaw=quaternion_to_yaw(imu_sample.quaternion_wxyz)+math.radians(float(cfg['sensors']['imu'].get('quaternion_yaw_offset_deg',0.0)))
                        if imu_zero is None:imu_zero=yaw
                        yaw=wrap_angle(yaw-imu_zero)
                        estimator.update_yaw(yaw,float(estimator_cfg.get('imu_yaw_variance',0.03)))
                    except Exception as e:errors.append(f'IMU: {e}');errors=errors[-20:]

            allowed_by_config=physical_arm and mission.state not in ('FAULT','COMPLETE')
            can_update=allowed_by_config and rc_mode=='AUTO' and not safety.latched and mission.state not in ('MECHANISM','PAUSED','IDLE')
            left=right=0.0;nav_status=nav.status()
            if mission.state=='NAVIGATING' and current and can_update:
                left,right,nav_status=nav.update(detections,now,enabled=True)
                if nav_status['state']=='ARRIVED':
                    event=mission.on_arrival()
                    if event['kind'] in ('EXCAVATE','DUMP'):
                        try:sequencer.start(event['kind']);mechanism_state='RUNNING'
                        except Exception as e:mission.on_mechanism_error(e);mechanism_state='ERROR';errors.append(str(e));errors=errors[-20:]
                    elif event['kind']=='ADVANCED':
                        current=mission.waypoint
                        if current:nav.set_target(current['tag_id'],current.get('standoff_m'),current.get('offset_deg'))
                    elif event['kind']=='COMPLETE':mission.state='COMPLETE'
            elif mission.state=='MECHANISM' and allowed_by_config and rc_mode=='AUTO' and not safety.latched:
                hold=devices.hold();mechanism_state=sequencer.update()
                if mechanism_state=='DONE':
                    mission.on_mechanism_done();current=mission.waypoint
                    if current:nav.set_target(current['tag_id'],current.get('standoff_m'),current.get('offset_deg'))
                elif mechanism_state=='ERROR':mission.on_mechanism_error(sequencer.error);errors.append(sequencer.error);errors=errors[-20:]
            else:
                if devices.motor_online:devices.hold()
                if mission.state=='NAVIGATING':nav_status=nav.status()

            if mission.state=='FAULT':safety.latch('MISSION_FAULT')
            decision=safety.evaluate(left,right,rc_mode,devices.motor_online,cap.isOpened(),imu_age,lidar_age,
                                     external_stop=False)
            if not physical_arm or args.no_drive:
                decision.allowed=False;decision.left=decision.right=0.0;decision.state='DISARMED';decision.reason='CLI_OR_CONFIG_DISARMED'
            if mission.state in ('PAUSED','IDLE','FAULT','COMPLETE') or rc_mode!='AUTO':
                decision.allowed=False;decision.left=decision.right=0.0
            if decision.allowed:
                if mission.state=='NAVIGATING':devices.drive(decision.left,decision.right)
                last_cmd=(decision.left,decision.right)
            else:
                if devices.motor_online:devices.hold()
                last_cmd=(0.0,0.0)
            if mission.state=='COMPLETE':devices.stop();logging.info('MISSION COMPLETE after %d cycles',mission.cycles_total)

            if now-last_print>2.0:
                last_print=now
                logging.info('rc=%s mission=%s cycle=%s/%s target=%s nav=%s d=%.2f bearing=%.1f motor=%s mechanism=%s safety=%s',
                    rc_mode,mission.state,mission.cycle+1,mission.cycles_total,nav.target_id,nav.state,nav.distance,math.degrees(nav.bearing),
                    devices.motor_online,devices.mechanism_online,decision.reason)
            status={
                'mode':rc_mode,'mission_state':mission.state,'cycle':mission.cycle+1,'cycles_total':mission.cycles_total,
                'active_id':nav.target_id,'state':nav_status.get('state'),'distance_m':nav.distance,'bearing_deg':math.degrees(nav.bearing),
                'left_command':last_cmd[0],'right_command':last_cmd[1],'mechanism_state':mechanism_state,
                'safety_state':decision.state+':'+decision.reason,
                'hardware':{'motor':devices.motor_online,'mechanism':devices.mechanism_online,'camera':cap.isOpened(),'lidar':bool(lidar),'imu':bool(imu_sample)},
                'estimator':{} if estimator is None else {'type':estimator_cfg.get('filter','ekf'),'pose':estimator.x.tolist(),'covariance_trace':estimator.covariance_trace,'last_nis':estimator.last_nis},
                'lidar':{} if lidar is None else lidar.status(),'errors':errors[-10:]}
            if dashboard:dashboard.update(status,frame)
            if not args.headless:
                overlay=frame.copy()
                for tid,item in detections.items():
                    corners=np.asarray(item['tag'].corners,dtype=int);cv2.polylines(overlay,[corners],True,(0,255,0),2)
                    cv2.putText(overlay,f'ID {tid} {item.get("decision_margin",0):.0f}',tuple(corners[0]),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),2)
                cv2.putText(overlay,f'{mission.state} / {nav.state} target={nav.target_id} cycle={mission.cycle+1}/{mission.cycles_total}',(10,24),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),2)
                cv2.putText(overlay,f'RC={rc_mode} motor={devices.motor_online} mech={devices.mechanism_online} safety={decision.reason}',(10,48),cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,0),1)
                cv2.imshow('Caterpillar autonomy - ESC to stop',overlay)
                if cv2.waitKey(1)&0xFF==27:break
            if mission.state=='COMPLETE':
                devices.stop();time.sleep(0.1);break
    except KeyboardInterrupt:logging.warning('Keyboard interrupt')
    except Exception as e:
        logging.exception('Fatal runtime exception: %s',e);devices.stop();raise
    finally:
        devices.stop();devices.close();cap.release()
        if lidar:lidar.close()
        cv2.destroyAllWindows()

if __name__=='__main__':main()
