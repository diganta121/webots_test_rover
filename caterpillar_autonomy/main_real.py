"""Laptop runtime: USB webcam + two auto-discovered ESP32 controllers."""
import time, argparse
import cv2
import numpy as np
from core.config import load_config
from core.navigation import MarkerNavigator
from vision.apriltag_vision import AprilTagVision
from hardware.serial_devices import DeviceManager
from mechanisms.excavation_sequence import ExcavationSequence, DumpSequence
from dashboard.server import Dashboard


def camera_params(cfg, width, height):
    import yaml
    p = cfg['camera'].get('calibration_file')
    try:
        with open(p, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
        K = np.asarray(data['camera_matrix'], dtype=float)
        if K.shape == (3,3):
            return (K[0,0], K[1,1], K[0,2], K[1,2])
    except Exception:
        pass
    # Approximate fallback; run camera calibration for metric range accuracy.
    f = 0.9 * width
    return (f, f, width/2, height/2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='config/robot.yaml')
    ap.add_argument('--camera', type=int, default=None)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--motor-backend', choices=['esp32','smartelex10d','none'], default=None,
                    help='Select normal ESP32 serial, SmartElex 10D serial, or vision-only test.')
    ap.add_argument('--motor-port', default=None, help='Explicit SmartElex COM port, e.g. COM7.')
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.motor_backend:
        cfg.setdefault('hardware', {})['motor_backend'] = args.motor_backend
    if args.motor_port:
        cfg.setdefault('hardware', {})['smartelex_port'] = args.motor_port
    index = args.camera if args.camera is not None else int(cfg['camera'].get('index',0))
    cap = cv2.VideoCapture(index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cfg['camera'].get('width',640)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cfg['camera'].get('height',480)))
    if not cap.isOpened():
        raise RuntimeError(f'Cannot open USB webcam index {index}')
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError('USB webcam opened but returned no frame')
    h,w = frame.shape[:2]
    params = camera_params(cfg,w,h)
    m=cfg['mission']
    vision=AprilTagVision(m['tag_family'],m['tag_size_m'],params,
        1,m['max_pose_disagreement_m'],1,m.get('average_frames',5),m.get('dropout_hold_frames',2))
    nav=MarkerNavigator(cfg)
    devices=DeviceManager(cfg)
    dc=cfg.get('dashboard',{})
    dashboard=Dashboard(dc.get('host','127.0.0.1'),dc.get('port',8765)) if dc.get('enabled',True) else None
    if dashboard: dashboard.start()
    excavation=ExcavationSequence(cfg, devices)
    excavation_started=False
    dump_sequence=DumpSequence(devices)
    dump_started=False
    print('[BOOT] Laptop autonomy ready.')
    print('[DRIVE] Physical wheel dia=160 mm, max=50 RPM, encoders disabled.')
    print('[BOOT] Motor backend:', cfg.get('hardware', {}).get('motor_backend', 'esp32'))
    if cfg.get('hardware', {}).get('motor_backend') == 'smartelex10d':
        print('[BOOT] SmartElex has no documented handshake/feedback; using configured COM port.')
    else:
        print('[BOOT] Discovering ESP32_ROVER and ESP32_MECHANISM independently...')
    devices.start_discovery()
    # Give both boards a chance to identify before the rover is allowed to navigate.
    discovery_deadline = time.monotonic() + float(cfg['hardware'].get('initial_discovery_wait_s', 6.0))
    backend = cfg.get('hardware', {}).get('motor_backend', 'esp32')
    while time.monotonic() < discovery_deadline and (
            (backend in ('esp32', 'auto') and devices.motor is None) or
            (cfg.get('hardware', {}).get('discover_mechanism_esp', True) and devices.mechanism is None)):
        time.sleep(0.05)
    print('[DEVICES] startup result: motor=', bool(devices.motor), 'backend=', backend, 'mechanism=', bool(devices.mechanism))
    seq=0
    try:
        while True:
            ok, frame=cap.read()
            if not ok:
                if devices.motor: devices.stop(seq)
                time.sleep(.05)
                continue
            now=time.monotonic()
            detections=vision.detect(frame)
            rc_mode, _, _ = devices.rc_state() if devices.motor else ('NO_MOTOR',0.0,0.0)
            manual = (rc_mode == 'MANUAL')
            left,right,status=nav.update(detections, manual=manual)

            # Abort an active mechanism transaction if the RC pilot takes control.
            if manual and excavation_started:
                devices.stop(seq)
                excavation.update(manual=True)
            if manual and dump_started:
                devices.stop(seq)
                dump_sequence.update(manual=True)

            # The excavation waypoint is held until the mechanism transaction completes.
            if status.get('state') == 'EXCAVATION_READY':
                if not devices.mechanism:
                    if not excavation_started:
                        print('[CAPABILITY][MISSING] Mechanism ESP32; skipping arm/dump hardware action.')
                        nav.release_excavation_waypoint()
                        excavation_started=False
                else:
                    if not excavation_started:
                        devices.stop(seq)
                        excavation.start()
                        excavation_started=True
                    seq_state=excavation.update(manual=manual)
                    if seq_state == 'DONE':
                        nav.release_excavation_waypoint()
                        excavation_started=False
                    elif seq_state == 'ERROR':
                        devices.stop(seq)
                        print('[MISSION][FAULT]', excavation.error)
                        # Remain stopped at excavation waypoint; do not silently continue.

            # Dump waypoint: actuate dump servo only after marker 1 is reached.
            if status.get('state') == 'DUMP_READY':
                if not devices.mechanism:
                    if not dump_started:
                        print('[CAPABILITY][MISSING] Mechanism ESP32; skipping dump action.')
                        nav.release_dump_waypoint()
                else:
                    if not dump_started:
                        devices.stop(seq)
                        dump_sequence.start()
                        dump_started=True
                    dump_state=dump_sequence.update(manual=manual)
                    if dump_state == 'DONE':
                        nav.release_dump_waypoint()
                        dump_started=False
                    elif dump_state == 'ERROR':
                        devices.stop(seq)
                        print('[MISSION][FAULT]', dump_sequence.error)

            # During the sequence, its own timed-drive state owns the motor output.
            if devices.motor:
                if not manual and not (excavation_started and excavation.state not in ('IDLE','DONE','ERROR','SKIPPED')) and not (dump_started and dump_sequence.state not in ('IDLE','DONE','ERROR','SKIPPED')):
                    devices.drive(left,right,seq)
                elif manual:
                    # ESP32 owns manual drive locally; host never fights RC.
                    pass
            else:
                left=right=0.0

            if seq % 25 == 0:
                print('[VISION] visible_ids=', vision.last_seen_ids, 'active_id=', nav.active_id)
                print('[NAV]', status, 'motor_backend=', backend, 'motor_online=', bool(devices.motor))
            if not args.headless:
                overlay=frame.copy()
                for tag_id,d in detections.items():
                    corners=np.asarray(d['tag'].corners,dtype=int)
                    cv2.polylines(overlay,[corners],True,(0,255,0),2)
                    cv2.putText(overlay,f'ID {tag_id} {d["votes"]}/{d["passes"]}',
                        tuple(corners[0]),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),2)
                cv2.putText(overlay,
                    f'{status["state"]} target={status["active_id"]} d={status.get("distance_m",0):.2f}m',
                    (10,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,255),2)
                cv2.putText(overlay,
                    f'MODE: {rc_mode} MOTOR: {"ONLINE" if devices.motor else "MISSING"} MECH: {"ONLINE" if devices.mechanism else "MISSING"}',
                    (10,50),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,255,0) if devices.motor else (0,0,255),2)
                if excavation_started:
                    cv2.putText(overlay,f'EXCAVATION: {excavation.state}',
                        (10,75),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,200,255),2)
                cv2.imshow('Caterpillar autonomy - ESC to stop',overlay)
                if cv2.waitKey(1)&0xFF==27:
                    break

            # Host watchdog refresh. ESP32 independently stops if this stream disappears.
            if devices.motor and not manual and not (excavation_started and excavation.state == 'ERROR'):
                if not excavation_started:
                    pass
            if dashboard:
                dets={}
                for tid,item in detections.items():
                    pt=np.asarray(item.get('pose_t',[0,0,0])).reshape(3)
                    dets[str(tid)]={'distance_m':float(np.linalg.norm(pt)),
                        'votes':int(item.get('votes',0)),
                        'average_frames':int(item.get('average_frames',1)),
                        'held':bool(item.get('held',False))}
                dashboard.update({
                    'mode':rc_mode,'state':status.get('state'),'active_id':status.get('active_id'),
                    'distance_m':status.get('distance_m'),'bearing_deg':status.get('bearing_deg'),
                    'filter_votes':status.get('filter_votes',0),'filter_passes':5,
                    'left_command':float(left),'right_command':float(right),
                    'excavation_state':excavation.state,'dump_state':dump_sequence.state,
                    'hardware':{'motor':bool(devices.motor),'motor_backend':backend,'mechanism':bool(devices.mechanism),
                        'camera':bool(cap.isOpened()),'flysky':rc_mode!='NO_RECEIVER',
                        'encoders':bool(cfg.get('optional',{}).get('use_encoders',False)),
                        'imu':bool(cfg.get('optional',{}).get('use_imu',False))},
                    'detections':dets,'landmark_map':status.get('landmark_map',{}),
                    'robot_pose_estimate':status.get('robot_pose_estimate',{})
                },overlay if not args.headless else frame)
            seq=(seq+1)%1000000
    finally:
        devices.stop(seq)
        devices.close()
        cap.release()
        cv2.destroyAllWindows()

if __name__=='__main__':
    main()
