"""Laptop runtime: USB webcam + auto-discovered ESP32 motor/mechanism devices."""
import time, argparse
import cv2, numpy as np
from core.config import load_config
from core.navigation import MarkerNavigator
from vision.apriltag_vision import AprilTagVision
from hardware.serial_devices import DeviceManager


def camera_params(cfg, width, height):
    import yaml
    p = cfg['camera'].get('calibration_file')
    try:
        with open(p, 'r', encoding='utf-8') as f: data = yaml.safe_load(f)
        K = np.asarray(data['camera_matrix'], dtype=float)
        if K.shape == (3,3): return (K[0,0], K[1,1], K[0,2], K[1,2])
    except Exception: pass
    # Fallback is only approximate. Run calibrate_camera.py for metric pose accuracy.
    f = 0.9 * width
    return (f, f, width/2, height/2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='config/robot.yaml')
    ap.add_argument('--camera', type=int, default=None)
    ap.add_argument('--headless', action='store_true')
    args = ap.parse_args()
    cfg = load_config(args.config)
    index = args.camera if args.camera is not None else int(cfg['camera'].get('index',0))
    cap = cv2.VideoCapture(index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cfg['camera'].get('width',640)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cfg['camera'].get('height',480)))
    if not cap.isOpened(): raise RuntimeError(f'Cannot open USB webcam index {index}')
    ok, frame = cap.read()
    if not ok: raise RuntimeError('USB webcam opened but returned no frame')
    h,w = frame.shape[:2]
    params = camera_params(cfg,w,h)
    m=cfg['mission']
    vision=AprilTagVision(m['tag_family'],m['tag_size_m'],params,m['minimum_filter_votes'],m['max_pose_disagreement_m'],m['confirm_frames'])
    nav=MarkerNavigator(cfg)
    devices=DeviceManager(cfg)
    print('[BOOT] Laptop autonomy ready. Scanning for ESP32 devices...')
    seq=0; last_scan=0; last_drive=0
    try:
        while True:
            ok, frame=cap.read()
            if not ok:
                if devices.motor: devices.stop(seq)
                time.sleep(.05); continue
            now=time.monotonic()
            if now-last_scan > cfg['hardware'].get('discovery_interval_s',3):
                devices.scan(force=True); last_scan=now
                print('[DEVICES] motor=',bool(devices.motor),'mechanism=',bool(devices.mechanism))
            detections=vision.detect(frame)
            rc_mode, rc_left, rc_right = devices.rc_state() if devices.motor else ('NO_MOTOR',0.0,0.0)
            manual = (rc_mode == 'MANUAL')
            left,right,status=nav.update(detections, manual=manual)
            if devices.motor:
                if manual:
                    # ESP32 applies the physical RC stick commands locally; laptop does not fight it.
                    pass
                else:
                    devices.drive(left,right,seq)
                last_drive=now
            else:
                left=right=0.0
            if not args.headless:
                overlay=frame.copy()
                for tag_id,d in detections.items():
                    corners=np.asarray(d['tag'].corners,dtype=int)
                    cv2.polylines(overlay,[corners],True,(0,255,0),2)
                    cv2.putText(overlay,f'ID {tag_id} {d["votes"]}/{d["passes"]}',tuple(corners[0]),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),2)
                cv2.putText(overlay,f'{status["state"]} target={status["active_id"]} d={status["distance_m"]:.2f}m',
                    (10,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,255),2)
                cv2.putText(overlay,f'MODE: {rc_mode}  MOTOR ESP: {"ONLINE" if devices.motor else "MISSING - DRIVE INHIBITED"}',
                    (10,50),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0) if devices.motor else (0,0,255),2)
                cv2.imshow('Caterpillar autonomy - ESC to stop',overlay)
                if cv2.waitKey(1)&0xFF==27: break
            if devices.motor and now-last_drive>0.20 and rc_mode != 'MANUAL':
                devices.stop(seq)
            seq=(seq+1)%1000000
    finally:
        devices.stop(seq); devices.close(); cap.release(); cv2.destroyAllWindows()

if __name__=='__main__': main()
