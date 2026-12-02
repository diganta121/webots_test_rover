"""Webots probe controller for the v7 terrain worlds (used by tools/terrain_eval.py --probe; copied into a TEMP world folder, never run
on the rover). Supervisor: puts the rover at each pose of $PROBE_POSES (JSON [[x, y, z, yaw], ...]), lets it settle, saves the depth
image, the registered gray image, the depth camera's world pose, the camera accelerometer and the robot's 3D pose to $PROBE_OUT/pose_<i>.npz,
then quits Webots."""
import json
import os

import numpy as np
from controller import Supervisor

r = Supervisor()
ts = int(r.getBasicTimeStep())
try:
    rf = r.getDevice("camera depth")
    rf.enable(ts)
    ir = r.getDevice("camera ir")
    ir.enable(ts)
    acc = r.getDevice("camera accelerometer")
    acc.enable(ts)
    me = r.getSelf()
    node = r.getFromDevice(rf._tag)                      # the Python API wants the integer device tag
    out = os.environ["PROBE_OUT"]
    settle = float(os.environ.get("PROBE_SETTLE_S", "1.5"))
    os.makedirs(out, exist_ok=True)
    r.step(ts)
    for i, (x, y, z, yaw) in enumerate(json.loads(os.environ["PROBE_POSES"])):
        me.getField("translation").setSFVec3f([float(x), float(y), float(z)])
        me.getField("rotation").setSFRotation([0.0, 0.0, 1.0, float(yaw)])
        me.resetPhysics()
        for _ in range(max(1, int(settle * 1000 / ts))):
            if r.step(ts) == -1:
                break
        w, h = rf.getWidth(), rf.getHeight()
        d = np.array(rf.getRangeImage(), np.float32).reshape(h, w)
        g = np.frombuffer(ir.getImage(), np.uint8).reshape((ir.getHeight(), ir.getWidth(), 4))[:, :, :3].mean(2).astype(np.uint8)
        np.savez_compressed(os.path.join(out, f"pose_{i}.npz"), depth=d, gray=g, cam_pos=np.array(node.getPosition()),
                            cam_rot=np.array(node.getOrientation()).reshape(3, 3), fov=rf.getFov(), acc=np.array(acc.getValues()),
                            robot_pos=np.array(me.getPosition()), robot_rot=np.array(me.getOrientation()).reshape(3, 3), t=r.getTime())
    with open(os.path.join(out, "done.txt"), "w") as fh:
        fh.write("ok\n")
except Exception:
    import traceback
    with open(os.path.join(os.environ.get("PROBE_OUT", "."), "error.txt"), "w") as fh:
        fh.write(traceback.format_exc())
finally:
    r.simulationQuit(0)            # never leave Webots running
