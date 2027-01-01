"""AutonomyCore: one shared core used by the Webots controller, the real rover and the kinematic simulator.
Call step(frame) at your control rate; it returns a DriveCommand (m/s, rad/s + optional mechanism action).

Per step:  IMU (attitude, velocity, slip; every sample of the batch) -> odometry choice (encoders > IMU > command model;
           heading: IMU > camera gyro > command model) -> pose filter predict (UKF by default)
           -> camera frame to the vision worker; finished results (tags, VO, camera gyro) moved from their CAPTURE time
              to now with the odometry history, then tag fixes (+IMU re-zero), marker memory, camera coverage
           -> LiDAR (deskew, latency, landmarks, scan matching, keyframes, loop closure, gated map update)
           -> depth camera (obstacles, craters) -> YOLO results -> navigator / mission -> safety + ramps -> telemetry
Timing of every section is in status['timing'] (ms, smoothed) so slow parts show up on the dashboard.
"""
import collections
import dataclasses
import math
import time

import numpy as np

from . import navigator as nv
from . import runinfo
from .config import ROOT, world_kind
from .arena_edge import ArenaEdge, box_marks, search_cfg, walls_allowed
from .wall_fix import WallFix, one_line
from .pose_error import DrawnWith, PoseError
from .depth import DepthProcessor
from .channels import Channel, PoseHistory, compose_pose, pts_to_now, to_now
from .ekf import pair_yaw, tag_fix, tag_fix_with_yaw
from .tag_guard import between, flip_agrees, guard_cfg, heading_wrong, noise_factor, pair_sigma, tag_pairs
from .tag_heading import TagHeading
from .lanes import Lanes, settings as lane_settings
from .explore import CoverageMap, SearchPlanner
from .marker_memory import MarkerMemory
from .ukf import filter_kind, make_pose_filter
from .odomfuse import LidarOdom, OdomFuse, WayDriven, vo_measurement
from .workers import VisionWorker
from .encoders import FAULT, EncoderHealth, EncoderOdometry, RawCounts
from .explorer import LIDAR as LIDAR_ONLY, ExternalDrive, SensorWatch
from .imu import ImuHeading
from .imu_motion import ImuMotion
from .map_keep import MapKeep
from .motor_watch import MotorWatch
from .odomwatch import OdomWatch
from .lidar_proc import OccupancyGrid, corridor_clearance, filter_scan
from .selfmask import SelfMask, selfmask_cfg
from .tagdepth import TagDepthWatch
from .mathutil import Pose2D, clamp, wrap
from .memory import WorldMemory
from .metrics import CollectionMetric, OdomCompare, WheelMetrics
from .mission import Mission, role_problems
from .narrate import narrate, narrate_context
from .safety import SOURCES, SafetySupervisor
from .timeline import Timeline
from .timing import Timing
from .turntune import TurnTune
from .watchdog import Watchdog
from .simspeed import speed_factor
from .slam import Slam, detect_circles
from .types import DriveCommand, LidarScan, SensorFrame
from .vision import CameraModel, TagDetector, to_gray
from .vo import GroundVO, VisualGyro
from .stop_memory import BlindWatch, YoloMemory
from .yolo import ObstacleMap, YoloManager
from .sensor_guard import SensorGuard
from .rear_tags import RearTrust, same_mount, to_obs
from .start_fix import StartFix, start_fix_cfg
from . import keepin
from .tagcal import TagCalibration
from .zones import PoseCheck, ZoneMap

TRACKS = ["cmd", "enc", "imu", "vo", "vio", "ekf", "slam", "truth"]
REF_DT = 0.05            # control step the filter noise settings were chosen for (20 Hz); other rates are scaled to the same noise per second


def camera_stall_check(cs, T, min_expect_m=0.3, min_fraction=0.25):
    """Pure decision of AutonomyCore._camera_stall. cs = [(t, v, {tag id: (range_m, bearing)})] over the window of T seconds.
    A tag in view in both the first and the last quarter must have changed its range by at least `min_fraction` of the travel
    commanded BETWEEN those two groups of samples (a tag that drifts out of view early leaves its last samples well before the
    window end, so the whole-window travel would over-state what the range should have done). Whether the rover drove enough to
    judge (`min_expect_m`) still uses the whole-window travel. Returns the fault text, or None.
    EVERY tag that can be judged must stand still: a tag leaving the picture gave two last ranges 0.5 m too long and stopped a rover
    whose other tag came closer all the time (tests/test_arena.py seed 1, 2026-12-23).
    The pictures BETWEEN the two groups must say the same: a tag that comes into the picture is measured 0.2 m wrong at its edge for two pictures, and
    those two were the whole first group (6.29, then 6.50 -> 6.21 m: stopped while it drove, test_sim_missions seed 4, 2026-12-26)."""
    stuck = None
    cum = [0.0]                                      # commanded travel up to each sample
    for a, b in zip(cs, cs[1:]):
        cum.append(cum[-1] + abs(b[1]) * (b[0] - a[0]))
    travel = cum[-1]
    q = max(2, len(cs) // 4)
    for tid in sorted(set().union(*(e[2].keys() for e in cs[:q]))):
        i0 = [i for i in range(q) if tid in cs[i][2]]
        i1 = [i for i in range(len(cs) - q, len(cs)) if tid in cs[i][2]]
        if len(i0) < 2 or len(i1) < 2:
            continue
        r0 = [cs[i][2][tid] for i in i0]
        ra, rb = float(np.median([r for r, _ in r0])), float(np.median([cs[i][2][tid][0] for i in i1]))
        cosb = abs(math.cos(float(np.median([b for _, b in r0]))))
        expect = travel * cosb
        span = float(np.interp(np.mean(i1), range(len(cum)), cum) - np.interp(np.mean(i0), range(len(cum)), cum)) * cosb
        if expect <= min_expect_m:
            continue
        if abs(rb - ra) >= min_fraction * span:
            return None
        seen = np.array([(cum[i], cs[i][2][tid][0]) for i in range(len(cs)) if tid in cs[i][2]])
        a, b = np.triu_indices(len(seen), 1)
        far = seen[b, 0] - seen[a, 0] > 0.3 * span                       # median slope over all pairs: half of the pictures must be wrong to fool it
        if far.any() and abs(np.median((seen[b, 1] - seen[a, 1])[far] / (seen[b, 0] - seen[a, 0])[far])) >= min_fraction * cosb:
            return None
        if stuck is None:
            stuck = (f"not moving: driving {travel:.2f} m worth for {T:g} s but tag {tid} stays at {ra:.2f} -> {rb:.2f} m "
                     f"(expected ~{span:.2f} m change). Pushing a rock / wall or dug in: stopped (safety.camera_stall_s)")
    return stuck


class AutonomyCore:
    def __init__(self, cfg, camera=None, logger=None):
        self.cfg = cfg
        self.f = cfg["features"]
        self.logger = logger
        self.events = []
        self.t_prev = None
        self.cam = camera or CameraModel.from_config(cfg, ROOT)
        self.detector = TagDetector(cfg, self.cam) if self.f["camera"] else None
        self.imu = ImuHeading(cfg)
        self.motion = ImuMotion(cfg, self.imu.mount)
        self.motor_watch = MotorWatch(cfg)          # 'motors not moving' (motor_watch.py): stop, try again, fault
        self.odo, self.health = EncoderOdometry(cfg), EncoderHealth(cfg)
        self.wheelm, self.compare, self.collect = WheelMetrics(cfg), OdomCompare(), CollectionMetric()
        self.ekf = make_pose_filter(cfg, self._event)
        self.tag_fixes = collections.deque(maxlen=400)   # (capture t, x, y, yaw of the robot implied by the tag, range, tag id, went into the position): tag noise self-test
        self.tag_shift = np.zeros(2)       # sum of all position corrections by tags (m, arena axes): what a tag look changed
        self._held_t = -math.inf          # latest picture whose tags would move the position and were not believed (recovery.py doubt)
        self._carry = {}                  # doubt recovery: tag id -> (t, sighting, marker, odometry pose) of a tag seen before the rover turned
        self._flips = []                  # claims of a large heading change (ekf.tag_guard, _flip_held)
        self._wall_shift = [0.0, 0.0]      # the same from the arena walls, since it was last reported
        self.manual_now = False            # the RC switch says manual in this step
        self._still_by = ""                                       # who says that the rover stands: "command" | "camera" (_heading_still)
        self.tagh = TagHeading(cfg, self._event)      # position and heading together from the tags; gyro drift learned while standing (tag_heading.py)
        self.drawn_with = DrawnWith()     # how sure the position was when each part of the map was drawn (ekf.uncertainty.map_floor)
        self.pose_error = PoseError()      # systematic part of the pose error + distance scale learned from tags (pose_error.py)
        self.hist = PoseHistory()          # odometry-frame pose over time: moves delayed measurements to "now"
        self.tm = Timing()                 # per-section timing windows (p50 / p95 / max), dashboard timing card + graphs
        self._acc = {}                     # ms per section in the tick being run
        self._t_sec = None
        self.wd = Watchdog(cfg)
        self.guard = SensorGuard(cfg)
        self._imu_lie = False
        self.chain = {}                    # command chain of the last tick: nav -> safety -> ramps (-> mixer -> line, filled by the App)
        self.narr_hist = collections.deque(maxlen=20)       # (t, wall time, text) at every change of situation
        self._narr_key = None
        self._status_t = -1e9
        self._ch5 = None
        self._wd_fault = ""
        self._vis_beat_t = None
        # ai branch: monocular depth as a camera-only obstacle source (pseudo-LiDAR over the camera FOV); it also needs the map grid
        self._md_on = bool(self.f["camera"] and ((cfg.get("ai") or {}).get("monodepth") or {}).get("enabled"))
        self.learned = world_kind(cfg) == "learned"   # world.kind: the room is unknown, the map is learned (MAPPING.md)
        self.range_src = self._range_source()        # lidar | depth | None: which sensor builds the grid / feeds SLAM (V7: LiDAR optional)
        self.grid = self._fresh_grid() if (self.range_src or self._md_on) else None
        self.slam = Slam(cfg, self._event) if (self.f["slam"] and self.range_src) else None
        self._depth_scan_n = 0
        self._tr_step_t = -1e9                       # time of the last picture that went into the floor map
        self.route = None                            # terrain.route: the time-optimal way (built with the first floor map)
        self.lanes = Lanes(cfg) if lane_settings(cfg)["enabled"] else None      # ground driven in this run: faster next time, and reversing up to 2 m on it
        self.terrain = None                          # V7 3D terrain (terrain.enabled + depth): local map -> safety, global map -> planner
        if self.f.get("depth") and (cfg.get("terrain") or {}).get("enabled"):
            from .terrain.runtime import TerrainRuntime
            self.terrain = TerrainRuntime(cfg, self._event, worker=not (cfg.get("runtime") or {}).get("deterministic", False))
        self.terrain_stats = {}
        self.terrain_off = ""                        # why the terrain stack was switched off (an exception in it): the rover goes on without it
        self._soft_m3, self._soft_tr = None, None    # planner soft cost layers (layer, gain) of the 3D map and of the terrain classes; the grid gets their cell-wise maximum
        self._tr_grid, self._tr_key, self._tr_use_t = None, None, -1e9
        self.stvl = None                             # v8 spatio-temporal voxel layer (stvl.py): depth cloud + LiDAR -> voxels -> planner layer + safety points
        if (cfg.get("stvl") or {}).get("enabled") and (self.f.get("depth") or self.f.get("lidar")):
            from .stvl import Stvl
            self.stvl = Stvl(cfg)
        self.depth = DepthProcessor(cfg) if self.f["depth"] else None
        self.map3d, self.map3d_off = None, ""         # persistent 3D map (map3d.py): depth -> voxels in the arena frame -> file -> back at the next start
        self._m3_dist_total, self._m3_last_odo, self._m3_grid, self._m3_key, self._m3_t = 0.0, None, None, None, -1e9
        self._m3_use_t, self._m3_slow, self._m3_stop = -1e9, np.zeros((0, 2)), np.zeros((0, 2))
        if (cfg.get("map3d") or {}).get("enabled") and self.depth is not None:
            try:
                from .map3d import Map3D
                self.map3d = Map3D(cfg, self._event)
                self.depth.want_points = True
            except Exception as e:                                          # noqa: BLE001
                self.map3d_off = f"build: {e!r}"
                self._event(f"3D map not built: {e!r}", "ERROR", "depth")
        # v8: self-detection mask (parts of the rover the LiDAR / depth camera see) and the depth marker check; both do nothing without data
        self.selfmask = SelfMask(cfg, self._event) if (self.f["lidar"] or self.f["depth"]) and selfmask_cfg(cfg)["enabled"] else None
        if self.selfmask is not None:
            self.selfmask.load()
        self.odow = OdomWatch(cfg)                   # odometry source switches, honest drift, slip, pose jumps, counts_per_rev proposal
        self._odw_tag_t = None
        self._jump_t = 0.0
        self._stuck = ""                             # why no allowed move is left (tilt stop + reverse run used up), recovery.stuck_text
        self.live_warn = {}                          # key -> problem text shown in the health panel (selfmask / tagdepth live checks)
        self.tagdepth = TagDepthWatch(cfg, self.cam, self._event) if (self.f["depth"] and self.f["camera"]
                                                                   and (cfg.get("tagdepth") or {}).get("live_check", True)) else None
        # depth obstacles that left the view (closer than the minimum range, to the side) stay remembered for safety (near_memory.py)
        self.near_mem = None
        self.yolo_mem, self.blind_watch = YoloMemory(cfg), BlindWatch(cfg)          # stop_memory.py: only ever ADD stop reasons
        if self.depth is not None and float(cfg["depth"].get("memory_s", 20.0) or 0.0) > 0.0:
            from .near_memory import NearMemory
            self.near_mem = NearMemory(cfg)
        # rocks remembered in the corrected position frame until their spot is looked at again (rockmap.py, docs/PLAN_ROCKS.md): a real stop source
        # ("depth_rock"). Any exception switches it off (_rock_fail) and the rover goes on with the other sources.
        self.rockmap, self.rock_off = None, ""
        if self.depth is not None and (cfg.get("rockmap") or {}).get("enabled"):
            try:
                from .rockmap import RockMap
                self.rockmap = RockMap(cfg, self._event)
            except Exception as e:                                          # noqa: BLE001
                self.rock_off = f"build: {e!r}"
                self._event(f"rock memory not built: {e!r}", "ERROR", "depth")
        # jam detection (jam.py): wheels turn, the depth pictures say "stood still". A missing / broken module leaves the core as it was.
        self.jam, self.driven, self._jam_t0, self.jam_off = None, None, None, ""
        if self.depth is not None and (cfg.get("jam") or {}).get("enabled"):
            try:
                from .jam import DrivenGround, JamWatch
                self.jam, self.driven = JamWatch(cfg), DrivenGround(cfg)
            except Exception as e:                                          # noqa: BLE001
                self.jam_off = f"build: {e!r}"
                self._event(f"jam detection not built: {e!r}", "ERROR", "depth")
        self.obstacles = ObstacleMap(cfg)
        self._load_obstacle_prior()
        self.yolo = YoloManager(cfg, self.cam, self._event) if self.f["yolo"] else None
        if self.yolo:
            self.yolo.map = self.obstacles
        self.edge = ArenaEdge(cfg)                                  # virtual walls + 'outside the arena' filter (acrylic walls, people)
        self.wall_fix = None if (not walls_allowed(cfg) or self.learned or self.edge.acrylic or not cfg["ekf"].get("wall_fix", True)) else \
            WallFix(cfg["sim"]["arena"]["w"], cfg["sim"]["arena"]["h"])       # zone missions: x / y from the known outer walls
        self.edge_stats = dict(lidar_out=0, yolo_out=0, fence=0)
        if not walls_allowed(cfg):
            self._event("arena walls are not used (competition.no_walls): no position fix, map, route or stop comes from them", "INFO", "core")
        elif cfg["profile"] == "hardware":
            self._event("arena walls ARE used (position, map, stops): not allowed in a CAC 2027 run, start that with --no-walls", "WARN", "core")
        self.zonemap, self.pcheck = ZoneMap(cfg), PoseCheck(cfg)    # where we are in the arena + is the pose believable (dashboard, narrative)
        try:
            self.role_warnings = role_problems(cfg)        # mission roles in the wrong zone (2026 rules): health panel + run log
            self.role_warnings += list(cfg.get("_config_warnings") or []) + list(cfg.get("_config_notes") or [])     # user_overrides.yaml entries dropped (wrong type)
        except Exception as e:                             # advisory only: never stops the rover from starting
            self.role_warnings = [f"mission role check failed: {e!r}"]
        self.zone, self.plaus, self._zone_key = None, None, None
        self.seen_objects = []                 # (label, kind, x, y, t) of what the YOLO models saw lately, in the robot frame of the last result
        self._seen_t = -1e9
        self.raw_counts, self._raw_txt = RawCounts(cfg), ""
        self._idle_s = self._lift_s = self._noimu_s = 0.0
        self._ratio = 1.0
        self._spin_s, self._spin_r = 0.0, 1.0
        self.start_refused = False
        self.vo = GroundVO(cfg, self.cam) if (self.f["vo"] and self.f["camera"]) else None
        fu = cfg["odometry"].get("fuse") or {}
        self.fuse = OdomFuse(cfg, self._event) if fu.get("enabled") else None      # cameras + LiDAR correct the wheel distance (odomfuse.py)
        self.lodo = LidarOdom(fu) if self.fuse is not None and self.f["lidar"] and fu.get("lidar", True) and walls_allowed(cfg) else None      # scans of the walls
        self._lodo_base, self._dl, self.fuse_error = None, 0.0, ""
        self._att_log = collections.deque(maxlen=300)          # (t, roll, pitch) of every control step: the attitude of a picture taken a little earlier
        self._vo_depth = collections.deque(maxlen=6)           # the last depth frames, for the picture of the same moment
        self._vo_wait, self._vo_ran = collections.deque(maxlen=4), -math.inf
        self._lvl = (-math.inf, True)
        self.vgyro = VisualGyro(cfg, self.cam) if (self.f["camera"] and cfg["vo"].get("visual_gyro", True)) else None
        self.vg_rate = Channel("camera_gyro", 64, hold_s=cfg["vo"].get("visual_gyro_hold_s", 0.35))
        self.vg_last = None
        self.vg_pending = 0.0                  # camera-gyro angle measured but not yet used by the odometry
        self._event(self._sources_line(), "INFO", "core")
        rt = cfg.get("runtime", {})
        vmode = rt.get("vision_worker", "auto")
        if vmode == "auto":
            vmode = "thread" if cfg["profile"] == "hardware" else "inline"
        self.deterministic = bool(rt.get("deterministic", False))
        if self.deterministic:               # tests: the result must not depend on the CPU load (REGR-E, V8_REGR_NOTES.md)
            vmode = "inline"
        self.vworker = VisionWorker(self._vision_job, vmode) if self.f["camera"] else None
        # V7 RGB-D VIO (autonomy/vio.py): gray image registered to the depth (frame.aux rs_gray) + depth + gyro -> robot motion.
        # Thread on hardware, inline in simulators. Results carry capture times; the odometry uses them as a speed while fresh.
        from .vio import vio_config
        self.vio_cfg = vio_config(cfg)
        self.vio, self.vio_last, self._vio_M = None, None, None
        if self.vio_cfg["enabled"] and self.f.get("depth"):
            from .vio import RgbdVio, VioRunner, mount_matrix
            self.vio = VioRunner(RgbdVio(cfg), threaded=(vmode == "thread"))
            self._vio_M = mount_matrix(cfg["depth"])[:3, :3]
        # ai branch: local vision-language model advisor (autonomy/ai). Simulators: lockstep (inline, answer released after its latency)
        self.ai, self.ai_marker, self._ai_t = None, None, 0.0
        self._ai_lockstep = (vmode == "inline")
        if self.f["camera"] and (cfg.get("ai") or {}).get("enabled"):
            from .ai.advisor import VlmAdvisor
            self.ai = VlmAdvisor(cfg["ai"], self.cam.hfov, self._event, backend=cfg.get("_ai_backend"), lockstep=self._ai_lockstep,
                                  context_fn=self._ai_remote_ctx)
        self.md = None
        if self._md_on:
            from .ai.monodepth import MonoDepthRunner
            self.md = MonoDepthRunner(cfg["ai"]["monodepth"], self.cam, cfg["camera"], self._event, lockstep=(vmode == "inline"))
        self.markers_mem = MarkerMemory(cfg)
        self.coverage = CoverageMap(search_cfg(cfg))
        self.planner = SearchPlanner(cfg, self.coverage, lambda: self.grid,
                                     lambda: [o for o in self.obstacles.confirmed() if o["src"] != "layout"])
        self.lat = dict(camera_ms=0.0, lidar_ms=0.0)
        self.yaw_src = None
        self.obs_log = collections.deque(maxlen=800)      # (capture t, id, raw bearing, range): latency calibration
        self.yaw_log = collections.deque(maxlen=4000)     # (t, IMU heading raw, yaw rate)
        self.safety = SafetySupervisor(cfg)
        self.nav = nv.Navigator(cfg)
        self.nav.log = self._event
        self.mission = Mission(cfg, self.nav)
        self.mission.log = self._event
        self.mission.recovery.log = self._event
        self.mission.recovery.core = self
        self.timeline = Timeline()                       # every state change of the mission and the navigator, with its reason (Behaviour tab)
        self.timeline.ctx = lambda: dict(mission=self.mission.state, target=self.nav.target)
        self.nav.tl = self.mission.tl = self.timeline
        self._enc_good = False                  # the wheels were sound in the last step
        self._enc_cut = 0.0                     # distance taken off the wheel data on suspicion (_encoder_scale)
        self._cs = collections.deque()          # camera stall check: (t, v_cmd, {tag: (range, bearing)})
        self._vo_new = None                    # the newest visual odometry result not used yet (the worker thread may already have replaced vo.last)
        self._vo_t, self._vo_base = None, 0.0    # visual odometry as distance: end of the last camera interval, distance counted since then
        self._cs_far = -99.0                # last time only a far tag claimed 'not moving' (see _camera_stall)
        self.v_prev = self.w_prev = 0.0
        self.stall_t = 0.0
        self.obs_all = []
        self.last_image = None
        self.last_frame_ref = None                # (capture time, image) as ONE tuple: what telemetry sends, so a picture and its time can never be paired wrong
        self._obs_t = None                        # capture time of the frame obs_all was found in (status tags carry it as t_img)
        self.last_scan = None
        self.last_depth = None
        self.dist_total, self.way = 0.0, WayDriven(cfg["odometry"]["way_min_m"])      # corrections back and forth are no way
        self.status = {}
        self.fps_t, self.fps_n, self.fps = time.time(), 0, 0.0
        self.cam_fps, self._cam_t = 10.0, None
        self.control_hz = float(cfg.get("runtime", {}).get("control_hz", 20.0))     # the App updates this when the rate is changed live
        self._job_ms, self._vo_thin, self._vo_n = 0.0, False, 0       # vision budget bookkeeping (vision worker)
        self.vparts = {}                      # EMA ms of the parts of one vision job (orient, tags, vo, gyro)
        self.narrative, self.narrative_key = "", ""
        self.override = None          # dashboard / tuner drive: (v, w, expires_t[, pwm_override])
        self.turn_tune = TurnTune(cfg)
        self.ext = ExternalDrive(cfg) if (cfg.get("explorer") or {}).get("enabled") else None     # nav:=explorer (explorer.py)
        self.sensors = SensorWatch(cfg, self.f["depth"], self.f["lidar"]) if self.ext is not None else None      # which range sensors work now
        self._sensors_told = False
        self.estop = False
        self._prev_state = "STOPPED"
        self._prev_nav = None
        self.trail = []
        self.crumbs = []              # breadcrumb trail (world x, y) for retracing
        self.sightings = {}           # tag id -> dict(pose, crumb_seq, t)
        self._crumb_base = 0
        self._last_ekf = None
        self._last_yolo_t = -1e9
        self._scan_n = 0
        self._kf_since_opt = 0
        self._last_event_key = {}
        self.slam_last = {}
        self.depth_stats = {}
        self._offs = collections.deque(maxlen=180)      # (t, x, y, yaw) once a second: how the odometry frame lay in the arena while the map was drawn
        self._stand_at = None                           # (t, x, y): not moved since, odometry frame (_redraw_stuck)
        self.pose_epoch = 0           # counts the position jumps from take_start_fix (brain_node: RTAB-Map starts again)
        rc = cfg.get("camera_rear") or {}
        self.rear_trust = RearTrust(rc.get("verified", False)) if rc.get("enabled") else None
        self._rear_t, self.rear_obs = -math.inf, []
        self._fix_idle = False        # the search was stopped before it found the position: start_fix goes on collecting without a mission
        self.keep_in = keepin.KeepIn(cfg)
        self.tagcal = TagCalibration(cfg)
        self.start_fix = None         # StartFix while the rover looks for its start position (zone mission); no tag goes into the filter meanwhile
        self.keep = MapKeep(self)     # keep the map over corrections; moved by hand / lost (map_keep.py)
        self.pose_found = False       # the position was measured from the tags (not the configured start pose) and the rover was not carried since
        sp = cfg["start_pose"]
        if cfg["world"]["use_start_pose"] and "sigma_m" in sp:
            self.ekf.init_pose(sp["x"], sp["y"], sp["yaw"], sp["sigma_m"], sp["sigma_yaw"], 0.0)
            self._event(f"pose filter started at the layout start pose ({sp['x']:.2f}, {sp['y']:.2f}, {math.degrees(sp['yaw']):.0f} deg) "
                        f"+-{sp['sigma_m']:.2f} m", "INFO", "ekf")
        self.reset_tracks()
        self.memory = WorldMemory(cfg)
        want = ["map"] if cfg["memory"]["load_map"] else []
        want += [k for k, m in (("map3d", self.map3d), ("terrain", self.terrain)) if m is not None and (cfg.get(k) or {}).get("load", True)]
        if want and not walls_allowed(cfg) and not self.learned:                         # a map of an earlier run can hold walls (and rocks)
            self._event("saved maps not loaded (competition.no_walls): " + ", ".join(want), "INFO", "memory")
            want = []
        self._map_from_file = bool(want)                     # asked for: then Start does not throw it away either (_new_map)
        if "map" in want:
            for line in self.memory.load(self):
                self._event(line, "INFO", "memory")
        if "map3d" in want:     # its own switch: the 2-D grid may stay unloaded; the 3-D map is there before the rover moves
            for line in self.memory.load_map3d(self):
                self._event(line, "INFO", "memory")
        if "terrain" in want:      # the floor map: its own switch, also before the rover moves
            for line in self.memory.load_terrain(self):
                self._event(line, "INFO", "memory")
        if cfg["memory"]["resume_pose"]:
            d = self.memory.load_pose()
            if d:
                self.ekf.init_pose(d["x"], d["y"], d["yaw"], max(d["std"], 0.2), 0.15, 0.0)
                self._event(f"resumed the last pose ({d['x']:.2f}, {d['y']:.2f}) from {int(time.time() - d['wall'])} s ago", "INFO", "memory")
        if self.grid is not None:
            self._refresh_blind()
        self.log_world(0.0)
        feats = ", ".join(k for k, v in self.f.items() if v)
        self._event(f"core built: stage {cfg['stage']} ({cfg['profile']}), features: {feats}", "INFO", "core")

    # ------------------------------------------------------------------ helpers
    def world_snapshot(self):
        """The world in the INTERNAL frame (x right, y up, metres, yaw CCW rad), for the run log."""
        c = self.cfg
        a = c["sim"].get("arena") or {}
        rd = lambda v: round(float(v), 3)                                               # noqa: E731
        return dict(profile=c["profile"], stage=c["stage"], features={k: bool(v) for k, v in self.f.items()},
                    arena=dict(w=rd(a.get("w", 9.0)), h=rd(a.get("h", 5.0)), cx=rd(a.get("cx", 4.5)), cy=rd(a.get("cy", 2.5))),
                    markers={str(k): dict(x=rd(m["x"]), y=rd(m["y"]), normal_yaw=rd(m.get("normal_yaw", 0.0))) for k, m in c["markers"].items()},
                    rocks=[dict(x=rd(o["x"]), y=rd(o["y"]), r=rd(o.get("r", 0.15))) for o in c["sim"].get("obstacles", [])],
                    craters=[dict(x=rd(o["x"]), y=rd(o["y"]), r=rd(o.get("r", 0.3))) for o in c["sim"].get("craters", [])],
                    tasks={k: dict(x=rd(v["x"]), y=rd(v["y"])) for k, v in (c.get("tasks") or {}).items()},
                    waypoints={k: dict(x=rd(v["x"]), y=rd(v["y"])) for k, v in (c.get("waypoints") or {}).items()},
                    start=dict(x=rd(c["start_pose"]["x"]), y=rd(c["start_pose"]["y"]), yaw=rd(c["start_pose"]["yaw"])))

    def log_world(self, t=None):
        for w in self.role_warnings:
            self._event_once("role:" + w[:40], w, "WARN", "mission", 3600.0)
        if self.logger:
            try:
                self.logger.world(self.t_prev or 0.0 if t is None else t, dict(self.world_snapshot(), run=runinfo.collect(self.cfg)))
            except Exception as e:                       # logging must never stop the rover
                self._event(f"world snapshot for the log failed: {e!r}", "WARN", "core")

    def _trace(self):
        """What the rover is trying to do, for the run log: navigator node, goal point (world), planned route (world, <= 25 points)."""
        n = self.nav
        out = dict(node=n.node())
        try:
            if n.tr.valid and self.ekf.initialised:
                sx, sy = Pose2D(*self.ekf.x).to_world(n.tr.S)
                out["goal"] = [round(float(sx), 2), round(float(sy), 2)]
            elif getattr(n, "point", None):
                out["goal"] = [round(float(n.point[0]), 2), round(float(n.point[1]), 2)]
            p = n.follower.path
            if p:
                k = max(1, len(p) // 25)
                out["plan"] = [[round(float(q[0]), 2), round(float(q[1]), 2)] for q in p[::k]]
        except Exception:
            pass
        return out

    def _range_source(self):
        """slam.range_source: auto = the LiDAR when its feature is on, else the depth camera (pseudo-scan) when depth is on; lidar / depth
        force one (None when that sensor is off). The owner's rover runs LiDAR OFF + RealSense: before V7 that meant no grid, no SLAM and
        no avoidance planner."""
        s = str(self.cfg["slam"].get("range_source", "auto"))
        dep = bool(self.f.get("depth"))
        if s == "lidar":
            return "lidar" if self.f["lidar"] else None
        if s == "depth":
            return "depth" if dep else None
        return "lidar" if self.f["lidar"] else ("depth" if dep else None)

    def _map_points(self):
        """world.kind learned: the mapped obstacles near the rover as safety stop points, whether or not a sensor sees them now (a shelf the
        camera has turned away from, a box below the depth minimum range). Only with a pose good enough to trust the map."""
        wl = (self.cfg["world"].get("learned") or {})
        if self.grid is None or not wl.get("map_safety", True) or not self.ekf.initialised:
            return np.zeros((0, 2))
        if self.ekf.pos_std > float(wl.get("map_safety_max_std_m", 0.35)):
            return np.zeros((0, 2))
        return self.grid.near_points(self.ekf.x, float(wl.get("map_safety_radius_m", 1.2)), float(wl.get("map_safety_min_L", 1.5)),
                                     int(wl.get("map_safety_max_pts", 600)))

    def _fresh_grid(self):
        g = OccupancyGrid(self.cfg)
        if getattr(self, "range_src", None) == "depth":                # rays start at the depth camera, not at the (absent) LiDAR
            g.lx, g.ly = float(self.cfg["depth"]["x_m"]), float(self.cfg["depth"]["y_m"])
        if self.cfg["slam"]["use_prior_map"]:
            g.set_prior(self.cfg, rocks=True, poles=True)
        return g

    def _load_obstacle_prior(self):
        use = self.cfg["yolo"]["use_layout_prior"]
        self.obstacles.load_prior([dict(o, kind="rock") for o in self.cfg["sim"]["obstacles"]] if use else [],
                                  [dict(o, kind="crater") for o in self.cfg["sim"]["craters"]] if use else [])

    def _route_update(self, t, pose):
        """The time-optimal way to the current goal over the floor map (terrain.route), or None. Advisory: any trouble = the older planners."""
        rc = (self.cfg.get("terrain") or {}).get("route") or {}
        tr = self.terrain
        if not rc.get("enabled", False) or self.grid is None:
            return None
        flat = tr is None and self.ext is not None and self.f["lidar"]       # LiDAR only (or the floor map failed): the same planner over unknown ground
        if not flat and (tr is None or getattr(tr, "classes", None) is None):
            return None
        try:
            if self.route is None:
                from .terrain.route import Route
                self.route = Route(self.cfg, inline=self.deterministic, log=self._event)
            live = pose is not None and self.nav.goal_w is not None and t - self.nav.goal_t < 1.0 and self.mission.running
            emap = self.grid if flat else tr.emap
            if not live:
                return self.route.update(t, emap, None, None, None, None, None, 0.0)
            occ = None
            if t - self.route._last[0] >= float(rc["period_s"]) or self.route.result is None:
                occ = self._route_occ(emap, flat)
            if self.ext is not None:                                    # explorer mode: Nav2 and our own driver get the same route
                self.route.yaw = float(self.ekf.x[2]) if self.ekf.initialised else None
                self.route.marks = self.ext.marks(t)                    # places where the rover was stopped cost more (ladder.py), fading
            ladder = self.route.marks
            self.route.marks = list(ladder) + ([] if self.learned else box_marks(self.cfg))       # competition.keep_in_box: dearer near the edge of the box
            try:
                if flat:
                    blank = np.zeros((emap.ny, emap.nx), np.uint8)           # class 0 = unknown: slower than easy ground, never a wall
                    return self.route.update(t, emap, blank, None, occ, (pose.x, pose.y), self.nav.goal_w, self.grid.body_radius_m() - float(self.grid.extra))
                return self.route.update(t, tr.emap, tr.classes, tr.seen_now, occ, (pose.x, pose.y), self.nav.goal_w,
                                         self.grid.body_radius_m() - float(self.grid.extra), tr.suspect(), tr.trav.slope,
                                         None if self.lanes is None else self.lanes.mask(tr.emap))       # extra: swelling while stuck, not the body
            finally:
                self.route.marks = ladder
        except Exception as e:                                              # noqa: BLE001
            self._event_once("route", f"route over the floor map failed, driving without it: {e!r}", "ERROR", "nav", 30.0)
            return None

    def _route_occ(self, emap, flat):
        """What the route planner takes for occupied besides the ground classes (bool, floor map cells)."""
        from .terrain.route import sample_mask
        g = self.grid                                    # everything but the terrain layer: the classes say that better (steep is not a solid)
        occ = sample_mask((g.L > g.thresh) | g.blind | g.stvl | g.marks, g, emap)
        if not flat and not self.f["lidar"]:             # the older layers come from the same depth pictures, one at a time, and take hills for walls:
            known = self.terrain.drivable_cells()        # where the floor map has measured the ground from near, it decides (medium, 2026-12-25: a way of
            if known is not None:                        # 6 m home existed, the old grid had closed it). A LiDAR hit is other evidence and stays.
                occ &= ~known
        return occ | sample_mask(g.prior, g, emap)       # the arena walls always (none in it with competition.no_walls)

    def _floor_now(self):
        """native.Floor by the route planner's rules, but from the maps of this moment, or None (no floor map)."""
        tr, g = self.terrain, self.grid
        from .native import Floor
        if g is not None and tr is None and self.f["lidar"]:                 # LiDAR only: what the grid holds
            return Floor(self._route_occ(g, True), None, g.res, (g.ox, g.oy))
        if g is None or tr is None or getattr(tr, "classes", None) is None or tr.seen_now is None:
            return None
        from .terrain import classes as K
        from .terrain.route import own_track
        e = tr.emap
        solid = (np.isin(tr.classes, (K.OBSTACLE, K.CRATER)) & tr.seen_now) | self._route_occ(e, False)
        steep = (tr.classes == K.STEEP) & tr.seen_now
        if self.route is not None and self.route.trail:                      # the rover stood there itself (route.solve opens rock, hole and steep in the same way)
            free = ~own_track(self.route.trail, solid.shape, e.res, (e.ox, e.oy), float(self.cfg["terrain"]["route"].get("trail_m", 0.18)))
            solid, steep = solid & free, steep & free
        return Floor(solid, steep, e.res, (e.ox, e.oy))

    def _steer_trav(self):
        """Traversability for the navigator's route planner (v11 phase 4, terrain.steer), or None = plain A* on the grid."""
        tc = self.cfg.get("terrain") or {}
        if not tc.get("steer", False) or self.terrain is None:
            return None
        return getattr(self.terrain, "trav", None)

    def _refresh_blind(self):
        discs = [(o["x"], o["y"], o["r"] + 0.04) for o in self.obstacles.confirmed()
                 if o["kind"] == "crater" and self.cfg["yolo"]["avoid_craters"]]
        self.grid.set_blind(discs)

    def clear_local_memory(self, radius_m):
        """Forget learned obstacles and grid evidence within radius_m of the rover (stale phantoms from pose drift that box the
        rover in). Layout obstacles and prior layers stay. Returns (obstacles removed, grid cells cleared)."""
        x, y = float(self.ekf.x[0]), float(self.ekf.x[1])
        keep = [i for i in self.obstacles.items if i["src"] == "layout" or i["src"] == "tilt" or math.hypot(i["x"] - x, i["y"] - y) > radius_m]
        removed = len(self.obstacles.items) - len(keep)
        self.obstacles.items = keep
        cells = 0
        if self.grid is not None:
            cells = self.grid.clear_near(x, y, radius_m, float(self.cfg["autonomy"].get("clear_map_free_logodds", 0.0)))
            self._refresh_blind()
        self._event(f"local map cleared within {radius_m:.1f} m: {removed} obstacles, {cells} grid cells", "WARN")
        return removed, cells

    def forget_pose(self):
        """Zone mission start: the rover may stand anywhere. Large uncertainty = no virtual walls, no map; tags are only collected (start_fix.py)."""
        self.keep.reset()                                                  # the start search takes over from a lost position
        x, y, yaw = (float(v) for v in self.ekf.x[:3]) if self.ekf.initialised else (0.0, 0.0, 0.0)
        self.ekf.init_pose(x, y, yaw, 2.0, 3.0, self.t_prev or 0.0)
        self.imu.offset = None
        self.pose_found = False
        self._rock_clear()
        if self.map3d is not None:                                         # what was seen since the last fix is in the wrong place now; the stored map stays
            try:
                self.map3d.restart(False)
            except Exception as e:                                          # noqa: BLE001
                self._map3d_fail("restart", e)
        if self.terrain is not None:                                       # the same for the floor map: the cells since the last fix are in an unknown place
            self.terrain.restart()
        self._fix_idle, self.start_fix = False, StartFix(self.cfg["markers"], self.cfg)

    def replay_scans(self, scans, odo):
        """The start survey: LiDAR scans [(odometry pose, points)] of before the position fix, drawn into the map at their places. odo: odometry pose now,
        where the filter's pose holds. Not under competition.no_walls (the scans are mostly walls)."""
        if self.grid is None or not self.ekf.initialised or not walls_allowed(self.cfg):
            return 0
        x, y, yaw = (float(v) for v in self.ekf.x[:3])
        a = wrap(yaw - odo[2])
        c, s = math.cos(a), math.sin(a)
        for p, xy in scans:
            dx, dy = p[0] - odo[0], p[1] - odo[1]
            self.grid.integrate(Pose2D(x + c * dx - s * dy, y + s * dx + c * dy, wrap(p[2] + a)), xy)
        return len(scans)

    def _idle_start_fix(self, t):
        """No mission runs and the position is unknown: take it from the tags in view as soon as they give one (recording of 2026-12-22: 330 good sightings of
        two tags refused one by one)."""
        n = max((len(v) for v in self.start_fix.seen.values()), default=0)
        if not self.start_fix.ready() and (n < 25 or self.start_fix.c["min_tags"] > 1):                      # two tags, or one seen for about a second
            return
        ok, msg = self.take_start_fix(t)
        if ok:
            self._event(msg, "INFO", "ekf")
        else:
            self._event_once("idlefix", msg, "WARN", "ekf", 10.0)
            self.start_fix = StartFix(self.cfg["markers"], self.cfg)

    def take_start_fix(self, t):
        """The collected sightings -> the pose. (True, text) or (False, why not)."""
        r = self.start_fix.solve(self.hist.pose_at(t)) if self.start_fix is not None else None
        if r is None:
            return False, "no start tag seen"
        if r["bad"]:
            return False, r["bad"]
        self.start_fix = None
        pre = self.ekf.x[:3].copy() if self.ekf.initialised else None
        self.ekf.init_pose(r["x"], r["y"], r["yaw"], r["sigma_m"], r["sigma_yaw"], t)
        self.ekf.last_tag_t = t
        self.pose_error = PoseError()
        if self.f["imu"] and self.imu.raw is not None:
            self.imu.zero_world(r["yaw"], weight=1.0, t=t)
            self.pose_error.heading_gain(t, r["sigma_yaw"], 0.0, first=True)
            self.tagh.age = 0.0
        self.clear_arena_memory("map", keep_rocks=True, keep_terrain=True)      # drawn around the wrong place (the rocks seen lately move with the fix instead)
        if pre is not None:
            self._rock_jump(pre, t)
        self.reset_tracks()
        self.pose_found = True
        self.pose_epoch += 1
        self._map3d_anchor()                                 # the 3-D map is NOT cleared here (clear_arena_memory above is the 2-D grid and learned obstacles)
        self._terrain_anchor(pre)                            # nor is the floor map: the cells since the last fix move by their share
        return True, (f"position found from tags {', '.join(map(str, r['tags']))}: ({r['x']:.2f}, {r['y']:.2f}) +-{r['sigma_m']:.2f} m, "
                      f"{math.degrees(r['yaw']):.0f} deg +-{math.degrees(r['sigma_yaw']):.0f}" + (f", {r['note']}" if r["note"] else "")
                      + (f"; the tags fit the arena file to {100 * r['misfit']:.0f} cm" if len(r["tags"]) > 1 else ""))

    def _redraw_map(self, jump, why, pre=None, solid=True):
        """Zone mission: the pose was `jump` metres wrong, so what was drawn since is in the wrong place, and the map matcher would pull the
        pose back to it. map_keep.enabled and the pose before the fix (pre) known: move that part and keep the rest (map_keep.py). Else start the
        map again from here (measured tilt spots stay; the safety layer uses the live sensors, not this map). solid: two tags or a near one said so."""
        if pre is not None and self.keep.on:
            self.keep.correct(jump, why, pre, solid)
            return
        if jump < float(self.cfg["ekf"].get("redraw_map_m", 0.15)) or self.grid is None:
            return
        self._wipe_map(f"map started again: the position was {jump:.2f} m wrong ({why})")

    def _wipe_map(self, text):
        if self.grid is None:
            return
        self.obstacles.items = [i for i in self.obstacles.items if i["src"] in ("layout", "tilt")]
        self.grid = self._fresh_grid()
        self._offs.clear()
        self._refresh_blind()
        if self.slam is not None:
            self.slam = Slam(self.cfg, self._event)
        if self.stvl is not None:
            self.stvl.clear_all()
        self._event(text, "WARN", "ekf")

    def moved_by_hand(self):
        """The dashboard button 'I moved the bot': stop, keep the map, find the position again (map_keep.py)."""
        no = self.keep.lose(self.t_prev or 0.0, "moved by hand (button)", moved=True)
        self._event("operator: the bot was moved" + (f". Nothing to do: {no}" if no else ": stopped, looking for its position"), "WARN" if no else "INFO", "safety")
        return not no

    def _redraw_stuck(self, t):
        """Zone mission: the rover has not moved for ekf.redraw_stuck_s on a drive, and since the map around it was drawn many small corrections, each below
        redraw_map_m, have together moved the position by more than that: the same case as one large correction, so the same answer (_redraw_map). Easy 3,
        2026-12-25: a wall drawn 0.33 m too near lay through the body, every way out was refused for 247 s."""
        c = self.cfg["ekf"]
        hold = float(c.get("redraw_stuck_s", 0.0) or 0.0)
        if hold <= 0.0 or self.grid is None or not self.ekf.initialised or not (self.mission.zone.active and self.mission.running):
            self._offs.clear()
            self._stand_at = None
            return
        o, p = self.hist.pose_at(float("inf")), self.ekf.x
        if not self._offs or t - self._offs[-1][0] >= 1.0:             # odometry frame -> arena, as the map was drawn with it
            a = wrap(float(p[2]) - o[2])
            self._offs.append((t, float(p[0]) - math.cos(a) * o[0] + math.sin(a) * o[1], float(p[1]) - math.sin(a) * o[0] - math.cos(a) * o[1], a))
        s = self._stand_at
        if s is None or self.mission.state != "GOTO" or math.hypot(o[0] - s[1], o[1] - s[2]) > 0.3:
            self._stand_at = (t, o[0], o[1])
            return
        if t - s[0] < hold:
            return
        jump = max(math.hypot(q[1] + math.cos(q[3]) * o[0] - math.sin(q[3]) * o[1] - p[0], q[2] + math.sin(q[3]) * o[0] + math.cos(q[3]) * o[1] - p[1])
                   for q in self._offs)
        if jump >= float(c.get("redraw_map_m", 0.15)):
            self._redraw_map(jump, f"many small corrections, no way out for {t - s[0]:.0f} s")

    def clear_arena_memory(self, level, keep_rocks=False, keep_terrain=False, keep_near=False):
        """Forget what the rover has learned about the arena (the Dashboard 'Arena' card). Returns the counts of what was cleared.
        level "map": LiDAR occupancy grid, learned obstacles (the layout's own obstacles stay), STVL voxels, terrain memory, camera
        coverage, breadcrumbs / retrace path, the drawn trail. level "all": also the remembered tag sightings and the marker memory.
        It never moves the rover, never touches the layout / setup edits or the config files, and does not touch the pose filter
        (the App resets that, and deletes the saved files)."""
        if level not in ("map", "all"):
            raise ValueError(f"unknown arena reset level {level!r}")
        learned = [i for i in self.obstacles.items if i["src"] != "layout"]
        cleared = dict(learned_obstacles=len(learned), grid=self.grid is not None, voxels=0,
                       terrain=self.terrain is not None, coverage=True, breadcrumbs=len(self.crumbs), trail=len(self.trail))
        self.obstacles.items = [i for i in self.obstacles.items if i["src"] == "layout"]
        if self.grid is not None:
            self.grid = self._fresh_grid()
            self._refresh_blind()
        if self.near_mem is not None and not keep_near:      # 2026-12-22: it kept stop points 1-12 cm ahead through a "clear all" and the next start
            self.near_mem = type(self.near_mem)(self.cfg)
            self.safety.extra.pop("depth_mem", None)
            self.safety.extra.pop("depth_blind", None)
        if not keep_rocks:
            self._rock_clear()
        if self.driven is not None:
            self.driven.clear()
        if self.stvl is not None:
            cleared["voxels"] = int(len(self.stvl.keys))
            self.stvl.clear_all()
        if self.terrain is not None and not keep_terrain:
            self.terrain.clear(keep_local=keep_near)
        if self.lanes is not None and not keep_terrain:
            self.lanes.clear()
        self.coverage.clear()
        # sightings point into the breadcrumb list (crumb_seq), so they go with it
        cleared["sightings"] = len(self.sightings)
        self.crumbs, self._crumb_base, self.sightings, self.trail = [], 0, {}, []
        if level == "all":
            cleared["markers"] = len(self.markers_mem.items)
            self.markers_mem.clear()
        return cleared

    # ------------------------------------------------------------------ rock memory / jam hooks (rockmap.py, jam.py)
    def _rock_fail(self, what, e):
        """Any exception in the rock memory: log once, switch it off, take its stop points away. The core goes on with the other sources."""
        self.rockmap, self.rock_off = None, f"{what}: {e!r}"
        self.safety.extra.pop("depth_rock", None)
        self._event(f"rock memory switched off ({what}): {e!r}", "ERROR", "depth")

    def _jam_fail(self, what, e):
        self.jam, self.driven, self.jam_off = None, None, f"{what}: {e!r}"
        self._event(f"jam detection switched off ({what}): {e!r}", "ERROR", "depth")

    def _rock_clear(self):
        if self.rockmap is not None:
            try:
                self.rockmap.clear()
            except Exception as e:                                          # noqa: BLE001
                self._rock_fail("clear", e)
        self.safety.extra.pop("depth_rock", None)

    def _rock_jump(self, pre, t):
        """The pose was corrected (tag, wall, start fix) from `pre`: the rocks seen lately move with it; the jam test's pictures and the driven
        track belong to the old pose, so they start again."""
        if self.jam is not None:
            try:
                self.jam.reset()
                self._jam_t0 = None
                if self.driven is not None:
                    self.driven.clear()
            except Exception as e:                                          # noqa: BLE001
                self._jam_fail("reset", e)
        if self.rockmap is None or not self.ekf.initialised:
            return
        try:
            self.rockmap.pose_jumped(tuple(float(v) for v in pre[:3]), tuple(float(v) for v in self.ekf.x[:3]), t)
        except Exception as e:                                              # noqa: BLE001
            self._rock_fail("pose_jumped", e)

    def _rock_depth(self, res, frame, t):
        """A new depth picture: its obstacle points into the rock memory, at the FUSED pose of the moment it was captured."""
        if self.rockmap is None or not self.ekf.initialised:
            return
        try:
            from .terrain.runtime import _compose_inv
            fr = frame.depth
            pose_cap = _compose_inv(tuple(float(v) for v in self.ekf.x[:3]), self.hist.delta(fr.t))
            self.rockmap.mount = None if res.floor_fit is None else (res.floor_fit["z_m"], res.floor_fit["pitch_deg"])
            self.rockmap.update(res.obstacles, fr, pose_cap, t)
        except Exception as e:                                              # noqa: BLE001
            self._rock_fail("update", e)

    def _jam_depth(self, frame, t):
        """A new depth picture for the jam test. An alarm: the rock memory learns the nose is against something, the mission gets a "jam" fault
        (recovery.py: back off over the driven ground, turn away; never skips the target)."""
        if self.jam is None:
            return
        try:
            yaw = float(self.imu.raw) if (self.f["imu"] and self.imu.raw is not None and self.imu.fresh(t)) else None
            text = self.jam.depth(frame.depth, yaw, frame.depth.t)
            if not text:
                return
            self._jam_t0 = t
            self._event(text, "WARN", "safety")
            if self.rockmap is not None and self.ekf.initialised:
                try:
                    self.rockmap.bump(tuple(float(v) for v in self.ekf.x[:3]), t)
                except Exception as e:                                      # noqa: BLE001
                    self._rock_fail("bump", e)
            if self.mission.running:
                self.mission.fault(text, t, kind="jam")
        except Exception as e:                                              # noqa: BLE001
            self._jam_fail("depth", e)

    def _jam_holds(self, t):
        """True while the travel must count as 0 (jammed: the wheels turn, the rover does not). Released after jam.window_s: a recovery that
        ended without a picture pair that says "moved" must not freeze the pose for ever."""
        j = self.jam
        if j is None or not j.jammed:
            return False
        if self._jam_t0 is None:
            self._jam_t0 = t
        if t - self._jam_t0 > float(self.cfg["jam"]["window_s"]):
            j.reset()
            self._jam_t0 = None
            self._event("jam: travel counted again (the jam flag was not cleared by a picture pair within jam.window_s)", "INFO", "safety")
            return False
        return True

    def _event(self, msg, level="INFO", cat="core", **data):
        self.events.append(msg)
        self.events = self.events[-60:]
        if self.logger:
            self.logger.event(self.t_prev or 0.0, msg, level, cat, **data)

    log = _event

    def _event_once(self, key, msg, level="WARN", cat="core", every=5.0):
        """Rate-limited event (same key at most every `every` seconds)."""
        t = self.t_prev or 0.0
        if t - self._last_event_key.get(key, -1e9) >= every:
            self._last_event_key[key] = t
            self._event(msg, level, cat)

    def apply_filter_config(self):
        """ekf.kind / mode / bank / chain / noise_scale changed live: swap or reconfigure the pose filter(s), keeping the current estimate."""
        from .filters import FilterBank
        c = self.cfg["ekf"]
        need_bank = str(c.get("mode", "single")).lower() != "single" or filter_kind(self.cfg) == "pf"
        if isinstance(self.ekf, FilterBank):
            self.ekf.configure()
        elif need_bank:
            old = self.ekf
            self.ekf = make_pose_filter(self.cfg, self._event)
            self.ekf.adopt(old)
        elif self.ekf.kind == filter_kind(self.cfg):
            pass                                              # same plain filter (e.g. only a noise scale changed: applied in predict)
        else:
            new = make_pose_filter(self.cfg, self._event)
            if self.ekf.initialised:
                new.x, new.P, new.initialised, new.last_tag_t = self.ekf.x.copy(), self.ekf.P.copy(), True, self.ekf.last_tag_t
            self.ekf = new
        return self.filters_status()

    def filters_status(self):
        """Members, roles, errors against the tags and the calibration verdicts (dashboard card, /api/filters)."""
        e = self.ekf
        if hasattr(e, "status"):
            return e.status()
        return dict(mode="single", kind=e.kind, bank=[e.kind], chain=[], head=e.kind, handovers=0, calibration_samples=0,
                    members=[dict(name=e.kind, role="output", ok=bool(e.initialised), std=round(e.pos_std, 3) if e.initialised else None)])

    def set_imu_mount(self, R):
        self.imu.mount.set(R)

    def close(self):
        """Stop background workers (App.rebuild / shutdown)."""
        if getattr(self, "vio", None) is not None:
            self.vio.close()
        if self.vworker is not None:
            self.vworker.close()
        if self.route is not None:
            self.route.close()
        if self.terrain is not None:
            self.terrain.close()
        if self.detector is not None:
            self.detector.close()
        if self.yolo is not None:
            self.yolo.close()
        if self.ai is not None:
            self.ai.close()
        if self.md is not None:
            self.md.close()

    @property
    def timing(self):
        """Smoothed ms per section (status.timing, graph signals time.<section>_ms)."""
        return self.tm.ema

    def _tic(self):
        self._t_sec = time.perf_counter()

    def _toc(self, name):
        """Add the time since the previous lap to section `name` (a section that runs several times in a tick adds up)."""
        t1 = time.perf_counter()
        self._acc[name] = self._acc.get(name, 0.0) + (t1 - self._t_sec) * 1000.0
        self._t_sec = t1

    # ------------------------------------------------------------------ operator API
    def no_heading(self):
        """Why a zone mission must not start on the real rover, '' = fine. The far side has no tags: with the heading from the camera alone the
        rover does not find the way back (2026-12-22: the IMU was never valid and nothing said so)."""
        mz = self.cfg["mission"].get("zones") or {}
        if self.cfg.get("profile") != "hardware" or not mz.get("need_heading", True) or not self.t_prev:
            return ""
        if not any(s.get("phase") for s in self.mission._build_plan()) or (self.f["imu"] and (self.imu.fresh(self.t_prev) or self.motion.valid)):
            return ""
        return ("no heading sensor: the IMU gives no data. The zone mission needs it (no tags at the far side). Install the RealSense USB rule "
                "(FIELD_TEST.md) or connect the BNO055. To drive without it: mission.zones.need_heading: false")

    def start(self, t=None):
        self.tagcal.stop()                   # while it measures, no tag reaches the pose
        self.estop = False
        why = self.no_heading() if not self.mission.running else ""
        self.start_refused = bool(why)
        if not why and not self.mission.running:
            why = self._start_refusal()
            self.start_refused = bool(why)
        if why:
            self.mission.fault(why, self.t_prev)
            self._event("mission start refused: " + why, "ERROR", "mission")
            return
        if not self.mission.running:
            self.keep.reset()
            self._new_map()
            self._distrust_position()
            self._motor_watch_reset()
        self.mission.start(self.t_prev or 0.0 if t is None else t)
        self._event("mission start", "INFO", "mission")

    def _new_map(self):
        """Start: the map and the route hold only what is measured from now on (owner 2026-12-25; memory.clear_at_start). What lies right at the rover stays in
        the safety memory: the camera cannot see it again from here."""
        if not self.cfg["memory"].get("clear_at_start", True) or self._map_from_file or self.learned:
            return
        self.clear_arena_memory("map", keep_rocks=True, keep_near=True)
        if self.map3d is not None:
            self.map3d.clear()
        if self.slam is not None:
            self.slam = Slam(self.cfg, self._event)
        if self.route is not None:
            self.route.clear()
        self._event("map empty: only what this run measures counts", "INFO", "memory")

    def stop(self):
        self.mission.stop()
        self._event("mission stop", "INFO", "mission")

    def retry(self):
        if self.start_refused:
            return self.start()
        if self.mission.state == "FAULT":
            self._distrust_position()
            self._motor_watch_reset()
        self.mission.retry(self.t_prev or 0.0)
        self._event("retry", "INFO", "mission")

    def _keep_in(self, t):
        """competition.keep_in, every tick before the mission: the course fence in the grid, and what to do when the pose is beyond it."""
        k = self.keep_in
        if k.box is None:
            return
        pose = None
        if self.ekf.initialised and self.pose_found and self.start_fix is None:
            pose = tuple(float(v) for v in self.ekf.x[:3])
        act = k.update(pose, self.mission.running)
        if self.grid is not None:
            self.grid.set_fence(k.mask(self.grid, pose))
        self.safety.keep_out = k.way_out(pose)
        ms = self.mission
        if act == "refind" and ms.state == ms.GOTO:
            self._event(f"believed outside the course at ({pose[0]:.2f}, {pose[1]:.2f}): stopping, looking for the tags again", "WARN", "mission")
            ms.recovery.find_start(t)
        elif act == "return":
            self._event(f"the tags confirm it: outside the course at ({pose[0]:.2f}, {pose[1]:.2f}): driving back in", "WARN", "mission")

    def _distrust_position(self):
        """mission.zones.start_fix.min_tags >= 2: every Start and every Retry after a fault looks for the tags again. The rover may have been carried."""
        self.keep_in.reset()
        if start_fix_cfg(self.cfg)["min_tags"] > 1:
            self.pose_found = False

    def _start_refusal(self):
        """Why a zone mission must not start: two tags are required and cannot be read, or a goal lies outside the course. '' = may start."""
        if not (self.cfg["mission"].get("zones") or {}).get("enabled", False):
            return ""
        if start_fix_cfg(self.cfg)["min_tags"] > 1:
            L = self.mission.zone.c
            if not (self.f["camera"] and self.f["ekf"] and self.cfg.get("markers") and L["find_start"] and self.mission.recovery.enabled):
                return "the position cannot be read from two tags here (camera, pose filter, find_start and competition mode must be on)"
        return keepin.goal_problem(self.cfg)

    def emergency(self, on=True):
        self.estop = on
        self.override = None                 # a drive command from before or during the E-stop must not run on after the release
        if on:
            self.mission.stop()
        self._event("EMERGENCY STOP" if on else "emergency cleared", "WARN", "safety")

    def reset_tracks(self, pose=None):
        p = np.array(pose if pose is not None else (self.ekf.x if self.ekf.initialised else (0, 0, 0)), float)
        self.tracks = {k: p.copy() for k in TRACKS}
        self.track_dist = {k: 0.0 for k in TRACKS}
        self.track_seen = {k: False for k in TRACKS}
        self._last_ekf = p.copy()
        if self.vo:
            self.vo.reset_pose(p)

    def _set_track(self, name, pose):
        """Absolute-pose sources (filter, SLAM, VO, truth): keep the path length too."""
        p = np.asarray(pose, float)
        if self.track_seen.get(name):
            self.track_dist[name] += float(math.hypot(*(p[:2] - self.tracks[name][:2])))
        self.tracks[name] = p.copy()
        self.track_seen[name] = True

    def _track(self, name, ds, dth):
        p = self.tracks[name]
        c, s = math.cos(p[2] + dth / 2), math.sin(p[2] + dth / 2)
        p[0] += ds * c
        p[1] += ds * s
        p[2] = wrap(p[2] + dth)
        self.track_dist[name] += abs(ds)
        self.track_seen[name] = True

    # ------------------------------------------------------------------ odometry
    def _vio_step(self, frame, t):
        """V7 VIO: gyro samples (rotated into the depth camera's optical frame) every step; a frame when depth + its registered gray
        image (frame.aux rs_gray) are new; finished results polled (oldest first, the newest good one kept as vio_last)."""
        try:
            Mt = self._vio_M.T
            batch = frame.imu_batch if frame.imu_batch else ([frame.imu] if frame.imu is not None else [])
            g = [(s_.t, *(Mt @ self.imu.mount.vec(s_.gyro))) for s_ in batch if s_ is not None and s_.gyro is not None] if self.f["imu"] else []
            if g:
                self.vio.add_gyro(g)
            rg = frame.aux.get("rs_gray") if frame.aux else None
            if frame.depth_new and frame.depth is not None and rg is not None:
                self.vio.submit(rg[1], frame.depth.depth, rg[2], float(frame.depth.t))
            for r in self.vio.poll():
                if r.get("ok"):
                    self.vio_last = r
            if self.vio.error:
                self._event_once("vio_err", f"VIO: {self.vio.error}", "WARN", "vision", 30.0)
        except Exception as e:                                 # noqa: BLE001  the VIO is optional: never stop the core for it
            self._event_once("vio_err", f"VIO step failed: {e!r}", "WARN", "vision", 30.0)

    def _encoder_feed_event(self, st):
        """The hardware adapter reports the state of the encoder feed in frame.aux["enc"] ("ok" | "stale" | "uncalibrated" | ...).
        A stale / unusable feed means frame.wheels is None and the command model carries the motion: say so once per change."""
        if not st:
            return
        state = st.get("state", "ok")
        if state == getattr(self, "_enc_feed_state", "ok"):
            return
        self._enc_feed_state = state
        if state == "ok":
            self._event("encoder feed is back", "INFO", "enc")
        else:
            self._event(f"encoder feed {state}: {st.get('note', '')} (the command model carries the motion until it is back)", "WARN", "enc")

    def _lifted(self, vo, dt, t):
        """The wheels stand still but the view moves: somebody carries the rover. Only while no mission runs (an arm in view also moves the picture)."""
        moves = vo is not None and t - float(self.vo.prev_t or -1e9) < 0.5 and abs(self.vo.last["speed"]) > 0.15
        self._lift_s = self._lift_s + dt if (moves and not self.mission.running) else max(0.0, self._lift_s - dt)
        if self._lift_s > 0.7:
            self._lift_s = 0.0
            self.pose_found = False
            if self.keep.on:
                self.keep.lose(t, "lifted: the wheels stand still, the view moves", moved=True)
            if self.ekf.initialised:
                self.ekf.P[:2, :2] = np.maximum(self.ekf.P[:2, :2], np.eye(2) * 1.0)      # the next tag may correct the position
            self._event_once("lifted", "the rover was moved by hand (the wheels stand still, the view moves): the position is not valid any more. "
                             "Put it on the start spot and reset the start pose, or show it a tag", "WARN", "ekf", 10.0)

    def _wheelspin(self, ds, dt, t, scale):
        """Wheels turning while the camera sees the floor stand still (slope, block): count what the camera sees and let the error grow by the rest.
        Only driving straight, and only after 0.6 s of clear disagreement (camera below half the wheel speed; creeping: below a fifth, the camera is
        noisy there. Stuck on a slope with the wheels creeping at 0.04 m/s, not checked before, moved the pose 3 m in 130 s)."""
        v = ds / dt if dt > 0 else 0.0
        o = self.vo.last if self.vo is not None else None
        if (o is None or not o["ok"] or t - float(self.vo.prev_t or -1e9) > 0.4 or abs(v) < 0.02 or abs(self.w_prev) > 0.15):
            self._spin_s = max(0.0, self._spin_s - dt)
            return ds, scale
        creep = abs(v) < 0.06
        r = min(abs(o["speed"] / v) if creep else max(o["speed"] / v, 0.0), 1.0)
        self._spin_r += min(dt / 0.4, 1.0) * (r - self._spin_r)
        self._spin_s = min(self._spin_s + dt, 1.0) if self._spin_r < (0.2 if creep else 0.5) else max(0.0, self._spin_s - 2 * dt)
        if self._spin_s < 0.6:
            return ds, scale
        real = ds * self._spin_r
        if self.ekf.initialised:
            self.pose_error.slipped(float(self.ekf.x[2]), ds - real)
        self._event_once("spin", f"the wheels are spinning: the camera sees {self._spin_r * 100:.0f} % of the wheel speed. The position follows the camera, its error grows", "WARN", "enc", 5.0)
        return real, 3.0

    def enc_state(self):
        """(state, reason) for the operator: never 'OK' while the wheel data is not used or a wheel is dead."""
        if self.health.state != "OK":
            return self.health.state, self.health.reason
        feed, why = getattr(self, "_enc_feed_state", "ok"), []
        if feed != "ok":
            why.append({"uncalibrated": "counts_per_rev is not set"}.get(feed, "encoder data " + feed))
        if self._raw_txt:
            why.append(self._raw_txt)
        return ("OK", "") if not why else ("NOT USED" if feed != "ok" else "DEGRADED", "; ".join(why))

    def _odometry_watch(self, frame, t, dt, ds, dth, osrc, noise):
        """Odometry watch (odomwatch.py): source switch event + health line, honest drift noise, wheel slip in turns, counts_per_rev proposal."""
        w = self.odow
        oc = self.cfg["odometry"]
        if self.ekf.initialised and self.ekf.last_tag_t != self._odw_tag_t:
            self._odw_tag_t = self.ekf.last_tag_t
            w.fix(t)
        sw = w.source(t, dt, osrc)
        if sw:
            txt = f"odometry source {sw[0]} -> {sw[1]} (distance since the last tag fix {w.dist_since_fix:.1f} m)"
            if set(sw) <= {"enc", "vo"}:                 # wheels and cameras take turns all the time: the status shows it, the log only now and then
                self._event_once("odosrc", txt, "INFO", "ekf", 30.0)
            else:
                self._event(txt, "WARN" if sw[1] in ("imu", "cmd") else "INFO", "ekf")
        top = "enc" if self.f["encoders"] else ("imu" if self.f["imu"] else "cmd")        # the best source this configuration has: using it is no problem
        line = w.fallback_line(top)
        if line:
            self.live_warn["odometry"] = line
        else:
            self.live_warn.pop("odometry", None)
        if "pose_jump" in self.live_warn and t - self._jump_t > float(oc.get("jump_show_s", 20.0)):
            del self.live_warn["pose_jump"]
        if osrc == "enc" and self.imu.fresh(t) and self.imu.delta is not None:
            if w.slip_check(dt, self.odo.dth / max(self.health.skid, 1e-3), self.imu.delta, self.w_prev):
                noise *= float(oc.get("slip_scale", 3.0))
                self._event_once("wheelslip", "wheels slip in turns: the wheel turn differs from the IMU turn. The wheel distance counts less", "WARN", "enc", 30.0)
        raw = (frame.aux.get("enc") or {}).get("raw")
        ref = None
        vo = self.vo.last if self.vo is not None else None
        if vo and vo["ok"] and t - float(self.vo.prev_t or -1e9) < 0.4:
            ref = vo["speed"] * dt
        elif self.motion.valid:
            ref = self.motion.ds
        w.cpr.update(raw, ref, self.w_prev, self.v_prev)
        if w.cpr.value is not None and not self.cfg["encoders"].get("counts_per_rev"):
            self._event_once("cpr_proposal", f"encoders.counts_per_rev looks like {w.cpr.value:.0f} (from {w.cpr.dist:.1f} m of straight driving against the camera / IMU distance). "
                             "PROPOSAL only: measure a tape distance, then set it in robot.yaml", "INFO", "enc", 120.0)
        return w.noise_mult(osrc, ds, noise)

    def _encoder_scale(self, dyaw_imu, dt):
        """Wheels that suddenly count double (sensor_guard.py): divide by the factor, take back what was counted too much."""
        g, o = self.guard, self.odo
        k0, sure0 = g.enc_k, g.enc_sure
        back = g.encoder_scale(o.ds, o.dth, self.v_prev, self.w_prev, dyaw_imu, dt)
        if g.enc_k != 1.0:
            o.ds, o.dth, o.vl, o.vr = o.ds / g.enc_k, o.dth / g.enc_k, o.vl / g.enc_k, o.vr / g.enc_k
            self._enc_cut += abs(o.ds) * (g.enc_k - 1.0) if not g.enc_sure else 0.0
        o.ds -= back
        if k0 == 1.0 and g.enc_k != 1.0:
            self._event(f"wheel encoders: they suddenly count {g.enc_k:.1f} x too much: divided by {g.enc_k:.1f}. Check the encoder board "
                        "(counts per revolution)", "ERROR", "enc")
        elif not sure0 and g.enc_sure and g.enc_k != 1.0:
            self._event(f"wheel encoders: the IMU says the same, they count {g.enc_k:.1f} x too much", "INFO", "enc")
        elif k0 != 1.0 and g.enc_k == 1.0:
            self._event("wheel encoders: they count as before again: used as they are", "WARN", "enc")
            if not sure0 and self.ekf.initialised:
                self.pose_error.slipped(float(self.ekf.x[2]), self._enc_cut)          # perhaps that distance was real
        if g.enc_sure:
            self._enc_cut = 0.0

    def _odometry(self, frame, dt, t):
        f, cm = self.f, self.cfg["cmd_model"]
        T = self.cfg["robot"]["track_width_m"]
        cvl, cvr = self.v_prev - self.w_prev * T / 2, self.v_prev + self.w_prev * T / 2
        wp = frame.wheel_pos
        if frame.wheels is not None:
            wp = self.health.ingest(frame.wheels)              # side angles from the four wheels (a dead / wrong-sign one is left out)
        if f["encoders"]:
            self._encoder_feed_event(frame.aux.get("enc"))
        raw = (frame.aux.get("enc") or {}).get("raw") if f["encoders"] else None
        if raw is not None:
            txt = self.raw_counts.update(t, dt, raw, cvl, cvr)
            if txt != self._raw_txt:
                self._raw_txt = txt
                self._event("encoder check: " + (txt or "all wheels count as expected"), "WARN" if txt else "INFO", "enc")
        self._noimu_s = 0.0 if not f["imu"] or self.imu.fresh(t) or self.motion.valid else self._noimu_s + dt
        if self._noimu_s > 5.0 and self.cfg.get("profile") == "hardware":
            self._event_once("noimu", "IMU: NO DATA. The heading comes from the camera and the motor commands only and drifts; a zone mission will not start", "ERROR", "imu", 30.0)
        self._idle_s = self._idle_s + dt if (abs(self.v_prev) + abs(self.w_prev) < 1e-3 and not frame.manual) else 0.0
        enc_ok = bool(f["encoders"] and wp is not None and self.odo.update(wp, dt))
        if enc_ok:
            dyaw_imu = self.imu.delta if f["imu"] and self.imu.fresh(t) else None
            self._encoder_scale(dyaw_imu, dt)
            if frame.wheels is not None:
                o, was = self.vo.last if self.vo is not None else None, self.guard.side_dead
                side = self.guard.encoder_side(self.health._d4, self.odo.r, self.odo.T, dyaw_imu, o["speed"] if o and o["ok"] and t - float(self.vo.prev_t or -1e9) < 0.4 else None, dt)
                if side != was:
                    self._event("wheel encoders: " + (f"the {side} side is DEAD, it does not count while the rover moves: its way is taken from the other side and the IMU" if side
                                                      else f"the {was} side counts again: used"), "ERROR" if side else "WARN", "enc")
                if side:
                    self.odo.fill_side(side, dyaw_imu if dyaw_imu is not None else self.w_prev * dt, dt)
            was = self.health.state
            self.health.update(t, dt, cvl, cvr, self.odo, dyaw_imu)
            if self.health.state != was:
                self._event(f"encoders {self.health.state}: {self.health.reason or 'ok'}", "WARN" if self.health.state != "OK" else "INFO", "enc")
            wf = tuple(self.health.wheel_fault)
            if wf != getattr(self, "_wheel_fault_seen", ("", "", "", "")):
                self._wheel_fault_seen = wf
                self._event(("encoder wheel check: " + self.health.wheel_fault_text()) if any(wf) else "encoder wheel check: all four wheels agree again",
                            "WARN" if any(wf) else "INFO", "enc")
            if self.health.opposite and not getattr(self, "_opp_faulted", False):
                self._opp_faulted = True
                txt = ("turn direction mismatch: the IMU and the wheel encoders measure turns in OPPOSITE directions. Check imu.yaw_sign "
                       "(self-test 'IMU turn direction'), the encoder sign and hardware.invert_* ('Turn direction and size'). Stopped.")
                self._event(txt, "ERROR", "enc")
                self.mission.fault(txt, t)
        dead = self.guard.enc_dead
        if enc_ok and frame.wheels is not None and self.guard.encoders_dead(self.health._d4, dyaw_imu) != dead:
            self._event("wheel encoders: " + ("DEAD, no wheel counts while the IMU says the rover turns: distance from the motor commands (inaccurate)" if not dead
                                              else "counting again: used"), "ERROR" if not dead else "WARN", "enc")
        enc_good = self._enc_good = bool(enc_ok and self.health.state != FAULT and not self.guard.enc_dead)
        ds_cmd, dth_cmd = self.v_prev * cm["v_gain"] * dt, self.w_prev * cm["w_gain"] * dt
        sample = frame.imu if f["imu"] else None
        v_ref = (self.odo.ds / dt) if enc_good else ds_cmd / dt
        batch = frame.imu_batch if f["imu"] else None
        if batch is not None and sample is not None:
            self.motion.update_batch(t, dt, batch, self.v_prev, self.w_prev, v_ref, enc_good)    # every sample, 100 Hz
        else:
            self.motion.update(t, dt, sample, self.v_prev, self.w_prev, v_ref, enc_good)
        for lvl, cat, msg in self.motion.events:
            self._event(msg, lvl, cat)
        vo = (self._vo_new or self.vo.last) if self.vo else None
        self._vo_new = None
        if vo and vo["ok"] and vo.get("_fresh"):
            self.motion.observe_speed(vo["speed"], self.cfg["vo"]["speed_tau_s"])
            self.motion.observe_motion("front", t, vo["dx"], vo["dy"], vo["dth"])
        # which source drives the pose prediction
        if enc_good:
            ds, dth_enc, src, scale = self.odo.ds, self.odo.dth / self.health.skid, "enc", 1.0 / max(self.health.trust, 0.2)
        elif f["imu"] and self.motion.valid:
            ds, dth_enc, src, scale = self.motion.ds, dth_cmd, "imu", 1.5
        else:
            ds, dth_enc, src, scale = ds_cmd, dth_cmd, "cmd", 3.0
        vg = self.vg_rate.at(t) if self.vgyro is not None else None
        if f["imu"] and self.imu.fresh(t):
            dth, self.yaw_src = self.imu.delta, "imu"
        elif f["imu"] and self.motion.valid:
            dth, self.yaw_src = self.motion.wz * dt, "imu-rate"
        elif (vg is not None and vg.kind != "stale" and self.vg_last is not None and self.vg_last["ok"] and not enc_good
              and abs(self.v_prev) <= self.cfg["vo"].get("visual_gyro_max_v", 0.05)):
            # camera gyro (stage 1, no IMU), only while (nearly) pivoting: driving forward makes nearby features spread
            # apart, which looks like rotation. The exact frame-to-frame angles are summed (no rate x time: holding a
            # rate over-counts after the turn stops); between frames that is 0, so the turn shows up one frame late.
            dth, self.yaw_src = self.vg_pending, "camera"
            self.vg_pending = 0.0
        else:
            dth, self.yaw_src = dth_enc, src
        if self.yaw_src != "camera":
            self.vg_pending = 0.0                 # a camera angle not used now must not burst in later
        self._dl = 0.0
        if f["imu"] and self.motion.valid:
            self._att_log.append((float(frame.imu.t) if frame.imu is not None else t, self.motion.roll, self.motion.pitch))
        if frame.depth is not None and frame.depth_new and self.vo is not None:
            self._vo_depth.append(frame.depth)
        fused = self._fuse_step(frame, t, dt, ds, dth, src, vo if vo and vo.get("_fresh") else None)
        if fused is not None:                                       # the fusion steers: it replaces the front-camera-only path below
            if vo:
                vo["_fresh"] = False
            slip = src == "enc" and not fused["visual"]
            ds, self._dl = fused["ds"], fused["dl"]
            if self.yaw_src not in ("imu", "imu-rate", "camera"):
                dth = fused["dth"]
            if fused["visual"]:
                src, scale = "vo", fused["noise"]
            elif slip:
                ds, scale = self._wheelspin(ds, dt, t, scale)
        elif self.vo and self.cfg["vo"]["use_for_odometry"] and vo and vo["ok"] and vo.get("_fresh"):
            # The camera frame covers the time since the frame before it, in which the other source has already been counted step by step:
            # replace that distance, do not add to it (50 Hz control with a 15 Hz camera had counted 1.7 x the true distance).
            # Only after another camera distance: before the first one (or after a gap) the time it covers is unknown, and _vo_base holds the whole
            # drive so far (2026-12-22: the first usable frame after 30 s took 5.4 m back in one step).
            span = t - self._vo_t + dt if self._vo_t is not None else math.inf
            if span <= 0.35:
                ds += vo["speed"] * span - (self._vo_base + ds)
            self._vo_base, self._vo_t = 0.0, t + dt
            vo["_fresh"] = False
        elif self.vo and self.cfg["vo"]["use_for_odometry"]:
            self._vo_base += ds
        if fused is not None:
            pass
        elif self._vo_t is not None and t - self._vo_t < 0.35:
            src, scale = "vo", 1.0
        elif src == "enc":
            ds, scale = self._wheelspin(ds, dt, t, scale)
        vr = self.vio_last
        if vr is not None and t - float(vr["t"]) <= self.vio_cfg["max_age_s"]:
            # the VIO motion over its own frame interval, used as a SPEED for this control step (frame and control rates differ)
            k = dt / max(float(vr["t"]) - float(vr.get("t_prev") or vr["t"]), 1e-3)
            ds_v, dth_v = vr["dx"] * k, vr["dyaw"] * k
            self._track("vio", ds_v, dth_v)
            if self.vio_cfg["use_for_odometry"]:
                ds, src, scale = ds_v, "vio", float(vr.get("noise", 1.0))
                if self.vio_cfg["use_yaw"] or not (f["imu"] and self.imu.fresh(t)):
                    dth, self.yaw_src = dth_v, "vio"
        if raw is not None and self.raw_counts.still and self._idle_s > 0.4:
            # nothing commanded and no wheel turns: the rover does not drive, whatever the camera says (2026-12-22: 6 m in 20 s while it was carried)
            self._lifted(vo, dt, t)
            ds, src, scale, self._dl = 0.0, "enc", 1.0, 0.0
            if self.yaw_src not in ("imu", "imu-rate"):
                dth = 0.0
        else:
            self._lift_s = 0.0
            v_c = abs(self.v_prev)
            if v_c > 0.05 and abs(self.w_prev) < 0.2 and src in ("enc", "vo") and dt > 0:       # drives faster than commanded: brake earlier
                fast = self.guard.enc_k if src == "enc" and not self.guard.enc_sure else 1.0      # not sure yet that the wheels only count double: brake as if it were true
                self._ratio += min(dt / 1.0, 1.0) * (min(abs(ds) * fast / dt / v_c, 4.0) - self._ratio)
                self.safety.speed_ratio = min(max(self._ratio, 1.0), 3.0)
                if self._ratio > 1.5 and self.guard.enc_sure:
                    self._event_once("fast", f"the rover drives {self._ratio:.1f} x as fast as commanded: hardware.full_pwm_speed_mps is too low "
                                     f"(about {self._ratio * float((self.cfg.get('hardware') or {}).get('full_pwm_speed_mps', 0.3)):.2f}, measure it with a 2 m drive)", "WARN", "nav", 30.0)
        # per-source dead-reckoning tracks (pattern test / graphs)
        self._track("cmd", ds_cmd, dth_cmd)
        if enc_ok:
            self._track("enc", self.odo.ds, self.odo.dth)
        if self.motion.valid:
            self._track("imu", self.motion.ds, self.imu.delta if self.imu.fresh(t) else self.motion.wz * dt)
        self.wheelm.update(frame.wheels, dt, self.motion.v if self.motion.valid else ds / dt,
                           self.motion.wz if self.motion.valid else (self.odo.dth / dt if enc_ok else self.w_prev))
        return ds, dth, src, scale, ds_cmd, enc_ok

    def _attitude(self, t):
        """(roll, pitch) at time t from the control steps around it; None when the IMU says nothing. odometry.fuse.late_imu: the last one stands in for up to attitude_max_age_s."""
        L, c = list(self._att_log), self.cfg["odometry"]["fuse"]
        if not L or not L[0][0] - 0.1 <= t <= L[-1][0] + (float(c["attitude_max_age_s"]) if c["late_imu"] else 0.1):
            return None
        for i in range(len(L) - 1, 0, -1):
            if L[i - 1][0] <= t:
                a, b = L[i - 1], L[i]
                f = min(max((t - a[0]) / max(b[0] - a[0], 1e-9), 0.0), 1.0)
                return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])
        return L[0][1], L[0][2]

    def _tilt_of(self, t0, t1):
        """(largest tilt, change of tilt) in degrees between two times; (0, 0) without an IMU."""
        a = [(r, p) for q, r, p in list(self._att_log)[-60:] if t0 - 0.05 <= q <= t1 + 0.05]
        if not a:
            return 0.0, 0.0
        r, p = [q[0] for q in a], [q[1] for q in a]
        return math.degrees(max(math.hypot(*q) for q in a)), math.degrees(max(max(r) - min(r), max(p) - min(p)))

    def _front_vo(self, gray, t):
        """In the vision worker, at most vo.max_hz: the newest picture that has a depth picture of the same moment, else (no depth at all) the picture itself."""
        gap = 1.0 / max(float(self.cfg["vo"].get("max_hz", 10.0)), 1.0) - 0.01
        self._vo_wait.append((t, gray))
        D = list(self._vo_depth)
        alive = bool(D) and t - D[-1].t < 0.5
        for ti, gi in reversed(list(self._vo_wait)):
            if ti - self._vo_ran < gap:
                break
            d = min(D, key=lambda q: abs(q.t - ti)) if alive else None
            if d is not None and abs(d.t - ti) > 0.035:
                continue
            att = self._attitude(ti)
            tilt, dt_ = self._tilt_of(self.vo.prev_t if self.vo.prev_t is not None else ti, ti)
            self._vo_ran = ti
            return self.vo.update(gi, ti, d, att, level=tilt < float(self.cfg["odometry"]["fuse"]["level_deg"]) and self._ground_level(1.4))
        return None

    def _ground_level(self, ahead):
        """What the floor map says about the ground the camera looks at (ahead m in front, negative = behind). True when it knows nothing. At most 5 times a second."""
        tr, t = self.terrain, self.t_prev or 0.0
        if tr is None or getattr(tr, "trav", None) is None or not self.ekf.initialised:
            return True
        key = "_lvl" if ahead > 0 else "_lvl_r"
        was = getattr(self, key, (-math.inf, True))
        if 0.0 <= t - was[0] < 0.2:
            return was[1]
        ok = True
        try:
            e, sl = tr.emap, np.asarray(tr.trav.slope)
            x, y, th = (float(v) for v in self.ekf.x[:3])
            d, s = np.meshgrid(np.sign(ahead) * np.array([0.8, 1.2, 1.6, 2.0, 2.4]), np.array([-0.4, 0.0, 0.4]))
            ix = ((x + math.cos(th) * d - math.sin(th) * s - e.ox) / e.res).astype(int).ravel()
            iy = ((y + math.sin(th) * d + math.cos(th) * s - e.oy) / e.res).astype(int).ravel()
            q = (ix >= 0) & (iy >= 0) & (ix < e.nx) & (iy < e.ny)
            v = sl[iy[q], ix[q]][e.seen[iy[q], ix[q]]] if sl.shape == (e.ny, e.nx) else np.zeros(0)
            ok = not len(v) or float(np.degrees(np.quantile(np.nan_to_num(v), 0.8))) < float(self.cfg["odometry"]["fuse"]["level_deg"])
        except Exception:                                           # noqa: BLE001  a hint only
            pass
        setattr(self, key, (t, ok))
        return ok

    def _fuse_steers(self):
        """May the fusion move the position? odometry.fuse.steer, and visual odometry is used or the LiDAR is the only measurement there is (no working
        encoders, no visual odometry: test bot, 2026-12-28). The LiDAR part is off under competition.no_walls (self.lodo is None then)."""
        return bool(self.cfg["odometry"]["fuse"].get("steer")
                    and (self.cfg["vo"]["use_for_odometry"] or (self.lodo is not None and not getattr(self, "_enc_good", False))))

    @property
    def motors_dead(self):
        """Commanded and nothing moves (motor_watch.py): no drawing into the map meanwhile."""
        return self.motor_watch.dead

    @property
    def no_draw(self):
        """Nothing is drawn into the map: the motors are dead, or the position is lost / the bot is being moved (map_keep.py)."""
        return self.motors_dead or self.keep.frozen

    def _motor_watch_reset(self):
        self.motor_watch.reset()
        self.live_warn.pop("motors", None)

    def _motor_watch_step(self, frame, t, dt):
        """True while the command is to be held at zero."""
        mw = self.motor_watch
        ev = mw.update(t, dt, self.v_prev, self.w_prev, self.motion, getattr(self, "_enc_good", False), bool(self.f["imu"] and self.motion.valid and self.imu.fresh(t)))
        if ev == "alive":
            self.live_warn.pop("motors", None)
            self._event("motors: the rover moves again", "INFO", "safety")
        elif ev:
            txt = self.live_warn["motors"] = mw.message()
            self._event(txt, "ERROR", "safety")
            if ev == "fault" and self.mission.running:
                self.mission.fault(txt, t)
        return mw.holding(t)

    def _fuse_step(self, frame, t, dt, ds, dth, src, vo):
        """Both cameras and the LiDAR against the wheel / IMU / commanded distance (odomfuse.py). Returns the corrected step, or None when it only measures
        (odometry.fuse.steer or vo.use_for_odometry off). Never raises: an error switches it off, the wheels go on alone."""
        fz = self.fuse
        if fz is None:
            return None
        try:
            c = self.cfg["odometry"]["fuse"]
            meas = []
            if vo is not None and vo.get("t") is not None:
                meas.append(("front", vo_measurement(vo, c, *self._tilt_of(vo.get("t_prev") or vo["t"], vo["t"]))))
            rv = frame.aux.get("rear_vo")
            if rv and float(rv.get("t") or 0.0) > fz.src["rear"].t and self._rear_current(rv):
                a_ = self._tilt_of(rv.get("t_prev") or rv["t"], rv["t"])
                if rv.get("ok") and (a_[0] > float(c["level_deg"]) or a_[1] > float(c["level_change_deg"]) or not self._ground_level(-1.4)):
                    rv = dict(rv, ok=False, reason="resting: the ground is not level (this camera has no depth)")
                meas.append(("rear", vo_measurement(rv, c, *a_)))
            if self.lodo is not None and frame.lidar is not None and frame.lidar_new:
                b = self._lodo_base or (fz.S, fz.TH)
                self._lodo_base = (fz.S, fz.TH)
                m = self.lodo.update(frame.lidar.xy, float(frame.lidar.t), ((fz.S - b[0]) * fz.x[0], 0.0, fz.TH - b[1]))
                meas.append(("lidar", m))
                if m is not None and m["ok"]:
                    self.motion.observe_motion("lidar", t, m["dx"], m["dy"], m["dth"])
                    self.keep.lidar_motion(m)
            out = fz.step(t, dt, ds, dth, src, meas, self.yaw_src in ("imu", "imu-rate"), base_ok=self.health.state == "OK" and not self.guard.enc_dead,
                          yaw_t=float(frame.imu.t) if c["late_imu"] and self.yaw_src in ("imu", "imu-rate") and frame.imu is not None else None)
            if meas:
                line = "; ".join(fz.problems())
                if line:
                    self.live_warn["odom_fuse"] = line
                else:
                    self.live_warn.pop("odom_fuse", None)
            return out if self._fuse_steers() else None
        except Exception as e:                                      # noqa: BLE001
            self.fuse, self.fuse_error = None, repr(e)
            self._event(f"odometry fusion switched off ({e!r}); the wheels go on alone", "ERROR", "ekf")
            return None

    # ------------------------------------------------------------------ vision / localisation
    def _orient(self, img):
        import cv2
        c = self.cfg["camera"]
        if c.get("rotate_180"):
            img = cv2.rotate(img, cv2.ROTATE_180)
        if c.get("flip_h"):
            img = cv2.flip(img, 1)
        if c.get("flip_v"):
            img = cv2.flip(img, 0)
        return img

    def _vision_job(self, job):
        """Runs in the vision worker (thread on the rover): everything heavy that a camera frame needs, inside the vision budget
        (vision.budget_ms, 33 ms for 30 Hz). In order of payoff: ONE gray conversion shared by the tag detector, ground VO and the
        camera gyro; tracked tags are searched in a crop only (TagDetector.observe); the extra detector passes only when the
        rover is not turning; the camera gyro only while turning (it is only used without an IMU, for turns); and when the
        job time stays over the budget, visual odometry runs on every 2nd frame until it fits (logged)."""
        pc = time.perf_counter
        t = job["t"]
        v = self.cfg["vision"]
        t0 = pc()
        img = self._orient(job["img"])
        gray = to_gray(img)
        t1 = pc()
        turning = abs(self.w_prev) > 0.25
        obs = self.detector.observe(gray, t, want_id=job["want"], allow_fallback=not turning)
        t2 = pc()
        out = dict(t=t, img=img, obs=obs, pass_=self.detector.last_pass, t_done=time.monotonic(), aux=job.get("aux"))
        parts = dict(orient=(t1 - t0) * 1000.0, tags=(t2 - t1) * 1000.0)
        for k, val in self.detector.prof.items():
            parts["det_" + k] = val
        budget = 0.0 if self.deterministic else float(v.get("budget_ms", 0.0) or 0.0)
        if budget > 0.0:
            if self._job_ms > budget and not self._vo_thin:
                self._vo_thin = True
                self._event_once("vobudget", f"vision: {self._job_ms:.0f} ms per frame is over the {budget:.0f} ms budget: visual odometry now runs on every "
                                 f"2nd frame until it fits", "WARN", "vision", 30.0)
            elif self._job_ms < 0.8 * budget and self._vo_thin:
                self._vo_thin = False
                self._event_once("vobudget2", "vision: back inside the time budget: visual odometry runs on every frame again", "INFO", "vision", 30.0)
        else:
            self._vo_thin = False
        self._vo_n += 1
        if self.vo and not (self._vo_thin and self._vo_n % 2):
            v_ = self._front_vo(gray, t)
            if v_ is not None:
                out["vo"] = v_
            t3 = pc()
            parts["vo"] = (t3 - t2) * 1000.0
            t2 = t3
        if self.vgyro is not None and not (self.f["imu"] and self.imu.fresh(job.get("t_now", t))) and abs(self.w_prev) > 0.03:
            out["vg"] = self.vgyro.update(gray, t)
            parts["gyro"] = (pc() - t2) * 1000.0
        out["parts"] = parts
        total = (pc() - t0) * 1000.0
        self._job_ms += 0.1 * (total - self._job_ms)
        return out

    def _obs_now(self, o, delta):
        """A tag observation from the capture time, moved into the robot frame of now."""
        p = to_now(o.p_robot, delta)
        return dataclasses.replace(o, p_robot=p, normal_heading=wrap(o.normal_heading - delta[2]), range_m=math.hypot(*p),
                                   bearing=math.atan2(p[1], p[0]))

    def _vision(self, r, want):
        t = r["t"]                                     # capture time of this frame
        now = self.t_prev if self.t_prev is not None else t
        if "error" in r:
            self._event_once("vworker", f"vision worker error: {r['error']}", "ERROR", "vision", 5.0)
            return
        img = r["img"]
        self.last_image = img
        self.last_frame_ref = (float(t), img)
        for k, v in (r.get("parts") or {}).items():
            old = self.vparts.get(k)
            self.vparts[k] = v if old is None else old + 0.2 * (v - old)
        if self._cam_t is not None and t - self._cam_t > 1e-3:
            self.cam_fps += 0.2 * (1.0 / (t - self._cam_t) - self.cam_fps)
        self._cam_t = t
        self.lat["camera_ms"] += 0.2 * ((now - t) * 1000.0 - self.lat["camera_ms"])
        delta = self.hist.delta(t)                    # robot motion since the frame was captured
        before = {o.id for o in self.obs_all}
        raw = r["obs"]
        if self.tagdepth is not None and raw and self.last_depth is not None:
            try:                                         # v8: tag range vs the depth image (the depth was already scaled / masked in _mask_depth)
                self.tagdepth.observe(raw, t, self.last_depth, abs(self.v_prev) + 0.5 * abs(self.w_prev))
                pr = self.tagdepth.problem()
                if pr:
                    self.live_warn["tagdepth"] = pr
                    self._event_once("tagdepth", pr, "WARN", "vision", 600.0)
                else:
                    self.live_warn.pop("tagdepth", None)
            except Exception as e:                       # an advisory check must never stop the rover
                self._event_once("tagdepth_err", f"depth marker check failed: {e!r}", "WARN", "vision", 600.0)
        for o in raw:
            self.obs_log.append((t, o.id, o.bearing, o.range_m))
        obs = [self._obs_now(o, delta) for o in raw]
        self.obs_all = obs
        self._obs_t = float(t)
        for o in obs:
            if o.id not in before:
                self._event(f"tag {o.id} seen at {o.range_m:.2f} m, bearing {math.degrees(o.bearing):+.0f} deg", "INFO", "vision",
                            pass_=self.detector.last_pass, q=round(o.quality, 1))
        for i in before - {o.id for o in obs}:
            self._event(f"tag {i} left the view", "DEBUG", "vision")
        if self.ekf.initialised and self.ekf.pos_std < 1.0:     # what the camera has looked at (explore picks new ground)
            yaw = self.ekf.x[2] + math.radians(self.cfg["camera"].get("yaw_deg", 0.0))
            self.coverage.mark((self.ekf.x[0], self.ekf.x[1], yaw), self.cam.hfov, self.cfg["explore"]["view_range_m"], now, 0.0)
        self._use_tags(raw, obs, delta, t)
        if self.vo and r.get("vo") is not None:
            v = r["vo"]
            v["_fresh"] = True
            self._vo_new = v
            if not v["ok"] and v["reason"] != "first frame":
                self._event_once("vofail", f"visual odometry: {v['reason']}", "DEBUG", "vision", 5.0)
        if self.vo:
            self._set_track("vo", self.vo.pose)
        vg = r.get("vg")
        if vg is not None:
            self.vg_last = vg
            if vg["ok"]:
                self.vg_rate.push(t, vg["rate"])
                self.vg_pending += vg["dth"]
            else:
                self.vg_pending = 0.0
        if self.yolo and self.ekf.initialised:
            # every model takes the frame only when its own switch / rate limit allows it; a hand-over, never a wait (own threads)
            self.yolo.submit(img, t, tuple(self.ekf.x), (r.get("aux") or {}).get("detect"))
        if self.ai is not None:
            self._ai_submit(img, t, want)
        if self.md is not None:
            self.md.submit(img, t, self._ai_t)

    def _sources_line(self):
        """One start line naming what may move the position or the map (the no-walls proof for the judges, docs/NO_WALLS.md)."""
        on = lambda v: "on" if v else "off"
        return ("position / map sources: tags " + on(self.cfg.get("markers") and self.f["camera"]) + ", wheels " + on(self.f["encoders"]) +
                ", IMU " + on(self.f["imu"]) + ", ground camera odometry " + on(self.vo) + ", camera gyro " + on(self.vgyro) +
                "; from the walls: wall fix " + on(self.wall_fix) + ", LiDAR odometry " + on(self.lodo) + ", any wall use " + on(walls_allowed(self.cfg)))

    # ------------------------------------------------------------------ heading (tag_heading.py)
    def _joint(self, t):
        """Zone mission with an IMU: tags correct position and heading together, the filter carries the heading's real uncertainty. With ekf.tag_guard also
        while idle: one update per tag counted 60 like pictures as 60 witnesses and walked the heading to what a bent pair said."""
        return bool(self.tagh.c["enabled"] and (self.mission.zone.active or (guard_cfg(self.cfg)["enabled"] and self.cfg["markers"])) and not hasattr(self.ekf, "members") and self.f["imu"]
                    and self.imu.fresh(t) and self.imu.world_yaw is not None)

    def _filter_step(self, t, dt, ds, dth, noise, dl):
        """One control step of the pose filter: the way driven, then the heading of the IMU."""
        p22 = float(self.ekf.P[2, 2])
        self.ekf.predict(ds, dth, noise, dt, dl)
        if self._joint(t):
            self.tagh.carry(self.ekf, self.imu.world_yaw, p22, dth, dt)
            return
        self.tagh.on = False
        if self.f["imu"] and self.imu.fresh(t) and self.imu.world_yaw is not None:
            # one yaw measurement per control step: the same information per second at any control rate (20 Hz = reference)
            self.ekf.update_yaw(self.imu.world_yaw, sigma=self.imu.drift_sigma(t) * math.sqrt(max(REF_DT / dt, 1.0)))

    def _heading_still(self, t, dt, still):
        """The rover stands: what the IMU heading does now is its drift. Learned at every stop, taken out from then on."""
        if not self.tagh.c["enabled"] or self.imu.raw is None:
            return
        yaw, by = self.imu.raw + self.imu.trim, ""
        q = self.vo.last.get("still") if self.vo is not None and self.tagh.c["still_by_camera"] and 0.0 <= t - float(self.vo.prev_t or -1e9) < 0.5 else None
        if still and not (q and self._still_by == "camera"):
            by = "command"
        elif q:                                                   # wedged: the wheels turn, the whole picture stands; what the view did turn is no drift
            yaw, still, by = yaw - q["turn"], True, "camera"
        if by != self._still_by:                                  # the two count from different zeros: one series each
            self.tagh.drift.step(t, wrap(yaw), False)
            self._still_by = by
        if self.tagh.drift.step(t, wrap(yaw), still):
            r = math.degrees(self.tagh.drift.rate) * 60.0
            if abs(self.tagh.drift.rate - self.imu.drift_rate) > math.radians(0.3) / 60.0:
                self._event_once("imudrift", f"IMU: the heading drifts {r:+.1f} deg per minute while standing: taken out", "INFO", "imu", 30.0)
            self.imu.drift_rate = self.tagh.drift.rate

    def _joint_tags(self, tags, t):
        """One picture's tags [(TagObs of now, marker)] into the filter: position and heading together."""
        if self.imu.holding:                                      # the heading may jump back within a second (imu.py): no fix on top of it
            return
        pe, pre = self.pose_error, self.ekf.x.copy()
        n = self._guard_sees()
        size = float(self.cfg["vision"]["tag_size_m"])
        r = self.tagh.update(self.ekf, [(o, m, float(m.get("size_m") or size)) for o, m in tags], t, self.motion.wz if self.motion.valid else self.w_prev,
                             pe.along(), 0.5 * pe.floor)
        ids = ", ".join(str(o.id) for o, _ in tags)
        if not r["used"]:
            self._event(f"tag {ids} fix rejected by the gate", "DEBUG", "ekf")
            if r.get("held"):
                self._held_t = t
                self._held_event(ids, r["held"])
            if r["yaw"]:                                         # the direction of a far tag still turned the heading: the gyroscope goes on from there
                self.imu.offset = wrap(float(self.ekf.x[2]) - self.imu.raw)
            if r["opened"]:
                self._event_once("tagopen", f"tag {ids} does not fit the position again and again: the position is less sure than believed "
                                 f"(now +-{self.ekf.pos_std:.2f} m, heading +-{math.degrees(math.sqrt(self.ekf.P[2, 2])):.0f} deg)", "WARN", "ekf", 5.0)
            return
        self._held_t = -math.inf
        self.imu.offset, self.imu.t_zero = wrap(float(self.ekf.x[2]) - self.imu.raw), t
        self.imu.drift_rate = self.tagh.drift.rate                                   # what stops and tags say about the drift
        o = min((q for q, _ in tags), key=lambda q: q.range_m)
        x, y, yaw = (float(v) for v in self.ekf.x)
        for q, _ in tags:
            self.tag_fixes.append((t, x, y, yaw, q.range_m, q.id, True))
        self._tag_used(o, t, x, y, yaw, pre, self.mission.zone.active, self._solid_since(n))     # idle (ekf.tag_guard): no map restart

    def _guard_sees(self):
        """Tell every filter's tag guard where the odometry is now. -> its count of fixes by two tags or a near one."""
        odo, n = tuple(self.hist.pose_at(float("inf"))), None
        for f in (getattr(self.ekf, "members", None) or {0: self.ekf}).values():
            g = getattr(f, "guard", None)
            if g is not None:
                g.odo, n = odo, g.solids
        return n

    def _solid_since(self, n):
        """The fix that was just taken came from two tags or a near one (guard off: every fix counts, as before)."""
        g = getattr(self.ekf, "guard", None)
        return g is None or not g.on or g.solids != n

    def _held_event(self, ids, d):
        self._event_once(f"held{ids}", f"tag {ids} puts the rover {d:.2f} m from where it is believed: not moved that far (needs two tags, or a tag nearer "
                         f"than {guard_cfg(self.cfg)['near_m']:.1f} m, in several pictures)", "INFO", "ekf", 10.0)

    def _guarded_fix(self, o0, m, delta, pr, pair_s, gc, both):
        """ekf.tag_guard: the pose one sighting implies now, how many tags stand behind it, and the sigma of a heading taken from two tags.
        One tag: the position comes from its distance and direction with the rover's OWN heading; its own face angle goes only into the heading."""
        known = self.ekf.initialised and float(self.ekf.P[2, 2]) < math.radians(gc["heading_known_deg"]) ** 2
        own = wrap(float(self.ekf.x[2]) - delta[2]) if known else None           # our heading when the picture was taken
        if pr is not None:
            yaw, inside = pr[0], o0.id in pr[2]
            if known:
                p, dy = float(self.ekf.P[2, 2]), wrap(pr[0] - own)
                if not heading_wrong(dy, pair_s, p, gc):                     # fits the heading we have: both count by what they are worth
                    yaw = wrap(own + p / (p + pair_s * pair_s) * dy)
            q = compose_pose(tag_fix_with_yaw(o0, m, yaw), delta)
            if known and heading_wrong(dy, pair_s, p, gc, math.hypot(q[0] - self.ekf.x[0], q[1] - self.ekf.x[1]) > gc["jump_m"]):
                q = compose_pose(tag_fix_with_yaw(o0, m, pr[0]), delta)
            return (q[0], q[1], wrap(pr[0] + delta[2])), 2 if inside and both else 1, pair_s
        face = compose_pose(tag_fix(o0, m), delta)
        if not known:
            return face, 1, None
        q = compose_pose(tag_fix_with_yaw(o0, m, own), delta)
        if o0.range_m <= gc["near_m"] and math.hypot(q[0] - self.ekf.x[0], q[1] - self.ekf.x[1]) > gc["jump_m"]:
            return face, 1, None                                                 # near and far off: our heading may be what is wrong
        return (q[0], q[1], face[2]), 1, None

    def _flip_held(self, fyaw, t, gc):
        """ekf.tag_guard: one picture does not replace a known heading with one far from it; several that agree do, as for a position jump."""
        if not self.ekf.initialised or self.imu.offset is None or float(self.ekf.P[2, 2]) >= math.radians(gc["heading_known_deg"]) ** 2:
            return False
        if abs(wrap(fyaw - float(self.ekf.x[2]))) <= 2.0 * gc["agree_rad"]:
            return False
        if flip_agrees(self._flips, wrap(fyaw - self.imu.raw), t, gc, int(self.cfg["ekf"].get("reinit_count", 3))):
            return False
        self._event_once("flip", f"a tag picture turns the heading by {math.degrees(wrap(fyaw - float(self.ekf.x[2]))):+.0f} deg: not taken until "
                         "several pictures agree", "INFO", "ekf", 5.0)
        return True

    def _with_carried(self, tags, t, turning):
        """Doubt recovery only: a tag seen before the turn counts with the one in view now, moved by the odometry since (turned on the spot, so the
        gyroscope carries it). Two tags then give place and heading, as if both were in one picture. Not from a picture taken in the turn.
        One stored sighting is not a new witness in every later picture: it counts ekf.reinit_count times at most (what a large correction needs),
        min_span_s apart, until the tag is really seen again."""
        rc = self.mission.recovery
        if not (rc.active and rc.kind == "doubt"):
            self._carry = {}
            return tags
        if turning:
            return tags
        now, ac = tuple(self.hist.pose_at(float("inf"))), self.cfg["autonomy"]
        out, ids = list(tags), {o.id for o, _ in tags}
        need, gap = int(self.cfg["ekf"].get("reinit_count", 3)), float(guard_cfg(self.cfg)["min_span_s"])
        for i, (t0, o, m, odo, used, last) in list(self._carry.items()):
            dx, dy, dth = between(odo, now)
            if i in ids or t - t0 > float(ac.get("doubt_carry_s", 30.0)) or math.hypot(dx, dy) > float(ac.get("doubt_carry_move_m", 0.1)):
                continue
            if used >= need or t - last < gap:
                continue
            self._carry[i] = (t0, o, m, odo, used + 1, t)
            px, py = o.p_robot[0] - dx, o.p_robot[1] - dy
            p = (math.cos(dth) * px + math.sin(dth) * py, math.cos(dth) * py - math.sin(dth) * px)
            out.append((dataclasses.replace(o, t=t, p_robot=p, range_m=math.hypot(*p), bearing=math.atan2(p[1], p[0]),
                                            normal_heading=wrap(o.normal_heading - dth)), m))
        for o, m in tags:
            self._carry[o.id] = (t, o, m, now, 0, -math.inf)
        return out

    def _use_tags(self, raw, obs, delta, t, front=True):
        """Tag sightings of one picture (front or rear camera) -> start search / pose filter. raw: robot frame at capture time t; obs: robot frame of now."""
        gc = guard_cfg(self.cfg)
        guard = bool(gc["enabled"])
        if guard:                                                    # a tag near the picture edge or seen at an angle counts less (never dropped)
            und = self.cam.distorted and self.cfg["vision"].get("undistort", True)
            ks = [noise_factor(o0, self.cam if front else None, gc, und) for o0 in raw]
            raw = [dataclasses.replace(o, noise=k) for o, k in zip(raw, ks)]
            obs = [dataclasses.replace(o, noise=k) for o, k in zip(obs, ks)]
        if self.tagcal.active:
            self.tagcal.add(raw, abs(self.v_prev) + abs(self.w_prev) < 1e-3 and not self.mission.running)
        ec = self.cfg["ekf"]
        # two (or more) map tags in this frame: the heading from the pair (positions only) replaces each tag's own orientation estimate
        pr, pair_s, both = None, None, False
        if ec.get("pair_fix", True):
            usable = [(o0, self.cfg["markers"][o0.id]) for o0 in raw if o0.id in self.cfg["markers"]
                      and o0.range_m <= ec["tag_max_range_m"] and o0.view_angle <= math.radians(ec["tag_max_view_angle_deg"])]
            if len(usable) >= 2:
                wide = float(ec.get("pair_min_baseline_m", 0.5))
                pr = pair_yaw(usable, float(gc["pair_floor_m"]) if guard else wide, rigid=tag_pairs(self.cfg))
                if pr is not None:
                    if guard:                                        # tags close together: used, with a larger error
                        a, b = (next(o for o, _ in usable if o.id == i) for i in pr[2])
                        pair_s = pair_sigma(a, b, pr[1], wide)
                        both = max(a.noise, b.noise) <= gc["jump_noise_max"]      # both clear of the picture edge: they may confirm a jump
                    self._event_once(f"pair{pr[2]}", f"two tags in view ({pr[2][0]}, {pr[2][1]}, {pr[1]:.2f} m apart): heading from the pair "
                                     f"{math.degrees(pr[0]):.1f} deg", "INFO", "ekf", 30.0)
        joint, tags = self.start_fix is None and self.ekf.initialised and self._joint(t), []
        turning = abs(self.motion.wz if self.motion.valid else self.w_prev) > float(gc["turn_wz"])
        alone = len({o.id for o in raw if o.id in self.cfg["markers"]}) == 1
        for o0, o in zip(raw, obs):
            if self.ekf.initialised:
                pre_pose = (float(self.ekf.x[0]), float(self.ekf.x[1]), float(self.ekf.x[2]))
                if self.markers_mem.observe(o.id, pre_pose, self.ekf.pos_std, o, t):
                    mm = self.markers_mem.items[o.id]
                    if mm["n"] == self.cfg["marker_memory"]["min_sightings"]:
                        self._event(f"tag {o.id} remembered at ({mm['x']:.2f}, {mm['y']:.2f}) facing {math.degrees(mm['normal_yaw']):.0f} deg "
                                    f"(+-{math.sqrt(mm['var']):.2f} m, {mm['n']} sightings)", "INFO", "memory")
            m = self.cfg["markers"].get(o.id)
            if m is None:
                empty = ((getattr(self.cfg.get("_world"), "L", None) or {}).get("markers") or {}).get(o.id, {}).get("placeholder")
                self._event_once(f"unk{o.id}", f"tag {o.id} has no measured place yet (run 'Calibrate tags')" if empty
                                 else f"tag {o.id} is not in the map (add it in the Setup tab)", "WARN", "vision", 30.0)
                continue
            if o.range_m > (self.tagh.c["max_range_m"] if joint else ec["tag_max_range_m"]) or o.view_angle > math.radians(ec["tag_max_view_angle_deg"]):
                continue
            if self.tagcal.active:                                  # 'Calibrate tags': measure only, the pose is not touched
                continue
            if self.start_fix is not None:                          # looking for the start position: collect, believe nothing yet
                self.start_fix.add(o.id, o0.p_robot, o0.normal_heading, o0.range_m, self.hist.pose_at(t), t, o0.noise)
                continue
            if self.keep.lost is not None:                          # moved / lost: two tags together give the position, no single one is believed
                self.keep.lost["tags"].add(o.id, o0.p_robot, o0.normal_heading, o0.range_m, self.hist.pose_at(t), t, o0.noise)
                continue
            if guard and turning and alone and self.ekf.initialised and float(self.ekf.P[2, 2]) < math.radians(gc["heading_known_deg"]) ** 2:
                # a picture taken in a turn may be placed wrong (its time): one tag, however near, makes no large correction then
                q = compose_pose(tag_fix_with_yaw(o0, m, wrap(float(self.ekf.x[2]) - delta[2])), delta)
                d = math.hypot(q[0] - self.ekf.x[0], q[1] - self.ekf.x[1])
                if d > float(gc["turn_m"]):
                    self._event_once(f"turn{o.id}", f"tag {o.id} puts the rover {d:.2f} m off while it turns: one tag, not believed until it stops turning",
                                     "INFO", "ekf", 5.0)
                    continue
            if self.ekf.initialised:                                # plausibility: is the tag where the pose (before this fix) says it is?
                self.pcheck.tag_seen(t, o, m, (float(self.ekf.x[0]), float(self.ekf.x[1]), float(self.ekf.x[2])), self.ekf.pos_std)
            if joint:
                tags.append((o, m))
                continue
            n_tags, yaw_s, held = 1, None, 0.0
            if guard:
                (fx, fy, fyaw), n_tags, yaw_s = self._guarded_fix(o0, m, delta, pr, pair_s, gc, both)
                if n_tags < 2 and o.range_m > gc["near_m"] and self.ekf.initialised:
                    d = math.hypot(fx - self.ekf.x[0], fy - self.ekf.x[1])
                    held = d if d > gc["jump_m"] else 0.0
                q = None
            else:
                fx, fy, fyaw = compose_pose(tag_fix(o0, m) if pr is None else tag_fix_with_yaw(o0, m, pr[0]), delta)   # capture time -> now
                q = self._tag_angle_misread(o0, m, delta, (fx, fy)) if pr is None else None
            if q is not None:
                self._event_once(f"flat{o.id}", f"tag {o.id}: distance and direction fit the pose, its angle does not ({math.degrees(wrap(fyaw - float(self.ekf.x[2]))):+.0f} deg): "
                                 "position used, angle not", "INFO", "ekf", 10.0)
                sp = math.hypot(self.ekf.tag_sigmas(o.range_m)[0], m.get("sigma_m", 0.05), o.range_m * math.sqrt(max(float(self.ekf.P[2, 2]), 0.0)))
                self.ekf.update_pose(q, [sp, sp, 3.0])                  # 3 rad: says nothing about the heading
                continue
            if self.f["imu"] and self.imu.raw is not None and o.range_m <= self.cfg["imu"]["offset_max_range_m"] and not (held and self.imu.offset is not None)                     and not (guard and self._flip_held(fyaw, t, gc)):
                w = 1.0 if self.imu.offset is None else None
                k_angle = o.noise * (1.0 if n_tags >= 2 or o.range_m <= gc["near_m"] else gc["face_k"])      # 1 while the guard is off
                if not guard:
                    k_angle = 1.0
                if w is not None or self.mission.zone.active:       # zone mission: average the sightings (the far leg has no tag to correct it)
                    sy = 0.5 * self.ekf.tag_sigmas(o.range_m)[1] if pr is not None else self.ekf.tag_sigmas(o.range_m)[1]
                    if guard:
                        sy = yaw_s or self.ekf.tag_sigmas(o.range_m)[1] * k_angle
                    k = self.pose_error.heading_gain(t, sy, math.radians(self.cfg["imu"]["yaw_drift_deg_per_min"]) / 60.0, first=w is not None)
                    w = 1.0 if w is not None else k
                elif guard:
                    w = float(self.cfg["imu"]["offset_alpha"]) / k_angle
                self.imu.zero_world(fyaw, weight=w, t=t)
            if not guard and pr is None and self.mission.zone.active and self.ekf.initialised and self.f["imu"] and self.imu.offset is not None:
                # one tag's apparent angle is 2-6 deg off, which at 3 m puts the rover 0.1-0.3 m to the side. The heading averaged over all
                # sightings is better: place the rover with that, as far as it is the more certain of the two.
                yc = float(self.ekf.x[2]) - delta[2]
                k = self.pose_error.heading_share(self.ekf.tag_sigmas(o.range_m)[1])
                fx, fy, _ = compose_pose(tag_fix_with_yaw(o0, m, wrap(yc + k * wrap(fyaw - float(self.ekf.x[2])))), delta)
            re0, pre = self.ekf.reinits, self.ekf.x.copy()
            zone_on = self.mission.zone.active and not hasattr(self.ekf, "members")
            if zone_on:                                             # after a long tag-free leg the filter must believe the tag, not its own drift
                self.ekf.P[:2, :2] += self.pose_error.S
            more = dict(scale=o.noise, n_tags=n_tags, yaw_sigma=yaw_s) if guard else {}
            solids = self._guard_sees()
            used = self.ekf.update_tag((fx, fy, fyaw), o.range_m, t, extra=m.get("sigma_m", 0.05), **more)
            self.tag_fixes.append((t, fx, fy, fyaw, o.range_m, o.id, bool(used)))      # (a refused one still counts for the noise self-test)
            if held and not used:
                self._held_event(str(o.id), held)
            if self.ekf.reinits != re0:
                self._event(f"pose re-initialised from tag {o.id}: the start pose was wrong or the rover was moved", "WARN", "ekf",
                            jump=round(math.hypot(*(self.ekf.x[:2] - pre[:2])), 2))
            elif not used:
                self._event(f"tag {o.id} fix rejected by the gate (disagrees with the pose estimate by "
                            f"{math.hypot(fx - pre[0], fy - pre[1]):.2f} m)", "DEBUG", "ekf")
            if used:
                self._tag_used(o, t, fx, fy, fyaw, pre, zone_on, self._solid_since(solids))
            elif zone_on:
                self.ekf.P[:2, :2] -= self.pose_error.S
        if tags:
            self._joint_tags(self._with_carried(tags, t, turning), t)
        if (guard and pr is not None and not turning and self.ekf.initialised and self.start_fix is None and self.keep.lost is None
                and not self.tagcal.active and not (self.f["imu"] and self.imu.holding)):
            self._unstick([(o0, o) for o0, o in zip(raw, obs) if o0.id in pr[2]], pr[0], delta, t, gc)

    def _unstick(self, two, yaw, delta, t, gc):
        """ekf.tag_guard: two tags and the filter have disagreed for too long (TagGuard.stuck): the filter takes what the tags say. yaw: the pair's heading
        at picture time. At least one of the two is clear of the picture edge and neither is far into it: two edge tags bent alike agree with each other."""
        noise = [o0.noise for o0, _ in two]
        if len(two) != 2 or min(noise) > gc["jump_noise_max"] or max(noise) > gc["stuck_noise_max"]:
            return
        if any(o.range_m > self.cfg["ekf"]["tag_max_range_m"] for _, o in two):
            return
        a, b = (self.cfg["markers"][o0.id] for o0, _ in two)
        if abs(math.dist(two[0][0].p_robot, two[1][0].p_robot) - math.hypot(a["x"] - b["x"], a["y"] - b["y"])) > gc["stuck_fit_m"]:
            return
        self._guard_sees()
        g = getattr(self.ekf, "guard", None)
        if g is None:
            return
        at = [compose_pose(tag_fix_with_yaw(o0, self.cfg["markers"][o0.id], yaw), delta) for o0, _ in two]
        w = [1.0 / k ** 2 for k in noise]
        x, y = (sum(k * q[i] for k, q in zip(w, at)) / sum(w) for i in (0, 1))
        z = (x, y, wrap(yaw + delta[2]))
        if not g.stuck(z, self.ekf.x, t):
            return
        pre = self.ekf.x.copy()
        o = min((o for _, o in two), key=lambda q: q.range_m)
        sp = self.ekf.tag_sigmas(o.range_m)[0] * max(noise)
        for f in (getattr(self.ekf, "members", None) or {0: self.ekf}).values():
            f._reset_to(z, np.diag([sp * sp, sp * sp, math.radians(3.0) ** 2]))
            f.guard.solid()
            f.reinits += 1
            f.last_tag_t = t
        if self.f["imu"] and self.imu.raw is not None:
            self.imu.offset, self.imu.t_zero = wrap(float(self.ekf.x[2]) - self.imu.raw), t
        self._event(f"two tags have put the rover {math.hypot(x - pre[0], y - pre[1]):.2f} m from where it was believed for {gc['stuck_s']:g} s: "
                    "their position is taken", "WARN", "ekf")
        self._tag_used(o, t, z[0], z[1], z[2], pre, self.mission.zone.active)

    def _tag_used(self, o, t, fx, fy, fyaw, pre, zone_on, solid=True):
        """A tag fix went into the filter (pre = the pose before it): tell everything that was placed with the old pose. solid: two tags or a near one."""
        self.tag_shift = self.tag_shift + (self.ekf.x[:2] - pre[:2])
        if self.lanes is not None:
            self.lanes.tag_fix(pre, self.ekf.x, float(self.ekf.pos_std))
        self._rock_jump(pre, t)
        if zone_on:
            self._redraw_map(float(np.hypot(*(self.ekf.x[:2] - pre[:2]))), f"corrected by tag {o.id}", pre, solid)
        self._map3d_anchor()                                # the open 3-D tiles move by the correction (nothing is redrawn)
        self._terrain_anchor(pre)                           # so do the floor map's just-measured cells
        n0 = sum(self.pose_error.measured.values())
        self.pose_error.tag_fix(fx, fy, self.ekf.tag_sigmas(o.range_m)[0] * o.noise, o.range_m, pose=self.ekf.x[:2])
        if zone_on:                                         # stay open for the next, nearer fix: 100 frames of a far tag share one error
            for i in (0, 1):
                self.ekf.P[i, i] = max(self.ekf.P[i, i], (0.5 * self.pose_error.floor) ** 2)
        if sum(self.pose_error.measured.values()) != n0:
            k = self.pose_error.factor("enc")
            self._event(f"distance scale measured between tags: {k:.3f} x the wheel data"
                        + (f". To keep it: robot.wheel_radius_m = {k * float(self.cfg['robot']['wheel_radius_m']):.4f}" if abs(k - 1) > 0.03 else ""), "INFO", "ekf")
        self.sightings[o.id] = dict(pose=self.ekf.x.copy(), crumb_seq=self._crumb_base + len(self.crumbs), t=t)
        if self.slam:
            sp, sy = (v * o.noise for v in self.ekf.tag_sigmas(o.range_m))
            self.slam.add_prior_now((fx, fy, fyaw), (sp, sp, sy), self.ekf.x)

    def _rear_current(self, d):
        """False: the rear camera's program still computes with an older mount than the settings (just calibrated, not restarted): its numbers do not count."""
        if same_mount(d, self.cfg["camera_rear"]):
            return True
        self._event_once("rearmount", "rear camera: its position or field of view was changed; it is NOT used until the rover programs are restarted", "WARN", "vision", 60.0)
        return False

    def _rear(self, frame):
        """Tag sightings of the camera that looks backwards (adapters/rear_camera.py)."""
        d = frame.aux.get("rear_tags")
        if not d or self.rear_trust is None or d["t"] <= self._rear_t or not self._rear_current(d):
            return
        t = self._rear_t = float(d["t"])
        far = self.tagh.c["max_range_m"] if self.start_fix is None and self.ekf.initialised and self._joint(t) else self.cfg["ekf"]["tag_max_range_m"]   # as in _use_tags
        raw = [o for o in (to_obs(q, t) for q in d["obs"]) if o.id in self.cfg["markers"]
               and all(math.isfinite(v) for v in (*o.p_robot, o.normal_heading)) and 0.2 < o.range_m <= far]
        self.rear_obs = []                                          # until 2026-12-26 the last sighting stayed: the log showed tags in view for minutes after it
        if not raw or (self.t_prev is not None and t < self.t_prev - 1.0):
            return
        delta = self.hist.delta(t)
        obs = [self._obs_now(o, delta) for o in raw]
        self.rear_obs = obs
        if self.ekf.initialised and self.start_fix is None:
            for o in obs:
                if self.rear_trust.check(o, self.cfg["markers"][o.id], [float(v) for v in self.ekf.x[:3]], self.pose_found and self.ekf.pos_std < 0.15):
                    self._event(self.rear_trust.text or "rear and front camera agree again", "INFO" if self.rear_trust.ok and not (self.rear_trust.verified and self.rear_trust.text) else "WARN", "vision")
        if self.rear_trust.ok:
            self._event_once("rearuse", "rear camera: its tag sightings are used for the position", "INFO", "vision", 60.0)
            self._use_tags(raw, obs, delta, t, front=False)

    # ------------------------------------------------------------------ ai branch: VLM advisor
    def _ai_submit(self, img, t, want):
        """Ask the model about this frame when its task is due. 'marker' only while the navigator searches for a tag the decoder does not see."""
        now = self._ai_t
        searching = (want is not None and self.nav.search is not None and not any(o.id == want for o in self.obs_all))
        if self.ai.hosted:                              # the ground station asks the model: it only needs to know what the rover would ask for now
            ev = self.cfg["ai"].get("every_s") or {}
            self.ai.want = {k: v for k, v in dict(marker=bool(searching), hazard=bool(self.mission.running), narrate=True).items()
                            if float(ev.get(k, 0.0) or 0.0) > 0.0}
            return
        if searching and self.ai.due("marker", now):
            self.ai.submit("marker", img, t, now)
        elif self.ai.due("hazard", now) and self.mission.running:
            self.ai.submit("hazard", img, t, now)
        elif self.ai.due("narrate", now):
            self.ai.submit("narrate", img, t, now)

    def _md_poll(self, t):
        """Mono-depth obstacle points: moved from the capture time to now (odometry history), then the safety corridor and the map,
        like a depth camera (use_for_safety / use_for_map of ai.monodepth)."""
        mc = self.cfg["ai"]["monodepth"]
        for tc, pts in self.md.poll(t):
            xy = pts_to_now(pts, self.hist.delta(tc)) if len(pts) else pts
            if mc.get("use_for_safety", True):
                self.safety.set_extra("monodepth", t, xy)
            near = xy[np.hypot(xy[:, 0], xy[:, 1]) <= float(mc.get("map_max_m", 2.5))] if len(xy) else xy
            if mc.get("use_for_map", True) and self.grid is not None and self.ekf.initialised and len(near) and not self.no_draw:
                self.grid.integrate(Pose2D(*self.ekf.x), near, free=True)        # only the reliable range: < 2 m err ~0.14 m, 3-4 m ~0.8 m

    def ai_inject(self, msg):
        """A hint from a ground station that hosts the model (ai.backend ground_station), called on the telemetry reader thread.
        Advisory only: it becomes an Advice that `_ai_poll` handles exactly like a local answer. Returns "accepted", "stale" (older than ai.max_age_s
        in ROVER time, judged with the frame's capture time img_t), "bad" (malformed / from the future) or "ignored" (this rover does not host)."""
        ai = self.ai
        if ai is None or not ai.hosted:
            return "ignored"
        from .ai.advisor import TASKS, Advice
        try:
            task, t_img = str(msg["task"]), float(msg["img_t"])
            if task not in TASKS or not math.isfinite(t_img):
                return "bad"
            conf = float(msg.get("conf") or 0.0)
            ms = float(msg.get("ms") or 0.0)
            bearing = msg.get("bearing_deg")
            bearing = None if bearing is None else math.radians(float(bearing))
            if not (math.isfinite(conf) and math.isfinite(ms)) or (bearing is not None and (not math.isfinite(bearing) or abs(bearing) > math.pi)):
                return "bad"
        except (KeyError, TypeError, ValueError):
            return "bad"
        now = self.t_prev
        if now is None or t_img > now + 1.0:
            return "bad"
        if now - t_img > float(self.cfg["ai"].get("max_age_s", 4.0)):
            ai.stale += 1                                  # a hint from the ground station is not in the history: it never reached the advisor
            return "stale"
        a = Advice(task, t_img)
        a.seen, a.bearing, a.conf, a.ms = bool(msg.get("seen")), bearing, min(max(conf, 0.0), 1.0), ms
        a.free = None if msg.get("free") is None else bool(msg["free"])
        a.near = None if msg.get("near") is None else bool(msg["near"])
        a.obstacle = str(msg.get("obstacle") or "")[:80]
        a.text = str(msg.get("text") or "")[:200]
        ai.inject(a)
        return "accepted"

    def _ai_poll(self, t):
        max_age = float(self.cfg["ai"].get("max_age_s", 4.0))
        for a in self.ai.poll(t):
            if not a.error and t - a.t > max_age:           # a slow link: the hint is about a scene the rover has left (also checked at use)
                self.ai.note(a.rid, "stale", "too old when it arrived (ai.max_age_s): dropped", "stale")
                continue
            if a.error:
                self._event_once("ai_err", f"vision-language model: {a.error}", "WARN", "ai", 20.0)
                continue
            if a.task == "marker":
                prev = self.ai_marker
                if prev is not None and prev.get("seen") and not prev.get("noted"):
                    # a newer answer before the navigator used this one: it was not searching for the tag (or was busy elsewhere)
                    self.ai.note(prev["rid"], "ignored", "a newer answer arrived before the navigator used this one (not searching, or busy)", "replaced")
                n = 1
                if a.seen and prev is not None and prev["seen"] and a.t - prev["t"] < 4.0 and a.bearing is not None:
                    pb = self._ai_bearing_now(prev, a.t)
                    n = prev["n"] + 1 if (pb is not None and abs(wrap(pb - a.bearing)) < math.radians(15.0)) else 1
                self.ai_marker = dict(t=a.t, seen=a.seen, bearing_cap=a.bearing, conf=a.conf, n=n, ms=a.ms, rid=a.rid, noted=False)
                self._event(f"ai: marker {'SEEN at %+.0f deg' % math.degrees(a.bearing) if a.seen and a.bearing is not None else ('seen, no bearing' if a.seen else 'not seen')}"
                            f" (conf {a.conf:.2f}, {a.ms:.0f} ms, agree {n})", "DEBUG", "ai")
            elif a.task == "hazard":
                if a.free is False:
                    self._event_once("ai_hz", f"ai: way ahead NOT free: {a.obstacle or 'obstacle'}{' (near)' if a.near else ''}", "INFO", "ai", 5.0)
            elif a.task == "narrate" and a.text:
                self._event(f"ai sees: {a.text}", "INFO", "ai")

    def _ai_nav_note(self):
        """Tell the AI history what the navigator did with the current marker answer: used (turned toward the board) or ignored, and why.
        Reported once per answer; the navigator's verdict must be about this answer (same capture time)."""
        m = self.ai_marker
        if self.ai is None or m is None or m.get("noted") or not m.get("seen"):
            return
        v = self.nav.ai_why
        if v is None or v[0] != m["t"]:
            return
        m["noted"] = True
        if v[1] == "used":
            self.ai.note(m["rid"], "used", v[2])
        else:
            self.ai.note(m["rid"], "ignored", v[2], v[1])

    def apply_ai_config(self):
        """Re-create ONLY the vision-language advisor from cfg["ai"] (the dashboard's live apply, app.ai_action). The rest of the core keeps
        running; the old advisor's thread stops and its history goes with it (it was another backend). Called under the App lock."""
        old = self.ai
        self.ai, self.ai_marker = None, None
        if old is not None:
            old.close()
        if self.f["camera"] and (self.cfg.get("ai") or {}).get("enabled"):
            from .ai.advisor import VlmAdvisor
            self.ai = VlmAdvisor(self.cfg["ai"], self.cam.hfov, self._event, backend=self.cfg.get("_ai_backend"), lockstep=self._ai_lockstep,
                                 context_fn=self._ai_remote_ctx)
            self._event(f"ai: on, {self.ai.be.describe()}", "INFO", "ai")
        else:
            self._event("ai: off" + ("" if self.f["camera"] else " (no camera in this stage)"), "INFO", "ai")

    def _ai_bearing_now(self, m, t_ref=None, rng=3.0):
        """A bearing measured at capture time m['t'] moved to now (or to t_ref) with the odometry history (a point `rng` m out)."""
        if m is None or m.get("bearing_cap") is None:
            return None
        d = self.hist.delta(m["t"], t_ref)
        p = (rng * math.cos(m["bearing_cap"]), rng * math.sin(m["bearing_cap"]))
        q = to_now(p, d)
        return math.atan2(q[1], q[0])

    def _ai_remote_ctx(self):
        """Small facts sent with a question to a remote VLM server (it may show them to the model; advisory). Called on the advisor thread."""
        x = self.ekf.x if self.ekf.initialised else None
        return dict(pose=None if x is None else [round(float(v), 2) for v in x[:3]], target=self.nav.target)

    def _ai_ctx(self, t):
        m = self.ai_marker
        if self.ai is None or m is None or t - m["t"] > float(self.cfg["ai"].get("max_age_s", 4.0)):
            return None
        # bearings of tags the decoder reads right now that are NOT the target: the VLM cannot read IDs, so a "marker" it reports at
        # one of these is a board we already know is the wrong one (Webots: the guide chased tag 2 while looking for tag 1)
        others = [o.bearing for o in self.obs_all if o.id != self.nav.target]
        return dict(t=m["t"], seen=m["seen"], bearing=self._ai_bearing_now(m) if m["seen"] else None, conf=m["conf"], n=m["n"], others=others)

    # ------------------------------------------------------------------ lidar / SLAM
    def _deskew(self, scan, t):
        """Points of one revolution were measured over ~0.1-0.2 s while the rover moved/turned: bring every point to the
        robot frame at the END of the scan (constant v, wz over the scan), then from the scan end to now (odometry history)."""
        xy = scan.xy
        if len(xy) == 0:
            return scan
        if scan.frac is not None and scan.t0 is not None and scan.t > scan.t0 and len(scan.frac) == len(xy):
            v = self.motion.v if self.motion.valid else self.v_prev
            wz = self.motion.wz if self.motion.valid else self.w_prev
            tau = (1.0 - scan.frac) * (scan.t - scan.t0)
            c, s_ = np.cos(wz * tau), np.sin(wz * tau)
            x = xy[:, 0] - v * tau
            xy = np.stack([c * x + s_ * xy[:, 1], -s_ * x + c * xy[:, 1]], 1)
        lag = (self.t_prev or t) - scan.t
        self.lat["lidar_ms"] += 0.2 * (lag * 1000.0 - self.lat["lidar_ms"])
        if lag > 1e-3:
            xy = pts_to_now(xy, self.hist.delta(scan.t))
        return dataclasses.replace(scan, xy=xy)

    def _lidar(self, frame, t):
        if not self.f["lidar"]:
            return                                   # LiDAR off = no LiDAR input at all (no mask watch, no wall check, no scan kept)
        sm = self.selfmask
        raw_scan = self._deskew(filter_scan(frame.lidar, self.cfg, sm if (sm is not None and sm.lidar_r is not None) else None), t)
        if sm is not None and sm.c.get("live_check", True):
            sus = sm.watch(raw_scan.xy, self.cfg["lidar"], self.dist_total)
            if sus:
                self.live_warn["selfmask"] = (f"LiDAR sees something fixed to the rover at {sus[0][0]:+.0f} deg, {sus[0][1]:.2f} m that is not in the "
                                              "self-detection mask (moved arm / new cable?): run the self-test step 'Self-detection mask'")
                self._event_once("selfmask_new", self.live_warn["selfmask"], "WARN", "lidar", 600.0)
            elif "selfmask" in self.live_warn and not sm._watch:
                del self.live_warn["selfmask"]
        self.last_scan = scan = raw_scan
        if self.edge.acrylic and self.ekf.initialised and len(raw_scan.xy):
            # clear acrylic walls: the LiDAR sees PEOPLE outside the arena through them. Points clearly beyond the walls are not mapped,
            # matched or used as landmarks; the safety corridor keeps the raw scan (arena_edge.py)
            keep = self.edge.inside_robot(raw_scan.xy, self.ekf.x, self.ekf.pos_std)
            if not keep.all():
                self.edge_stats["lidar_out"] = int((~keep).sum())
                scan = dataclasses.replace(raw_scan, xy=raw_scan.xy[keep], frac=None if raw_scan.frac is None or len(raw_scan.frac) != len(keep)
                                           else raw_scan.frac[keep])
        if self.ekf.initialised and not self.edge.acrylic:
            try:                                     # cross-check: do the arena walls lie where the pose says? (advisory only)
                self.pcheck.lidar(t, scan.xy, tuple(float(v) for v in self.ekf.x), self.ekf.pos_std)
            except Exception as e:
                self._event_once("pcheck", f"pose plausibility (LiDAR walls) failed: {e!r}", "WARN", "ekf", 60.0)
        self.safety.set_scan(raw_scan)
        if self.stvl is not None and self.ekf.initialised:
            try:
                self.stvl.update_lidar(scan.xy, tuple(float(v) for v in self.ekf.x[:3]), t)
            except Exception as e:                                    # noqa: BLE001
                self._event_once("stvl_fail_l", f"stvl (LiDAR) failed: {e!r}", "WARN", "lidar", 30.0)
        self._toc("lidar")
        if self.range_src == "lidar":
            self._wall_update(scan.xy, t)
            self._range_seen(scan.xy, t, (self.cfg["lidar"]["x_m"], self.cfg["lidar"]["y_m"]))

    def _wall_update(self, xy, t):
        """Zone mission (tags only in the start zone): correct x or y from an arena wall in view (wall_fix.py)."""
        if self.keep.frozen:                                          # lost, or being moved: no wall may correct (and "confirm") the position
            return
        if self.wall_fix is None or not walls_allowed(self.cfg) or self.start_fix is not None or not self.mission.zone.active or not self.ekf.initialised or hasattr(self.ekf, "members"):
            return
        pre = self.ekf.x.copy()
        r = self.wall_fix.update(xy, self.ekf, self.pose_error, t)
        if r is None:
            return
        if r[2] is not None and self.f["imu"] and self.imu.raw is not None and self.imu.offset is not None:
            k = self.pose_error.heading_gain(t, 0.02, math.radians(self.cfg["imu"]["yaw_drift_deg_per_min"]) / 60.0)
            turn = k * wrap(float(self.ekf.x[2]) + r[2] - self.imu.world_yaw)
            self.imu.zero_world(wrap(float(self.ekf.x[2]) + r[2]), weight=k, t=t)         # the line of the wall is a compass
            self.ekf.x[:2] += self.pose_error.swing(turn)                                 # the leg since the last tag was driven with that heading error
        self._rock_jump(pre, t)
        d = self.ekf.x[:2] - pre[:2]                                  # what the filter really did: it takes a part of the residual r[1] each time
        self._redraw_map(float(np.hypot(*d)) if self.keep.on else abs(r[1]), "corrected from an arena wall", pre, solid=False)
        self._map3d_anchor()
        self._terrain_anchor(pre)
        if self.slam:
            sg = [2.0, 2.0, 1.0]
            sg[r[0]] = 0.08
            self.slam.add_prior_now(self.ekf.x, sg, pre)
        s = self._wall_shift
        s[0], s[1] = s[0] + float(d[0]), s[1] + float(d[1])
        if abs(s[r[0]]) > 0.15:
            self._event(f"position corrected by {s[r[0]]:+.2f} m in {'xy'[r[0]]} from the arena wall in view (added up since the last such line)", "INFO", "ekf")
            s[r[0]] = 0.0

    def _real_edges(self, pts):
        """Zone mission in an arena of known size: the platform can only end AT the arena boundary, and an edge lies at or before the point
        where the ray crosses the floor height. A `drop-off` clearly inside is the ground hidden behind a small crest (about 20 per run on
        gentle sand: each one stopped the rover and was drawn into the map). Pits inside the arena are the crater detector's job.
        Solid walls only: behind clear walls this drop-off is the one real sign of the edge, and it must count even if the arena size is wrong."""
        if not len(pts) or self.learned or self.edge.acrylic or not self.mission.zone.active or not self.ekf.initialised:
            return pts
        s = self.pose_error.std(self.ekf)
        rect = self.edge.rect()
        if rect is None or s > 0.5:
            return pts
        m = 0.35 + 2.0 * s
        c, sn = math.cos(self.ekf.x[2]), math.sin(self.ekf.x[2])
        w = np.stack([self.ekf.x[0] + c * pts[:, 0] - sn * pts[:, 1], self.ekf.x[1] + sn * pts[:, 0] + c * pts[:, 1]], 1)
        inside = (w[:, 0] > rect[0] + m) & (w[:, 0] < rect[1] - m) & (w[:, 1] > rect[2] + m) & (w[:, 1] < rect[3] - m)
        return pts[~inside]

    def _tag_angle_misread(self, o0, m, delta, fix):
        """The position from this tag with the rover's OWN heading, when distance and direction fit the pose and only the tag's apparent angle does not;
        else None. Measured in Webots against the truth (2026-12-23, 0.4 m tag): distance and direction right to 1 cm, the angle 7-11 deg off, the same
        way over 2 m of driving, and some pictures 22-30 deg off to the other side. At 2.8 m that is 0.5 m to the side, and "three rejected fixes agree"
        re-initialised a right pose to it. Close to the tag (3 x its size) the angle is right to 1-4 deg and is believed. A wrong position or heading
        does not fit distance and direction, so a really wrong pose is still re-initialised."""
        if not self.ekf.initialised or self.ekf.pos_std > 0.3 or o0.range_m < 3.0 * float(m.get("size_m") or self.cfg["vision"]["tag_size_m"]):
            return None
        x = self.ekf.x
        d = math.hypot(fix[0] - x[0], fix[1] - x[1])
        q = compose_pose(tag_fix_with_yaw(o0, m, wrap(float(x[2]) - delta[2])), delta)
        dq = math.hypot(q[0] - x[0], q[1] - x[1])
        return q if d > 0.2 and dq < min(0.35, 0.8 * d) else None           # 0.35: the tag may also stand 0.2-0.3 m beside its place in the map

    def _plausible_match(self, r, t):
        """Zone mission: a match may not move the pose further than the pose can be wrong (30 depth points fit a wrong place with score 0.98:
        0.27 m off before the first metre), and the same view counts once: standing still, 10 matches a second made the filter sure of it."""
        x, odo, last = self.ekf.x, self.hist.pose_at(t), getattr(self, "_match_at", None)       # moved: by the odometry. By the pose, each match that
        if last is not None and math.hypot(odo[0] - last[0], odo[1] - last[1]) < 0.05 and abs(wrap(odo[2] - last[2])) < math.radians(3):    # moved it allowed the next one
            return None
        if math.hypot(r["z"][0] - x[0], r["z"][1] - x[1]) > max(0.08, 1.5 * self.pose_error.std(self.ekf)):
            return None
        self._match_at = tuple(odo)
        return dict(r, sig=np.maximum(np.asarray(r["sig"], float), [0.05, 0.05, 0.02]))

    def _drop_along_wall(self, r, xy):
        """A view of one smooth wall fits anywhere along that wall: keep only what the match says across it (None = nothing useful left)."""
        a = one_line(xy)
        if a is None:
            return r
        a = wrap(2.0 * (a + float(self.ekf.x[2]))) / 2.0                     # world direction of the line, -90..90 deg
        axis = 0 if abs(a) < math.pi / 4 else 1                              # the axis the line runs along
        if abs(abs(a) - (0.0 if axis == 0 else math.pi / 2)) > math.radians(20):
            return None
        z, sig = np.array(r["z"], float), np.array(r["sig"], float)
        z[axis], sig[axis] = float(self.ekf.x[axis]), 5.0
        return dict(r, z=z, sig=sig)

    def _range_seen(self, xy, t, lxy, **kw):
        """_range_update; afterwards the filter is no surer of the position than the map was drawn with (ekf.uncertainty.map_floor): the map is our own
        drawing, and scan after scan that fits it is one witness, not many."""
        e = self.ekf
        if not (self.cfg["ekf"].get("uncertainty") or {}).get("map_floor") or self.grid is None or not e.initialised or hasattr(e, "members") or not len(xy):
            return self._range_update(xy, t, lxy, **kw)
        before, g, n = [float(e.P[i, i]) for i in (0, 1)], self.grid, self.grid.scans
        now = 0.5 * float(np.trace(self.pose_error.cov(e)))
        self._range_update(xy, t, lxy, **kw)
        near = xy[np.hypot(xy[:, 0], xy[:, 1]) <= float(self.cfg["slam"]["max_match_range_m"])]
        floor = self.drawn_with.var(g, e.x, near, now)
        for i in (0, 1):
            e.P[i, i] = max(float(e.P[i, i]), min(before[i], floor))
        if self.grid.scans != n and len(near):
            self.drawn_with.drawn(self.grid, e.x, near, 0.5 * float(np.trace(self.pose_error.cov(e))))

    def _range_update(self, scan_xy, t, lxy, match_every=None, min_points=None):
        """One range scan (robot frame points; lxy = sensor position on the robot) into SLAM (landmarks, scan match, keyframes, loop
        closure) and the occupancy grid. The LiDAR scan or, with the LiDAR off, the depth camera's pseudo-scan (self.range_src)."""
        if self.grid is None or not self.ekf.initialised:
            return
        draw = self.keep.scan(t, scan_xy)                    # False: the position is lost, or the scan does not fit the map (map_keep.py)
        if self.motors_dead or self.keep.lost is not None:
            return
        sc = self.cfg["slam"]
        scan = LidarScan(t, scan_xy)
        self._scan_n += 1
        every = max(int(match_every if match_every is not None else sc["match_every_scans"]), 1)
        if self.slam is not None:
            if sc["landmarks"] and self.ekf.pos_std < 0.8:                    # (a) rocks / poles as landmarks
                self._landmark_update(scan.xy)
            walls = walls_allowed(self.cfg)                            # a match fits whatever is in view, mostly walls: competition.no_walls = no match, no loop
            if walls and self._scan_n % every == 0 and self.ekf.pos_std < 1.0:   # (b) scan-to-map match
                sp = max(self.ekf.pos_std / math.sqrt(2), 0.03)
                sy = math.sqrt(max(self.ekf.P[2, 2], 1e-4))
                r = self.slam.match_scan(t, self.ekf.x, sp, sy, scan.xy, self.grid, lxy, min_points=min_points)
                self.slam_last = dict(self.slam.last)
                if r is not None and self.mission.zone.active:
                    r = self._drop_along_wall(r, scan.xy)
                    r = self._plausible_match(r, t) if r is not None else None
                if r is not None:
                    pre = self.ekf.x.copy()
                    if self.ekf.update_pose(r["z"], r["sig"]):
                        self._set_track("slam", r["z"])
                        self.pose_error.pulled(self.ekf.x - pre)
                        if self.slam.stats["accepted"] % 5 == 0:
                            self.slam.add_prior_now(r["z"], r["sig"], pre)
                    else:
                        self._event_once("slamgate", "scan match disagrees with the filter (gated out)", "DEBUG", "slam", 3.0)
            if draw and self.slam.maybe_keyframe(t, self.ekf.x, scan.xy, lxy, min_points=min_points):  # (c) keyframes, loops, optimisation
                self._kf_since_opt += 1
                # zone mission: tags and walls are absolute; a look-alike corner of a small arena (score 0.6) moved the pose 0.45 m
                loop = self.slam.find_loop() if walls and not self.mission.zone.active else None
                if loop is not None:
                    self.ekf.apply_correction(loop["T"], loop["sigma"])
                    self._event(f"LOOP CLOSURE keyframe {loop['k']} <-> {loop['j']}, score {loop['score']:.2f}", "INFO", "slam",
                                dx=float(loop["T"][0]), dy=float(loop["T"][1]), dyaw_deg=math.degrees(loop["T"][2]))
                    if sc["rebuild_after_loop"]:
                        self.slam.rebuild_async(self._fresh_grid)
                elif self._kf_since_opt >= sc["optimise_every_kf"]:
                    self._kf_since_opt = 0
                    T = self.slam.optimize_all()
                    if T is not None and self.mission.zone.active and math.hypot(T[0], T[1]) > 2.0 * self.pose_error.std(self.ekf):
                        T = None                                            # further than the pose can be wrong
                    if T is not None and (abs(T[0]) > 0.01 or abs(T[1]) > 0.01 or abs(T[2]) > 0.01):
                        self.ekf.apply_correction(T, 0.01)
                        self._event(f"pose graph optimised: correction ({T[0]:+.3f}, {T[1]:+.3f}, {math.degrees(T[2]):+.2f} deg)", "DEBUG", "slam")
            g2 = self.slam.take_rebuilt()
            if g2 is not None:
                g2.prior, g2.blind, g2.prior_version = self.grid.prior, self.grid.blind, self.grid.prior_version
                self.grid = g2
            self._toc("slam")
        # map only with a good pose and not while spinning fast (smeared, wrong-heading scans are what makes the map drift)
        lc = self.cfg["lidar"]
        wz = self.motion.wz if (self.f["imu"] and self.motion.valid) else self.w_prev
        if draw and (self.ekf.pos_std <= lc.get("map_max_std_m", 1e9) or self.keep.adrift) and abs(wz) <= lc.get("map_max_wz_rad_s", 1e9):
            self.grid.integrate(Pose2D(*self.ekf.x), scan.xy, **self.keep.draw_args())
        else:
            self.slam_last["map_skipped"] = self.slam_last.get("map_skipped", 0) + 1
        self._toc("map")

    def _landmark_update(self, xy):
        circles = detect_circles(xy)
        if not circles:
            return
        sc = self.cfg["slam"]
        lms = [(m["x"], m["y"], m.get("sigma_m", 0.05)) for m in self.cfg["markers"].values()]
        lms += [(o["x"], o["y"], 0.08) for o in self.obstacles.confirmed() if o["kind"] == "rock"]
        pose = self.ekf.x
        c, s = math.cos(pose[2]), math.sin(pose[2])
        used = 0
        for (cx, cy, r, n) in circles[:8]:
            wx, wy = pose[0] + c * cx - s * cy, pose[1] + s * cx + c * cy
            best, bd = None, 1e9
            for lm in lms:
                d = math.hypot(lm[0] - wx, lm[1] - wy)
                if d < bd:
                    best, bd = lm, d
            if best is not None and bd < sc["landmark_gate_m"]:
                if self.ekf.update_landmark((best[0], best[1]), (cx, cy), math.hypot(sc["landmark_sigma_m"], best[2])):
                    used += 1
        self.slam_last["landmarks"] = used

    # ------------------------------------------------------------------ depth / yolo
    def _depth(self, frame, t):
        was = self.guard.state[0]
        bad = self.guard.picture(self.depth, frame.depth, self.tagdepth.now(t) if self.tagdepth is not None else None, t, self.hist.pose_at(frame.depth.t),
                                 self.fuse.src["front"].level_way if self.fuse is not None else None)
        if self.guard.doubt:
            self._event_once("depth_doubt", "depth camera: " + self.guard.doubt, "WARN", "depth", 30.0)
        if self.guard.z_note:
            self._event_once("depth_z", self.guard.z_note, "WARN", "depth", 60.0)
        if bad:                                        # nobody may use it: not the safety corridor, not the map, not the position from the walls
            self.last_depth, self._depth_t = frame.depth, t
            self.safety.no_forward = "" if self.guard.wrong else bad                   # not sure yet: do not drive on. Sure: _depth_stale() holds the rover (LiDAR on: it drives with that)
            if self.guard.wrong:
                self._event_once("depth_lie", bad, "ERROR", "safety", 30.0)
            return
        res = self.depth.process(frame.depth, t)
        self.last_depth = frame.depth
        self._depth_t = t
        kind, why = self.guard.depth(frame.depth.depth, self.hist.pose_at(t), t)
        self.safety.no_forward = why if kind == "ahead" else ""
        if kind and kind != was:
            self._event_once("depth_lie", why, "ERROR" if kind == "hold" else "WARN", "safety", 5.0)
        elif was and not kind:
            self._event("depth camera: the picture is good again", "INFO", "safety")
        dc = self.cfg["depth"]
        if dc["use_for_safety"]:
            self.safety.set_extra("depth", t, res.obstacles)
            if self.near_mem is not None:
                self.near_mem.mount = None if res.floor_fit is None else (res.floor_fit["z_m"], res.floor_fit["pitch_deg"])
                self.near_mem.update(res.obstacles, frame.depth, self.hist.pose_at(frame.depth.t), t)
                if self.near_mem.blind:
                    self._event_once("depth_blind", "depth camera: the lower image is suddenly empty (something closer than "
                                     f"depth.min_range_m {self.cfg['depth']['min_range_m']:g} m?): stop points in front", "WARN", "depth", 5.0)
                sc = self.safety.scan                       # blind for long and no fresh LiDAR: say why (the stop row stays, the rover stays stopped)
                why = self.blind_watch.update(t, self.near_mem.blind, self.f["lidar"] and sc is not None
                                              and t - sc.t <= float(self.cfg["lidar"]["max_scan_age_s"]))
                if why:
                    self._event(why, "ERROR", "depth")
                    if self.mission.running:
                        self.mission.fault(why, t)
                if len(self.near_mem.blind_new) and dc["use_for_map"] and self.grid is not None and self.ekf.initialised and not self.no_draw:
                    # REGR-F: the stop row is transient; as grid evidence it survives the back-off, so A* does not replan across the unseen corner
                    self.grid.mark_occupied(Pose2D(*self.ekf.x), self.near_mem.blind_new, float(dc.get("blind_grid_logodds", 3.0)))
                    self._event("depth camera: blind stop row written into the map (depth.blind_to_grid)", "INFO", "depth")
            self._rock_depth(res, frame, t)
            res.edges = self._real_edges(res.edges)
            self.safety.set_extra("crater", t, res.craters)
            self.safety.set_extra("edge", t, res.edges)             # platform drop-off (acrylic walls: the LiDAR may not see the edge)
        if not kind:
            self._jam_depth(frame, t)
        if len(res.edges):
            self._event_once("depth_edge", f"depth camera: floor drop-off {float(np.hypot(res.edges[:, 0], res.edges[:, 1]).min()):.2f} m ahead "
                             "(platform edge)", "INFO", "depth", 5.0)
            if dc["use_for_map"] and self.grid is not None and self.ekf.initialised and not self.no_draw:
                self.grid.integrate(Pose2D(*self.ekf.x), res.edges, free=False)
        if self.terrain is not None:
            try:
                self._terrain_depth(frame, t)
            except Exception as e:                                          # noqa: BLE001
                self._terrain_fail("depth", e)
            self._toc("terrain")
        if self.stvl is not None:
            self._stvl_depth(frame, t)
        if self.range_src == "depth":
            # the depth camera IS the range sensor (LiDAR off): its pseudo-scan feeds SLAM and the grid with free space along each ray
            self._depth_scan_n += 1
            sxy = res.scan if len(res.scan) else res.obstacles
            if len(sxy):
                self._wall_update(sxy, t)
                self._range_seen(sxy, t, (float(dc["x_m"]), float(dc["y_m"])), match_every=self.cfg["slam"].get("depth_match_every", 3),
                                 min_points=int(self.cfg["slam"].get("depth_min_points", 15)))
        elif dc["use_for_map"] and self.grid is not None and self.ekf.initialised and len(res.obstacles) and not self.no_draw:
            self.grid.integrate(Pose2D(*self.ekf.x), res.obstacles, free=False)
        if len(res.craters) and self.ekf.initialised and self.ekf.pos_std < 0.6:
            pose = Pose2D(*self.ekf.x)
            new = 0
            for p in res.craters[:: max(1, len(res.craters) // 12)]:
                wx, wy = pose.to_world((float(p[0]), float(p[1])))
                if self.route is not None and self.terrain is not None and self.terrain.use("planner"):
                    break                                     # the floor map finds the holes; this per-picture guess took hillsides for craters
                new += self.obstacles.observe("crater", wx, wy, 0.15, 0.8, t, "depth")
            if new:
                self._event(f"depth camera: {new} new crater cell(s) ahead", "INFO", "depth")
                if self.grid is not None:
                    self._refresh_blind()
        ff = res.floor_fit
        fc = dc.get("floor_fit") or {}                        # a config without the thresholds: no warning (a KeyError here stopped the core)
        if ff is not None and "warn_pitch_deg" in fc and "warn_z_m" in fc and (abs(ff["dpitch_deg"]) > fc["warn_pitch_deg"] or abs(ff["dz_m"]) > fc["warn_z_m"]):
            self._event_once("depth_mount", f"depth camera: the floor fits a mount {ff['pitch_deg']:+.1f} deg / {ff['z_m']:.2f} m but the config says "
                             f"{dc['pitch_deg']:+.1f} deg / {dc['z_m']:.2f} m: using the fitted floor. Set depth.pitch_deg / z_m (self-test "
                             "'Depth camera floor calibration') to make it permanent", "WARN", "depth", 60.0)
        if ff is not None and self.vo is not None and str(self.cfg["camera"].get("source")) == "realsense":
            # colour and depth are ONE camera: measuring speed needs its real height and angle (2026-12-22: 0.37 m / -10 deg set, 0.60 m / -5.6 deg real)
            cc = self.cfg["camera"]
            off = abs(ff["z_m"] - cc["z_m"]) > 0.03 or abs(ff["pitch_deg"] - cc["pitch_deg"]) > 2.0
            self.vo.mount = (ff["z_m"], ff["pitch_deg"]) if off else None
            if off:
                self._event_once("cam_mount", f"camera: set to {cc['z_m']:.2f} m / {cc['pitch_deg']:+.1f} deg, the floor says {ff['z_m']:.2f} m / {ff['pitch_deg']:+.1f} deg: "
                                 "visual odometry uses the measured one. Set camera.z_m / pitch_deg", "WARN", "vision", 60.0)
        self.depth_stats = dict(min_range=res.min_range, valid=round(res.valid_frac, 2), obstacles=len(res.obstacles), craters=len(res.craters), edges=len(res.edges), fit=ff,
                                floor=res.floor_residual)
        if self.map3d is not None:
            self._map3d_depth(res, frame, t)
            self._toc("map3d")

    # ------------------------------------------------------------------ floor map (terrain/: elevation map -> classes -> planner / safety / speed)
    def _terrain_fail(self, what, e):
        """Any exception in the terrain stack: logged once, the stack is switched off, the rover goes on (it must never fault the core)."""
        old, self.terrain, self.terrain_off = self.terrain, None, f"{what}: {e!r}"
        if old is not None:
            old.close()
        self.terrain_stats = dict(enabled=False, off=self.terrain_off)
        try:
            if self.grid is not None:
                self.grid.set_terrain(None)
            self._soft_tr = None
            self._push_soft()
            self.safety.extra.pop("terrain", None)
            self.safety.set_ground_speed(0.0, None, None)
        except Exception:                                                   # noqa: BLE001
            pass
        self._event(f"terrain map switched off ({what} failed: {e!r}); the rover goes on without it", "ERROR", "depth")

    def _terrain_depth(self, frame, t):
        tr = self.terrain
        if 0.0 <= t - self._tr_step_t < 0.9 / float(self.cfg["terrain"].get("max_hz", 8.0)):       # more pictures do not make the map better, they starve the control loop
            return
        self._tr_step_t = t
        pts = tr.step(frame.depth, frame, self, t)
        self.safety.set_extra("terrain", t, pts if tr.use("safety") else np.zeros((0, 2)))
        g = self.grid
        if g is not None:
            if tr.use("planner"):
                g.set_terrain(tr.planner_mask(g))
                if (self.cfg["terrain"].get("route") or {}).get("enabled", False):
                    g.clear_mask(tr.drivable_mask(g), float(self.cfg["terrain"].get("slope_clear_logodds", -0.4)))
                    keep = [i for i in self.obstacles.items if not (i["kind"] == "crater" and i["src"] == "depth")]     # holes come from the floor map
                    if len(keep) != len(self.obstacles.items):
                        self.obstacles.items = keep
                        self._refresh_blind()
                elif self.cfg["terrain"].get("clear_slope_walls", False):
                    n = g.clear_mask(tr.walkable_mask(g), float(self.cfg["terrain"].get("slope_clear_logodds", -0.4)))
                    self.terrain_cleared = getattr(self, "terrain_cleared", 0) + n
                self._terrain_soft(t)
            else:
                g.set_terrain(None)
                if self._soft_tr is not None:
                    self._soft_tr = None
                    self._push_soft()
        self.terrain_stats = tr.status()
        if self.route is not None:
            self.terrain_stats["route"] = self.route.status()

    def _terrain_soft(self, t):
        """ROUGH / HARSH and remembered-only impassable ground as a soft planner cost; a new grid (map redrawn) gets it again, otherwise only when
        the classes or the map changed."""
        tr, g = self.terrain, self.grid
        if not hasattr(g, "set_soft"):
            return
        key = (tr.cls_rev, tr.emap.rev)
        if g is self._tr_grid and key == self._tr_key:
            return
        self._tr_grid, self._tr_key = g, key
        layer = tr.soft_layer(g)
        self._soft_tr = None if layer is None else (layer, float(tr.tc["planner"]["gain"]))
        self._push_soft()

    def _push_soft(self):
        """The grid's ONE soft layer = the cell-wise maximum of the 3D map's and the terrain's (cost = 1 + gain * soft: each keeps its own gain)."""
        g = self.grid
        if g is None or not hasattr(g, "set_soft"):
            return
        a, b = self._soft_m3, self._soft_tr
        if a is None or b is None:
            lay, gain = a if a is not None else (b if b is not None else (None, 0.0))
        else:
            gain = max(float(a[1]), float(b[1]))
            lay = np.maximum(np.asarray(a[0], np.float32) * np.float32(a[1]), np.asarray(b[0], np.float32) * np.float32(b[1])) / np.float32(max(gain, 1e-9))
        g.set_soft(lay, gain)

    def _terrain_trusted_pose(self):
        return self.terrain is not None and self.terrain.trusted(self)

    def _terrain_anchor(self, pre):
        """A tag / wall / start fix was accepted: the floor map's cells measured since the previous fix move by the correction (pre = the pose
        before it). Nothing is wiped. Never raises."""
        tr = self.terrain
        if tr is None or not self.ekf.initialised:
            return
        try:
            far = float(((self.cfg.get("terrain") or {}).get("anchor") or {}).get("max_jump_m", 1.0))
            if self.route is not None and (pre is None or math.hypot(self.ekf.x[0] - pre[0], self.ekf.x[1] - pre[1]) > far):
                self.route.trail = []                        # in the old place: route.solve would open the moved craters under it
            if pre is None:
                if self.lanes is not None:
                    self.lanes.pending = []                  # nobody knows where that was
                tr.restart()
            else:
                tr.anchor(tuple(float(v) for v in pre[:3]), tuple(float(v) for v in self.ekf.x[:3]), self)
        except Exception as e:                                              # noqa: BLE001
            self._terrain_fail("anchor", e)

    def _position_sure(self, t):
        """High confidence in where the floor map lies under the rover: small error claimed AND a tag confirmed the position lately."""
        c = self.cfg["safety"].get("reverse_sure") or {}
        if not self.ekf.initialised or self.ekf.pos_std > float(c.get("std_m", 0.15)):
            return False
        fixes = (f[0] for f in reversed(self.tag_fixes) if len(f) <= 6 or f[6])       # refused ones do not count
        return t - next(fixes, -math.inf) <= float(c.get("tag_age_s", 30.0))

    def _behind_good(self, pose):
        """For reverse_leg.py: a function (metres) -> the floor map measured that much ground behind the tail as good, or None when it may not steer."""
        tr = self.terrain
        if tr is None or pose is None or not (tr.use("safety") and tr.trusted(self)):
            return None
        rb = self.cfg["robot"]
        p = (float(pose.x), float(pose.y), float(pose.yaw))
        short = float(self.cfg["safety"]["reverse_max_seen_m"])                      # farther than this the safety layer lets through only when sure
        sf = self.safety      # it counts the whole reverse run (back_m): when what is left of it no longer covers the rest, the leg is given up
        return lambda dist: (dist <= sf.reverse_limit(False) - sf.back_m and (dist <= short or self._position_sure(self.t_prev or 0.0))
                             and tr.free_behind(p, float(rb["length_m"]), float(rb["width_m"]), float(dist)))

    def _terrain_use(self, t):
        """Every tick: the speed cap from the ground class under and ahead of the rover (terrain.use.speed)."""
        tr = self.terrain
        try:
            tr.poll(t)                                                      # ground classes finished in the worker process
            rb = self.cfg["robot"]
            if t - getattr(self, "_rear_t0", -1.0) >= 0.1 or t < getattr(self, "_rear_t0", -1.0):      # 1.4 ms: ten times a second, the answer holds in between
                self._rear_t0 = t
                self._rear_free = bool(tr.use("safety") and tr.trusted(self) and tr.free_behind(
                    tuple(float(v) for v in self.ekf.x[:3]), float(rb["length_m"]), float(rb["width_m"]), 0.35))
            self.safety.rear_seen = self._rear_free
            self.safety.rear_sure = self._position_sure(t)
            lane = self.lanes.mask(tr.emap) if self.lanes is not None and self.lanes.c["speed"] else None
            if tr.use("speed") and tr.trusted(self):
                if t - self._tr_use_t >= 0.1:
                    self._tr_use_t = t
                    self._tr_cap = tr.ground_speed(tuple(float(v) for v in self.ekf.x[:3]), float(rb["length_m"]), float(rb["v_max_mps"]), lane)
                fwd, back = getattr(self, "_tr_cap", (None, None))
                self.safety.set_ground_speed(t, fwd, back)
            else:
                self.safety.set_ground_speed(t, None, None)
        except Exception as e:                                              # noqa: BLE001
            self._terrain_fail("use", e)

    # ------------------------------------------------------------------ persistent 3D map (map3d.py, docs/PLAN_MAP3D.md)
    def _map3d_fail(self, what, e):
        """Any exception in the 3D map: logged once, the map is switched off, the rover goes on (the map must never fault the core)."""
        self.map3d, self.map3d_off = None, f"{what}: {e!r}"
        if self.depth is not None:
            self.depth.want_points = False
        try:
            self._soft_m3 = None
            self._push_soft()
            if hasattr(self.safety, "set_slow"):
                self.safety.set_slow(0.0, None, 0.0)
            self.safety.extra.pop("map3d", None)
        except Exception:                                                   # noqa: BLE001
            pass
        self._event(f"3D map switched off ({what} failed: {e!r}); the rover goes on without it", "ERROR", "depth")

    def _map3d_trusted(self):
        """The position is known well enough to write into / read from the map: found from the tags in a zone mission, else an initialised filter,
        and its std is within map3d.use_max_std_m."""
        if not self.ekf.initialised or (self.mission.zone.active and not self.pose_found):
            return False
        return float(self.ekf.pos_std) <= float(self.cfg["map3d"]["use_max_std_m"])

    def _m3_dist(self, odo):
        """Path length of the odometry frame so far (it never goes down)."""
        if self._m3_last_odo is not None:
            self._m3_dist_total += math.hypot(odo[0] - self._m3_last_odo[0], odo[1] - self._m3_last_odo[1])
        self._m3_last_odo = (odo[0], odo[1])
        return self._m3_dist_total

    def _map3d_depth(self, res, frame, t):
        m = self.map3d
        if res.points is None:
            return
        try:
            if not self._map3d_trusted():
                m.note_dropped()
                return
            from .terrain.runtime import _compose_inv
            cap = frame.depth.t
            odo = self.hist.pose_at(cap)
            world = _compose_inv(tuple(float(v) for v in self.ekf.x[:3]), self.hist.delta(cap))
            m.add_points(res.points, odo, world, float(self.ekf.pos_std), self._m3_dist(odo), cap)
            self._map3d_planner(t)
        except Exception as e:                                              # noqa: BLE001
            self._map3d_fail("depth", e)

    def _map3d_anchor(self):
        """A tag / wall / start fix was accepted: tell the 3D map the corrected pose (it moves its open tiles and stores them)."""
        m = self.map3d
        if m is None:
            return
        try:
            if not self._map3d_trusted():
                return
            odo = self.hist.pose_at(float("inf"))
            m.anchor(odo, tuple(float(v) for v in self.ekf.x[:3]), float(self.ekf.pos_std), self._m3_dist(odo), self.t_prev or 0.0)
        except Exception as e:                                              # noqa: BLE001
            self._map3d_fail("anchor", e)

    def _map3d_planner(self, t):
        """Soft cost layer for the planner (OccupancyGrid.set_soft, only when the grid has it): a new grid (map redrawn) gets it again; otherwise at
        most map3d.planner.hz when the map changed."""
        pc, g = self.cfg["map3d"]["planner"], self.grid
        if g is None or not pc.get("enabled", True) or not hasattr(g, "set_soft"):
            return
        key = self.map3d.rev
        if g is self._m3_grid and (key == self._m3_key or t - self._m3_t < 1.0 / max(1e-3, float(pc["hz"]))):
            return
        self._m3_grid, self._m3_key, self._m3_t = g, key, t
        lay = self.map3d.cost_layer(g)
        self._soft_m3 = None if lay is None else (lay, float(pc["gain"]))
        self._push_soft()

    def _map3d_use(self, t):
        """Every tick: the speed cap for remembered obstacles of earlier runs (and, if safety.stop, stop points of this run)."""
        m = self.map3d
        try:
            sc = self.cfg["map3d"]["safety"]
            if t - self._m3_use_t >= 0.1:
                self._m3_use_t = t
                ok = self._map3d_trusted()
                pose = tuple(float(v) for v in self.ekf.x[:3])
                self._m3_slow = m.slow_points(pose) if (ok and sc.get("slow", True)) else np.zeros((0, 2))
                self._m3_stop = m.stop_points(pose) if (ok and sc.get("stop", False)) else np.zeros((0, 2))
            if hasattr(self.safety, "set_slow"):
                self.safety.set_slow(t, self._m3_slow, float(sc["slow_mps"]) if len(self._m3_slow) else 0.0)
            if sc.get("stop", False):
                self.safety.set_extra("map3d", t, self._m3_stop)
            m.challenge(t, self.safety.info)
        except Exception as e:                                              # noqa: BLE001
            self._map3d_fail("use", e)

    def _stvl_depth(self, frame, t):
        """Depth frame -> voxel layer (marks + frustum clearing), then the height-band cells into the occupancy grid's planner layer. Never raises
        (a failure here is logged and the rover keeps the other sensors)."""
        if not self.ekf.initialised or self.hist is None:
            return
        try:
            fr = frame.depth
            if self.terrain is not None and self.terrain.last.get("att") == "none":
                return                                       # no attitude that can be believed (terrain/attitude.py)
            cloud = self.terrain.last_cloud if (self.terrain is not None and self.terrain.last_cloud is not None) else None
            if cloud is None:
                from .terrain.cloud import cloud_for_frame
                cloud, _ = cloud_for_frame(fr, self.cfg, frame, self)
            from .terrain.runtime import _compose_inv
            from .terrain.cloud import no_return_endpoints
            pose_cap = _compose_inv(tuple(float(v) for v in self.ekf.x[:3]), self.hist.delta(fr.t))
            cl = self.stvl.c["clear"]
            free = None                                  # no-return pixels: free space up to max_range (same attitude as the cloud)
            if cl.get("enabled", True):
                free = no_return_endpoints(fr, self.cfg["depth"], cloud.att[0], cloud.att[1], float(self.stvl.c["max_range_m"]),
                                           int(cl.get("free_stride", 8)))
            self.stvl.update_depth(cloud, pose_cap, t, free=free)
            if self.grid is not None and self.stvl.c.get("planner", True):
                self.grid.set_stvl(self.stvl.layer_mask(self.grid))
            self._toc("stvl")
        except Exception as e:                                        # noqa: BLE001
            self._event_once("stvl_fail", f"stvl (depth) failed: {e!r}", "WARN", "depth", 30.0)

    def _sensor_watch(self, t, raw):
        """Explorer mode: which range sensors work now (explorer.SensorWatch). Slows the command down when the LiDAR is alone; its hold goes to the
        safety supervisor. It never adds motion."""
        s = self.sensors
        changed = s.update(t, getattr(self, "_depth_t", None), None if self.safety.scan is None else self.safety.scan.t)
        if changed or not self._sensors_told:
            blind = " A 2D LiDAR cannot see craters, slopes or rocks lower than its beam: slow, and only with somebody at the stop button" if s.mode == LIDAR_ONLY else ""
            self._event(f"explorer sensors: {s.mode} (set up: {s.setup}).{blind}", "INFO" if s.mode == s.setup and not blind else "WARN", "nav")
            self._sensors_told = True
        v, w = s.cap(raw.v, raw.w)
        return raw if (v, w) == (raw.v, raw.w) else dataclasses.replace(raw, v=v, w=w)

    def _depth_stale(self, t):
        """'' or why the rover must hold: the depth camera is the ONLY range sensor (depth.required auto = depth on and used for safety,
        LiDAR feature off) and its last frame is older than depth.stale_s. Found on the rover (RealSense, LiDAR off): a dropped
        RealSense just made the safety corridor ignore its old points, so the rover would have driven blind. Like a stale LiDAR."""
        dc = self.cfg["depth"]
        req = dc.get("required", "auto")
        if self.depth is None or req is False or str(req).lower() in ("false", "no", "off"):
            return ""
        if str(req).lower() == "auto" and (not dc.get("use_for_safety", True) or self.f["lidar"]):
            return ""
        if self.guard.state[0] == "hold":
            return self.guard.state[1]
        last = getattr(self, "_depth_t", None)
        if last is None:
            last = getattr(self, "_depth_wait0", None)
            if last is None:
                self._depth_wait0 = last = t                  # give the first frame time to arrive
        age = t - last
        if age <= float(dc.get("stale_s", 1.0)):
            return ""
        self._event_once("depth_stale", f"depth camera stale ({age:.1f} s): it is the only obstacle sensor (LiDAR off), holding the rover",
                         "WARN", "safety", 10.0)
        return f"depth camera stale ({age:.1f} s)"

    def _yolo_poll(self, t):
        """Finished detections of every model (each on its own thread): moved from the capture time to now with the odometry history (like
        tag sightings), into the ObstacleMap, the safety corridor (own key per model) and the 'what do I see' list of the narrative."""
        yc = self.cfg["yolo"]
        refresh = False
        while True:
            p = self.yolo.poll()
            if p is None:
                break
            delta = self.hist.delta(p["t"])                        # robot motion since the frame was captured
            pose = tuple(float(v) for v in self.ekf.x) if self.ekf.initialised else p["pose"]
            if self.ekf.initialised and p.get("disc"):
                # people / things OUTSIDE the arena (spectators behind the walls): the camera sees over any wall. Not obstacles.
                now_xy = np.array([to_now((d["x"], d["y"]), delta) for d in p["disc"]], float).reshape(-1, 2)
                keep = self.edge.inside_robot(now_xy, pose, self.ekf.pos_std)
                ppl = {str(x).lower() for x in (self.cfg.get("arena_edge") or {}).get("people_labels", ["person"])}
                band = float((self.cfg.get("arena_edge") or {}).get("people_band_m", 1.0))
                isp = np.array([str(d.get("label", "")).lower() in ppl for d in p["disc"]], bool)
                if isp.any() and band > 0:
                    keep &= ~isp | self.edge.inside_robot(now_xy, pose, self.ekf.pos_std, band=band)
                hall = [(i, d["hall"]) for i, d in enumerate(p["disc"]) if d.get("hall") is not None]
                if hall:                                           # a person whose feet are on the HALL floor beyond the walls: a spectator
                    hxy = np.array([to_now(h, delta) for _, h in hall], float).reshape(-1, 2)
                    for (i, _), ok in zip(hall, self.edge.inside_robot(hxy, pose, self.ekf.pos_std)):
                        keep[i] &= bool(ok)
                if not keep.all():
                    out = [d for d, k in zip(p["disc"], keep) if not k]
                    self.edge_stats["yolo_out"] += len(out)
                    self._event_once("yolo_out", f"ignored {len(out)} detection(s) outside the arena "
                                     f"({', '.join(sorted({d.get('label') or d['kind'] for d in out}))})", "INFO", "yolo", 10.0)
                    p = dict(p, disc=[d for d, k in zip(p["disc"], keep) if k])
            new = self.yolo.integrate(p, self.cam.hfov, pose=pose, delta=delta)
            for kind, x, y, label in new:
                self._event(f"new {label if label not in ('', kind) else kind} ({kind}) candidate at ({x:.2f}, {y:.2f})", "INFO", "yolo")
            moved = [dict(d, x=q[0], y=q[1]) for d in p["disc"] for q in [to_now((d["x"], d["y"]), delta)]]
            keep = [d for d in moved if d["conf"] >= d.get("conf_min", yc["conf"]) and (d["kind"] != "crater" or yc["avoid_craters"])]
            keep = self.yolo_mem.update(p["model"], keep, pose, t)       # + what left the image under the camera's blind zone (stop_memory.py)
            self.safety.set_extra("yolo:" + p["model"], t, self.yolo.footprint_points(keep))
            seen = [dict(s, x=q[0], y=q[1], model=p["model"], t=t) for s in p.get("seen", []) for q in [to_now((s["x"], s["y"]), delta)]]
            self.seen_objects = [o for o in self.seen_objects if o["model"] != p["model"]] + seen
            for o in seen:
                if o["conf"] >= 0.5:
                    self._event_once(f"yseen:{o['label']}", f"camera sees: {o['label']} {math.hypot(o['x'], o['y']):.1f} m away, "
                                     f"{abs(math.degrees(math.atan2(o['y'], o['x']))):.0f} deg {'left' if o['y'] >= 0 else 'right'}", "INFO", "yolo", 10.0)
            refresh = refresh or bool(new)
        self.obstacles.prune_dynamic(t, float(yc.get("dynamic_ttl_s", 6.0)))
        self.seen_objects = [o for o in self.seen_objects if t - o["t"] < 2.0]
        if refresh and self.grid is not None:
            self._refresh_blind()

    # ------------------------------------------------------------------ breadcrumbs
    def _crumb(self):
        x, y = float(self.ekf.x[0]), float(self.ekf.x[1])
        if not self.crumbs or math.hypot(x - self.crumbs[-1][0], y - self.crumbs[-1][1]) >= 0.2:
            self.crumbs.append((x, y))
            if len(self.crumbs) > 600:
                del self.crumbs[:100]
                self._crumb_base += 100

    def _retrace_path(self, target):
        sg = self.sightings.get(target)
        if sg is None or not self.crumbs:
            return None
        i = max(sg["crumb_seq"] - self._crumb_base - 1, 0)
        if i >= len(self.crumbs):
            return None
        path = self.crumbs[i:][::-1] + [(float(sg["pose"][0]), float(sg["pose"][1]))]
        out = [path[0]]
        for p in path[1:]:
            if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= 0.15:
                out.append(p)
        L = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(out[:-1], out[1:]))
        return out if (len(out) >= 2 and L > 0.4) else None

    # ------------------------------------------------------------------ main step
    def _sanitize(self, frame):
        """Inputs the core must never see (tools/fuzz_core.py): a NaN IMU yaw reached the spin guard (turned = NaN, so the 720 deg cap
        test 'turned > cap' was always False) and the pose filter. Non-finite / absurd values are treated as MISSING, never used."""
        fin = math.isfinite
        bad = []
        if not (isinstance(frame.t, (int, float)) and fin(frame.t)):
            frame.t = self.t_prev if self.t_prev is not None else 0.0
            bad.append("time stamp")
        if frame.imu_yaw is not None and not fin(frame.imu_yaw):
            frame.imu_yaw, frame.imu_ok = None, False
            bad.append("imu yaw")
        def ok_imu(s):
            return s is not None and all(fin(x) for v in (s.q, s.gyro, s.acc, s.lin) if v is not None for x in v)
        if frame.imu is not None and not ok_imu(frame.imu):
            frame.imu = None
            bad.append("imu sample")
        if frame.imu_batch:
            nb = [s for s in frame.imu_batch if ok_imu(s)]
            if len(nb) != len(frame.imu_batch):
                bad.append("imu batch")
            frame.imu_batch = nb
        lim = 1e7                                                        # rad of wheel angle: ~4000 km of driving; beyond = garbage
        for name in ("wheel_pos", "wheels"):
            v = getattr(frame, name)
            if v is not None and not all(fin(x) and abs(x) < lim for x in v):
                setattr(frame, name, None)
                bad.append(name)
        if frame.lidar is not None:
            xy = frame.lidar.xy
            if xy is None or getattr(xy, "ndim", 0) != 2 or (len(xy) and xy.shape[1] != 2):
                frame.lidar, frame.lidar_new = None, False
                bad.append("lidar shape")
            elif len(xy):
                m = np.isfinite(xy).all(axis=1) & (np.abs(xy) < 100.0).all(axis=1)
                if not m.all():
                    frame.lidar = dataclasses.replace(frame.lidar, xy=xy[m], frac=None if frame.lidar.frac is None or len(frame.lidar.frac) != len(xy)
                                                      else frame.lidar.frac[m])
                    bad.append(f"{int((~m).sum())} lidar points")
        if frame.image is not None and (getattr(frame.image, "ndim", 0) not in (2, 3) or min(frame.image.shape[:2]) < 16):
            frame.image, frame.image_new = None, False
            bad.append("image shape")
        if bad:
            self._event_once("badinput:" + bad[0][:12], "sensor input ignored (not finite / impossible): " + ", ".join(bad), "WARN", "core", 5.0)
        return frame

    def ext_cmd(self, v, w, t=None):
        """Explorer mode: store the outside planner's (Nav2) velocity for the navigator. Called by brain_node (nav:=explorer) with
        app.lock held. Returns False (and stores nothing) when explorer mode is off. t defaults to the last control time."""
        if self.ext is None:
            return False
        now = (self.t_prev or 0.0) if t is None else float(t)
        self.ext.set_cmd(v, w, now)
        return True

    def step(self, frame: SensorFrame) -> DriveCommand:
        try:
            frame = self._sanitize(frame)
        except Exception as e:                       # the check itself must never stop the loop
            self._event_once("sanitize", f"input check failed: {e!r}", "ERROR", "core", 5.0)
        t = frame.t
        dt = clamp(t - self.t_prev, 1e-3, 0.5) if self.t_prev is not None else 0.05
        self.t_prev = t
        self.timeline.now = t
        self.fps_n += 1
        if time.time() - self.fps_t > 2.0:
            self.fps, self.fps_n, self.fps_t = self.fps_n / (time.time() - self.fps_t), 0, time.time()
        try:
            cmd = self._step(frame, t, dt)
        except Exception as e:                       # any bug must stop the rover, not freeze it moving
            import traceback
            self._event(f"core exception: {e!r}", "ERROR", "core", trace=traceback.format_exc()[-800:])
            self.mission.fault(f"core exception: {e!r}", t)
            self.v_prev = self.w_prev = 0.0
            self.safety.v_prev = self.safety.w_prev = 0.0
            cmd = DriveCommand(reason="exception")
            self.status["error"] = repr(e)
        return cmd

    def _watch(self, frame, t):
        """Heartbeats of the background workers (adapter beats + the vision worker). A critical worker silent for too long holds the
        rover at zero (via safety.hold) and faults the mission; a stalled camera / vision worker just empties the tag list."""
        beats = dict(frame.aux.get("beats") or {})
        if self.vworker is not None and self.vworker.mode == "thread":
            age = self.vworker.heartbeat_age()
            beats["vision"] = age if age is None else age * speed_factor(self.cfg)
        if beats.get("imu") is not None:                       # a stream of frozen or impossible readings is as good as silent
            beats["imu"] = max(beats["imu"], self._noimu_s)
        crit, soft = self.wd.check(beats)
        if crit:
            txt = self.wd.text()
            self._event_once("wd:" + ",".join(crit), txt, "ERROR", "safety", 5.0)
            if self.mission.running:
                self.mission.fault(txt, t, kind="watchdog")
        elif self._wd_fault:
            self._event("watchdog: every critical worker answers again" + ("" if self.mission.recovery.enabled else
                                                                           " (the mission stays in FAULT until Retry / Start)"), "INFO", "safety")
        self.mission.recovery.monitor(t)
        self._wd_fault = self.wd.text()
        if soft:
            self._event_once("wd:soft", "watchdog: " + ", ".join(sorted(soft)) + " stalled: tags are treated as missing until it answers again",
                             "WARN", "vision", 10.0)
            self.obs_all = []

    def _camera_stall(self, t):
        """'Not moving' from the camera alone: driving (|v| > 0.05 m/s) for safety.camera_stall_s while every tag in view keeps its
        range (change < 25 % of what the commanded travel should give) = the rover is pushing a rock / a wall or is dug in.
        Found in Webots: at stage 1 (no LiDAR, no IMU, no encoders) the rover pushed a rock for 2 minutes; a wall bump costs 50 points.
        Faults the mission (zero output); Retry continues. Works at every stage (wheels that spin on a stuck rover fool the encoders)."""
        T = float(self.cfg["safety"].get("camera_stall_s", 3.0) or 0.0)
        if T <= 0.0 or not self.mission.running or abs(self.v_prev) < 0.05:
            self._cs.clear()
            return
        self._cs.append((t, self.v_prev, {o.id: (o.range_m, o.bearing) for o in self.obs_all}))
        while self._cs and t - self._cs[0][0] > T:
            self._cs.popleft()
        if len(self._cs) < 8 or t - self._cs[0][0] < 0.9 * T:
            return
        txt = camera_stall_check(list(self._cs), T)
        if txt and self.mission.zone.active and min((r for e in self._cs for r, _ in e[2].values()), default=0.0) > 3.5 and t - self._cs_far > 2.5 * T:
            self._cs_far = t                                    # a far tag's range jumps by decimetres: it must say so twice in a row
            self._cs.clear()
            return
        if txt:
            self._event(txt, "ERROR", "safety")
            self._cs.clear()
            self.mission.fault(txt, t, kind="stall")

    def _factory_intrinsics(self, intr):
        """A camera that knows its own intrinsics (RealSense: (w, h, fx, fy, cx, cy) in frame.aux["cam_intr"]) replaces the guess from
        camera.hfov_rad (the webcam's field of view: ~19 % range error for the RealSense colour lens). A calibration file wins."""
        if not intr or self.cfg["camera"].get("calibration_file"):
            return
        try:
            w, h, fx, fy, cx, cy = (float(v) for v in intr)
        except (TypeError, ValueError):
            return
        if not all(math.isfinite(v) and v > 0 for v in (w, h, fx, fy, cx, cy)):
            return
        c = self.cam
        if (int(w), int(h)) == (c.width, c.height) and abs(c.fx - fx) < 1e-6 and abs(c.cx - cx) < 1e-6 and abs(c.fy - fy) < 1e-6 and abs(c.cy - cy) < 1e-6:
            return
        m = CameraModel(int(w), int(h), fx, fy, cx, cy)
        m.note = "factory intrinsics (from the camera)"
        old = math.degrees(c.hfov)
        c.copy_from(m)
        self._event_once("camintr", f"camera intrinsics from the device: {int(w)}x{int(h)} fx {fx:.1f} cx {cx:.1f} cy {cy:.1f} "
                         f"(field of view {math.degrees(c.hfov):.1f} deg; camera.hfov_rad gave {old:.1f} deg)", "INFO", "vision", 600.0)

    def _check_image_size(self, img):
        """The camera model must describe the image that really arrives. A different size (driver gave 640x480 instead of
        1280x720) rescales the intrinsics so range / bearing stay right, and says so once."""
        h, w = img.shape[:2]
        if (w, h) != (self.cam.width, self.cam.height):
            old = (self.cam.width, self.cam.height)
            hf = self.cam.hfov
            self.cam.resize_to(w, h, hf)
            self._event_once("camsize", f"camera image is {w}x{h} but the camera model was {old[0]}x{old[1]}: the intrinsics were rescaled "
                             f"(same field of view {math.degrees(hf):.0f} deg). Set camera.width / height to what the camera delivers.",
                             "WARN", "vision", 120.0)

    def refresh_camera(self):
        """camera.hfov_rad / size / calibration changed live (slider, calibration step): rebuild the ONE camera model IN PLACE, so
        the tag detector, ground VO, camera gyro, YOLO projection, coverage map and the dashboard overlay all follow."""
        self.cam.copy_from(CameraModel.from_config(self.cfg, ROOT))

    def live_problems(self):
        """Advisory problems from the live calibration checks (self-detection mask, depth marker): health panel."""
        return list(self.live_warn.values())

    def _mask_depth(self, frame):
        """Self-detection mask (and depth.scale) applied to the depth image once, before every depth user (obstacles, terrain, VIO)."""
        sm = self.selfmask
        if frame.depth is None or not frame.depth_new:
            return frame
        masked = sm is not None and sm.depth is not None and sm.c["enabled"]
        scale = float((self.cfg.get("tagdepth") or {}).get("depth_scale", 1.0) or 1.0)
        if not masked and scale == 1.0:
            return frame
        d = frame.depth.depth
        if masked:
            d = sm.apply_depth(d)
        if scale != 1.0:
            d = d * np.float32(scale)
        return dataclasses.replace(frame, depth=dataclasses.replace(frame.depth, depth=d))

    def _step(self, frame, t, dt):
        f = self.f
        frame = self._mask_depth(frame)
        T0 = time.perf_counter()
        self._acc = {}
        self._tic()
        self._ai_t = t
        self.manual_now = bool(frame.manual)
        if self.start_fix is not None and not self.mission.running and not self._fix_idle:
            self._fix_idle, self.start_fix = True, StartFix(self.cfg["markers"], self.cfg)      # stopped while looking for the start: go on collecting (from here:
        if self._fix_idle and self.start_fix is not None:                             # the rover may be carried now). The filter cannot take the first tag
            self._idle_start_fix(t)                                                   # itself: it caps the heading error at 36 deg and refuses a rover facing back
        self._watch(frame, t)
        self._camera_stall(t)
        if frame.aux.get("ch5") is not None:
            self._ch5 = frame.aux["ch5"]
        lie = bool(f["imu"] and self.guard.imu_frozen(frame.imu, abs(self.v_prev) > 0.05 or abs(self.w_prev) > 0.1, dt))
        if lie != self._imu_lie:
            self._imu_lie = lie
            self._event("IMU: " + ("the same reading over and over while the rover drives: frozen, not used" if lie else "readings change again: used"), "ERROR" if lie else "WARN", "imu")
        if lie:
            frame = dataclasses.replace(frame, imu=None, imu_yaw=None, imu_ok=False, imu_batch=None)
        if f["imu"]:
            n = self.imu.lost
            self.imu.update_frame(frame, self.odo.dth / self.health.skid if self._enc_good and self.guard.enc_k == 1.0 else None)      # (wheels of the step before)
            if self.imu.lost != n:
                if self.ekf.initialised:
                    self.ekf.P[2, 2] += self.imu.lost_std ** 2        # (the next tag may correct the heading by more)
                self._event_once("imu_step", f"IMU: the heading jumped {self.imu.lost_deg:+.0f} deg in one reading, faster than the rover can turn: jump left out. Is the board loose?", "WARN", "imu", 5.0)
            if self.imu.offset is None and self.imu.raw is not None and self.ekf.initialised and self.start_fix is None and self.cfg["world"]["use_start_pose"]:
                self.imu.zero_world(self.ekf.x[2], weight=1.0, t=t)
                self._event(f"IMU heading zeroed to the start heading ({math.degrees(self.ekf.x[2]):.0f} deg); re-zeroed at every tag sighting",
                            "INFO", "imu")
        if self.terrain is not None:                          # attitude samples of every tick: a depth picture gets the one of its own moment
            try:
                self.terrain.att.observe(frame, self if f["imu"] else None)
            except Exception as e:                            # noqa: BLE001
                self._terrain_fail("attitude", e)
        self._toc("imu")
        if self.vio is not None:
            self._vio_step(frame, t)
        if self.ekf.initialised:
            jm = self.odow.pose_jump(t, self.ekf.x)
            if self.pose_found and jm > float(self.cfg["odometry"].get("jump_m", 0.5)):      # the first fix of a run is a normal correction of the start pose
                self.odow.note_jump(t, jm)
                self.live_warn["pose_jump"] = f"the position jumped {jm:.2f} m in one step (tag fix or map match): check the markers and the start pose"
                self._jump_t = t
                self._event(f"pose jump {jm:.2f} m (pos std {self.ekf.pos_std:.2f} m)", "WARN", "ekf")
        ds, dth, osrc, noise, ds_cmd, enc_ok = self._odometry(frame, dt, t)
        if f["imu"]:                          # no command, and the wheels (when they are counted) do not turn either
            self._heading_still(t, dt, abs(self.v_prev) + abs(self.w_prev) < 1e-3 and not (enc_ok and abs(self.odo.ds) + abs(self.odo.dth) > 1e-3))
        noise = self._odometry_watch(frame, t, dt, ds, dth, osrc, noise)
        osrc_key = osrc if osrc in ("enc", "imu", "vo", "vio") else "cmd"
        if self.mission.zone.active and self.cfg["ekf"].get("learn_scale", True):
            ds *= self.pose_error.factor(osrc_key)                       # distance scale measured between tag fixes
        if self._jam_holds(t):
            ds = self._dl = 0.0                               # jammed: the wheels turn, the rover does not (jam.py); counted as 0 from here on
        dl = self._dl
        self.hist.step(t, ds, dth, dl)
        self._redraw_stuck(t)
        if self.rockmap is not None and self.cfg["depth"]["use_for_safety"] and self.ekf.initialised:
            try:
                self.safety.set_extra("depth_rock", t, self.rockmap.points(tuple(float(v) for v in self.ekf.x[:3])))
            except Exception as e:                            # noqa: BLE001
                self._rock_fail("points", e)
        if self.near_mem is not None and self.cfg["depth"]["use_for_safety"]:
            pose_now = self.hist.pose_at(t)
            tr = self.terrain
            if tr is not None and tr.use("safety") and tr.trusted(self) and (self.cfg["terrain"].get("route") or {}).get("enabled", False):
                self.near_mem.forget_floor(tuple(float(v) for v in self.ekf.x[:3]), pose_now, tr.plain_floor)
            split = not bool((self.cfg["lidar"].get("escape") or {}).get("mark_blind", False))
            self.safety.set_extra("depth_mem", t, self.near_mem.points(pose_now, t, with_blind=not split))
            if split:                                       # its own source: a stop for a BLIND camera is not an obstacle (navigator._mark_block)
                self.safety.set_extra("depth_blind", t, self.near_mem.blind_points(pose_now))
        if self.learned or self.mission.zone.active:                     # zone mission: also what the camera saw long ago (blocks around the rover)
            self.safety.set_extra("map", t, self._map_points())
        if self.stvl is not None and self.stvl.c["safety"].get("enabled", True) and self.ekf.initialised:
            self.safety.set_extra("stvl", t, self.stvl.near_points(self.ekf.x[:3]))
        if self.map3d is not None and self.ekf.initialised:
            self._map3d_use(t)
        if self.terrain is not None and self.ekf.initialised:
            self._terrain_use(t)
        if f["imu"] and self.imu.raw is not None:
            ts = self.imu.sample.t if (self.imu.sample is not None and frame.imu_batch is not None) else t
            self.yaw_log.append((ts, self.imu.raw, self.motion.wz))
        self.dist_total = self.way.step(ds)
        self._toc("odometry")
        if self.ekf.initialised:
            th = float(self.ekf.x[2]) + dth / 2.0
            self.pose_error.moved(ds * math.cos(th) - dl * math.sin(th), ds * math.sin(th) + dl * math.cos(th), osrc_key)
            if f["imu"] and self.imu.fresh(t) and self.motion.valid:
                self.pose_error.slid(dth, math.hypot(self.motion.roll, self.motion.pitch))
            k_turn = float((self.cfg["ekf"].get("uncertainty") or {}).get("turn_m_per_rad", 0.0) or 0.0)
            if k_turn > 0.0:
                self.pose_error.turned(dth, k_turn)
            self._filter_step(t, dt, ds, dth, noise if hasattr(self.ekf, "members") else noise * float((self.cfg["ekf"].get("noise_scale") or {}).get(self.ekf.kind, 1.0)), dl)
            self._crumb()
            self._set_track("ekf", self.ekf.x)
        if frame.truth is not None:
            self._set_track("truth", frame.truth)
        self._toc("filter")
        want = self.nav.target if (self.mission.running and self.mission.state == "GOTO" and self.nav.kind == "tag") else None
        active_obs = None
        if f["camera"] and frame.image is not None and frame.image_new:
            self._factory_intrinsics(frame.aux.get("cam_intr"))
            self._check_image_size(frame.image)
            t_img = frame.image_t if frame.image_t is not None else t
            self.vworker.submit(dict(img=frame.image, t=t_img, want=want, t_now=t, aux=frame.aux))
        if self.vworker is not None:
            for r in self.vworker.poll():
                self._toc("vision_poll")
                self._vision(r, want)
                self._toc("tags")
                active_obs = next((o for o in self.obs_all if o.id == want), None) if want is not None else None
        self._rear(frame)
        self._toc("vision_poll")
        if self.wd.soft:
            active_obs = None
        if frame.lidar is not None and frame.lidar_new:
            self._lidar(frame, t)
            self._toc("lidar")
        if self.depth is not None and frame.depth is not None and frame.depth_new:
            self._depth(frame, t)
            self._toc("depth")
        if self.yolo is not None:
            self._yolo_poll(t)
            self._toc("yolo")
        if self.ai is not None:
            self._ai_poll(t)
        if self.md is not None:
            self._md_poll(t)
        if self.ekf.initialised:
            self.compare.update(t, cmd=ds_cmd, enc=self.odo.ds if enc_ok else None, imu=self.motion.ds if self.motion.valid else None,
                                vo=(math.hypot(self.vo.last["dx"], self.vo.last["dy"]) if self.vo and self.vo.last["ok"] else None),
                                ekf=(math.hypot(*(self.ekf.x[:2] - self._last_ekf[:2])) if self._last_ekf is not None else None))
            self._last_ekf = self.ekf.x.copy()
        self._toc("odometry")
        # ---- planning context
        pose_trusted = Pose2D(*self.ekf.x) if (f["ekf"] and self.ekf.initialised
                                               and (self.ekf.trusted or self.mission.zone.trusts(self.ekf.pos_std))) else None
        hint = None
        sc = self.cfg["search"]
        if self.ekf.initialised and (t - self.ekf.last_tag_t) < sc["hint_max_age_s"] and self.ekf.pos_std < sc["hint_max_std_m"]:
            hint = Pose2D(*self.ekf.x)
        marker = self.cfg["markers"].get(self.nav.target) if (self.nav.target is not None and self.nav.kind == "tag") else None
        retrace = self._retrace_path(self.nav.target) if (self.nav.seen_once and not self.nav.retraced and sc.get("retrace", True)) else None
        learned = self.markers_mem.search_marker(self.nav.target) if (self.nav.kind == "tag" and self.nav.target is not None) else None
        views = tuple(self.markers_mem.items[self.nav.target]["views"]) if learned is not None else ()
        wz = self.motion.wz if self.motion.valid else (self.imu.delta / dt if f["imu"] else 0.0)
        c = nv.make_ctx(t=t, dt=dt, obs=active_obs, ds=ds, dth=dth, pose=pose_trusted, hint_pose=hint, marker=marker,
                        blocked=self.safety.info.get("blocked", False), held=bool(self.safety.info.get("held", False)), grid=self.grid,
                        map_ok=bool(f["ekf"] and pose_trusted is not None and (marker is not None or self.nav.kind == "point")
                                    and self.cfg["mission"].get("use_map", True)),
                        avoid_ok=bool((self.range_src or self.md is not None) and pose_trusted is not None and self.grid is not None),
                        fov=self.cam.hfov, imu=bool(f["imu"]), wz=wz, cam_fps=self.cam_fps, retrace=retrace,
                        planner=self.planner if sc.get("explore", True) else None, learned=learned, learned_views=views,
                        search_marker=learned, measured=self.yaw_src in ("imu", "imu-rate", "camera"),
                        wheel_fault=bool(f["encoders"] and self.health.state != "OK") or bool(f["imu"] and self.motion.valid and self.motion.stalled),
                        ai=self._ai_ctx(t), behind=self._behind_good(pose_trusted), ext=self.ext, trail=self.trail, clearance=self.safety.info.get("clearance"), stop_source=self.safety.info.get("source", ""),
                        trav=self._steer_trav(), route=self._route_update(t, pose_trusted),
                        floor=self._floor_now if self.ext is not None else None)
        self._keep_in(t)
        # ---- mission
        motor_hold = self._motor_watch_step(frame, t, dt)
        lost_hold = self.keep.step(frame, t, dt)
        if self.estop:
            raw = DriveCommand(reason="estop")
        elif motor_hold or lost_hold:
            if frame.manual and f["motion"]:                 # the mission must know that CH5 went to manual: afterwards manual_resume_s and the arm first
                self.mission.step(c, frame.mech, True, t)
            raw = DriveCommand(reason=self.live_warn.get("motors", "motors not moving") if motor_hold else lost_hold)
        elif self.override is not None and t < self.override[2]:
            raw = DriveCommand(self.override[0], self.override[1], reason="manual drive (dashboard)",
                               pwm_override=(self.override[3] if len(self.override) > 3 else None))
        elif not f["motion"]:
            raw = DriveCommand(reason="stage 0: motion disabled")
        else:
            raw = self.mission.step(c, frame.mech, frame.manual, t)
        self.mission.recovery.dither_sample(t, raw.v, raw.w)     # the navigator's commanded v, w, before safety (recovery.py dither)
        if self.ekf.initialised and self.keep.lost is None:
            self.mission.recovery.lost_sample(t, self.ekf.pos_std, t - self.ekf.last_tag_t)   # lost pose: spin and find a marker (recovery.py lost)
            self.mission.recovery.doubt_sample(t, t - self._held_t, self.safety.info.get("limit", ""))     # held, place doubted: a second tag
        if self.ext is not None:
            self.ext.idle(t)             # no-op when the navigator delegated this tick
            raw = self._sensor_watch(t, raw)
        cap = float(self.guard.c["doubt_v_mps"])
        if self.guard.doubt and abs(raw.v) > cap:                # the depth distances may be wrong (sensor_guard.py): slowly, on the same curve
            raw = dataclasses.replace(raw, v=math.copysign(cap, raw.v), w=raw.w * cap / abs(raw.v))
        self._toc("nav")
        self._ai_nav_note()
        self._collect(dt)
        if f["encoders"] and self.health.state == FAULT and abs(self.v_prev) + abs(self.w_prev) > 0.02:
            self.stall_t += dt
            if self.stall_t > 3.0 and self.mission.running:
                self.mission.fault(f"wheel stalled ({self.health.stalled})", t, kind="stall")
        else:
            self.stall_t = 0.0
        # ---- safety (outranks everything) and trapezoidal ramps
        self.safety.scale = self.motion.speed_scale if (f["imu"] and self.motion.valid) else 1.0
        tilt_now = bool(f["imu"] and self.motion.valid and self.motion.tilt_stop)
        gate_hold = self.mission.recovery.gate(frame, tilt_now, t)
        self.safety.lidar_lost = "lidar" in self.mission.recovery.degraded
        self.safety.lane_back = self.lanes.back_m(self.hist.pose_at(float("inf"))) if self.lanes is not None else 0.0
        tilt_escape = bool(tilt_now and not gate_hold and self.mission.recovery.tilt_escape)
        self.safety.hold = (gate_hold or ("tilt too large" if tilt_now and not tilt_escape else
                            (self.wd.text() if self.wd.critical else (self._depth_stale(t) or (self.terrain.hold(t) if self.terrain is not None else "")
                                                                              or (self.sensors.hold if self.sensors is not None else "")))))
        self._stuck = self.mission.recovery.stuck_text() if tilt_escape else ""          # health panel, narrative and the reason of the command
        if self._stuck:
            self.live_warn["tilt_stuck"] = self._stuck
        else:
            self.live_warn.pop("tilt_stuck", None)
        if tilt_escape:                      # stuck on a slope: only a REVERSE, no turn, passes (still through the safety filter below)
            raw = DriveCommand(v=min(raw.v, 0.0), w=0.0, reason=self._stuck or ("tilt escape: reversing" if raw.v < 0.0 else "tilt escape: only reversing is allowed"),
                               mech_action=raw.mech_action, mech_seq=raw.mech_seq)
        if self.estop:
            frame = SensorFrame(**{**frame.__dict__, "estop": True})
        fence = np.zeros((0, 2))
        if self.ekf.initialised and f["ekf"]:
            self.edge.give_way(self.ekf.x, self.ekf.pos_std)
            fence = self.edge.fence_points(self.ekf.x, self.ekf.pos_std, half_len=self.cfg["robot"]["length_m"] / 2.0, give=self.edge.give)
            if self.edge.over > 0.05:
                self._event_once("overwall", f"the position says the rover is {self.edge.over:.2f} m INTO or beyond a wall of the arena file "
                                 f"({str(self.cfg['world'].get('arena_file') or '').replace(chr(92), '/').split('/')[-1] or 'default layout'}): the position or the arena file is wrong. "
                                 "Driving further out stays blocked", "WARN", "ekf", 10.0)
        # f["ekf"]: only with a TRUSTED pose (stage >= 4). At stage 1 (camera only) the dead-reckoned pose drifts 0.4 m / 24 deg while it
        # reports a 0.3 m std: the wall built from it stopped a rover 0.8 m from the real wall (test_ai far-tag search, after the merge),
        # and it could not protect anything either (FINDINGS_FUZZ.md: stage 1 is not wall-safe).
        self.edge_stats["fence"] = len(fence)
        self.safety.in_fence = bool(len(fence)) and getattr(self.edge, "inside", False)
        self.safety.set_extra("fence", t, fence)               # virtual layout walls (acrylic walls: the LiDAR may not see them)
        out = self.safety.filter(t, dt, raw, frame)
        pivot = out.w if abs(out.v) < 1e-3 else 0.0
        tuned = self.turn_tune.update(dt, pivot, self.imu.delta if f["imu"] and self.imu.fresh(t) else None, out.pwm_override, self.cfg.get("hardware") or {})
        if tuned is not None:
            out = dataclasses.replace(out, pwm_override=tuned[0], pulse_duty=tuned[1])
            self._event_once("turntune", f"turn drive adjusted to the measured rate: {self.turn_tune.status()}", "INFO", "safety", 5.0)
        lim = self.safety.info.get("limit", "")
        if lim and lim not in ("estop",):
            src = SOURCES.get(self.safety.info.get("source"), self.safety.info.get("source") or "")
            self._event_once("safe:" + lim, f"safety: {lim}" + (f" ({src})" if src else "") + (f" (clearance {self.safety.info['clearance']:.2f} m)" if self.safety.info.get("clearance") is not None else ""),
                             "INFO", "safety", 3.0)
        self.v_prev, self.w_prev = out.v, out.w
        if self.jam is not None:
            try:
                self.jam.command(out.v, out.w, dt)            # what really goes to the motors (after the supervisor and the ramps)
            except Exception as e:                            # noqa: BLE001
                self._jam_fail("command", e)
        if self.rockmap is not None:
            try:
                self.rockmap.held(dt, bool(self.safety.info.get("blocked")) and self.safety.info.get("source") == "depth_rock")
            except Exception as e:                            # noqa: BLE001
                self._rock_fail("held", e)
        self._toc("safety")
        si = self.safety.info
        self.chain = dict(nav=dict(v=round(raw.v, 3), w=round(raw.w, 3), mode=(self.nav.mode if self.mission.state == "GOTO" else self.mission.state),
                                   pwm=raw.pwm_override, reason=raw.reason),
                          safety=dict(v=round(si.get("pre_v", out.v), 3), w=round(si.get("pre_w", out.w), 3), limit=lim, clearance=si.get("clearance")),
                          ramps=dict(v=round(out.v, 3), w=round(out.w, 3), pwm=out.pwm_override))
        self._publish(frame, t, out, raw, osrc, dt)
        self._toc("publish")
        total = (time.perf_counter() - T0) * 1000.0
        acc = self._acc
        for name, ms in acc.items():
            self.tm.add(t, name, ms)
        self.tm.add(t, "total", total)
        return out

    def _collect(self, dt):
        st = self.mission.state
        if st == "EXC_ADVANCE":
            if not self.collect.active:
                self.collect.begin(self.imu.pitch)
            self.collect.update(dt, self.v_prev * self.cfg["cmd_model"]["v_gain"], self.motion.v if self.motion.valid else self.v_prev * 0.85, self.motion.vib)
        elif self.collect.active and st in ("EXC_RETREAT", "SETTLE", "GOTO", "DUMP"):
            rec = self.collect.finish(self.imu.pitch)
            if rec:
                self._event(f"excavation pass: collection index {rec['index']} (~{rec['est_kg']} kg est), speed deficit "
                            f"{rec['resistance']:.2f}, pitch shift {rec['pitch_shift_deg']:.1f} deg", "INFO", "mission", **rec)

    # ------------------------------------------------------------------ telemetry
    def _narr_inputs(self, frame, out):
        n = self.nav
        sr = dict(n.describe())
        sr.update(spin_deg=math.degrees(n.guard.turned), spin_cap=math.degrees(n.guard.cap))
        tgt = n.target
        mm = self.markers_mem.items.get(tgt) if isinstance(tgt, int) else None
        sr["sightings"] = mm["n"] if mm else 0
        return dict(estop=self.estop, manual=frame.manual, ch5=self._ch5, link=frame.link_ok, mission=self.mission.state, reason=self.mission.reason,
                    step=self.mission.idx, steps=len(self.mission.plan), step_desc=self.mission.step_text(), target=tgt,
                    target_desc=self.mission.target_text(tgt) if tgt is not None else "", nav_mode=n.mode, nav_info=n.info,
                    route=(dict(name=self.mission.route["name"], i=self.mission.route["i"], n=len(self.mission.route["wps"]),
                                wp=self.mission.route["wps"][self.mission.route["i"]]) if self.mission.route else None),
                    tags=[dict(id=o.id, range=o.range_m, bearing=math.degrees(o.bearing)) for o in self.obs_all], search=sr,
                    safety=dict(limit=self._stuck or self.safety.info.get("limit", ""), clearance=None if self._stuck else self.safety.info.get("clearance"),
                                source=SOURCES.get(self.safety.info.get("source"), self.safety.info.get("source") or "")), v=out.v, w=out.w)

    def _zone_update(self, t):
        """Zone readout (which arena zone, how sure) and the pose plausibility verdict, at the status rate. Advisory: never raises into the loop."""
        if not self.ekf.initialised:
            self.zone = self.plaus = None
            return
        try:
            pose = tuple(float(v) for v in self.ekf.x)
            z = self.zonemap.readout(pose, self.ekf.pos_std)
            if self.start_fix is not None:                           # start not known yet (+-2.8 m): no zone. It said "outside the arena (67 % sure)"
                z = None
            self.zone = z
            if z and z["key"] != self._zone_key and z["conf"] >= 0.6:
                if self._zone_key is not None:
                    self._event(f"zone: now in the {z['label']} ({z['conf'] * 100:.0f} % sure, pose std {self.ekf.pos_std:.2f} m)", "INFO", "ekf")
                self._zone_key = z["key"]
            self.pcheck.tag_pairs(self.obs_all, self.cfg["markers"])
            self.plaus = self.pcheck.status(t, pose, self.ekf.pos_std, self.cam, self.cfg["markers"], {o.id for o in self.obs_all})
            if self.plaus["doubtful"]:
                self._event_once("pdoubt", "pose doubtful: " + "; ".join(self.plaus["reasons"]), "WARN", "ekf", 10.0)
        except Exception as e:
            self.zone = self.plaus = None
            self._event_once("zoneerr", f"zone / plausibility readout failed: {e!r}", "WARN", "ekf", 60.0)

    def _narrate(self, frame, t, out):
        """status.narrative (what it is doing, plain language) and its history: one line per CHANGE of situation, which must last
        0.6 s so a flickering detection does not fill the history."""
        text, key = narrate(self._narr_inputs(frame, out))
        extra = narrate_context(dict(zone=self.zone, plaus=self.plaus, objects=self.seen_objects))      # where we are, pose doubt, what the camera sees
        if extra:
            text = text + " " + extra
        self.narrative, self.narrative_key = text, key
        pend = getattr(self, "_narr_pend", None)
        if key == self._narr_key:
            self._narr_pend = None
        elif pend is None or pend[0] != key:
            self._narr_pend = (key, t)
        elif t - pend[1] >= 0.6:
            self._narr_key, self._narr_pend = key, None
            self.narr_hist.append((round(t, 1), time.strftime("%H:%M:%S"), text))
            self._event(text, "INFO", "narrate")

    def _publish(self, frame, t, out, raw, osrc, dt=0.05):
        ms = self.mission.state
        if ms != self._prev_state:
            self._event(f"mission {self._prev_state} -> {ms}" + (f" ({self.mission.reason})" if self.mission.reason else ""),
                        "WARN" if ms == "FAULT" else "INFO", "mission")
            self._prev_state = ms
        nm = self.nav.mode
        if nm != self._prev_nav:
            self._event(f"nav {self._prev_nav} -> {nm}", "DEBUG", "nav", **({k: v for k, v in self.nav.info.items() if v is not None}))
            self._prev_nav = nm
        e = self.ekf
        if self.lanes is not None:
            m, ok = self.motion, self.motion.valid
            self.lanes.add(t, self.hist.pose_at(float("inf")), tuple(e.x[:3]) if e.initialised and (not self.mission.zone.active or self.pose_found) else None,
                           ok and not m.slip and math.degrees(max(abs(float(m.roll)), abs(float(m.pitch)))) <= self.lanes.c["max_tilt_deg"],
                           not (self.jam is not None and self.jam.jammed))
        if e.initialised and not (self.jam is not None and self.jam.jammed):          # jammed: no new trail points (the pose does not move)
            if self.driven is not None:
                try:
                    self.driven.add(tuple(float(v) for v in e.x[:3]))
                except Exception as ex:                                               # noqa: BLE001
                    self._jam_fail("driven", ex)
            if not self.trail or math.hypot(e.x[0] - self.trail[-1][0], e.x[1] - self.trail[-1][1]) > 0.08:
                self.trail = (self.trail + [(float(e.x[0]), float(e.x[1]))])[-600:]
        hz = max(float(self.cfg.get("runtime", {}).get("status_hz", 10.0)), 1.0)
        if dt < 0.03 and self.status and (t - self._status_t) < 1.0 / hz:       # fast loop: the big status dict only at status_hz
            st = self.status
            st.update(t=round(t, 2), mission=ms, nav=nm, cmd=dict(v=round(out.v, 3), w=round(out.w, 3), want_v=round(raw.v, 3),
                                                                  want_w=round(raw.w, 3), pwm=raw.pwm_override), chain=self.chain)
            return
        self._status_t = t
        self._zone_update(t)
        self._narrate(frame, t, out)
        scan_age = (t - self.last_scan.t) if self.last_scan is not None else None
        fwd = None
        if self.last_scan is not None:
            fwd = corridor_clearance(self.last_scan.xy, 1, self.cfg["robot"]["width_m"] / 2 + 0.05, 6.0, 2, start=self.cfg["robot"]["length_m"] / 2)
        mo, im = self.motion, self.imu
        sl = None
        if self.slam:
            st_ = self.slam.stats
            sl = dict(self.slam_last, nodes=len(self.slam.nodes), loops=st_["loops"], matches=st_["matches"],
                      n_accepted=st_["accepted"], n_rejected=st_["rejected"], optimisations=st_["optimisations"])
        self.status = dict(
            t=round(t, 2), stage=self.cfg["stage"], profile=self.cfg["profile"], features=dict(self.f),
            mission=ms, mission_mode=self.mission.mode, step=self.mission.idx, steps=len(self.mission.plan),
            target=self.nav.target, nav=self.nav.mode, nav_info=self.nav.info, reason=self.mission.reason or out.reason,
            tags=[dict(id=o.id, range=round(o.range_m, 2), bearing=round(math.degrees(o.bearing), 1),
                       px=[round(o.center_px[0]), round(o.center_px[1])], q=round(o.quality, 1), agree=o.agree, size_px=round(o.size_px, 1),
                       t_img=None if self._obs_t is None else round(self._obs_t, 3),
                       corners=[[round(a), round(b)] for a, b in o.corners_px]) for o in self.obs_all],
            cmd=dict(v=round(out.v, 3), w=round(out.w, 3), want_v=round(raw.v, 3), want_w=round(raw.w, 3), pwm=raw.pwm_override),
            odo=osrc, dist_total=round(self.dist_total, 2),
            pose=dict(x=round(e.x[0], 3), y=round(e.x[1], 3), yaw=round(e.x[2], 3), std=round(e.pos_std, 3),
                      trusted=bool(e.trusted), n_tag=e.accepted, rejected=e.rejected, reinits=e.reinits, err=self.pose_error.ellipse(e, *self.cfg["ekf"].get("ellipse_levels_m", (0.4, 0.9))),
                      scale=round(self.pose_error.factor(self.pose_error.src), 3)) if e.initialised else None,
            zone_log=[dict(z) for z in self.mission.zone.summary],
            truth=frame.truth,
            imu=dict(ok=im.fresh(t), heading_from=self.yaw_src, raw=im.raw, offset=im.offset, world=im.world_yaw, roll=round(math.degrees(im.roll), 1), pitch=round(math.degrees(im.pitch), 1),
                     a_f=round(mo.a_f, 3), a_l=round(mo.a_l, 3), wz=round(mo.wz, 3), v=round(mo.v, 3), vib=round(mo.vib, 3), slip_ratio=round(mo.slip_ratio, 2),
                     turn_ratio=round(mo.turn_ratio, 2), slip=mo.slip, stalled=mo.stalled, tilt=mo.tilt_warn, bump=mo.bump, scale=round(mo.speed_scale, 2),
                     cal=list(im.sample.cal) if im.sample else None, drift_sigma=round(im.drift_sigma(t), 3), valid=mo.valid) if self.f["imu"] else None,
            enc=dict(state=self.enc_state()[0], reason=self.enc_state()[1], trust=round(self.health.trust, 2)) if self.f["encoders"] else None,
            wheels=self.wheelm.as_dict() if self.wheelm.valid else None,
            odom_pct=dict(ref=self.compare.ref, **{k: round(v, 1) for k, v in self.compare.pct.items()}),
            odom_dist={k: round(v, 2) for k, v in self.compare.dist.items()},
            lidar=dict(age=round(scan_age, 2) if scan_age is not None else None, front=fwd, pts=0 if self.last_scan is None else len(self.last_scan.xy),
                       map=(self.grid.field().summary() if (self.grid is not None and self.grid.map_mode == "potential") else dict(mode="binary"))),
            slam=sl,
            depth=self.depth_stats if self.depth else None,
            tagcal=self.tagcal.status(), calcheck=dict(selfmask=self.selfmask.status() if self.selfmask is not None else None,
                          tagdepth=self.tagdepth.stats() if self.tagdepth is not None else None),
            yolo=(dict(backend=self.yolo.kind, fps=round(self.yolo.fps, 1), n=sum(len(r["disc"]) for r in list(self.yolo.last_by.values())),
                       ms=round(max([r["ms"] for r in list(self.yolo.last_by.values())] or [0.0]), 0),
                       error=self.yolo.error, landmarks=len([o for o in self.obstacles.confirmed() if o["src"] != "layout"]),
                       models=self.yolo.models_status(),
                       seen=[dict(label=o["label"], x=round(o["x"], 2), y=round(o["y"], 2), conf=round(o["conf"], 2)) for o in self.seen_objects[:8]])
                  if self.yolo else None),
            zone=self.zone, plausibility=self.plaus,
            ai=self.ai.status() if self.ai is not None else None,
            monodepth=self.md.status() if self.md is not None else None,
            tag_passes=self.detector.pass_report() if self.detector else None,
            odom_fuse=(dict(self.fuse.status(self.t_prev or 0.0), steers=self._fuse_steers())
                       if self.fuse is not None else (dict(error=self.fuse_error) if self.fuse_error else None)),
            rear=(dict(trust=self.rear_trust.ok, text=self.rear_trust.text, tags=[int(o.id) for o in self.rear_obs] if (self.t_prev or 0.0) - self._rear_t < 1.0 else [])
                  if self.rear_trust is not None else None),
            vo=(dict(ok=self.vo.last["ok"], inl=self.vo.last["inliers"], speed=round(self.vo.last["speed"], 3), reason=self.vo.last["reason"],
                     total=round(self.vo.total, 2)) if self.vo else None),
            safety=dict(limit=self.safety.info["limit"], source=self.safety.info["source"], clearance=self.safety.info["clearance"], blocked=self.safety.info["blocked"],
                        scale=round(self.safety.scale, 2)),
            mech=dict(state=frame.mech.state, seq=frame.mech.seq, action=frame.mech.action, result=frame.mech.result),
            collect=(self.collect.history[-1] if self.collect.history else None),
            manual=frame.manual, link=frame.link_ok, estop=self.estop, fps=round(self.fps, 1), cam_fps=round(self.cam_fps, 1),
            vision_backend=self.detector.backend if self.detector else None, vision_pass=self.detector.last_pass if self.detector else None,
            filter=dict(kind=e.kind, nis=round(getattr(e, "last_nis", 0.0), 2)),
            filters=self.filters_status(),
            timing={k: round(v, 2) for k, v in self.timing.items()},
            terrain=(self.terrain_stats if self.terrain is not None else None),
            lanes=(self.lanes.status() if self.lanes is not None else None),
            stvl=(self.stvl.status() if self.stvl is not None else None),
            map3d=(self.map3d.status() if self.map3d is not None else dict(enabled=False, off=self.map3d_off)),
            rockmap=(self.rockmap.status() if self.rockmap is not None else dict(enabled=False, off=self.rock_off)),
            jam=(dict(enabled=True, jammed=bool(self.jam.jammed), last=dict(self.jam.last)) if self.jam is not None else dict(enabled=False, off=self.jam_off)),
            map_kind=("learned" if self.learned else "arena"),
            vio=(dict(ok=bool(self.vio_last), mode=self.vio_last.get("mode") if self.vio_last else None,
                      quality=self.vio_last.get("quality") if self.vio_last else None, ms=round(self.vio.vio.last["ms"], 1) if self.vio.vio.last else None,
                      dropped=self.vio.dropped, error=self.vio.error, stats=dict(self.vio.vio.stats)) if self.vio is not None else None),
            latency=dict(camera_ms=round(self.lat["camera_ms"], 1), lidar_ms=round(self.lat["lidar_ms"], 1)),
            vworker=(dict(mode=self.vworker.mode, ms=round(self.vworker.busy_ms, 1), dropped=self.vworker.dropped, error=self.vworker.error,
                          hz=round(self.vworker.hz, 1), parts={k: round(v, 1) for k, v in self.vparts.items()})
                     if self.vworker else None),
            narrative=self.narrative, narrative_key=self.narrative_key, narrative_hist=list(self.narr_hist), chain=self.chain,
            watchdog=self.wd.status(), recovery=self.mission.recovery.snapshot(), timing_table=self.tm.table(t, 1.0 / max(self.control_hz, 1.0)),
            control_dt_ms=round(dt * 1000.0, 1),
            yaw_src=getattr(self, "yaw_src", None),
            camera_gyro=(dict(ok=self.vg_last["ok"], rate=round(self.vg_last["rate"], 3), n=self.vg_last["n"], reason=self.vg_last["reason"])
                         if self.vg_last else None),
            camera_model=self.cam.note,
            search=dict(spin_deg=round(math.degrees(self.nav.guard.turned)), spin_cap=round(math.degrees(self.nav.guard.cap)),
                        spots=len(self.nav.spots), recoveries=self.nav.recoveries, plan=self.planner.last, seen=round(self.coverage.fraction, 3)),
            markers_learned=self.markers_mem.as_list(),
            trace=self._trace(),
            explorer=(dict(self.ext.status(t), sensors=self.sensors.status()) if self.ext is not None else None),
            events=self.events[-12:])
        if self.logger:
            self.logger.sample(t, {k: v for k, v in self.status.items() if k not in ("events", "features")})
