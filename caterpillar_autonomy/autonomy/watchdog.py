"""Worker heartbeat watchdog.

Every background piece reports how long ago it last did its job (`age_s`): the motor sender thread, the sensor-board
reader (LiDAR + IMU lines), the IMU stream, the LiDAR scan stream, the camera thread and the vision worker. The control
loop checks them every cycle:

  critical  (motor sender, sensor reader, IMU / LiDAR while their feature is on and was alive before)
            silent for watchdog.critical_s  ->  the safety supervisor holds the rover at zero, the mission faults, the event
            says WHICH worker stopped (and the dashboard banner shows it). When the worker comes back the hold is lifted;
            the mission stays in FAULT until Retry / Start (never resumes by itself).
  soft      (camera, vision worker) silent for watchdog.vision_s  ->  no fault; the tag list is cleared so the navigator
            treats the tag as missing (it searches / dead-reckons), and the dashboard says "vision stalled".

Adapters give the ages in frame.aux["beats"] ({name: age_s}); names missing from the dict are simply not watched
(the simulator and Webots have no threads to watch).
"""

CRITICAL = ("motor", "sensor", "imu", "lidar")
SOFT = ("camera", "vision")
LABEL = {"motor": "motor sender thread", "sensor": "sensor-board reader (LiDAR/IMU serial)", "imu": "IMU stream", "lidar": "LiDAR scan stream",
         "camera": "camera thread", "vision": "vision worker"}


class Watchdog:
    def __init__(self, cfg):
        c = cfg.get("watchdog", {})
        self.enabled = bool(c.get("enabled", True))
        self.critical_s = float(c.get("critical_s", 1.0))
        self.vision_s = float(c.get("vision_s", 1.5))
        self.f = cfg["features"]
        self.lidar_required = bool(cfg["lidar"].get("required", True))
        self.ages = {}
        self.critical = []          # names currently stalled and critical
        self.soft = []              # names currently stalled and soft
        self._was = set()

    def check(self, beats):
        """beats: {name: age_s}. Returns (critical_names, soft_names) newly computed; also kept on the object."""
        self.ages = dict(beats or {})
        crit, soft = [], []
        if not self.enabled:
            self.critical, self.soft = crit, soft
            return crit, soft
        for name, age in self.ages.items():
            if age is None:
                continue
            if name in CRITICAL:
                needed = {"motor": True, "sensor": bool(self.f["lidar"] or self.f["imu"]), "imu": bool(self.f["imu"]),
                          "lidar": bool(self.f["lidar"] and self.lidar_required)}[name]
                if needed and age > self.critical_s:
                    crit.append(name)
            elif name in SOFT and self.f["camera"] and age > self.vision_s:
                soft.append(name)
        self.critical, self.soft = crit, soft
        return crit, soft

    def text(self):
        if self.critical:
            t = "watchdog: " + ", ".join(LABEL[n] + f" silent for {self.ages[n]:.1f} s" for n in self.critical)
            if "imu" in self.critical:
                t += " (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)"
            return t
        return ""

    def status(self):
        return dict(ages={k: (round(v, 2) if v is not None else None) for k, v in self.ages.items()}, critical=list(self.critical),
                    soft=list(self.soft), vision_stalled=bool(self.soft))
