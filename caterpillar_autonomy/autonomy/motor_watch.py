"""'Motors not moving' (flat battery, dead motor link, held fast): a drive or turn command, no vibration, the gyro not turning and neither camera
nor LiDAR sees motion. Then the command is stopped, tried again a few times, and then the mission faults. It can only ask for a stop: the
SafetySupervisor stays the last step. Only without healthy encoders and only with imu.quiet_still_s (the vibration must mean something on this
platform). A stuck rover whose wheels still shake it is not this: the recovery handles it. Settings motors_dead.*, UNVERIFIED on the rover."""


class MotorWatch:
    def __init__(self, cfg):
        self.c = cfg.get("motors_dead") or {}
        self.on = float(self.c.get("after_s", 0.0) or 0.0) > 0.0 and float(cfg["imu"].get("quiet_still_s", 0.0) or 0.0) > 0.0
        self.reset()

    def reset(self):
        self.dead = False                      # nothing has moved since it was noticed
        self.tries = 0
        self.hold_until = -1e9
        self.still_s = self.alive_s = self.idle_s = 0.0

    def holding(self, t):
        return t < self.hold_until

    def message(self):
        n, of = self.tries, int(self.c.get("retries", 3))
        return (f"MOTORS NOT MOVING: commanded for {float(self.c['after_s']):g} s but no vibration, no turn and neither camera nor LiDAR sees motion. "
                "Check the motor battery, the motor link, or whether it is stuck against something. " + (f"Stopped, try {n}/{of}" if n <= of else "Given up"))

    def update(self, t, dt, v, w, motion, enc_good, imu_ok):
        """(v, w) = what went to the motors in the last step. Returns None, "stop", "fault" or "alive" (moving again)."""
        if not self.on or enc_good or not imu_ok:
            was = self.dead
            self.reset()
            return "alive" if was else None
        if abs(v) < float(self.c.get("min_v_mps", 0.03)) and abs(w) < float(self.c.get("min_w_rad_s", 0.2)):
            self.idle_s += dt
            if self.idle_s > 1.0:              # a short gap between two commands does not start the count again
                self.still_s = 0.0
            if self.dead:                      # RC driving, or it was a false alarm: nothing of ours is commanded, and it moves
                return self._moves(motion, t, dt)
            return None
        self.idle_s = 0.0
        if motion.shaking or abs(motion.wz) > 0.08 or motion.seen_moving(t):
            self.still_s = 0.0
            return self._moves(motion, t, dt)
        self.alive_s = max(0.0, self.alive_s - dt)
        self.still_s += dt
        if self.still_s < float(self.c["after_s"]):
            return None
        self.still_s, self.dead = 0.0, True
        self.tries += 1
        self.hold_until = t + float(self.c.get("hold_s", 3.0))
        return "fault" if self.tries > int(self.c.get("retries", 3)) else "stop"

    def _moves(self, motion, t, dt):
        """Seen motion for 0.3 s: not dead any more."""
        if not (motion.shaking or abs(motion.wz) > 0.08 or motion.seen_moving(t)):
            self.alive_s = max(0.0, self.alive_s - dt)
            return None
        self.alive_s += dt
        if self.alive_s < 0.3 or not (self.dead or self.tries):
            return None
        was, self.dead, self.tries = self.dead, False, 0
        return "alive" if was else None
