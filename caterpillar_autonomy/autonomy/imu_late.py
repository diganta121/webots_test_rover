"""How old is the IMU reading? (heading steps back by 14-26 deg in a turn and forth when the readings catch up, Webots 2026-12-26)

A reading that comes late shows the heading of `age` seconds ago: the turn since then is missing. The wheels are not late, so they say how much that is, and
the age itself follows from comparing the two: a reading that steps back while the wheels turn on, stays put when they start or goes on when they stop.
Every age of 0 .. 1 s (and three sizes of wheel slip) has a probability, updated with each reading. Nothing is summed up: heading = reading + turn of the
wheels during its age, so a wrong guess is gone as soon as the rover stands, and readings that are not late pass unchanged.
"The wheels do not fit at any age" (jam, dug in, board knocked round) is one more possibility: then the reading counts as it is.
"""
import math
from collections import deque

import numpy as np

AGES = np.arange(0.0, 1.01, 0.05)
SLIPS = np.array([1.0, 0.8, 0.62])                 # turn of the rover / turn of the wheels
P_SLIP = np.array([0.5, 0.3, 0.2])
P_AGE = np.exp(-0.5 * (np.log(np.maximum(AGES, 0.02) / 0.05) / 1.7) ** 2) / np.maximum(AGES, 0.02)       # most readings are fresh
P_AGE /= P_AGE.sum()
AGE_MIN = 0.10                                     # younger readings are left alone
AGE_EVERY_S = 0.5                                  # a new age about this often
P_MISFIT, P_FIT_AGAIN = 0.004, 0.05                # per reading
SIG_RAD, SIG_REL, SIG_TIME_S = 0.025, 0.04, 0.013  # how well a step of the reading fits the wheels: fixed, share of the step, jitter of the wheel times
STEP_S, STEP_RAD = 0.045, 0.07                     # readings closer together are taken together, unless they step
SURE = 0.3                                         # correct when the reading is late with this probability
JAM_S, JAM_RAD_S = 0.3, 0.25                       # the wheels turn faster than this and the reading stands still for so long: jammed, not late
KEEP_S = 1.6


class LateReadings:
    def __init__(self):
        self.reset()

    def reset(self):
        self.p = np.outer(P_SLIP, P_AGE) * (1.0 - P_MISFIT)       # [slip, age]
        self.misfit = P_MISFIT
        self.wheels = deque()                                     # (t, summed turn)
        self.jam, self._still = False, 0.0                        # the wheels turn, the reading stands still for too long: nothing is added until it moves
        self.missing = 0.0                                        # turn that is missing in the reading, by its age (rad)
        self.turn = 0.0                                           # what is added to the reading: this, or nothing in a jam
        self._d = self._w = self._dt = 0.0

    def step(self, d, t, dt, wheels):
        """d: change of the reading, wheels: turn of the wheels in the step BEFORE this one (rad), None = not known. -> what to add to the reading (rad)"""
        if wheels is None or not math.isfinite(wheels) or not 0.0 < dt < 0.3:
            self.reset()
            return 0.0
        self._d, self._w, self._dt = self._d + d, self._w + wheels, self._dt + dt
        if self._dt < STEP_S and abs(self._d) < STEP_RAD:
            return self.turn
        d, wheels, step, self._d, self._w, self._dt = self._d, self._w, self._dt, 0.0, 0.0, 0.0
        h, n = self.wheels, 3                                     # (averaged over 3: they come with a jitter of their own)
        if not h:
            h.extend((t - k * step - dt, 0.0) for k in range(n, 0, -1))
        h.append((t - dt, h[-1][1] + wheels))
        while h[0][0] < t - KEEP_S and len(h) > n + 3:
            h.popleft()
        a = np.array(h)
        a = (a[2:] + a[1:-1] + a[:-2]) / 3.0
        ts, W = a[:, 0], a[:, 1]
        k = max(len(ts) - 3, 0)
        rate = (W[-1] - W[k]) / max(ts[-1] - ts[k], 1e-3)
        now = W[-1] + rate * (t - ts[-1])
        ts, W = np.append(ts, t), np.append(W, now)
        new, old = np.interp(t - AGES, ts, W), np.interp(t - step - AGES, ts, W)
        fit = SLIPS[:, None, None] * (new[None, :] - old[:, None])               # step of the reading if its age went from [1] to [2] at slip [0]
        sig = SIG_RAD + SIG_REL * np.abs(fit) + SIG_TIME_S * abs(rate)
        fit = np.exp(-0.5 * ((d - fit) / sig) ** 2) / sig
        same = np.einsum("sii->si", fit)
        change = min(step / AGE_EVERY_S, 0.5)
        p = (1.0 - P_MISFIT) * ((1.0 - change) * self.p * same + change * P_AGE * np.einsum("si,sij->sj", self.p, fit))
        p = 0.97 * p + 0.03 * P_SLIP[:, None] * p.sum(axis=0)
        p += P_FIT_AGAIN * self.misfit * np.outer(P_SLIP, P_AGE) * same
        free = 18.0 * math.exp(-0.5 * (d / 0.05) ** 2) + 0.02      # any turn a rover can make, and a little for every step
        misfit = free * ((1.0 - P_FIT_AGAIN) * self.misfit + P_MISFIT * float(self.p.sum()))
        s = float(p.sum()) + misfit
        self.p, self.misfit = p / s, misfit / s
        late = self.p[:, AGES > AGE_MIN - 1e-6]
        sure = float(late.sum())
        self.missing = float((late * SLIPS[:, None] * (now - new[AGES > AGE_MIN - 1e-6])).sum()) / sure if sure > SURE else 0.0
        still = abs(d) < 0.15 * abs(rate) * step + 0.005
        self._still = self._still + step if still and abs(rate) > JAM_RAD_S else 0.0
        if self._still > AGES[-1]:                                 # no reading is that late
            self.p, self.misfit, self.missing = np.outer(P_SLIP, P_AGE) * P_MISFIT, 1.0 - P_MISFIT, 0.0
        self.jam = self._still > JAM_S or self.jam and abs(d) < 0.02 and self.missing != 0.0
        self.turn = 0.0 if self.jam else self.missing
        return self.turn
