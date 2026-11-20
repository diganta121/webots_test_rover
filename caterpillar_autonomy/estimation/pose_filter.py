"""Observable 3-state planar pose filters. No unmeasured slip/bias states are invented."""
import math
import numpy as np


def wrap_angle(a):
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def quaternion_to_yaw(q_wxyz):
    if len(q_wxyz) != 4:
        raise ValueError("Quaternion must be w,x,y,z")
    w, x, y, z = [float(v) for v in q_wxyz]
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if not math.isfinite(n) or n < 1e-8:
        raise ValueError("Invalid zero/non-finite quaternion")
    w, x, y, z = w/n, x/n, y/n, z/n
    return math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))


def _motion(state, left_mps, right_mps, dt, track, slip=1.0):
    x, y, yaw = state
    vl, vr = float(left_mps)*slip, float(right_mps)*slip
    v = 0.5 * (vl + vr)
    omega = (vr - vl) / max(0.05, float(track))
    dtheta = omega * dt
    if abs(omega) < 1e-7:
        dx = v * dt * math.cos(yaw)
        dy = v * dt * math.sin(yaw)
    else:
        radius = v / omega
        dx = radius * (math.sin(yaw+dtheta) - math.sin(yaw))
        dy = -radius * (math.cos(yaw+dtheta) - math.cos(yaw))
    return np.array([x+dx, y+dy, wrap_angle(yaw+dtheta)], dtype=float)


class PoseEKF:
    def __init__(self, initial=(0.0, 0.0, 0.0), covariance=None,
                 process_noise=(0.02, 0.02, 0.04)):
        self.x = np.asarray(initial, dtype=float).reshape(3)
        self.P = np.diag([0.1, 0.1, 0.1]) if covariance is None else np.asarray(covariance, dtype=float).reshape(3, 3)
        self.q = np.diag(np.asarray(process_noise, dtype=float).reshape(3))
        self.updates = 0
        self.last_nis = None

    def predict(self, left_mps, right_mps, dt, track_width_m, slip_scale=1.0, noise_scale=1.0):
        dt = max(0.0, min(float(dt), 0.5))
        if dt == 0:
            return
        x, y, yaw = self.x
        base = _motion(self.x, left_mps, right_mps, dt, track_width_m, slip_scale)
        v = 0.5*(left_mps+right_mps)*slip_scale
        eps = 1e-5
        F = np.eye(3)
        F[0, 2] = -v*dt*math.sin(yaw)
        F[1, 2] =  v*dt*math.cos(yaw)
        self.x = base
        self.P = F @ self.P @ F.T + self.q * max(0.02, dt) * max(1.0, float(noise_scale))
        self._stabilize()

    def update_yaw(self, yaw, variance=0.03, gate_nis=9.0):
        z = wrap_angle(yaw)
        innovation = wrap_angle(z - self.x[2])
        S = float(self.P[2, 2] + variance)
        nis = innovation*innovation/max(S, 1e-9)
        self.last_nis = nis
        if not math.isfinite(nis) or nis > gate_nis:
            return False
        K = self.P[:, 2] / S
        self.x += K * innovation
        self.x[2] = wrap_angle(self.x[2])
        H = np.array([[0.0, 0.0, 1.0]])
        I = np.eye(3)
        # Joseph form for numerical robustness.
        self.P = (I-K[:, None]@H)@self.P@(I-K[:, None]@H).T + np.outer(K, K)*variance
        self._stabilize(); self.updates += 1
        return True

    def update_pose(self, pose_xyyaw, covariance=None, gate_nis=11.3):
        z = np.asarray(pose_xyyaw, dtype=float).reshape(3)
        R = np.diag([0.08, 0.08, 0.05]) if covariance is None else np.asarray(covariance, dtype=float).reshape(3,3)
        innov = z - self.x; innov[2] = wrap_angle(innov[2])
        S = self.P + R
        try:
            nis = float(innov.T @ np.linalg.solve(S, innov))
            K = np.linalg.solve(S.T, self.P.T).T
        except np.linalg.LinAlgError:
            return False
        self.last_nis = nis
        if not math.isfinite(nis) or nis > gate_nis:
            return False
        self.x += K @ innov; self.x[2] = wrap_angle(self.x[2])
        I = np.eye(3); self.P = (I-K)@self.P@(I-K).T + K@R@K.T
        self._stabilize(); self.updates += 1
        return True

    def _stabilize(self):
        self.P = 0.5*(self.P+self.P.T)
        eig, vec = np.linalg.eigh(self.P)
        self.P = vec @ np.diag(np.maximum(eig, 1e-9)) @ vec.T

    @property
    def covariance_trace(self): return float(np.trace(self.P))


class PoseUKF(PoseEKF):
    """Optional 3-state UKF for replay comparison; same observable state as EKF."""
    def __init__(self, initial=(0.0,0.0,0.0), covariance=None,
                 process_noise=(0.02,0.02,0.04), alpha=0.35, beta=2.0, kappa=0.0):
        super().__init__(initial, covariance, process_noise)
        self.alpha, self.beta, self.kappa = float(alpha), float(beta), float(kappa)

    def _sigma(self):
        n=3; lam=self.alpha*self.alpha*(n+self.kappa)-n
        P=self.P + np.eye(3)*1e-9
        try: L=np.linalg.cholesky((n+lam)*P)
        except np.linalg.LinAlgError: L=np.linalg.cholesky((n+lam)*(P+np.eye(3)*1e-6))
        pts=[self.x.copy()]
        for i in range(n): pts.append(self.x+L[:,i]); pts.append(self.x-L[:,i])
        wm=np.full(2*n+1, 1.0/(2*(n+lam))); wc=wm.copy()
        wm[0]=lam/(n+lam); wc[0]=wm[0]+(1-self.alpha*self.alpha+self.beta)
        return np.asarray(pts),wm,wc

    @staticmethod
    def _mean(points, weights):
        out=np.sum(points*weights[:,None],axis=0)
        out[2]=math.atan2(float(np.sum(weights*np.sin(points[:,2]))), float(np.sum(weights*np.cos(points[:,2]))))
        return out

    def predict(self,left_mps,right_mps,dt,track_width_m,slip_scale=1.0,noise_scale=1.0):
        dt=max(0.0,min(float(dt),0.5))
        if dt==0: return
        pts,wm,wc=self._sigma()
        moved=np.asarray([_motion(p,left_mps,right_mps,dt,track_width_m,slip_scale) for p in pts])
        mean=self._mean(moved,wm); P=np.zeros((3,3))
        for w,p in zip(wc,moved):
            d=p-mean; d[2]=wrap_angle(d[2]); P+=w*np.outer(d,d)
        P+=self.q*max(0.02,dt)*max(1.0,float(noise_scale))
        self.x=mean; self.P=P; self._stabilize()

    def update_yaw(self,yaw,variance=0.03,gate_nis=9.0):
        pts,wm,wc=self._sigma(); zpts=pts[:,2]
        zmean=math.atan2(float(np.sum(wm*np.sin(zpts))),float(np.sum(wm*np.cos(zpts))))
        S=float(variance); cross=np.zeros(3)
        for w,p,z in zip(wc,pts,zpts):
            dz=wrap_angle(z-zmean); dx=p-self.x; dx[2]=wrap_angle(dx[2]); S+=w*dz*dz; cross+=w*dx*dz
        innov=wrap_angle(yaw-zmean); nis=innov*innov/max(S,1e-9); self.last_nis=nis
        if not math.isfinite(nis) or nis>gate_nis:return False
        K=cross/S; self.x+=K*innov; self.x[2]=wrap_angle(self.x[2]); self.P-=np.outer(K,K)*S
        self._stabilize(); self.updates+=1; return True
