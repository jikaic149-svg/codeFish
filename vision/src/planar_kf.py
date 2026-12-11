"""Four-state visual position KF with aligned IMU turn input and bounded recovery."""
from __future__ import annotations

import math
import numpy as np


class PlanarKalmanTracker:
    """Estimate [x, y, vx, vy] in world metres, x right and y down.

    Consecutive aligned CW yaw samples bend the short-term velocity prediction,
    preserving the measured sideslip angle rather than forcing zero lateral speed.
    IMU never refreshes the last visual measurement time.
    """

    @classmethod
    def from_config(cls, control):
        cfg = (control or {}).get('planar_kf') or {}
        if not cfg.get('enabled', False):
            return None
        return cls(
            accel_sigma=float(cfg.get('accel_sigma_mps2', 0.420)),
            meas_sigma=float(cfg.get('meas_sigma_m', 0.008)),
            nis_threshold=float(cfg.get('nis_threshold', 11.83)),
            max_predict_s=float(cfg.get('max_predict_s', 0.40)),
            max_speed_mps=float((control or {}).get('speed', {}).get('max_speed_mps', 0.80)),
            imu_yaw_std_deg=float(cfg.get('imu_yaw_std_deg', 3.0)),
            reacquire_frames=int(cfg.get('reacquire_frames', 2)),
        )

    def __init__(
        self,
        accel_sigma=0.420,
        meas_sigma=0.008,
        nis_threshold=11.83,
        max_predict_s=0.40,
        max_speed_mps=0.80,
        imu_yaw_std_deg=3.0,
        reacquire_frames=2,
    ):
        self.accel_sigma = max(1e-4, float(accel_sigma))
        self.meas_sigma = max(1e-4, float(meas_sigma))
        self.nis_threshold = max(1.0, float(nis_threshold))
        self.max_predict_s = max(0.05, float(max_predict_s))
        self.max_speed_mps = max(0.05, float(max_speed_mps))
        self.imu_yaw_std = math.radians(float(imu_yaw_std_deg))
        self.reacquire_frames = max(1, int(reacquire_frames))
        self._H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        self._I4 = np.eye(4, dtype=np.float64)
        self._R = (self.meas_sigma ** 2) * np.eye(2, dtype=np.float64)
        self.reset()

    def reset(self):
        self.x = None
        self.P = None
        self.last_time = None
        self.last_meas_time = None
        self.last_nis = None
        self.last_accepted = False
        self.rejected_streak = 0
        self.source = 'UNINITIALIZED'
        self.imu_used = False
        self.reacquire_count = 0
        self._yaw = None
        self._yaw_source_id = None
        self._recovering = False
        self._candidate = None
        self._visual_position = None

    def _seed(self, meas, now, velocity=None):
        self.x = np.r_[meas, np.zeros(2) if velocity is None else velocity]
        s2 = self.meas_sigma ** 2
        self.P = np.diag([s2, s2, 0.25 ** 2, 0.25 ** 2])
        self.last_time = self.last_meas_time = now
        self.last_nis = 0.0
        self.last_accepted = True
        self.rejected_streak = self.reacquire_count = 0
        self._recovering = False
        self._candidate = None
        self._visual_position = meas.copy()
        self.source = 'MEASUREMENT'

    def _predict(self, dt, turn):
        half = turn / 2.
        c, s = math.cos(turn), math.sin(turn)
        rotation = np.array([[c, -s], [s, c]])
        # Exact constant-turn displacement; its zero-turn limit is the old CV model.
        scale = dt * (math.sin(half) / half if abs(half) > 1e-6 else 1. - half * half / 6.)
        ch, sh = math.cos(half), math.sin(half)
        advance = scale * np.array([[ch, -sh], [sh, ch]])
        F = np.eye(4)
        F[:2, 2:] = advance
        F[2:, 2:] = rotation
        displacement = advance @ self.x[2:]
        self.x = F @ self.x
        dt2 = 0.5 * dt * dt
        G = np.array([[dt2, 0.], [0., dt2], [dt, 0.], [0., dt]])
        Q = (self.accel_sigma ** 2) * (G @ G.T)
        if self.imu_used:
            # Two noisy yaw observations form one increment; retain turn uncertainty.
            j = np.array([-.5 * displacement[1], .5 * displacement[0], -self.x[3], self.x[2]])
            Q += 2. * self.imu_yaw_std ** 2 * np.outer(j, j)
        self.P = F @ self.P @ F.T + Q

    def reachable_from_visual(self, position, timestamp):
        if self.last_meas_time is None or timestamp <= self.last_meas_time:
            return False
        return np.linalg.norm(position - self._visual_position) <= (
            self.max_speed_mps * (timestamp - self.last_meas_time) + 3. * self.meas_sigma)

    def _confirm(self, meas, now):
        velocity = np.zeros(2)
        previous = self._candidate
        if previous is not None:
            delta, dt = meas - previous[0], now - previous[1]
            consistent = (0. < dt <= self.max_predict_s and
                          np.linalg.norm(delta) <= self.max_speed_mps * dt + 3. * self.meas_sigma)
            if consistent:
                self.reacquire_count += 1
                # A single short inter-frame baseline is dominated by detector jitter.
                velocity = delta / max(dt, 0.20)
                speed = float(np.linalg.norm(velocity))
                speed_limit = min(self.max_speed_mps, 0.25)
                if speed > speed_limit:
                    velocity *= speed_limit / speed
            else:
                self.reacquire_count = 1
        else:
            self.reacquire_count = 1
        self._candidate = (meas.copy(), now)
        return self.reacquire_count >= self.reacquire_frames, velocity

    def update(self, position, timestamp, *, yaw_cw_rad=None, source_id=None):
        """Return (pos, vel, accepted, nis, gap_s). vel is None if uninitialized or stale."""
        now = float(timestamp)
        if not math.isfinite(now):
            return None, None, False, None, math.inf
        if self.last_time is not None and now <= self.last_time:
            gap = max(0., self.last_time - self.last_meas_time)
            vel = self.x[2:].copy() if gap <= self.max_predict_s else None
            return self.x[:2].copy(), vel, False, self.last_nis, gap

        meas = None
        if position is not None:
            arr = np.asarray(position, dtype=np.float64).reshape(2)
            if np.isfinite(arr).all():
                meas = arr

        yaw = float(yaw_cw_rad) if yaw_cw_rad is not None else None
        if yaw is not None and not math.isfinite(yaw):
            yaw = None
        previous_yaw, previous_source_id = self._yaw, self._yaw_source_id
        self._yaw, self._yaw_source_id = yaw, source_id
        self.imu_used = False

        if self.x is None:
            if meas is None:
                return None, None, False, None, math.inf
            self._seed(meas, now)
            return self.x[:2].copy(), self.x[2:].copy(), True, 0.0, 0.0

        dt = now - self.last_time
        predict_dt = min(dt, max(0., self.last_meas_time + self.max_predict_s - self.last_time))
        epoch_ok = not (type(source_id) is int and type(previous_source_id) is int and
                        ((source_id - previous_source_id) & 0xffffffff) >= 0x80000000)
        self.imu_used = (yaw is not None and previous_yaw is not None and epoch_ok
                         and dt <= self.max_predict_s and predict_dt > 0.)
        turn = ((yaw - previous_yaw + math.pi) % (2. * math.pi) - math.pi) * predict_dt / dt if self.imu_used else 0.
        if predict_dt > 0.:
            # ponytail: constant body-frame velocity over <=0.4s; no acceleration integration.
            self._predict(predict_dt, turn)
        self.last_time = now

        accepted = False
        nis = None
        expired = now - self.last_meas_time > self.max_predict_s
        if expired:
            self._recovering = True
        if meas is not None:
            y = meas - (self._H @ self.x)
            S = self._H @ self.P @ self._H.T + self._R
            try:
                S_inv = np.linalg.inv(S)
                nis = float(y @ S_inv @ y)
            except np.linalg.LinAlgError:
                nis = math.inf
            reachable = not expired or self.reachable_from_visual(meas, now)
            if reachable and (expired or math.isfinite(nis) and nis <= self.nis_threshold):
                ready, velocity = self._confirm(meas, now) if self._recovering else (True, None)
                if ready:
                    if expired:
                        # A confirmed new visual fix may re-seed estimation, never control ownership.
                        self._seed(meas, now, velocity)
                    else:
                        K = self.P @ self._H.T @ S_inv
                        self.x = self.x + K @ y
                        I_KH = self._I4 - K @ self._H
                        self.P = I_KH @ self.P @ I_KH.T + K @ self._R @ K.T
                        speed = float(np.linalg.norm(self.x[2:]))
                        if speed > self.max_speed_mps:
                            self.x[2:] *= self.max_speed_mps / speed
                        self.last_meas_time = now
                        self._visual_position = meas.copy()
                        self._recovering = False
                        self._candidate = None
                        self.reacquire_count = 0
                    accepted = True
            else:
                self._recovering = True
                self._candidate = None
                self.reacquire_count = 0
        else:
            self._recovering = True
            self._candidate = None
            self.reacquire_count = 0

        self.last_nis = nis
        self.last_accepted = accepted
        self.rejected_streak = 0 if accepted else self.rejected_streak + 1
        gap = max(0.0, now - self.last_meas_time)
        vel = self.x[2:].copy() if gap <= self.max_predict_s else None
        self.source = ('MEASUREMENT' if accepted else 'EXPIRED' if vel is None
                       else 'RECOVERING' if self.reacquire_count else 'PREDICTION')
        return self.x[:2].copy(), vel, accepted, nis, gap
