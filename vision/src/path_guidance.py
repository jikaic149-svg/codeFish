"""纯几何轨迹引导。

水池坐标沿用视觉标定：x 向画面右侧增加，y 向画面下方增加。
本模块不依赖 OpenCV、UI、网络或固件，只输出鱼体坐标下的引导误差。
"""

from __future__ import annotations

from collections import deque
import math

import numpy as np


def _unit(vector):
    value = np.asarray(vector, dtype=np.float64).reshape(2)
    length = float(np.linalg.norm(value))
    if not np.isfinite(value).all() or length <= 1e-9:
        raise ValueError("方向向量无效")
    return value / length


def wrap_to_pi(angle):
    """Return a scalar angle in the half-open interval [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def compensate_camera_latency(
    position, velocity, latency_s, max_prediction_m=0.12
):
    """按速度向前预测相机延迟，并限制最大补偿距离。"""
    current = np.asarray(position, dtype=np.float64).reshape(2)
    motion = np.asarray(velocity, dtype=np.float64).reshape(2)
    if not np.isfinite(current).all() or not np.isfinite(motion).all():
        raise ValueError("位置或速度无效")
    offset = motion * max(0.0, float(latency_s))
    offset_length = float(np.linalg.norm(offset))
    limit = max(0.0, float(max_prediction_m))
    if offset_length > limit and offset_length > 1e-9:
        offset *= limit / offset_length
    return current + offset


def resample_polyline(points, spacing_m=0.03):
    """按累计弧长等距重采样折线，保留首尾点并移除重复点。"""
    path = np.asarray(points, dtype=np.float64).reshape((-1, 2))
    if len(path) < 2 or not np.isfinite(path).all():
        raise ValueError("轨迹至少需要两个有限坐标点")
    spacing_m = float(spacing_m)
    if spacing_m <= 0.0:
        raise ValueError("轨迹采样间距必须大于零")

    kept = [path[0]]
    for point in path[1:]:
        if float(np.linalg.norm(point - kept[-1])) > 1e-6:
            kept.append(point)
    path = np.asarray(kept, dtype=np.float64)
    if len(path) < 2:
        raise ValueError("轨迹有效长度为零")

    lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    total = float(cumulative[-1])
    samples = np.arange(0.0, total, spacing_m, dtype=np.float64)
    if len(samples) == 0 or total - float(samples[-1]) > 1e-9:
        samples = np.append(samples, total)
    else:
        samples[-1] = total

    output = np.empty((len(samples), 2), dtype=np.float64)
    segment = 0
    for index, distance in enumerate(samples):
        while segment + 1 < len(cumulative) - 1 and distance > cumulative[segment + 1]:
            segment += 1
        segment_length = lengths[segment]
        ratio = 0.0 if segment_length <= 1e-9 else (
            distance - cumulative[segment]
        ) / segment_length
        output[index] = path[segment] + ratio * (path[segment + 1] - path[segment])
    return output


def round_polyline(points, spacing_m, desired_radius_m, max_offset_m, *, adaptive=False, min_radius_m=0.0):
    """Round corners; adaptive=True clamps per-corner to local space instead of aborting all."""
    from curve_speed import _simplify

    original = resample_polyline(points, spacing_m)

    def curvature_metrics(path):
        segments = np.diff(path, axis=0)
        a, b = segments[:-1], segments[1:]
        denominator = np.linalg.norm(a, axis=1)*np.linalg.norm(b, axis=1)*np.linalg.norm(a+b, axis=1)
        if np.any(denominator < 1e-12):
            return None, 0.
        curvature = 2*np.abs(a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0])/denominator
        maximum = float(np.max(curvature)) if len(curvature) else 0.
        return maximum, 1/maximum if maximum > 1e-6 else None

    source_curvature, source_radius = curvature_metrics(original)
    detail = dict(source="GEOMETRIC", desired_radius_m=desired_radius_m,
                  max_offset_m=max_offset_m, rounded=False, limited_corners=0,
                  clamped_corners=0, status="unchanged", reason="already_smooth",
                  original_min_radius_m=source_radius, achieved_min_radius_m=source_radius,
                  max_curvature_per_m=source_curvature)
    if desired_radius_m <= 0 or max_offset_m <= 0:
        detail['reason'] = 'disabled'
        return original, detail
    if source_curvature is None:
        detail.update(status='unachievable', reason='degenerate_reversal_kept_original')
        return original, detail
    if len(original) < 3 or source_curvature <= 1 / desired_radius_m:
        return original, detail
    simplify_offset = min(.02, max_offset_m / 4)
    # Simplify deduplicated raw points before resampling so artificial 3 cm
    # samples near vertices never create tiny stub legs that crush corner radii.
    raw = np.asarray(points, dtype=np.float64).reshape((-1, 2))
    deduped = [raw[0]]
    for pt in raw[1:]:
        if float(np.linalg.norm(pt - deduped[-1])) > 1e-6:
            deduped.append(pt)
    path = _simplify(np.asarray(deduped, dtype=np.float64), simplify_offset)
    delta = np.diff(path, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    units = delta / lengths[:, None]
    result = [path[0]]
    for i in range(1, len(path) - 1):
        u, v = units[i - 1], units[i]
        angle = math.atan2(float(u[0]*v[1] - u[1]*v[0]), float(u @ v))
        if abs(angle) < 1e-4 or abs(angle) > math.pi - .01:
            result.append(path[i])
            detail['limited_corners'] += int(abs(angle) > math.pi - .01)
            continue
        tangent = math.tan(abs(angle) / 2)
        prev_budget = (.95 if i == 1 else .495) * lengths[i - 1]
        next_budget = (.95 if i == len(path) - 2 else .495) * lengths[i]
        available = min(min(prev_budget, next_budget) / tangent,
                        (max_offset_m-simplify_offset) / (1 / math.cos(angle / 2) - 1))
        if available < desired_radius_m - 1e-6:
            if not adaptive:
                detail['limited_corners'] += 1
                continue
            if available < max(spacing_m, min_radius_m) - 1e-6:
                detail['limited_corners'] += 1
                if available < spacing_m:
                    result.append(path[i])
                    continue
            radius = min(desired_radius_m, available)
            detail['clamped_corners'] += 1
        else:
            radius = desired_radius_m
        entry = path[i] - radius * tangent * u
        centre = entry + math.copysign(radius, angle) * np.array([-u[1], u[0]])
        start = math.atan2(entry[1] - centre[1], entry[0] - centre[0])
        angles = np.linspace(start, start + angle, max(3, math.ceil(abs(angle)*radius/spacing_m)+1))
        result.extend(centre + radius * np.column_stack((np.cos(angles), np.sin(angles))))
        detail['rounded'] = True
    if not adaptive and detail['limited_corners']:
        detail.update(rounded=False, status='unachievable',
                      reason='radius_exceeds_local_space_or_offset_kept_original')
        return original, detail
    result.append(path[-1])
    result = np.asarray(result)
    achieved_curvature, achieved_radius = curvature_metrics(resample_polyline(result, spacing_m))
    if achieved_curvature is None or (not adaptive and achieved_curvature > 1.05 / desired_radius_m):
        detail.update(rounded=False, status='unachievable',
                      reason='discrete_curve_constraint_kept_original')
        return original, detail
    status = 'rounded' if detail['rounded'] else 'unchanged'
    reason = 'requested_radius_fits' if detail['rounded'] else 'already_smooth'
    if adaptive and detail['limited_corners']:
        status = 'clamped'
        reason = 'below_min_radius_locally_clamped'
    elif adaptive and detail['clamped_corners']:
        status = 'clamped'
        reason = 'locally_clamped_to_space'
    detail.update(status=status, reason=reason,
                  achieved_min_radius_m=achieved_radius, max_curvature_per_m=achieved_curvature)
    return result, detail


class VelocityEstimator:
    """用短窗口直线拟合估计平移速度，抑制鱼尾逐帧摆动和单帧尖峰。"""

    def __init__(
        self,
        history_seconds=0.40,
        min_span_seconds=0.12,
        min_samples=3,
        blend=0.45,
        max_speed_mps=0.80,
        reject_overspeed=False,
        robust_floor_m=0.,
    ):
        self.history_seconds = float(history_seconds)
        self.min_span_seconds = float(min_span_seconds)
        self.min_samples = int(min_samples)
        self.blend = float(np.clip(blend, 0.0, 1.0))
        self.max_speed_mps = float(max_speed_mps)
        self.reject_overspeed = reject_overspeed
        self.robust_floor_m = robust_floor_m
        self.reset()

    def reset(self, position=None, timestamp=None):
        self._history = deque()
        self.velocity = None
        if position is not None and timestamp is not None:
            self._history.append(
                (float(timestamp), np.asarray(position, dtype=np.float64).reshape(2))
            )

    def update(self, position, timestamp):
        now = float(timestamp)
        current = np.asarray(position, dtype=np.float64).reshape(2)
        if not np.isfinite(current).all() or not math.isfinite(now):
            return None if self.velocity is None else self.velocity.copy()

        if self._history and now <= self._history[-1][0]:
            return None if self.velocity is None else self.velocity.copy()
        self._history.append((now, current.copy()))
        while self._history and now - self._history[0][0] > self.history_seconds:
            self._history.popleft()
        if len(self._history) < self.min_samples:
            return None if self.velocity is None else self.velocity.copy()

        times = np.asarray([sample[0] for sample in self._history], dtype=np.float64)
        positions = np.asarray([sample[1] for sample in self._history], dtype=np.float64)
        span = float(times[-1] - times[0])
        if span < self.min_span_seconds:
            return None if self.velocity is None else self.velocity.copy()

        centred_t = times - float(np.mean(times))
        denominator = float(np.dot(centred_t, centred_t))
        if denominator <= 1e-9:
            return None if self.velocity is None else self.velocity.copy()
        raw_velocity = np.sum(
            centred_t[:, None] * positions, axis=0
        ) / denominator
        if self.robust_floor_m and len(times)>=5:
            # One Huber re-fit: de-weight isolated position spikes without
            # lengthening the window or imposing an acceleration limit.
            residual=positions-positions.mean(axis=0)-centred_t[:,None]*raw_velocity
            errors=np.linalg.norm(residual-np.median(residual,axis=0),axis=1)
            cutoff=max(self.robust_floor_m,2.5*float(np.median(errors)))
            weights=cutoff/np.maximum(cutoff,errors)
            dt=times-np.average(times,weights=weights)
            raw_velocity=(weights*dt) @ positions / np.dot(weights,dt*dt)
        raw_speed = float(np.linalg.norm(raw_velocity))
        if not np.isfinite(raw_velocity).all():
            return None if self.velocity is None else self.velocity.copy()

        # 超过机器鱼物理可能范围的结果来自色块跳变；不让它污染制动判断。
        if raw_speed > self.max_speed_mps:
            if self.reject_overspeed:
                self.reset(current, now)
                return None
            if self.velocity is not None:
                return self.velocity.copy()
            raw_velocity *= self.max_speed_mps / max(raw_speed, 1e-9)

        if self.velocity is None:
            self.velocity = raw_velocity
        else:
            self.velocity = (
                self.blend * raw_velocity + (1.0 - self.blend) * self.velocity
            )
        return self.velocity.copy()


class PathGuidance:
    """Metric path association, heading reference and forward-speed target."""

    @classmethod
    def from_config(cls, control, **options):
        settings = dict(control['guidance'])
        return cls(k_f=settings.pop('cross_track_gain'),
                   min_speed_target_mps=settings.pop('min_speed_mps'),
                   **settings, **options)

    def __init__(
        self,
        spacing_m=0.03,
        lookahead_m=0.24,
        min_lookahead_m=0.10,
        full_attraction_error_m=0.18,
        curve_preview_m=0.32,
        estimated_min_turn_radius_m=0.20,
        left_turn_radius_m=None,
        right_turn_radius_m=None,
        max_x_error_m=(1.0 / 3.0),
        arrival_radius_m=0.20,
        brake_radius_m=0.40,
        search_ahead_m=0.45,
        k_f=1.20,
        k_psi=2.40,
        k_kappa=0.80,
        r_max_rps=3.00,
        cruise_speed_mps=0.14,
        min_speed_target_mps=0.06,
        curve_speed_planner=None,
        max_curve_heading_deg=22.0,
        cross_track_filter_s=0.35,
        heading_reference_rate_deg_s=35.0,
        desired_turn_radius_m=0.0,
        path_smoothing_offset_m=0.15,
        adaptive_rounding=True,
        min_turn_radius_m=0.50,
        reverse_decel_mps2=0.03,
        heading_lookahead_s=2.6,
        lateral_damping_s=0.85,
        turn_budget_rps=0.11,
        fix_speed_mps=0.19,
        fix_slack_m=0.014,
        cross_track_integral_gain=0.0,
        max_cross_track_integral_deg=16.0,
    ):
        self.spacing_m = float(spacing_m)
        self.lookahead_m = float(lookahead_m)
        self.min_lookahead_m = min(
            self.lookahead_m, float(min_lookahead_m)
        )
        self.full_attraction_error_m = max(
            1e-6, float(full_attraction_error_m)
        )
        self.curve_preview_m = max(self.spacing_m, float(curve_preview_m))
        # Nominal curvature scale only; this is not a measured turning envelope.
        self.estimated_min_turn_radius_m = max(
            0.01, float(estimated_min_turn_radius_m)
        )
        self.left_turn_radius_m = self._validated_turn_radius(
            left_turn_radius_m
        )
        self.right_turn_radius_m = self._validated_turn_radius(
            right_turn_radius_m
        )
        self.max_x_error_m = max(0.01, float(max_x_error_m))
        self.arrival_radius_m = float(arrival_radius_m)
        self.brake_radius_m = max(
            self.arrival_radius_m, float(brake_radius_m)
        )
        self.search_ahead_m = float(search_ahead_m)
        # Geometry produces a reference; yaw feedback comes only from IMU.
        self.k_f = max(0.0, float(k_f))
        self.k_psi = max(0.0, float(k_psi))
        self.k_kappa = max(0.0, float(k_kappa))
        self.r_max_rps = max(1e-3, float(r_max_rps))
        self._cruise_speed_mps = max(0.0, float(cruise_speed_mps))
        self.min_speed_target_mps = float(min_speed_target_mps)
        if not 0 <= self.min_speed_target_mps <= self._cruise_speed_mps:
            raise ValueError("Minimum guidance speed must be within the cruise speed")
        self.body_heading = None
        self.curve_speed_planner = curve_speed_planner
        self.max_curve_heading_rad = math.radians(max(0., float(max_curve_heading_deg)))
        self.cross_track_filter_s = max(0., float(cross_track_filter_s))
        self.cross_track_integral_gain = max(0., float(cross_track_integral_gain))
        self.max_cross_track_integral_rad = math.radians(max(0., float(max_cross_track_integral_deg)))
        self.heading_reference_rate_rps = math.radians(max(0., float(heading_reference_rate_deg_s)))
        self.desired_turn_radius_m = max(0., float(desired_turn_radius_m))
        self.path_smoothing_offset_m = max(0., float(path_smoothing_offset_m))
        self.adaptive_rounding = adaptive_rounding
        self.min_turn_radius_m = min_turn_radius_m
        self.reverse_decel_mps2 = reverse_decel_mps2
        self.heading_lookahead_s = heading_lookahead_s
        self.lateral_damping_s = lateral_damping_s
        self.turn_budget_rps = turn_budget_rps
        self.fix_speed_mps = fix_speed_mps
        self.fix_slack_m = fix_slack_m
        self.clear()

    @property
    def cruise_speed_mps(self):
        return self._cruise_speed_mps

    @cruise_speed_mps.setter
    def cruise_speed_mps(self, value):
        speed = max(0.0, float(value))
        self._cruise_speed_mps = speed
        if self.prepared:
            self._speed_envelope = self._build_speed_envelope()
            if self.curve_speed_planner is not None:
                self.curve_speed_planner.prepare(self.path, self.cumulative, self._cruise_speed_mps)

    @staticmethod
    def _validated_turn_radius(radius_m):
        if radius_m is None:
            return None
        radius_m = float(radius_m)
        if not math.isfinite(radius_m) or radius_m <= 0.0:
            raise ValueError("实测转圈半径必须大于零")
        return radius_m

    def set_turn_radius(self, direction, radius_m):
        """运行中更新一侧 HYBRID 满转实测半径。"""
        direction = str(direction).upper()
        radius_m = self._validated_turn_radius(radius_m)
        if direction == "LEFT":
            self.left_turn_radius_m = radius_m
        elif direction == "RIGHT":
            self.right_turn_radius_m = radius_m
        else:
            raise ValueError(f"未知转向方向：{direction}")

    def _turn_radius_for_curvature(self, curvature_per_m):
        if curvature_per_m > 0.0 and self.left_turn_radius_m is not None:
            return self.left_turn_radius_m, "MEASURED_LEFT"
        if curvature_per_m < 0.0 and self.right_turn_radius_m is not None:
            return self.right_turn_radius_m, "MEASURED_RIGHT"
        return self.estimated_min_turn_radius_m, "ESTIMATED"

    def clear(self):
        if self.curve_speed_planner is not None:self.curve_speed_planner.reset()
        self.path = None
        self.cumulative = None
        self.progress_m = 0.0
        self.segment_index = 0
        self.last_result = None
        self.body_heading = None
        self._filtered_cross_track = None
        self._cross_track_integral = 0.0
        self._reference_timestamp = None
        self._heading_reference = None
        self._accepted_position = None
        self._accepted_speed = 0.
        self._speed_envelope = None
        self.tight_bends = []
        self.path_geometry = dict(source="GEOMETRIC", rounded=False)

    @property
    def prepared(self):
        return self.path is not None

    def prepare_geometry(self, path_points):
        self.path_geometry = dict(source="GEOMETRIC", rounded=False)
        planner = self.curve_speed_planner
        if planner is None or planner.profile is None:
            path_points, self.path_geometry = round_polyline(
                path_points, self.spacing_m, self.desired_turn_radius_m,
                self.path_smoothing_offset_m, adaptive=self.adaptive_rounding,
                min_radius_m=self.min_turn_radius_m)
        else:
            path_points = planner.round_path(path_points, self.spacing_m, self.cruise_speed_mps)
        self.path = resample_polyline(path_points, self.spacing_m)
        segments = np.diff(self.path, axis=0)
        lengths = np.linalg.norm(segments, axis=1)
        self.cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
        self._arc_mid = .5 * (self.cumulative[:-1] + self.cumulative[1:])
        self._path_angles = np.unwrap(np.arctan2(-segments[:, 1], segments[:, 0]))
        # Circumradius of each three-point window; a reversal is a zero-radius cusp.
        turns = np.abs(np.diff(self._path_angles))
        radii = np.full(len(turns), np.inf)
        np.divide(np.linalg.norm(segments[:-1]+segments[1:],axis=1), 2*np.abs(np.sin(turns)),
                  out=radii, where=turns>1e-8)
        radii[turns >= math.pi-1e-8] = 0.
        tight = np.flatnonzero(radii < self.min_turn_radius_m-1e-9)
        self.tight_bends = []
        for run in np.split(tight,np.flatnonzero(np.diff(tight)>1)+1):
            if run.size:
                i = run[np.argmin(radii[run])]
                self.tight_bends.append((int(i)+1,float(radii[i])))
        if planner is not None:
            planner.prepare(self.path, self.cumulative, self.cruise_speed_mps)

    def start(self, path_points, position, timestamp, initial_heading, *, initial_speed_mps=None):
        previous_path, previous_progress = self.path, self.progress_m
        self.prepare_geometry(path_points)
        self._speed_envelope = self._build_speed_envelope()
        self.progress_m = 0.0
        self.segment_index = 0
        self.last_result = None
        self.body_heading = _unit(initial_heading)
        self._initial_progress(position, self.body_heading)
        if (previous_path is not None and previous_path.shape == self.path.shape
                and np.allclose(previous_path, self.path) and previous_progress > self.progress_m
                and np.linalg.norm(np.asarray(position) - self._point_at(previous_progress))
                    <= np.linalg.norm(np.asarray(position) - self._point_at(self.progress_m)) + self.spacing_m):
            self.progress_m = previous_progress
            self.segment_index = min(len(self.path)-2, np.searchsorted(
                self.cumulative, self.progress_m, side='right')-1)
        self._filtered_cross_track = None
        self._cross_track_integral = 0.0
        self._accepted_position = None
        self._accepted_speed = 0.
        self._reference_timestamp = float(timestamp)
        self._heading_reference = math.atan2(-float(self.body_heading[1]), float(self.body_heading[0]))
        return self.update(position,timestamp,body_heading=self.body_heading,speed_mps=initial_speed_mps)

    def accepts_position(self, position, timestamp):
        """Pure check against the last accepted fix, before fitting velocity."""
        if self._accepted_position is None:
            return True
        dt = timestamp - self._reference_timestamp
        # The low-speed trial bound must not impose a new cruise-speed limit.
        limit = max(self.fix_speed_mps, 2*self.cruise_speed_mps, self._accepted_speed + .04)
        return dt > 0 and np.linalg.norm(position-self._accepted_position) <= (
            self.fix_slack_m + dt*limit)

    def update(
        self,
        position,
        timestamp,
        speed_mps=None,
        velocity=None,
        body_heading=None,
        body_yaw_rate_rps=0.0,
    ):
        """Use a fresh metric position and explicitly supplied IMU heading."""
        if not self.prepared:
            raise RuntimeError("轨迹尚未准备")
        current = np.asarray(position, dtype=np.float64).reshape(2)
        if not np.isfinite(current).all():
            raise ValueError("当前位置无效")
        now = float(timestamp)
        if not math.isfinite(now):
            raise ValueError("采样时间无效")
        if body_heading is None:
            raise RuntimeError("IMU yaw is unavailable; position course is not a heading")
        heading = _unit(body_heading)
        if not self.accepts_position(current, now):
            return dict(self.last_result, position_accepted=False)
        dt = now - self._reference_timestamp
        speed_valid = speed_mps is not None and math.isfinite(float(speed_mps))
        measured_speed_mps = max(0., float(speed_mps)) if speed_valid else 0.
        speed_cap = max(self.fix_speed_mps, 2*self.cruise_speed_mps, self._accepted_speed)
        step = min(self.search_ahead_m, dt*(min(measured_speed_mps, speed_cap)+.05))
        self._project_connected(current, step)
        self._accepted_position = current.copy()
        self._accepted_speed = measured_speed_mps
        closest = self._point_at(self.progress_m)
        cross_track_m = float(np.linalg.norm(current - closest))
        off_path_ratio = float(np.clip(
            cross_track_m / self.full_attraction_error_m, 0.0, 1.0
        ))

        total_path_m = float(self.cumulative[-1])
        psi_path = float(self._angle_at(self.progress_m))
        near_tangent = np.array((math.cos(psi_path), -math.sin(psi_path)))
        path_curve_angle_rad, curve_measure_span_m = self._curve_at(self.progress_m)
        path_curvature_per_m = path_curve_angle_rad / curve_measure_span_m
        turn_radius_m, turn_radius_source = self._turn_radius_for_curvature(
            path_curvature_per_m
        )
        radius_scale = max(turn_radius_m, self.desired_turn_radius_m)
        path_curve_severity = min(1., abs(path_curvature_per_m) * radius_scale)

        # 根据前方曲率和离轨距离，在配置的最大／最小前视之间连续调整。
        lookahead_demand = max(path_curve_severity, off_path_ratio)
        active_lookahead_m = (
            self.lookahead_m
            - (self.lookahead_m - self.min_lookahead_m) * lookahead_demand
        )
        lookahead_distance = min(
            total_path_m, self.progress_m + active_lookahead_m
        )
        lookahead = self._point_at(lookahead_distance)
        self.body_heading = heading.copy()
        target = lookahead - current
        body_forward_m = float(heading @ target)
        body_left_m = float(heading[1]*target[0]-heading[0]*target[1])
        psi_body = math.atan2(-heading[1], heading[0])
        v_along_mps, v_cross_mps, course_error_deg, sideslip_deg = self._motion_at(
            velocity, near_tangent, psi_path, psi_body)
        offset = current - closest
        signed_cross_track_error_m = float(near_tangent[0]*offset[1]-near_tangent[1]*offset[0])
        cross_track_rate_mps = self._filter_cross_track(signed_cross_track_error_m, dt)
        lead_speed = measured_speed_mps if v_along_mps is None else v_along_mps
        raw_psi_ref, curve_heading, cross_track_feedback = self._tangent_reference(
            psi_path, lead_speed, v_cross_mps or 0., dt)
        psi_ref, reference_rate_limited = self._limit_heading_reference(raw_psi_ref, dt)
        self._reference_timestamp = now
        heading_error_rad=wrap_to_pi(psi_ref-psi_body)
        heading_feedback=self.k_psi*heading_error_rad
        curve_term=self.k_kappa*measured_speed_mps*path_curvature_per_m
        curve_feedforward=float(np.clip(curve_term/self.r_max_rps,-1.,1.))
        r_cmd=heading_feedback+curve_term
        steering_demand=float(np.clip(r_cmd/self.r_max_rps,-1.,1.))
        x_error_m = steering_demand * self.max_x_error_m
        control_severity = abs(steering_demand)
        endpoint_distance = float(np.linalg.norm(current - self.path[-1]))
        remaining = max(0.0, float(self.cumulative[-1]) - self.progress_m)
        drive_distance = max(remaining, endpoint_distance)
        arrived = (
            endpoint_distance <= self.arrival_radius_m
            and remaining <= self.arrival_radius_m
        )
        speed_target_mps, curve_speed = self._speed_target(raw_psi_ref - psi_body, drive_distance)
        result = {
            "heading_policy": "tangent",
            "position_accepted": True,
            "position_sample_time": now,
            "curve_speed": curve_speed,
            "path_geometry": self.path_geometry,
            "cross_m": x_error_m,
            "x_error_m": x_error_m,
            "body_left_m": body_left_m,
            "body_forward_m": body_forward_m,
            "heading_error_deg": math.degrees(heading_error_rad),
            "v_along_mps": v_along_mps,
            "v_cross_mps": v_cross_mps,
            "course_error_deg": course_error_deg,
            "sideslip_deg": sideslip_deg,
            "steering_error_deg": math.degrees(heading_error_rad),
            # 固件用这一无量纲量连续混合直线/满转动力；它与本次真正
            # 下发的总转向需求一致，不再单独用曲率把推进削到 20%。
            "curve_severity": control_severity,
            "path_curve_severity": path_curve_severity,
            "curve_speed_radius_scale_m": radius_scale,
            "path_curve_angle_deg": math.degrees(path_curve_angle_rad),
            "path_curvature_per_m": path_curvature_per_m,
            "curve_measure_span_m": curve_measure_span_m,
            "curve_feedforward": curve_feedforward,
            "heading_feedback": heading_feedback,
            "cross_track_feedback": cross_track_feedback,
            "cross_track_integral_deg": math.degrees(self._cross_track_integral),
            "filtered_cross_track_error_m": self._filtered_cross_track,
            "curve_heading_feedforward_deg": math.degrees(curve_heading),
            "raw_psi_ref_rad": raw_psi_ref,
            "reference_rate_limited": reference_rate_limited,
            "psi_path_rad": wrap_to_pi(psi_path),
            "psi_body_rad": psi_body,
            "psi_ref_rad": psi_ref,
            "r_cmd_rps": r_cmd,
            "cross_track_rate_mps": cross_track_rate_mps,
            "speed_target_mps": speed_target_mps,
            "steering_demand": steering_demand,
            "estimated_min_turn_radius_m": self.estimated_min_turn_radius_m,
            "turn_radius_m": turn_radius_m,
            "turn_radius_source": turn_radius_source,
            "cross_track_m": cross_track_m,
            "signed_cross_track_error_m": signed_cross_track_error_m,
            "control_severity": control_severity,
            "curve_direction": (
                "LEFT" if path_curve_angle_rad > math.radians(3.0)
                else "RIGHT" if path_curve_angle_rad < math.radians(-3.0)
                else "STRAIGHT"
            ),
            "heading": heading.copy(),
            "heading_source": "IMU_YAW",
            "lookahead_m": active_lookahead_m,
            "lookahead_demand": lookahead_demand,
            "off_path_ratio": off_path_ratio,
            "max_x_error_m": self.max_x_error_m,
            "lookahead_point": lookahead.copy(),
            "closest_point": closest.copy(),
            "along_m": self.progress_m,
            "dist_m": remaining,
            "drive_distance_m": drive_distance,
            "end_distance_m": endpoint_distance,
            "speed_mps": measured_speed_mps if speed_valid else None,
            "brake_distance_m": self.brake_radius_m,
            "brake_request": arrived,
            "seg_index": self.segment_index,
            "arrived": arrived,
            "settled": arrived,
        }
        self.last_result = result
        return result

    def _angle_at(self, arc_m):
        return np.interp(arc_m, self._arc_mid, self._path_angles)

    def _curve_at(self, arc_m):
        # Average tangent change over a short span to suppress drawing jitter.
        before = np.maximum(0., arc_m - .12)
        after = np.minimum(self.cumulative[-1], arc_m + .12)
        return self._angle_at(after) - self._angle_at(before), np.maximum(self.spacing_m, after - before)

    def _build_speed_envelope(self):
        s = self.cumulative
        turn, span = self._curve_at(s)
        curvature = np.abs(turn / span)
        # Look forward across the smoothing half-window (0.15 m) so the speed
        # cap reaches curve speed AT arc entry instead of 15 cm inside the bend.
        window = max(1, int(round(.15 / max(self.spacing_m, 1e-3))))
        if window > 1 and len(curvature) > 1:
            curvature = np.maximum.reduce([
                np.concatenate((curvature[k:], np.full(k, curvature[-1])))
                for k in range(min(window + 1, len(curvature)))
            ])
        # v * |curvature| is yaw rate. Preserve rudder flow even if the
        # requested geometry would exceed the nominal turn budget at the floor.
        yaw_at_cruise = self.cruise_speed_mps * curvature
        caps = self.cruise_speed_mps * self.turn_budget_rps / np.maximum(self.turn_budget_rps, yaw_at_cruise)
        envelope = np.clip(caps, self.min_speed_target_mps, self.cruise_speed_mps)
        for i in range(len(s) - 2, -1, -1):
            next_cap = math.sqrt(envelope[i+1]**2 + 2*self.reverse_decel_mps2*(s[i+1] - s[i]))
            envelope[i] = min(envelope[i], next_cap)
        return envelope

    def _speed_target(self, heading_error, drive_distance):
        cap = float(np.interp(self.progress_m, self.cumulative, self._speed_envelope))
        alignment = max(0., math.cos(heading_error))
        floor = self.min_speed_target_mps
        target = floor + (cap - floor) * (.45 + .55 * alignment**2)
        # Approach continuously; arrival itself is a separate brake request.
        if drive_distance < self.brake_radius_m:
            target = min(target, self.cruise_speed_mps * drive_distance / self.brake_radius_m)
        curve_speed = {'enabled': False, 'active': False, 'status': 'disabled'}
        if self.curve_speed_planner is not None:
            target, curve_speed = self.curve_speed_planner.limit(self.progress_m, target, self.cruise_speed_mps)
        return max(floor, target), curve_speed

    @staticmethod
    def _motion_at(velocity, tangent, psi_path, psi_body):
        motion = np.asarray(velocity, dtype=float)
        if motion.shape != (2,) or not np.isfinite(motion).all():
            return None, None, None, None
        along = float(motion @ tangent)
        # Positive lateral speed increases signed cross-track error.
        lateral = float(tangent[0]*motion[1] - tangent[1]*motion[0])
        if np.linalg.norm(motion) < .02:
            return along, lateral, None, None
        course = math.atan2(-motion[1], motion[0])
        return along, lateral, math.degrees(wrap_to_pi(course-psi_path)), math.degrees(wrap_to_pi(course-psi_body))

    def _filter_cross_track(self, error, dt):
        if self._filtered_cross_track is None:
            self._filtered_cross_track = error
            return 0.
        alpha = 1. if self.cross_track_filter_s <= 0 else -math.expm1(-dt/self.cross_track_filter_s)
        change = alpha * (error - self._filtered_cross_track)
        self._filtered_cross_track += change
        return change / dt

    def _tangent_reference(self, psi_path, speed, lateral_speed, dt=0.0):
        lead_speed = float(np.clip(speed, self.min_speed_target_mps, self.cruise_speed_mps))
        lead_m = min(self.curve_preview_m, lead_speed * self.heading_lookahead_s)
        turn = self._angle_at(self.progress_m + lead_m) - psi_path
        lead = float(np.clip(turn, -self.max_curve_heading_rad, self.max_curve_heading_rad))
        lateral_error = self._filtered_cross_track + self.lateral_damping_s * lateral_speed
        base_correction = math.atan(self.k_f * lateral_error)
        if (self.cross_track_integral_gain > 0. and self.max_cross_track_integral_rad > 0.
                and dt > 0. and speed >= .5 * self.min_speed_target_mps):
            candidate = float(np.clip(
                self._cross_track_integral + self.cross_track_integral_gain * self._filtered_cross_track * dt,
                -self.max_cross_track_integral_rad, self.max_cross_track_integral_rad))
            combined = base_correction + candidate
            if abs(combined) <= .9 or (self._filtered_cross_track * self._cross_track_integral < 0.):
                self._cross_track_integral = candidate
        correction = float(np.clip(base_correction + self._cross_track_integral, -.9, .9))
        return wrap_to_pi(psi_path + lead + correction), lead, correction

    def _limit_heading_reference(self, target, dt):
        change = wrap_to_pi(target - self._heading_reference)
        allowed = self.heading_reference_rate_rps * dt
        self._heading_reference = wrap_to_pi(self._heading_reference + float(np.clip(change, -allowed, allowed)))
        return self._heading_reference, abs(change) > allowed + 1e-9

    def _project_connected(self, position, step):
        """Score only points *inside* the reachable, connected arc interval."""
        lo = max(0., self.progress_m - .5*step)
        hi = min(self.cumulative[-1], self.progress_m + step)
        i = min(len(self.path)-2, max(0, int(np.searchsorted(self.cumulative, lo, 'right'))-1))
        j = min(len(self.path)-1, int(np.searchsorted(self.cumulative, hi, 'right')))
        arc = self.cumulative[i:j]
        lengths = np.diff(self.cumulative[i:j+1])
        units = (self.path[i+1:j+1]-self.path[i:j])/lengths[:, None]
        s = np.clip(arc+np.sum((position-self.path[i:j])*units, axis=1),
                    np.maximum(lo, arc), np.minimum(hi, self.cumulative[i+1:j+1]))
        residual = self.path[i:j] + (s-arc)[:, None]*units - position
        nearest = int(np.argmin(np.sum(residual**2, axis=1)))
        self.progress_m = float(s[nearest])
        self.segment_index = i+nearest

    def _initial_progress(self, position, heading):
        """Acquire the nearby path branch when starting/resuming in mid-route."""
        current = np.asarray(position, dtype=float).reshape(2)
        if not np.isfinite(current).all():
            raise ValueError("当前位置无效")
        segments = np.diff(self.path, axis=0)
        lengths = np.linalg.norm(segments, axis=1)
        ratios = np.clip(np.sum((current-self.path[:-1])*segments, axis=1)/lengths**2, 0., 1.)
        projections = self.path[:-1]+ratios[:, None]*segments
        distances = np.linalg.norm(projections-current, axis=1)
        nearby = np.flatnonzero(distances <= float(np.min(distances))+self.spacing_m)
        alignment = (segments[nearby]/lengths[nearby, None]) @ heading
        scores = distances[nearby]**2+(self.spacing_m*(1.-alignment))**2
        index = int(nearby[int(np.argmin(scores))])
        self.progress_m = float(self.cumulative[index]+ratios[index]*lengths[index])
        self.segment_index = index

    def _point_at(self, distance_m):
        distance = float(np.clip(distance_m, 0.0, self.cumulative[-1]))
        index = min(
            len(self.path) - 2,
            max(0, int(np.searchsorted(
                self.cumulative, distance, side="right"
            )) - 1),
        )
        segment_length = float(self.cumulative[index + 1] - self.cumulative[index])
        ratio = 0.0 if segment_length <= 1e-9 else (
            distance - float(self.cumulative[index])
        ) / segment_length
        return self.path[index] + ratio * (self.path[index + 1] - self.path[index])
