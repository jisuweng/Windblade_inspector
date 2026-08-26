"""ROS-independent persistent tracker for active blade bbox geometry."""

from collections import deque
import math

import numpy as np

from .blade_geometry import BladeGeometry


_EPS = 1.0e-9


def _unit(value):
    vector = np.asarray(value, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if not np.isfinite(norm) or norm <= _EPS:
        return None
    return vector / norm


class BladeBBoxTracker:
    """Own the active cloud accumulation and blade bbox lifecycle.

    ``config`` is the existing planner configuration object.  It is deliberately
    injected by the ROS adapter so the core neither reads parameters nor imports
    ROS.  Timestamps are represented as ``(secs, nsecs)`` tuples.
    """

    STATUS_BUILDING = "BUILDING"
    STATUS_FINISHED = "FINISHED"

    def __init__(self, config):
        self.config = config
        self._history = deque(maxlen=int(config.s_max_smooth_window))
        self.reset()

    def reset(self, blade_id=None):
        if blade_id is not None:
            self.blade_id = int(blade_id)
        elif not hasattr(self, "blade_id"):
            self.blade_id = int(getattr(self.config, "front_blade_id", 1))
        self.initial_cloud_buffer = deque()
        self.initial_accumulation_start_time = None
        self.accumulated_points = np.empty((0, 3), dtype=np.float64)
        self.initialized = False
        self.frozen = False
        self.status = self.STATUS_BUILDING
        self.frame_id = str(getattr(self.config, "static_frame_id", "map"))
        self.stamp = None
        self.last_cloud_stamp = None
        self.last_extension_stamp = None
        self.origin = self.u_span = self.u_chord = self.u_normal = None
        self.s_min = self.s_max = None
        self.c_min = self.c_max = None
        self.h_min = self.h_max = None
        self.locked_flight_bounds = None
        self.stable_candidate_since = None
        self.last_stability_length = None
        self.no_new_count = 0
        self.initial_uav_s = None
        self.max_uav_s = None
        self.yellow_observations = {}
        self.yellow_direction_early_corrected = False
        self.yellow_direction_finalized = False
        self.yellow_direction_reference_span = None
        self.yellow_progressive_last_point_count = 0
        self.yellow_progressive_last_length = 0.0
        self._history.clear()

    def start_blade(self, blade_id):
        if int(blade_id) != self.blade_id:
            self.reset(blade_id)

    def freeze(self, frozen=True, stamp=None):
        if frozen and not self.initialized:
            return False
        self.frozen = bool(frozen)
        self.status = (self.STATUS_FINISHED if self.frozen
                       else self.STATUS_BUILDING)
        self.stamp = stamp or self.stamp
        self.stable_candidate_since = None
        return True

    def lock_flight_bounds(self):
        if self.initialized and self.locked_flight_bounds is None:
            self.locked_flight_bounds = self._flight_bounds()
        return self.locked_flight_bounds

    def update_cloud(self, points, *, blade_id, uav_position, origin,
                     u_span, u_chord, u_normal, frame_id, stamp,
                     stamp_seconds):
        """Consume one numeric cloud and update the persistent bbox state."""
        self.start_blade(blade_id)
        if self.frozen:
            return self.geometry()
        points = np.asarray(points, dtype=np.float64).reshape((-1, 3))
        points = points[np.all(np.isfinite(points), axis=1)]
        if not len(points):
            return self.geometry()
        self.stamp = stamp
        self.last_cloud_stamp = stamp
        if not self.initialized:
            points, ready = self._accumulate_initial(points, stamp_seconds)
            if not ready:
                return self.geometry()
            if not self._initialize(points, uav_position, origin, u_span,
                                    u_chord, u_normal, frame_id):
                return self.geometry()
            self.initial_cloud_buffer.clear()
            self.initial_accumulation_start_time = None
            return self.geometry()
        local = self._project(points)
        uav_s = float(np.dot(np.asarray(uav_position) - self.origin,
                             self.u_span))
        if self.status != self.STATUS_FINISHED:
            self._update(points, local, uav_s, stamp_seconds)
        elif getattr(self.config, "accumulate_after_finished", False):
            self._accumulate_visible(points, local,
                float(self.config.finished_accumulation_span_margin))
        return self.geometry()

    def update_active_observation(self, point_index, point, *, face_id,
                                  final=False, progressive=False):
        if str(face_id).strip().lower() != "yellow" or not self.initialized:
            return False, "非黄色活动观察或包围盒未初始化"
        point = np.asarray(point, dtype=np.float64)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            return False, "黄色观察点无效"
        self.yellow_observations[int(point_index)] = point.copy()
        return self.correct_from_yellow_observations(
            final=final, progressive=progressive)

    def correct_from_yellow_observations(self, final=True, progressive=False):
        cfg = self.config
        if not cfg.yellow_direction_correction_enabled:
            return False, "黄色观察点方向校正已关闭"
        if final and self.yellow_direction_finalized:
            return False, "黄色观察点最终方向已经校正"
        minimum = (cfg.yellow_direction_min_points if final else
                   cfg.yellow_direction_early_min_points)
        if len(self.yellow_observations) < minimum:
            return False, "黄色观察点不足%d/%d" % (
                len(self.yellow_observations), minimum)
        points = np.asarray([self.yellow_observations[key]
                             for key in sorted(self.yellow_observations)])
        centered = points - np.mean(points, axis=0)
        values, vectors = np.linalg.eigh(
            np.dot(centered.T, centered) / max(1, len(points)))
        order = np.argsort(values)
        linearity = float(values[order[-1]]) / max(
            float(values[order[-2]]), _EPS)
        candidate = _unit(vectors[:, order[-1]])
        if candidate is None or linearity < cfg.yellow_direction_min_linearity:
            return False, "黄色观察点直线性不足"
        if np.dot(candidate, self.u_span) < 0.0:
            candidate = -candidate
        raw_step = math.degrees(math.acos(float(np.clip(
            np.dot(candidate, self.u_span), -1.0, 1.0))))
        if progressive and raw_step > cfg.yellow_direction_progressive_max_step_deg:
            ratio = cfg.yellow_direction_progressive_max_step_deg / raw_step
            candidate = _unit((1.0 - ratio) * self.u_span + ratio * candidate)
        new_chord = _unit(np.cross(self.u_normal, candidate))
        new_normal = None if new_chord is None else _unit(
            np.cross(candidate, new_chord))
        if new_normal is None:
            return False, "黄色观察方向无法建立正交坐标"
        if np.dot(new_normal, self.u_normal) < 0.0:
            new_chord, new_normal = -new_chord, -new_normal
        projected = np.dot(points - self.origin, candidate)
        length = float(np.percentile(projected, 98.0) -
                       np.percentile(projected, 2.0))
        min_length = (cfg.yellow_direction_min_length if final else
                      cfg.yellow_direction_early_min_length)
        if length < min_length:
            return False, "黄色观察点覆盖长度不足"
        step = math.degrees(math.acos(float(np.clip(
            np.dot(candidate, self.u_span), -1.0, 1.0))))
        min_step = (cfg.yellow_direction_progressive_min_step_deg
                    if progressive else cfg.yellow_direction_min_angle_deg)
        max_step = (cfg.yellow_direction_progressive_max_step_deg
                    if progressive else cfg.yellow_direction_max_angle_deg)
        if step < min_step or step > max_step + 1.0e-6:
            return False, "黄色观察方向变化超出阈值"
        if self.yellow_direction_reference_span is None:
            self.yellow_direction_reference_span = self.u_span.copy()
        old_c_size, old_h_size = self.c_max-self.c_min, self.h_max-self.h_min
        offset = (0.5*(self.c_min+self.c_max)*self.u_chord +
                  0.5*(self.h_min+self.h_max)*self.u_normal)
        flight = self._flight_bounds()
        flight_offset = (0.5*(flight[0]+flight[1])*self.u_chord +
                         0.5*(flight[2]+flight[3])*self.u_normal)
        flight_c_size, flight_h_size = flight[1]-flight[0], flight[3]-flight[2]
        self.u_span, self.u_chord, self.u_normal = candidate, new_chord, new_normal
        c_center, h_center = np.dot(offset, new_chord), np.dot(offset, new_normal)
        self.c_min, self.c_max = c_center-old_c_size/2, c_center+old_c_size/2
        self.h_min, self.h_max = h_center-old_h_size/2, h_center+old_h_size/2
        fc, fh = np.dot(flight_offset, new_chord), np.dot(flight_offset, new_normal)
        self.locked_flight_bounds = (fc-flight_c_size/2, fc+flight_c_size/2,
                                     fh-flight_h_size/2, fh+flight_h_size/2)
        if final:
            root_floor = float(cfg.root_s_min)
            self.s_min = max(root_floor, float(np.percentile(projected, 2.0)))
            self.s_max = min(float(cfg.max_blade_span),
                             float(np.percentile(projected, 98.0)))
        local = self._project(self.accumulated_points)
        mask = ((local[:, 0] >= self.s_min-cfg.finished_accumulation_span_margin) &
                (local[:, 0] <= self.s_max+cfg.finished_accumulation_span_margin))
        self.accumulated_points = self._voxel(self.accumulated_points[mask])
        self._history.clear(); self._history.append(self.s_max)
        self.yellow_direction_early_corrected |= not final
        self.yellow_direction_finalized = bool(final)
        return True, "黄色观察方向已校正"

    def geometry(self):
        valid = bool(self.initialized)
        zero = (0.0, 0.0, 0.0)
        flight = self._flight_bounds() if valid else (0.0,)*4
        return BladeGeometry(
            blade_id=self.blade_id, frame_id=self.frame_id, stamp=self.stamp,
            origin=tuple(self.origin) if valid else zero,
            u_span=tuple(self.u_span) if valid else zero,
            u_chord=tuple(self.u_chord) if valid else zero,
            u_normal=tuple(self.u_normal) if valid else zero,
            s_min=float(self.s_min or 0.0), s_max=float(self.s_max or 0.0),
            blade_width_min=float(self.c_min or 0.0),
            blade_width_max=float(self.c_max or 0.0),
            blade_thickness_min=float(self.h_min or 0.0),
            blade_thickness_max=float(self.h_max or 0.0),
            flight_width_min=float(flight[0]), flight_width_max=float(flight[1]),
            flight_thickness_min=float(flight[2]), flight_thickness_max=float(flight[3]),
            valid=valid, stable=self.status == self.STATUS_FINISHED,
            frozen=self.frozen, status=self.status,
            last_cloud_stamp=self.last_cloud_stamp,
            last_extension_stamp=self.last_extension_stamp)

    def accumulated_cloud(self):
        return self.accumulated_points.copy()

    def _voxel(self, points):
        points = np.asarray(points, dtype=np.float64).reshape((-1, 3))
        voxel = float(self.config.accumulated_voxel_size)
        if voxel > 0.0 and len(points):
            keys = np.floor(points / voxel).astype(np.int64)
            _, indices = np.unique(keys, axis=0, return_index=True)
            points = points[np.sort(indices)]
        limit = int(self.config.max_accumulated_points)
        if len(points) > limit:
            points = points[np.linspace(0, len(points)-1, limit).astype(np.int64)]
        return points

    def _accumulate_initial(self, points, stamp_seconds):
        duration = float(self.config.initial_accumulation_duration)
        if duration <= 0.0:
            return self._voxel(points), True
        if (self.initial_accumulation_start_time is None or
                stamp_seconds < self.initial_accumulation_start_time):
            self.initial_cloud_buffer.clear()
            self.initial_accumulation_start_time = stamp_seconds
        self.initial_cloud_buffer.append((stamp_seconds, self._voxel(points)))
        combined = self._voxel(np.vstack([item[1]
                                          for item in self.initial_cloud_buffer]))
        return combined, stamp_seconds-self.initial_accumulation_start_time >= duration

    @staticmethod
    def _project_with(points, origin, span, chord, normal):
        delta = points - origin
        return np.column_stack((np.dot(delta, span), np.dot(delta, chord),
                                np.dot(delta, normal)))

    def _project(self, points):
        return self._project_with(points, self.origin, self.u_span,
                                  self.u_chord, self.u_normal)

    def _initialize(self, points, uav, origin, span, chord, normal, frame_id):
        origin = np.asarray(origin, dtype=np.float64)
        span, chord, normal = _unit(span), _unit(chord), _unit(normal)
        if span is None or chord is None or normal is None:
            return False
        local = self._project_with(points, origin, span, chord, normal)
        start = float(self.config.root_s_min)
        end = float(self.config.root_s_max)
        mask = ((local[:, 0] >= start) & (local[:, 0] <= end) &
                (np.abs(local[:, 1]) <= self.config.initial_chord_half_width) &
                (np.abs(local[:, 2]) <= self.config.initial_normal_half_thickness))
        if np.count_nonzero(mask) < int(self.config.initial_min_points):
            return False
        root = local[mask]
        low, high = self.config.initial_percentile_low, self.config.initial_percentile_high
        c_low, h_low = np.percentile(root[:, 1:3], low, axis=0)
        c_high, h_high = np.percentile(root[:, 1:3], high, axis=0)
        self.origin, self.u_span, self.u_chord, self.u_normal = origin, span, chord, normal
        self.s_min = start
        self.s_max = float(np.clip(np.percentile(root[:, 0], high),
                                   start+self.config.min_extension, end))
        self.c_min = float(c_low-self.config.bbox_chord_padding)
        self.c_max = float(c_high+self.config.bbox_chord_padding)
        self.h_min = float(h_low-self.config.bbox_normal_padding)
        self.h_max = float(h_high+self.config.bbox_normal_padding)
        self._ensure_cross_size()
        accepted = mask & (local[:, 0] <= self.s_max)
        self.accumulated_points = self._voxel(points[accepted])
        self.frame_id = str(frame_id or self.frame_id)
        self.initialized = True
        self.initial_uav_s = float(np.dot(np.asarray(uav)-origin, span))
        self.max_uav_s = self.initial_uav_s
        self.last_stability_length = self.s_max-self.s_min
        self._history.append(self.s_max)
        return True

    def _ensure_cross_size(self):
        minimum = float(self.config.min_bbox_cross_size)
        if self.c_max-self.c_min < minimum:
            center = 0.5*(self.c_min+self.c_max); self.c_min=center-minimum/2; self.c_max=center+minimum/2
        if self.h_max-self.h_min < minimum:
            center = 0.5*(self.h_min+self.h_max); self.h_min=center-minimum/2; self.h_max=center+minimum/2

    def _flight_bounds(self):
        if self.locked_flight_bounds is not None:
            return tuple(self.locked_flight_bounds)
        c_center, h_center = 0.5*(self.c_min+self.c_max), 0.5*(self.h_min+self.h_max)
        width = max(self.c_max-self.c_min, self.config.min_bbox_cross_size)
        height = max(self.h_max-self.h_min, self.config.min_bbox_cross_size)
        flight_width = max(width*self.config.inspection_bbox_width_multiplier,
                           self.config.inspection_bbox_min_width)
        flight_height = max(height*self.config.inspection_bbox_thickness_multiplier,
                            self.config.inspection_bbox_min_thickness)
        return (c_center-flight_width/2, c_center+flight_width/2,
                h_center-flight_height/2, h_center+flight_height/2)

    def _continuous_frontier(self, values):
        candidates = np.sort(values[values > self.s_max+self.config.min_extension])
        previous, frontier = self.s_max, None
        for value in candidates:
            if value-previous > self.config.max_continuity_gap:
                break
            previous = float(value); frontier = float(value)
        return frontier

    def _update(self, points, local, uav_s, stamp_seconds):
        corridor = ((local[:, 0] >= self.s_max-self.config.continuity_backtrack) &
                    (np.abs(local[:, 1]-0.5*(self.c_min+self.c_max)) <=
                     0.5*(self.c_max-self.c_min)+self.config.chord_continuity_margin) &
                    (np.abs(local[:, 2]-0.5*(self.h_min+self.h_max)) <=
                     0.5*(self.h_max-self.h_min)+self.config.normal_continuity_margin))
        target = self._continuous_frontier(local[corridor, 0])
        extended = False
        if target is not None:
            target = float(np.clip(target, self.s_max, self.config.max_blade_span))
            self._history.append(target)
            proposed = min(max(self.s_max, float(np.mean(self._history))),
                           self.s_max+self.config.max_span_growth)
            if proposed > self.s_max+self.config.min_extension:
                self.s_max = proposed; self.last_extension_stamp = self.stamp; extended = True
        self._accumulate_visible(points, local, 0.0)
        self.max_uav_s = max(float(self.max_uav_s), uav_s)
        if extended:
            self.no_new_count = 0
        else:
            self.no_new_count += 1
        if (self.no_new_count >= self.config.finish_no_new_frames and
                uav_s >= self.s_max-self.config.finish_uav_lag):
            self.status = self.STATUS_FINISHED

    def _accumulate_visible(self, points, local, span_margin):
        mask = ((local[:, 0] >= self.s_min-span_margin) &
                (local[:, 0] <= self.s_max+span_margin) &
                (local[:, 1] >= self.c_min-self.config.chord_continuity_margin) &
                (local[:, 1] <= self.c_max+self.config.chord_continuity_margin) &
                (local[:, 2] >= self.h_min-self.config.normal_continuity_margin) &
                (local[:, 2] <= self.h_max+self.config.normal_continuity_margin))
        combined = points[mask] if not len(self.accumulated_points) else np.vstack((self.accumulated_points, points[mask]))
        self.accumulated_points = self._voxel(combined)

