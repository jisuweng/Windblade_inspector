#!/usr/bin/env python3
import types
import unittest

import numpy as np

from wtb_perception.blade_bbox_tracker import BladeBBoxTracker


def config():
    return types.SimpleNamespace(
        front_blade_id=1, static_frame_id="map", s_max_smooth_window=3,
        accumulated_voxel_size=0.0, max_accumulated_points=1000,
        initial_accumulation_duration=1.0, initial_min_points=3,
        root_s_min=0.0, root_s_max=1.0, initial_chord_half_width=4.0,
        initial_normal_half_thickness=2.0, bound_low_percentile=2.0,
        bound_high_percentile=98.0, bbox_chord_padding=0.0,
        bbox_normal_padding=0.0, min_bbox_cross_size=0.1,
        min_extension=0.01, max_blade_span=10.0, continuity_backtrack=0.5,
        chord_continuity_margin=0.6, normal_continuity_margin=0.35,
        max_continuity_gap=0.8, max_span_growth=1.0,
        accumulate_after_finished=False, finished_accumulation_span_margin=0.0,
        inspection_bbox_width_multiplier=10.0, no_new_point_frames=3,
        finish_uav_lag=1.0, yellow_direction_correction_enabled=True,
        yellow_direction_min_points=3, yellow_direction_early_min_points=3,
        yellow_direction_min_length=0.5, yellow_direction_early_min_length=0.5,
        yellow_direction_min_linearity=2.0,
        yellow_direction_progressive_max_step_deg=15.0,
        yellow_direction_progressive_min_step_deg=0.1,
        yellow_direction_min_angle_deg=0.1, yellow_direction_max_angle_deg=45.0)


class BladeBBoxTrackerTest(unittest.TestCase):
    def test_initial_accumulation_and_reset(self):
        tracker = BladeBBoxTracker(config())
        cloud = np.asarray([[.2, .1, .1], [.4, -.1, .0], [.8, 0., .1]])
        kwargs = dict(blade_id=1, uav_position=[0, 0, 0], origin=[0, 0, 0],
                      u_span=[1, 0, 0], u_chord=[0, 1, 0], u_normal=[0, 0, 1],
                      frame_id="map", stamp=(1, 0))
        tracker.update_cloud(cloud, stamp_seconds=0.0, **kwargs)
        self.assertFalse(tracker.geometry().valid)
        tracker.update_cloud(cloud, stamp_seconds=1.0, **kwargs)
        self.assertTrue(tracker.geometry().valid)
        self.assertEqual(tracker.accumulated_cloud().shape[1], 3)
        tracker.start_blade(2)
        self.assertFalse(tracker.geometry().valid)

    def test_freeze_and_yellow_axis_correction(self):
        tracker = BladeBBoxTracker(config())
        cloud = np.asarray([[.2, .1, .1], [.4, -.1, 0.], [.8, 0., .1],
                            [.9, .05, -.1]])
        kwargs = dict(blade_id=1, uav_position=[0, 0, 0], origin=[0, 0, 0],
                      u_span=[1, 0, 0], u_chord=[0, 1, 0], u_normal=[0, 0, 1],
                      frame_id="map", stamp=(1, 0), stamp_seconds=0.0)
        tracker.update_cloud(cloud, **kwargs)
        kwargs["stamp_seconds"] = 1.0
        tracker.update_cloud(cloud, **kwargs)
        self.assertTrue(tracker.freeze(True))
        self.assertTrue(tracker.geometry().frozen)


if __name__ == "__main__":
    unittest.main()
