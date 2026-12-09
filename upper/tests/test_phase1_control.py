"""Unit tests for Phase-1 adaptive smoothing, reverse speed envelope, and planar KF."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'vision/src'))
from control_config import load_control_config
from path_guidance import PathGuidance, round_polyline
from planar_kf import PlanarKalmanTracker


class Phase1ControlTests(unittest.TestCase):
    def test_adaptive_rounding_clamps_locally_without_discarding_whole_path(self):
        # Right angle with tight offset: non-adaptive aborts, adaptive rounds locally.
        pts = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]
        _, old_info = round_polyline(pts, 0.03, 0.68, 0.15, adaptive=False)
        self.assertEqual(old_info['status'], 'unachievable')
        path, new_info = round_polyline(pts, 0.03, 0.68, 0.15, adaptive=True, min_radius_m=0.50)
        self.assertTrue(new_info['rounded'])
        self.assertEqual(new_info['status'], 'clamped')
        self.assertGreater(new_info['clamped_corners'], 0)
        self.assertGreater(len(path), 3)

    def test_reverse_deceleration_envelope_slows_well_before_curve(self):
        cfg = load_control_config()
        g = PathGuidance.from_config(cfg)
        # 2m straight into a 90-degree curve of R=0.6m
        theta = np.linspace(-math.pi / 2, 0.0, 31)
        arc = np.column_stack((2.0 + 0.6 * np.cos(theta), 0.6 + 0.6 * np.sin(theta)))
        straight = np.column_stack((np.linspace(0.0, 1.97, 66), np.zeros(66)))
        path = np.vstack((straight, arc))
        g.start(path, [0.1, 0.0], 10.0, [1.0, 0.0], initial_speed_mps=0.14)
        self.assertIsNotNone(g._speed_envelope)
        # Far from curve: near straight speed; 0.55 m before curve entry (>37 cm): already slowing
        r_far = g.update([0.2, 0.0], 10.1, speed_mps=0.14, velocity=[0.14, 0.0], body_heading=[1.0, 0.0])
        g.start(path, [1.45, 0.0], 20.0, [1.0, 0.0], initial_speed_mps=0.14)
        r_pre = g.update([1.45, 0.0], 20.1, speed_mps=0.14, velocity=[0.14, 0.0], body_heading=[1.0, 0.0])
        self.assertLess(r_pre['speed_target_mps'], r_far['speed_target_mps'])

    def test_planar_kf_rejects_10_glare_spikes_without_dropout_and_times_out_safely(self):
        kf = PlanarKalmanTracker(accel_sigma=0.42, meas_sigma=0.008, nis_threshold=11.83, max_predict_s=0.40)
        dt = 1.0 / 30.0
        t = 0.0
        # Warm up on clean 0.10 m/s straight motion
        for i in range(20):
            pos, vel, acc, nis, gap = kf.update([0.10 * t, 0.0], t)
            self.assertTrue(acc)
            t += dt
        self.assertIsNotNone(vel)
        self.assertAlmostEqual(vel[0], 0.10, delta=0.025)

        # Inject 10 consecutive glare spikes (0.33 s < 0.40 s): all rejected, velocity stays continuous
        for i in range(10):
            pos, vel, acc, nis, gap = kf.update([0.10 * t + 0.34, -0.24], t)
            self.assertFalse(acc)
            self.assertGreater(nis, 11.83)
            self.assertIsNotNone(vel)
            self.assertLess(abs(pos[0] - 0.10 * t), 0.05)
            t += dt

        # The first clean frame is only a candidate; a second consecutive fix commits recovery.
        pos, vel, acc, nis, gap = kf.update([0.10 * t, 0.0], t)
        self.assertFalse(acc)
        self.assertIsNotNone(vel)
        self.assertEqual(kf.source,'RECOVERING')
        t += dt
        pos, vel, acc, nis, gap = kf.update([0.10 * t, 0.0], t)
        self.assertTrue(acc)
        self.assertEqual(gap, 0.0)

        # Sustained dropout > 0.40 s must return vel=None so upstream pauses safely
        for i in range(15):
            t += dt
            pos, vel, acc, nis, gap = kf.update(None, t)
        self.assertIsNone(vel)
        self.assertGreater(gap, 0.40)


if __name__ == '__main__':
    unittest.main()
