"""Regressions for adaptive rounding, the speed envelope, and planar KF recovery."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'vision/src'))
from control_config import load_control_config
from path_guidance import PathGuidance, round_polyline
from planar_kf import PlanarKalmanTracker
from vision_speed import VisualSpeedLoop


class GuidanceControlTests(unittest.TestCase):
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
        # Vertex at an exact sample: rounding preserves a horizontal approach.
        path = [[0., 0.], [2.10, 0.], [2.10, 1.20]]
        g.start(path, [0.1, 0.0], 10.0, [1.0, 0.0], initial_speed_mps=0.14)
        # Far from the curve: cruise. On the straight before entry (arc starts at ~1.47 m): slow continuously.
        r_far = g.update([0.12, 0.0], 10.1, speed_mps=0.14, velocity=[0.14, 0.0], body_heading=[1.0, 0.0])
        self.assertTrue(r_far['position_accepted'])
        self.assertAlmostEqual(r_far['speed_target_mps'], .14)
        results = [g.start(path, [x, 0.0], 20.0, [1.0, 0.0], initial_speed_mps=.14)
                   for x in (0.95, 1.10, 1.25)]
        targets = [r['speed_target_mps'] for r in results]
        self.assertTrue(.06 <= targets[-1] < targets[0] < r_far['speed_target_mps'])
        self.assertTrue(np.all(np.diff(targets) <= 0.))
        envelope = g._speed_envelope
        self.assertAlmostEqual(results[0]['psi_path_rad'], 0.)
        self.assertAlmostEqual(results[-1]['psi_path_rad'], 0.)
        self.assertLess(np.interp(results[0]['along_m'], g.cumulative, envelope), .14)
        self.assertGreaterEqual(float(np.min(envelope)), .06)
        self.assertTrue(np.all(-np.diff(envelope**2) <=
                               2*cfg['guidance']['reverse_decel_mps2']*np.diff(g.cumulative) + 1e-12))

    def test_tangent_arc_rounding_fits_large_90deg_and_uturn_arcs_without_stubs(self):
        cfg = load_control_config()
        g = cfg['guidance']
        _, info_l = round_polyline(
            [[0.2, 0.3], [1.7, 0.3], [1.7, 1.3]], 0.03,
            g['desired_turn_radius_m'], g['path_smoothing_offset_m'],
            adaptive=True, min_radius_m=g['min_turn_radius_m'],
        )
        self.assertTrue(info_l['rounded'])
        self.assertGreaterEqual(info_l['achieved_min_radius_m'], 0.60)
        # 0.8 m U-turn must form a ~0.39 m semicircle instead of a 4.5 cm stub.
        _, info_u = round_polyline(
            [[0.3, 0.3], [2.2, 0.3], [2.2, 1.1], [0.3, 1.1]], 0.03,
            g['desired_turn_radius_m'], g['path_smoothing_offset_m'],
            adaptive=True, min_radius_m=g['min_turn_radius_m'],
        )
        self.assertTrue(info_u['rounded'])
        self.assertGreaterEqual(info_u['achieved_min_radius_m'], 0.38)

    def test_speed_loop_coasts_on_approach_but_preserves_flow_in_turn(self):
        cfg = load_control_config()
        loop = VisualSpeedLoop(**cfg['speed'], max_age_s=cfg['feedback_max_age_s'])
        # Steady tracking at curve target keeps nominal feedforward (~10.15%).
        self.assertGreater(loop.update(0.06, 0.06, 10.0, now=10.0), 9.0)
        # A straight approach at 0.14 m/s still coasts when the target drops to 0.06 m/s.
        loop.reset()
        self.assertEqual(loop.update(0.06, 0.14, 10.0, now=10.0), 0.0)
        # Decelerating while still overspeeding must not inject positive D-term thrust.
        self.assertEqual(loop.update(0.06, 0.12, 10.1, now=10.1), 0.0)
        floor = cfg['speed']['turn_min_power_pct']
        self.assertEqual(floor, 8.0)
        self.assertEqual(loop.update(0.06, 0.14, 10.2, now=10.2, min_power_percent=floor), floor)
        self.assertEqual(loop.update(0.06, 0.14, 10.3, now=10.3, min_power_percent=floor, brake=True), 0.0)
        self.assertEqual(loop.update(0.0, 0.14, 10.4, now=10.4, min_power_percent=floor), 0.0)

        # A positive demand below the turn floor must not wind the integral down.
        loop = VisualSpeedLoop(reference_mps=0.5, kp=0., ki=10.)
        for stamp in (10.0, 10.1, 10.2):
            self.assertEqual(loop.update(0.04, 0.05, stamp, now=stamp, min_power_percent=floor), floor)
        self.assertEqual(loop.integral, 0.0)

    def test_ilos_integral_eliminates_steady_cross_track_offset_and_live_speed_rebuilds_envelope(self):
        import math
        cfg = load_control_config()
        g = PathGuidance.from_config(cfg)
        path = [[0.0, 0.0], [3.0, 0.0]]
        # Simulate a fish with a constant 10 deg heading/sideslip bias moving at 0.12 m/s.
        pos = np.array([0.0, 0.08], dtype=float)
        psi = 0.0
        bias_rad = math.radians(-10.0)
        g.start(path, pos, 0.0, [1.0, 0.0], initial_speed_mps=0.12)
        dt = 0.1
        for step in range(1, 200):
            t = step * dt
            vel = np.array([0.12 * math.cos(psi + bias_rad), -0.12 * math.sin(psi + bias_rad)])
            pos = pos + vel * dt
            r = g.update(pos, t, speed_mps=0.12, velocity=vel, body_heading=[math.cos(psi), -math.sin(psi)])
            # First-order yaw tracking of psi_ref
            err = ((r['psi_ref_rad'] - psi + math.pi) % (2.0 * math.pi)) - math.pi
            psi += 1.2 * err * dt
        self.assertLess(abs(pos[1]), 0.01)
        self.assertGreater(abs(r['cross_track_integral_deg']), 5.0)

        # Updating cruise_speed_mps live must rebuild the curvature speed envelope.
        g2 = PathGuidance.from_config(cfg)
        g2.start([[0.0, 0.0], [2.1, 0.0], [2.1, 1.2]], [0.1, 0.0], 0.0, [1.0, 0.0], initial_speed_mps=0.14)
        self.assertAlmostEqual(float(np.max(g2._speed_envelope)), 0.14)
        g2.cruise_speed_mps = 0.10
        self.assertAlmostEqual(float(np.max(g2._speed_envelope)), 0.10)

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

    def test_planar_kf_reacquire_damps_short_baseline_and_caps_seed_speed(self):
        cfg = load_control_config()
        for dt, delta, limit, expected in ((.033, [.012, .012], .8, [.06, .06]),
                                          (.033, [.06, 0.], .8, [.25, 0.]),
                                          (.033, [.05, 0.], .12, [.12, 0.]),
                                          (.25, [.03, 0.], .8, [.12, 0.])):
            with self.subTest(dt=dt, delta=delta, limit=limit):
                kf = PlanarKalmanTracker.from_config({**cfg, 'speed': {'max_speed_mps': limit}})
                kf.update([0., 0.], 1.)
                _, vel, accepted, _, _ = kf.update([0., 0.], 1.5)
                self.assertFalse(accepted)
                self.assertIsNone(vel)
                _, vel, accepted, _, _ = kf.update(delta, 1.5 + dt)
                self.assertTrue(accepted)
                np.testing.assert_allclose(vel, expected)


if __name__ == '__main__':
    unittest.main()
