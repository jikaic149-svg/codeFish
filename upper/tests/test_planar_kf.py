"""IMU-assisted prediction and occlusion recovery; pure offline numeric tests."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'vision/src'))
from planar_kf import PlanarKalmanTracker


def rotation(angle):
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,-s],[s,c]])


class PlanarKalmanTests(unittest.TestCase):
    def warmed(self,yaw=0.):
        kf=PlanarKalmanTracker()
        for i in range(30):
            stamp=10.+i*.04
            kf.update([.1*(stamp-10.),.02*(stamp-10.)],stamp,
                      yaw_cw_rad=yaw,source_id=1000+i)
        return kf

    def test_imu_bends_missing_measurement_prediction_and_preserves_sideslip(self):
        kf=self.warmed()
        now=kf.last_time;point=kf.x[:2].copy();velocity=kf.x[2:].copy()
        turn=.3;dt=.3
        pos,vel,accepted,_,gap=kf.update(None,now+dt,yaw_cw_rad=turn,source_id=2000)
        np.testing.assert_allclose(vel,rotation(turn)@velocity,atol=1e-12)
        expected=point+dt*math.sin(turn/2)/(turn/2)*rotation(turn/2)@velocity
        np.testing.assert_allclose(pos,expected,atol=1e-12)
        # Nonzero lateral motion survives; course is NOT snapped onto the fish's yaw.
        body_velocity=rotation(-turn)@vel
        self.assertGreater(body_velocity[1],.015)
        self.assertTrue(kf.imu_used)
        self.assertFalse(accepted)
        self.assertAlmostEqual(gap,dt)
        self.assertGreaterEqual(np.linalg.eigvalsh(kf.P).min(),-1e-12)

    def test_yaw_wrap_uses_short_increment(self):
        kf=self.warmed(math.radians(179.));velocity=kf.x[2:].copy()
        _,vel,_,_,_=kf.update(None,kf.last_time+.04,yaw_cw_rad=math.radians(-179.),source_id=2000)
        np.testing.assert_allclose(vel,rotation(math.radians(2.))@velocity,atol=1e-12)

    def test_missing_yaw_does_not_apply_a_catchup_turn(self):
        kf=self.warmed();now=kf.last_time;velocity=kf.x[2:].copy()
        kf.update(None,now+.04)
        _,vel,_,_,_=kf.update(None,now+.08,yaw_cw_rad=1.,source_id=2000)
        np.testing.assert_allclose(vel,velocity)
        self.assertFalse(kf.imu_used)
        _,vel,_,_,_=kf.update(None,now+.12,yaw_cw_rad=1.01,source_id=2001)
        np.testing.assert_allclose(vel,rotation(.01)@velocity)

    def test_imu_restart_does_not_rotate_motion_but_uptime_wrap_is_valid(self):
        kf=self.warmed();velocity=kf.x[2:].copy()
        _,vel,_,_,_=kf.update(None,kf.last_time+.04,yaw_cw_rad=1.,source_id=5)
        np.testing.assert_allclose(vel,velocity)
        self.assertFalse(kf.imu_used)
        kf._yaw_source_id=0xfffffff0
        _,vel,_,_,_=kf.update(None,kf.last_time+.04,yaw_cw_rad=1.02,source_id=10)
        np.testing.assert_allclose(vel,rotation(.02)@velocity)
        self.assertTrue(kf.imu_used)

    def test_imu_does_not_extend_visual_deadline_and_expired_position_freezes(self):
        kf=self.warmed();now=kf.last_time;last=kf.last_meas_time
        kf.update(None,now+.4,yaw_cw_rad=.1,source_id=2000)
        frozen=kf.x.copy()
        for i in range(11,21):
            _,vel,accepted,_,gap=kf.update(None,now+i*.04,yaw_cw_rad=.01*i,source_id=2000+i)
            self.assertIsNone(vel)
            self.assertFalse(accepted)
            self.assertGreater(gap,.4)
            np.testing.assert_allclose(kf.x,frozen,atol=1e-12)
        self.assertEqual(kf.source,'EXPIRED')
        self.assertEqual(kf.last_meas_time,last)

    def test_recovery_needs_consecutive_fixes_and_a_single_fix_cannot_refresh_deadline(self):
        kf=self.warmed();now=kf.last_time;last=kf.last_meas_time
        kf.update(None,now+.04)
        def fix(stamp):
            return kf.update(kf.x[:2]+(stamp-kf.last_time)*kf.x[2:],stamp)
        self.assertFalse(fix(now+.08)[2])
        self.assertEqual(kf.reacquire_count,1)
        self.assertEqual(kf.last_meas_time,last)
        kf.update(None,now+.12)
        self.assertEqual(kf.reacquire_count,0)
        self.assertFalse(fix(now+.16)[2])
        self.assertTrue(fix(now+.20)[2])
        self.assertAlmostEqual(kf.last_meas_time,now+.20)
        self.assertEqual(kf.source,'MEASUREMENT')

    def test_expired_state_reseeds_only_after_consistent_visual_burst(self):
        kf=self.warmed();now=kf.last_time
        kf.update(None,now+.5)
        first=kf.update([.3,.04],now+.54)
        self.assertFalse(first[2]);self.assertIsNone(first[1])
        self.assertFalse(kf.update([-.1,.04],now+.58)[2])
        self.assertEqual(kf.reacquire_count,1)
        pos,vel,accepted,_,gap=kf.update([-.096,.04],now+.62)
        self.assertTrue(accepted)
        np.testing.assert_allclose(pos,[-.096,.04])
        np.testing.assert_allclose(vel,[.1,0.],atol=1e-12)
        self.assertEqual(gap,0.)

    def test_consistent_but_unreachable_false_fixes_do_not_reseed_a_short_occlusion(self):
        kf=self.warmed();now=kf.last_time;last=kf.last_meas_time
        kf.update(None,now+.5)
        for i in range(4):
            _,vel,accepted,_,_=kf.update([2.+i*.004,2.],now+.54+i*.04)
            self.assertFalse(accepted)
            self.assertIsNone(vel)
            self.assertEqual(kf.reacquire_count,0)
        self.assertEqual(kf.last_meas_time,last)

    def test_duplicate_or_old_frames_do_not_confirm_recovery_or_change_yaw_anchor(self):
        kf=self.warmed();now=kf.last_time
        kf.update(None,now+.04,yaw_cw_rad=.01,source_id=2000)
        point=kf.x[:2]+.04*kf.x[2:]
        kf.update(point,now+.08,yaw_cw_rad=.02,source_id=2001)
        anchor=kf._yaw
        for stamp in (now+.08,now+.04):
            self.assertFalse(kf.update(point,stamp,yaw_cw_rad=2.,source_id=1)[2])
            self.assertEqual(kf.reacquire_count,1)
            self.assertEqual(kf._yaw,anchor)


if __name__=='__main__':unittest.main()
