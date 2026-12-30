import sys
import math
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hw3_scan_motion import ScanMotion,rot,compose,between

class ScanMotionTests(unittest.TestCase):
    def setUp(self):
        rng=np.random.default_rng(42)
        self.world=rng.uniform([-3.,-2.],[4.,3.],size=(180,2))
    def points(self,pose):
        return (self.world-np.array(pose[:2]))@rot(pose[2])
    def test_se2_relative_transform_round_trip(self):
        a=np.array([1.,2.,2.9]);b=np.array([3.,-1.,-2.9])
        np.testing.assert_allclose(compose(a,between(a,b)),b,atol=1e-12)
    def test_known_motion_corrects_encoder_yaw_bias(self):
        m=ScanMotion();self.assertTrue(m.update_points(self.points((0,0,0)),[0,0,0],0.))
        for i in range(1,41):
            true=(i*.02,0.,0.)
            self.assertTrue(m.update_points(self.points(true),[i*.02,0.,i*.015],i*.2))
        np.testing.assert_allclose(m.pose,[.8,0,0],atol=.01)
    def test_numpy_fallback_matches_scipy_path(self):
        m=ScanMotion()
        with patch('hw3_scan_motion.cKDTree',None):
            m.update_points(self.points((0,0,0)),[0,0,0],0.)
            self.assertTrue(m.update_points(self.points((.04,0,.04)),[.05,0,.06],.2))
        np.testing.assert_allclose(m.pose,[.04,0,.04],atol=.005)
    def test_unrelated_scan_rejected_without_map_history_update(self):
        m=ScanMotion();m.update_points(self.world,[0,0,0],0.)
        self.assertFalse(m.update_points(self.world+50,[.02,0,0],.2))
        self.assertEqual(len(m.history),1)
        self.assertEqual(m.bad_streak,1)
    def test_duplicate_and_out_of_order_scans_ignored(self):
        m=ScanMotion();m.update_points(self.world,[0,0,0],1.)
        self.assertFalse(m.update_points(self.world,[0,0,0],1.))
        self.assertFalse(m.update_points(self.world,[0,0,0],.9))
        self.assertEqual(len(m.history),1)
    def test_short_or_nonfinite_cloud_rejected(self):
        for points in (self.world[:20],np.full((180,2),float('nan'))):
            m=ScanMotion();self.assertFalse(m.update_points(points,[0,0,0],0.))
            self.assertIsNone(m.good_stamp)
    def test_interpolation_wraps_yaw_and_rejects_stale_history(self):
        m=ScanMotion();m.history.extend([(1.,np.array([0,0,math.radians(179)])),(1.2,np.array([.1,0,math.radians(-179)]))])
        p=m.at(1.1);self.assertAlmostEqual(p[0],.05)
        self.assertAlmostEqual(abs(p[2]),math.pi)
        self.assertIsNone(m.at(2.))
        self.assertIsNone(m.at(.5))
    def test_long_history_gap_cannot_supply_pose_confidence(self):
        m=ScanMotion();m.history.extend([(1.,np.zeros(3)),(2.,np.ones(3))])
        self.assertIsNone(m.at(1.5))

if __name__=='__main__':unittest.main(verbosity=2)
