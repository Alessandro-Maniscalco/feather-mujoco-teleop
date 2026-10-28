"""Offline boundary and corruption tests for startup pose readback."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rhoda_readback import initial_startup_pose_checks

class StartupPose(unittest.TestCase):
    def setUp(self):
        self.park=np.arange(20,dtype=float)/10
        self.tolerance=np.full(20,.002)
        self.row={'body_measured':np.stack([self.park.copy(),np.zeros(20),np.zeros(20),np.zeros(20)]),
                  'flags':{'acquired_support_enabled':False},'original_ns':100,'physics_revision':1}
    def check(self,rows=None):
        return initial_startup_pose_checks([self.row] if rows is None else rows,self.park,self.tolerance)
    def test_selected_arms_and_head_match(self):
        checks,detail=self.check()
        self.assertTrue(all(checks.values()))
        self.assertEqual((detail['original_ns'],detail['physics_revision'],detail['axis_count']),(100,1,16))
    def test_arm_and_head_errors_fail_with_real_profile_tolerance(self):
        for index in (0,7,14,15):
            with self.subTest(index=index):
                self.row['body_measured'][0,index]=self.park[index]+.0021
                checks,_=self.check();self.assertFalse(checks['initial_measured_arms_camera_down'])
                self.row['body_measured'][0,index]=self.park[index]
    def test_tolerance_boundary_and_unrelated_axes(self):
        self.park[0]=0.;self.row['body_measured'][0,0]=.002
        self.row['body_measured'][0,16:]=99
        self.assertTrue(self.check()[0]['initial_measured_arms_camera_down'])
    def test_acquired_support_must_be_disabled(self):
        self.row['flags']['acquired_support_enabled']=True
        checks,_=self.check();self.assertFalse(checks['initial_acquired_support_disabled'])
    def test_bad_or_missing_evidence_never_passes(self):
        self.row['body_measured'][0,0]=float('nan')
        checks,_=self.check();self.assertFalse(checks['initial_measured_arms_camera_down'])
        with self.assertRaisesRegex(ValueError,'initial_startup_sample_required'):self.check([])
        self.row['body_measured']=np.zeros((1,15))
        with self.assertRaisesRegex(ValueError,'initial_startup_axis_shape'):self.check()
    def test_is_first_acquisition_not_later_moving_pose(self):
        later=dict(self.row,body_measured=np.full((4,20),100.))
        self.assertTrue(self.check([self.row,later])[0]['initial_measured_arms_camera_down'])
        self.assertFalse(self.check([later,self.row])[0]['initial_measured_arms_camera_down'])

if __name__=='__main__':unittest.main()
