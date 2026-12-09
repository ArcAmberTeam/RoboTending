import math
import unittest
from collections import deque
from unittest.mock import Mock, patch

import numpy as np

from robotending.arm.contract import ARM, arm_description, joint_limits
# Internal state fixtures preserve the pre-migration endpoint/refinement regression.
from robotending.operator.motion import ApproachCheck, Monitor, TargetTag
from robotending.approach.snapshot_approach import Snapshot, camera_model, snapshot_goal
from robotending_core.approach.whole_arm_approach import aim_step, edge_roll


class RollAndSnapshotTest(unittest.TestCase):
    def check_stop(self, reading, refine=False):
        monitor = Mock(mode="hold", stop_call=None, command=None, joints_at=1.)
        monitor.end_frames = deque(maxlen=3)
        monitor.joint_history = [(t,np.zeros(6)) for t in (.75,.85,.95)]
        monitor.approach_check = ApproachCheck(TargetTag(),40.,100.,462.,5.,refine,finished_at=0.)
        with patch("robotending.operator.motion.tag_observation",return_value=(None,None,np.array(reading))):
            for t in (.94,.97,1.):
                monitor.detections_at = t
                Monitor.check_endpoint(monitor,1.)
        return monitor

    def test_visual_result_and_opt_in_correction(self):
        monitor = self.check_stop([126.,54.,.7])
        self.assertIn("尚未到位", monitor.tell.call_args.args[0])
        monitor.capture_snapshot.assert_not_called()
        monitor = self.check_stop([126.,54.,.7],True)
        monitor.capture_snapshot.assert_called_once()
        self.assertEqual(monitor.approach_check.corrections,1)
        monitor = self.check_stop([102.,5.,2.],True)
        self.assertIn("已到位", monitor.tell.call_args.args[0])
        monitor.capture_snapshot.assert_not_called()

    def test_too_close_holds_and_missing_endpoint_expires(self):
        monitor = self.check_stop([88.,15.,1.],True)
        monitor.capture_snapshot.assert_not_called()
        monitor = Mock()
        monitor.approach_check = ApproachCheck(TargetTag(),40.,100.,462.,5.,True,finished_at=1.)
        Monitor.check_endpoint(monitor,5.)
        self.assertIsNone(monitor.approach_check)
        monitor.capture_snapshot.assert_not_called()

    def test_centered_tag_can_command_roll_alone(self):
        q = np.zeros(6)
        bearing = np.eye(2, 6)
        axis = np.eye(6)[5]
        for angle in [-.15,.15]:
            result = aim_step(q, q-.013, q+.013, bearing, np.zeros((3,6)), np.zeros(2), 462., 0,
                              (angle, axis))
            self.assertIsNotNone(result)
            self.assertLess(abs(angle-axis@result.goal),abs(angle))
            np.testing.assert_allclose(bearing@result.goal,0,atol=1e-10)

    def test_horizontal_edge_is_independent_of_half_turn(self):
        corners = np.array([[10,10],[50,15],[49,52],[9,47]])
        self.assertAlmostEqual(edge_roll(corners),edge_roll(np.roll(corners,2,axis=0)))
        self.assertAlmostEqual(edge_roll(corners),math.atan2(5,40))

    def test_frozen_target_jacobian_and_goal(self):
        model = camera_model(arm_description(), ARM, dict(camera_axes_tcp=[-2,-3,1],
                             camera_mount_rpy_rad=[.06,-.09,0],camera_offset_tcp_m=[-.044,-.006,.044]))
        q=np.radians([10.,-40.,-55.,13.,30.,5.])
        snap=Snapshot.capture(model,q,np.array([.003,.002,.26]),np.eye(3),.24,462.,.04)
        values,jac=snap.features(model,q)
        for i in range(6):
            shifted=snap.features(model,q+1e-6*np.eye(6)[i])[0]
            np.testing.assert_allclose((shifted-values)/1e-6,jac[:,i],atol=1e-5)
        goal=snapshot_goal(snap,model,q,joint_limits(),5.)
        for option in goal.request.goal_constraints:
            endpoint=np.array([jc.position for jc in option.joint_constraints])
            self.assertTrue(snap.reached(snap.features(model,endpoint)[0]))
