import queue
import time
import unittest
from dataclasses import asdict
from unittest.mock import patch

from controller import ArmController, JOINTS
from test_controller import FakeLeader, FakeRobot
from visual_servo import ServoConfig, ServoStep


class HoldingSolver:
    phase = 'holding'

    def compute_step(self, *_args):
        return ServoStep(self.phase, {'wrist_yaw': .1} if self.phase == 'whole_arm' else {},
                         250., 0., 0., 'test')


class PointFollowControllerTests(unittest.TestCase):
    def setUp(self):
        self.controller = ArmController(queue.Queue())
        self.controller.robot = FakeRobot()
        self.controller.leader = FakeLeader()
        self.controller.state = 'connected'
        self.solver = HoldingSolver()
        self.controller._whole_arm_servo = self.solver
        self.config = ServoConfig.from_dict({'servo_mode': 'whole_arm'})

    def start(self):
        self.controller._set_vision_target({
            'id': 0, 'center': (320., 240.), 'size_px': 104.,
            'image_width': 640, 'image_height': 480, 'timestamp': time.monotonic(),
            'corners': ((268, 188), (372, 188), (372, 292), (268, 292)),
        })
        self.controller._start_auto({'developer': True, 'tag_id': 0, 'config': asdict(self.config)})

    def test_start_at_goal_remains_armed_and_can_resume_without_new_start(self):
        self.start()
        self.controller._tick(True)
        self.assertTrue(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, 'auto_track')
        hold = self.controller._observation_to_action(self.controller.robot.observation)
        self.assertEqual(self.controller.robot.actions[-1], hold)
        self.solver.phase = 'whole_arm'
        self.controller._tick(True)
        self.assertAlmostEqual(self.controller.robot.actions[-1]['wrist_yaw.pos'], hold['wrist_yaw.pos'] + .1)

    def test_loss_in_holding_still_locks_out_automatic_resume(self):
        self.start()
        self.controller._tick(True)
        self.controller._set_vision_target(None)
        self.controller._tick(True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, 'connected')
        self.solver.phase = 'whole_arm'
        self.controller._tick(False)
        self.assertFalse(self.controller.auto_tracking)

    def test_feedback_interpolates_all_joints_at_image_timestamp(self):
        with patch('controller.time.monotonic', side_effect=[10., 10.1]):
            self.controller._remember_pose({j + '.pos': 0. for j in JOINTS})
            self.controller._remember_pose({j + '.pos': 2. for j in JOINTS})
        sample = self.controller._pose_at(10.025)
        for joint in JOINTS:
            self.assertAlmostEqual(sample[joint + '.pos'], .5)
        with self.assertRaises(ValueError):
            self.controller._pose_at(9.)

    def test_feedback_gap_is_not_extrapolated(self):
        with patch('controller.time.monotonic', side_effect=[10., 10.5]):
            self.controller._remember_pose({j + '.pos': 0. for j in JOINTS})
            self.controller._remember_pose({j + '.pos': 2. for j in JOINTS})
        with self.assertRaises(ValueError):
            self.controller._pose_at(10.25)


if __name__ == '__main__':
    unittest.main()
