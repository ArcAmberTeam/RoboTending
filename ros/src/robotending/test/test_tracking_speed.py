import math
import unittest
from unittest.mock import Mock

import numpy as np
from builtin_interfaces.msg import Duration
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robotending.arm.real_arm import ARM, MOTOR_ACCEL_RAD_S2, TICK_S, MotorSpeedRamp, RealArm
from robotending_core.approach.whole_arm_approach import approach_step


class TrackingSpeedTest(unittest.TestCase):
    def test_tag_and_leader_driver_limits(self):
        for mode, speed, accepted in [('tag_approach', 9, True), ('tag', 11, False), ('arm102', 9, False)]:
            with self.subTest(mode=mode, speed=speed):
                driver = Mock(mode=mode, granted=True, test_wrist=False, waypoint_stamp=0, waypoint_mode_stamp=0)
                driver.origin = driver.sample = np.zeros(6)
                driver.indices = range(6)
                driver.speed_ramp = MotorSpeedRamp()
                driver.send_stream_target = RealArm.send_stream_target.__get__(driver)
                driver.healthy.return_value = driver.within_limits.return_value = True
                now = Time(seconds=5)
                driver.get_clock.return_value.now.return_value = now
                target = [math.radians(speed) * .18] + [0.] * 5
                msg = JointTrajectory(joint_names=list(ARM), points=[
                    JointTrajectoryPoint(positions=target, time_from_start=Duration(nanosec=180000000))])
                msg.header.stamp = now.to_msg()
                RealArm.on_waypoint(driver, msg, mode)
                self.assertEqual(driver.arm.send_synchronized.called, accepted)
                if accepted:
                    first = driver.arm.send_synchronized.call_args.args[2][0]
                    self.assertGreater(first,0.)
                    self.assertLessEqual(first,MOTOR_ACCEL_RAD_S2*TICK_S)
                    target, caps, until = driver.stream_profile
                    self.assertAlmostEqual(caps[0],math.radians(speed))
                    RealArm.send_stream_target(driver,until+.01)
                    self.assertIsNone(driver.stream_profile)
                    driver.arm.send_synchronized.assert_called_once()

    def test_larger_stride_tapers_near_target_and_respects_remaining_budget(self):
        q = np.zeros(6)
        features = np.eye(3, 6)
        def step(distance, speed, budget=.012):
            return approach_step(q, q-.02, q+.02, distance, features, features, np.zeros(2),
                                 462., .1, 0, budget, speed_scale=speed).travel
        self.assertGreater(step(.4, 2), 1.9 * step(.4, 1))
        self.assertAlmostEqual(step(.16, 2), step(.16, 1))
        self.assertLessEqual(step(.4, 2, .002), .002)
