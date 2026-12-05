import unittest
import math
from unittest.mock import Mock

from control_msgs.action import FollowJointTrajectory
from rclpy.time import Time
from robotending.arm.real_arm import (FOLLOWING_ERROR_RAD, MAX_TRAJECTORY_LEAD_RAD, MOTOR_ACCEL_RAD_S2,
                      MotorSpeedRamp, RealArm, TICK_S, TrajectoryRun)


class TrajectoryFeedbackTest(unittest.TestCase):
    def setUp(self):
        self.points = [(0., (0.,)*6), (1., (.16, -.08, .04, 0., 0., 0.))]

    def test_delayed_joint_slows_whole_path_and_recovers(self):
        run = TrajectoryRun(None, None, self.points, 0., 0.)
        measured = [0.]*6
        last = measured
        waits = 0
        for k in range(1, 81):
            goal = run.next_target(k*TICK_S, measured, range(6))
            if goal is None:
                waits += 1
            else:
                self.assertLessEqual(max(abs(x-y) for x,y in zip(goal,measured)), MAX_TRAJECTORY_LEAD_RAD)
                self.assertAlmostEqual(goal[0], -2*goal[1])
                last = goal
            measured = list(last)
            if k < 13:
                measured[0] = 0.
        self.assertGreater(waits, 0)
        self.assertEqual(run.elapsed, 1.)
        self.assertEqual(last, self.points[-1][1])

    def test_delayed_timer_does_not_skip_ahead(self):
        run = TrajectoryRun(None, None, self.points, 0., 0.)
        first = run.next_target(2., [0.]*6, range(6))[0]
        self.assertGreater(first, 0.)
        self.assertLess(first, .16*TICK_S)

    def test_axis_speed_ramps_and_restarts_after_direction_change_or_gap(self):
        ramp = MotorSpeedRamp()
        def speed(t, sign):
            return ramp.caps(t, [sign*.05]*6, [0.]*6, [.16]*6, [.16]*6)[0]
        previous = 0.
        for tick in range(9):
            value = speed(tick*TICK_S,1.)
            self.assertLessEqual(value-previous, MOTOR_ACCEL_RAD_S2*TICK_S+1e-8)
            previous = value
        self.assertAlmostEqual(previous,.16)
        self.assertLessEqual(speed(.45,-1.),MOTOR_ACCEL_RAD_S2*TICK_S+1e-8)
        self.assertLessEqual(speed(2.,-1.),MOTOR_ACCEL_RAD_S2*TICK_S+1e-8)

    def test_speed_tapers_on_approach_and_stream_keeps_joint_ratios(self):
        ramp = MotorSpeedRamp()
        for k in range(20):
            v = ramp.caps(k*TICK_S,[.1,.025],[0.,0.],[.16,.04],[.16,.04],synchronize=True)
            self.assertAlmostEqual(v[0],4*v[1])
        for k in range(20,32):
            near = ramp.caps(k*TICK_S,[.1,.025],[.0998,.02495],[.16,.04],[.16,.04],synchronize=True)
        self.assertLess(near[0],math.radians(1))
        self.assertLess(near[0],v[0])

    def driver(self):
        driver = Mock(wraps=None)
        driver.indices = range(6)
        driver.sample = (0.,)*7
        driver.last_goal = (.016,0.,0.,0.,0.,0.)
        driver.error_detail = RealArm.error_detail.__get__(driver)
        driver.stop_trajectory = RealArm.stop_trajectory.__get__(driver)
        driver.get_clock.return_value.now.return_value = Time(seconds=2)
        return driver

    def test_jammed_joint_aborts_without_sending_ahead(self):
        driver = self.driver()
        handle = Mock(is_cancel_requested=False)
        driver.active = TrajectoryRun(handle, Mock(), self.points, .1, .1, .1)
        RealArm.drive_action(driver, 1.6)
        driver.arm.send.assert_not_called()
        driver.hold.assert_called_once()
        driver.set_mode.assert_called_once_with("hold")
        code, reason = driver.finish.call_args.args
        self.assertEqual(code, FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED)
        self.assertIn("joint1", reason)

    def test_external_displacement_still_trips_hard_limit(self):
        driver = self.driver()
        driver.sample = (0., 0., FOLLOWING_ERROR_RAD+.001, 0., 0., 0., 0.)
        driver.arm_at = 0.
        RealArm.check_feedback(driver, .1, driver.sample[:6])
        driver.hold.assert_called_once()
        self.assertIn("joint3", driver.fault.call_args.args[0])
        driver.drive_action.assert_not_called()

    def test_cancel_while_waiting_holds_immediately(self):
        driver = self.driver()
        driver.active = TrajectoryRun(Mock(is_cancel_requested=True), Mock(), self.points, .1,.1,.1)
        RealArm.drive_action(driver, .3)
        driver.hold.assert_called_once()
        self.assertTrue(driver.finish.call_args.kwargs["canceled"])
