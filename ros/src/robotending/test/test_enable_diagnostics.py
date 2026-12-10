import math
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from std_srvs.srv import Trigger
from robotending.arm.real_arm import RealArm


def test_limit_failure_identifies_joint_without_powering_motors():
    driver = Mock(motion=True, granted=False, powered=False, mode="disabled")
    driver.fresh.return_value = driver.healthy_motor_status.return_value = True
    driver.planning_positions.return_value = (0., -1., math.radians(.046), 0., 0., 0.)
    driver.limits = [(-3., 3.), (-3., 0.), (-3., 0.), (-3., 3.), (-3., 3.), (-3., 3.)]
    driver.within_limits = RealArm.within_limits.__get__(driver)
    result = RealArm.on_enable(driver, Trigger.Request(), Trigger.Response())
    assert not result.success and "关节 3 当前 +0.046°" in result.message
    driver.arm.arm.assert_not_called()
    assert not driver.powered


def unowned_driver(*, motion=True):
    driver = Mock(motion=motion, granted=False, powered=False,
                  mode="disabled" if motion else "read_only", test_wrist=False,
                  indices=tuple(range(6)))
    driver.states = [SimpleNamespace(status_code=0) for _ in range(7)]
    driver.set_mode.side_effect = lambda mode: setattr(driver, "mode", mode)
    return driver


@pytest.mark.parametrize("motion", [False, True])
@pytest.mark.parametrize("motor", [0, 6])
def test_restarted_driver_reports_actual_power_without_writing_to_motors(motion, motor):
    driver = unowned_driver(motion=motion)
    driver.states[motor].status_code = 1
    RealArm.observe_unowned_power(driver)
    assert driver.mode == "unmanaged"
    driver.arm.assert_not_called()
    assert not driver.arm.mock_calls and not driver.gripper.mock_calls
    driver.states[motor].status_code = 0
    RealArm.observe_unowned_power(driver)
    assert driver.mode == ("disabled" if motion else "read_only")


def test_explicit_disable_reaches_unowned_motors_and_waits_for_feedback():
    driver = unowned_driver()
    driver.states[0].status_code = 1
    result = RealArm.on_disable(driver, Trigger.Request(), Trigger.Response())
    assert result.success and driver.mode == "unmanaged"
    driver.arm.disable.assert_called_once_with(tuple(range(6)))
    driver.gripper.disable.assert_called_once_with(force=True)
    RealArm.observe_unowned_power(driver)
    assert driver.mode == "unmanaged"  # A sent command is not power-off proof.
    driver.states[0].status_code = 0
    RealArm.observe_unowned_power(driver)
    assert driver.mode == "disabled"


def test_unowned_power_cannot_enable_and_bad_feedback_is_not_power_off():
    driver = unowned_driver()
    driver.mode = "unmanaged"
    result = RealArm.on_enable(driver, Trigger.Request(), Trigger.Response())
    assert not result.success and "先失能" in result.message
    driver.arm.arm.assert_not_called()
    driver.states[0].status_code = 8
    RealArm.observe_unowned_power(driver)
    driver.fault.assert_called_once()
    assert driver.mode != "disabled"


def test_unowned_disable_write_failure_is_reported():
    driver = unowned_driver()
    driver.arm.disable.side_effect = RuntimeError("no CAN reply")
    result = RealArm.on_disable(driver, Trigger.Request(), Trigger.Response())
    assert not result.success and "no CAN reply" in result.message
    driver.fault.assert_called_once()


def test_owned_motion_is_not_reclassified_by_power_observation():
    driver = unowned_driver()
    driver.granted = driver.powered = True
    driver.mode = "rviz"
    driver.states[0].status_code = 1
    RealArm.observe_unowned_power(driver)
    assert driver.mode == "rviz"
    driver.set_mode.assert_not_called()


def test_gripper_only_disables_unowned_motor_on_explicit_request():
    from robotending.arm.gripper import GripperDrive
    gripper = GripperDrive.__new__(GripperDrive)
    motor = Mock()
    gripper.owner = SimpleNamespace(arm=SimpleNamespace(motors=[None]*6+[motor]))
    gripper.powered = False
    gripper.run = None
    gripper.epoch = 0
    gripper.disable()  # Shutdown may not remove torque owned by another session.
    motor.disable.assert_not_called()
    gripper.disable(force=True)
    motor.disable.assert_called_once()

