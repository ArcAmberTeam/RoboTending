import math
from unittest.mock import Mock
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

