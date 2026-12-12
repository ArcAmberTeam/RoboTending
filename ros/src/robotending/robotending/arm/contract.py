"""B601-DM joint limits and physical waypoint contract."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


ARM = tuple(f"joint{i}" for i in range(1, 7))
ARM102_WAYPOINT = "/rebotarm/arm102/physical_waypoint"
FEEDBACK_LIMIT_S = 0.24
TRAJECTORY_SPEED_LIMIT_DEG_S = 10.
SOFT_LIMITS_DEG = ((-145, 145), (-170, 0), (-180, 0), (-80, 90), (-90, 90), (-130, 130))
TAG_TRAVEL = math.radians(12)
TAG_SPEED = math.radians(5)


def arm_description():
    urdf = Path(get_package_share_directory("rebotarm_bringup"))
    urdf /= "description/DM/urdf/ReBot_Arm_DM.urdf"
    return ET.parse(urdf).getroot()


def joint_limits(description=None):
    if description is None:
        description = arm_description()
    result = []
    for name, (minimum, maximum) in zip(ARM, SOFT_LIMITS_DEG):
        limit = description.find(f"./joint[@name='{name}']/limit")
        result.append((max(float(limit.get("lower")), math.radians(minimum)),
                       min(float(limit.get("upper")), math.radians(maximum))))
    return result
