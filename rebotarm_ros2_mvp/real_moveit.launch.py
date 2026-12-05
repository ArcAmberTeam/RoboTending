from importlib.machinery import SourceFileLoader
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    root = Path(__file__).resolve().parent
    moveit_share = Path(get_package_share_directory("rebotarm_moveit_config"))
    common = SourceFileLoader(
        "moveit_launch_common", str(moveit_share / "launch/moveit_launch_common.py"),
    ).load_module()
    config = (
        MoveItConfigsBuilder("rebotarm", package_name="rebotarm_moveit_config")
        .robot_description(file_path="config/rebotarm.urdf.xacro")
        .robot_description_semantic(file_path="config/rebotarm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path=str(root / "real-joint-limits.yaml"))
        .trajectory_execution(file_path="config/moveit_hardware_controllers.yaml")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    config = common.apply_rviz_urdf_compat(config)
    parameters = common.moveit_parameters(config)
    remappings = [("/joint_states", "/rebotarm/joint_states")]
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            arguments=["--frame-id", "world", "--child-frame-id", "base_link"],
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            parameters=[config.robot_description], remappings=remappings,
        ),
        Node(
            package="moveit_ros_move_group", executable="move_group",
            # The physical driver pauses path time while waiting for joint feedback.
            parameters=[parameters, {
                "trajectory_execution.allowed_execution_duration_scaling": 5.0,
                "trajectory_execution.allowed_goal_duration_margin": 1.25,
            }], remappings=remappings,
        ),
        Node(
            package="rviz2", executable="rviz2", name="real_arm_rviz",
            arguments=["-d", str(root / "ik_mvp.rviz")],
            parameters=[parameters], remappings=remappings,
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
