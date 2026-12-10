cmake_minimum_required(VERSION 3.8)
project(rebotarm_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CanInterface.msg"
  "srv/ListCanInterfaces.srv"
  "srv/SelectCanInterface.srv"
  "msg/CameraDevice.msg"
  "msg/CameraResolution.msg"
  "msg/CameraConfiguration.msg"
  "srv/ListCameraResolutions.srv"
  "srv/SetCameraResolution.srv"
  "msg/ObjectDetection.msg"
  "msg/ObjectDetectionFrame.msg"
  "srv/ListCameras.srv"
  "srv/SelectCamera.srv"
  "msg/JointMitCmd.msg"
  "msg/JointPosVelCmd.msg"
  "msg/JointMotorState.msg"
  "msg/ArmStatus.msg"
  "srv/SetZero.srv"
  "srv/MoveToPoseIK.srv"
  "srv/SetGripper.srv"
  "srv/GripperCommand.srv"
  "action/MoveToPose.action"
  "action/Grip.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
