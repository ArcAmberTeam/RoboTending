# 操作台与遥操作

构建完成后，从仓库根目录选择入口。真机控制台脚本会同时启动现场后端；只打开已运行后端的 Tk 客户端，可在加载工作区和 SDK 的终端使用 `ROS_DOMAIN_ID=43 ros2 run robotending_operator real_control_ui`。

| 用途 | 命令 |
| --- | --- |
| 启动真机控制台与后台节点 | `./rebotarm_ros2_mvp/run-real-ui.sh` |
| 读取真机驱动模式 | `./rebotarm_ros2_mvp/real-arm-control.sh status` |
| 请求驱动保持当前姿态 | `./rebotarm_ros2_mvp/real-arm-control.sh hold` |
| 在 RViz 中查看真机关节状态 | `./rebotarm_ros2_mvp/desktop-control.sh real-view` |
| 用 Arm 102 控制模拟机械臂 | `./rebotarm_ros2_mvp/desktop-control.sh sim-arm102` |

现场脚本将真机驱动放在 ROS 域 43，仿真放在域 42。Arm 102 的输入桥和真机跟随节点分开实现。软件零位、限位与姿态保持由真机驱动执行。快捷方式的进程日志保存在 `${XDG_STATE_HOME:-~/.local/state}/rebotarm-desktop/`。

[操作台源码](../../app/operator_tk/robotending_operator/real_control_ui.py) · [Arm 102 遥操作](../../ros/src/robotending/robotending/teleop) · [真机驱动](../../ros/src/robotending/robotending/arm/real_arm.py)
