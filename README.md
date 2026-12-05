# RoboTending · ROS 2

用于 Jetson 上的 reBot B601-DM。`tim` 分支包含 MoveIt 2 整臂 IK、RViz 仿真、Arm 102 遥操作、AprilTag 识别和真机控制界面。真机支持连续对中与接近，也可以锁定一次测量后按规划路径运动。手动保持、软件零位标定和关节保护都由真机驱动处理。

| 目录 | 内容 |
| --- | --- |
| `rebotarm_ros2_mvp/` | colcon 工作区、节点、真机和仿真启动脚本、桌面快捷方式、测试 |
| `rebotarm_ros2_mvp/src/` | Tag 接口、机械臂接口、控制器、模型和 MoveIt 配置，共五个 ROS 包 |
| `rebot-arm-control/` | ROS 节点使用的相机、测距和机器人模型模块，以及配套资源 |
| `docs/history/` | 2026 年 11 月交接记录，含当时的排障现场和验证结果 |

旧版独立 Python 控制台、手眼采集工具和旧版文档保存在 `legacy/standalone` 分支。使用 `git switch legacy/standalone` 检出旧版，使用 `git switch tim` 返回 ROS 2。

## 构建

已部署平台为 Jetson ARM64、Ubuntu 24.04、ROS 2 Jazzy 和系统 Python 3.12。在仓库根目录执行以下命令。工作区与共享模块目录需要保持同级。

```bash
cd rebotarm_ros2_mvp
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --executor sequential
```

视觉与真机节点还使用 NumPy、支持 ArUco 的 OpenCV、PyYAML、Tk/Pillow、MotorBridge 0.5.6，以及 Arm 102 所需的 motorbridge-smart-servo 0.0.4。现有启动脚本从 `/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages` 加载设备端依赖。桌面文件使用现场的绝对路径 `/home/jetson/rebotarm_ros2_mvp`；在其他目录检出时可从工作区直接运行脚本。

## 常用入口

以下命令均在 `rebotarm_ros2_mvp/` 下执行。

| 用途 | 命令 |
| --- | --- |
| 启动仿真与 RViz，在交互标记上拖动末端 | `./run-ik-sim.sh` |
| 打开真机控制 UI | `./run-real-ui.sh` |
| 查看真机驱动模式 | `./real-arm-control.sh status` |
| 保持真机当前姿态 | `./real-arm-control.sh hold` |

仿真使用 ROS 域 42，真机使用域 43。Tag 尺寸、相机安装方向、焦距和速度默认值见 [real-tag-params.yaml](rebotarm_ros2_mvp/real-tag-params.yaml)。现场配置为 40 mm 黑框和 100 mm 目标停距。单次接近可勾选“停稳后复测并自动微调”。每台真机在工作区内维护自己的 `real-arm-zero-offsets.json` 和 `target-tag.json`。更新已有工作区时保留这两个文件。

## 回归测试

在完成构建并准备好上述 Python 依赖后，运行以下命令。

```bash
source ./ros-environment.sh
export PYTHONPATH="$PWD:$PWD/../rebot-arm-control:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
/usr/bin/python3 -m unittest discover -s tests -v
```

测试涵盖视觉反馈过滤、绕行恢复、整臂 IK、单次接近的停车复核、速度曲线和驱动跟随误差。真机驱动的改动入口是 [real_arm.py](rebotarm_ros2_mvp/real_arm.py)，UI 的入口是 [real_control_ui.py](rebotarm_ros2_mvp/real_control_ui.py)。

## 源码来源

本次整理以 2026-12-06 Jetson 实际部署的源码和模型为准，补入开发工作区的回归测试。ROS 包的上游基线为 Seeed 的 `87780c6a5c2fb43b55ddebda5eac375ceb9c5a40`，仓库保存现场使用的配置及修改。[上游版本](https://github.com/Seeed-Projects/reBotArmController_ROS2/tree/87780c6a5c2fb43b55ddebda5eac375ceb9c5a40)
