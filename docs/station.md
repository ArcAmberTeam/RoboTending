# 构建、仿真与验证

现场环境为 Jetson ARM64、Ubuntu 24.04、ROS 2 Jazzy、系统 Python 3.12。以下命令使用 Bash。从仓库根目录进入工作区后构建。

```bash
cd ros
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install --executor sequential
source install/setup.bash
```

已有站点也可以从原 `rebotarm_ros2_mvp/` 运行同一组构建命令。它的 `src` 指向同一份源码。使用原路径构建时，先让 colcon 重新生成安装目录，再启动节点。

## 第一次仿真

构建完成后，在仓库根目录运行：

```bash
./rebotarm_ros2_mvp/run-ik-sim.sh
```

脚本在 ROS 域 42 启动 MoveIt 与 RViz。可以在 RViz 里拖动末端交互标记并执行仿真轨迹。仿真运行时，在另一个已加载工作区的终端用 `ROS_DOMAIN_ID=42 ros2 run robotending verify_ik_sim` 检查模型和模拟反馈。

## 设备依赖与状态

真机驱动使用 MotorBridge 0.5.6，Arm 102 使用 motorbridge-smart-servo 0.0.4。视觉使用带 ArUco 的 OpenCV。现有启动适配器支持 Jetson 上的 `/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages`。SDK 装在其他位置时，设置 `ROBOTENDING_DEVICE_PYTHONPATH` 后加载旧入口的 `ros-environment.sh`。桌面文件中的站点路径为 `/home/jetson/rebotarm_ros2_mvp`。

| 设备设置 | 原站点位置 | 自定义位置 |
| --- | --- | --- |
| 软件零位、目标 Tag | `rebotarm_ros2_mvp/real-arm-zero-offsets.json`、`target-tag.json` | `ROBOTENDING_STATE_DIR` |
| 相机标定、手眼样本和报告 | `rebot-arm-control/config/` | `ROBOTENDING_CALIBRATION_DIR` |

升级已有真机时保留这些文件。纯安装部署可将这两个变量显式指向既有目录；无既有站点配置时，默认使用 `${XDG_STATE_HOME:-~/.local/state}/robotending` 及其 `config/` 子目录。

## 回归测试

从仓库根目录运行依赖检查。核心测试只需要 Python 依赖。

```bash
python3 tools/check_architecture.py
python3 -m pip install -e './src/robotending_core[camera]'
python3 -m unittest discover -s src/robotending_core/test -v
```

在装有 ROS 和设备 SDK 的构建环境中，从仓库根目录运行完整的现有功能回归：

```bash
cd rebotarm_ros2_mvp
source ./ros-environment.sh
/usr/bin/python3 -m unittest discover -s tests -v
```

测试文件随所属功能包维护。兼容目录聚合原有测试，覆盖视觉反馈、绕行恢复、单次接近、速度限制和轨迹跟随误差。
