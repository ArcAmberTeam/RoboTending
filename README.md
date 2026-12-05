# RoboTending · 旧版独立控制台

本分支保存迁移 ROS 2 前的 B601-DM Python 桌面控制台、Arm 102 遥操作、AprilTag 视觉模块、手眼采集程序、模型和测试。当前 ROS 2 系统在 `main` 分支，运行 `git switch main` 即可切换。

## 在原 Jetson 环境启动

```bash
cd rebot-arm-control
./run.sh
```

独立手眼采集入口为同目录的 `./run_collection.sh`。两套界面共用相机和串口，切换版本前应退出占用设备的程序。旧版启动脚本使用系统 Python 3.12、`/home/jetson/miniforge3/envs/rebot_arm` 和 `/home/jetson/rebot_lerobot/lerobot/src`。

## 目录与依赖

| 路径 | 内容 |
| --- | --- |
| `rebot-arm-control/` | UI、机械臂控制、视觉与 IK、模型、独立采集入口和回归测试 |
| `drivers/lerobot_robot_seeed_b601/` | 现场基于 1.0.5 修改的 follower 驱动源码，供恢复原 Python 环境时核对 |
| `environment/` | 原环境的包版本、LeRobot 提交、系统依赖和驱动差异记录 |
| `docs/` | 原交付手册和历史快照说明，其中备份名称及旧操作记录对应原交付包 |

复现环境时按 [环境快照](environment/snapshot.json) 中的版本安装 LeRobot 与设备驱动，并核对已安装的 follower 与上述现场驱动。原始整包备份、编译缓存和逐台机械臂的零位数据保存在原工程或设备上。AprilTag 操作见 [APRILTAG.md](rebot-arm-control/APRILTAG.md)。
