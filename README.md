# RoboTending

RoboTending 在 Jetson 上控制 reBot B601-DM。当前可运行 RViz 仿真、Arm 102 遥操作、AprilTag 识别、视觉接近和Electron 操作台。机床上下料整循环属于后续开发范围。

| 要做的事 | 从这里开始 |
| --- | --- |
| 在 Jetson 构建，启动第一次仿真 | [构建、仿真与验证](docs/station.md) |
| 让机械臂对准夹具上的标记 | [识别与接近](docs/features/visual-approach.md) |
| 操作真机、查看反馈、使用示教臂 | [操作台与遥操作](docs/features/operator.md) |
| 使用 Electron 桌面管理后台服务 | [独立管理端](app/management/README.md) |
| 修改代码、了解 Go 与 Rust 通信边界 | [仓库结构与依赖方向](docs/architecture.md) |

`app/` 放操作员应用，`src/` 放可独立测试的 Python 功能，`ros/` 是 ROS 2 Jazzy 工作区。三个目录内再按功能组织。

已有部署仍可从 `rebotarm_ros2_mvp/` 调用原来的脚本。更新后先重新构建工作区，再使用原桌面快捷方式。旧独立控制台及手眼采集工具保存在 `legacy/standalone` 分支。
