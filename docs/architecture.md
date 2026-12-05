# 仓库结构

| 位置 | 负责什么 | 对外入口 |
| --- | --- | --- |
| [app/operator_tk](../app/operator_tk) | 当前 Tk 操作台、状态展示和操作流程 | `ros2 run robotending_operator real_control_ui` |
| [src/robotending_core](../src/robotending_core) | 机械臂运动学、标记测量、手眼标定、接近算法与参数持久化 | `robotending_core.arm`、`vision`、`approach` 下相应功能模块 |
| [ros/src/robotending](../ros/src/robotending) | ROS 节点、真机驱动、MoveIt 请求、遥操作和站点启动脚本 | `ros2 run robotending <节点名>`、ROS 话题、服务与动作 |
| [ros/src](../ros/src) 中的 `rebotarm*` 包 | 消息定义、底层控制器、机器人描述和 MoveIt 配置 | 现有 ROS 包名和 launch 入口 |
| [rebotarm_ros2_mvp](../rebotarm_ros2_mvp) | 已部署的脚本路径、桌面入口和每台设备的状态文件 | 兼容旧命令 |

例如，修改“接近目标时怎样计算下一步”，从 [整臂接近算法](../src/robotending_core/robotending_core/approach/whole_arm_approach.py) 开始。修改“收到新检测后何时发布轨迹”，从 [ROS 跟踪节点](../ros/src/robotending/robotending/approach/tag_tracking.py) 开始。修改“操作员何时看到复测结果”，从 [操作台](../app/operator_tk/robotending_operator/real_control_ui.py) 开始。

Python 依赖方向为操作台 → ROS 适配与核心算法，ROS 节点 → 核心算法。核心包可单独安装，在无 ROS 环境中导入和测试。`ros/src` 中的 `robotending_core` 和 `robotending_operator` 是指向各自源码目录的相对链接，供 colcon 一次发现全部包。发布源码时保留符号链接，并包含三个顶层目录。

## Electron 操作台的接入位置

新前端适合放在 `app/operator_electron/`。窗口按关节状态、夹具定位、设备操作等功能组织。渲染进程负责展示和交互，通过 preload 提供有名称的有限操作，例如订阅关节状态、请求保持、接收命令结果。主进程或配套的 ROS 进程负责转发消息和处理连接中断。驱动使能、运动限位、指令互斥继续由 ROS 后端执行。

第一步可以复用 `/rebotarm/joint_states` 和 `/rebotarm/control_mode` 做只读面板，再接 `/rebotarm/hold`，分别核验服务响应与状态反馈。当前单次接近与停稳复测还有一部分编排留在 Tk 的 `Monitor` 中。迁移这个功能时，先把这段编排提取成可由两种界面调用的后端操作，再替换按钮。Electron 客户端和这项新后端操作尚待实现。

## 边界检查

从仓库根目录运行 `python3 tools/check_architecture.py`，检查三个 Python 包之间的依赖方向、核心包的 ROS 依赖和模块循环。

ROS 包基于 Seeed 的 `87780c6a5c2fb43b55ddebda5eac375ceb9c5a40`，本仓库保留了现场配置。核心算法使用的上游模型和 ROS 运行时的 DM 模型拥有不同的 URDF，分别随各自的包安装。[Seeed 上游版本](https://github.com/Seeed-Projects/reBotArmController_ROS2/tree/87780c6a5c2fb43b55ddebda5eac375ceb9c5a40)
