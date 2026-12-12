# 仓库结构

| 位置 | 负责什么 | 对外入口 |
| --- | --- | --- |
| [app/management](../app/management) | 独立 Electron 管理界面、Go 管理 API、Rust 系统通信层 | 在 `desktop` 运行 `npm run dev` |
| [ROS 操作节点](../ros/src/robotending/robotending/operator) | 机械臂操作编排、相机与状态快照、单次接近和复测 | `ros2 run robotending operator_gateway` |
| [app/RT_Cli](../app/RT_Cli) | The [startup management feature](../app/RT_Cli/src/features/startup_management) keeps terminal views in `display/` and station operations in `business/`. Debian packaging lives in `debian/`. | `sudo rt`, `sudo rt set 1`, `rt status` |
| [src/robotending_core](../src/robotending_core) | 机械臂运动学、标记测量、手眼标定、接近算法与参数持久化 | `robotending_core.arm`、`vision`、`approach` 下相应功能模块 |
| [ros/src/robotending](../ros/src/robotending) | ROS 节点、真机驱动、MoveIt 请求、遥操作和站点启动脚本 | `ros2 run robotending <节点名>`、ROS 话题、服务与动作 |
| [ros/src](../ros/src) 中的 `rebotarm*` 包 | 消息定义、底层控制器、机器人描述和 MoveIt 配置 | 现有 ROS 包名和 launch 入口 |
| [rebotarm_ros2_mvp](../rebotarm_ros2_mvp) | 已部署的脚本路径、桌面入口和每台设备的状态文件 | 兼容旧命令 |

例如，修改“接近目标时怎样计算下一步”，从 [整臂接近算法](../src/robotending_core/robotending_core/approach/whole_arm_approach.py) 开始。修改“收到新检测后何时发布轨迹”，从 [ROS 跟踪节点](../ros/src/robotending/robotending/approach/tag_tracking.py) 开始。修改“操作员何时看到复测结果”，从 [Electron 操作台](../app/management/desktop/src/packages/operator) 开始。

Python 依赖方向为 ROS 节点 → 核心算法。核心包可单独安装，在无 ROS 环境中导入和测试。`ros/src/robotending_core` 指向核心包源码，供 colcon 发现。发布源码时保留符号链接，并包含三个顶层目录。

## 独立管理端

管理端位于 `app/management`。前端采用 React、TypeScript、shadcn/ui、Tailwind CSS 和 CSS。Electron 主进程管理 Go 后端生命周期，渲染进程通过 preload 的 `ManagerAPI` 接口交互。浏览器开发使用 `npm run dev`，Vite 通过共享 Node 运行模块启动 Go，并代理页面的 API 请求。`npm run dev:desktop` 启动 Electron。Go 负责 API 校验、操作互斥和超时，Rust 负责调用 RT_Cli、ROS 2 和操作系统接口。

依赖方向为 Electron → Go → Rust → RT_Cli / ROS / 系统组件。管理端提供服务启停、重启、ROS 节点查询、系统信息和机械臂操作台。Rust 通过本机 Unix socket 访问 ROS 操作节点。运行和构建方式见 [管理端说明](../app/management/README.md)。

单次接近、停稳复测与微调、归零、模式切换和标定已迁入 ROS 操作节点。Electron 展示相机、Tag 测量和关节反馈。驱动使能、运动限位和控制模式由 ROS 后端执行。Tk 包与旧 Python 界面入口已删除。

## 边界检查

从仓库根目录运行 `python3 tools/check_architecture.py`，检查Python 包之间的依赖方向、核心包的 ROS 依赖和模块循环。

从 `app/management/desktop` 运行 `npm run check`，检查 TypeScript 类型、模块公共入口、依赖方向与循环。

ROS 包基于 Seeed 的 `87780c6a5c2fb43b55ddebda5eac375ceb9c5a40`，本仓库保留了现场配置。核心算法使用的上游模型和 ROS 运行时的 DM 模型拥有不同的 URDF，分别随各自的包安装。[Seeed 上游版本](https://github.com/Seeed-Projects/reBotArmController_ROS2/tree/87780c6a5c2fb43b55ddebda5eac375ceb9c5a40)

取放速度由 Go 的 `internal/handlingconfig` 通过 Unix socket 读写本地 MySQL。
前端仍仅调用 ManagerAPI；ROS 在任务开始前读取同一设置并固定本轮速度，
继续独占轨迹规划、限位、运动执行和 CAN 控制。标定位置仍沿用 ROS 的存储适配器。
