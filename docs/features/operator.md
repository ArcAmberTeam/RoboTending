# 操作台与遥操作

独立桌面管理端位于 `app/management`，采用 Electron + TypeScript + shadcn/ui + Tailwind CSS，配套 Go 后端和 Rust 通信层。进入 `app/management/desktop` 后运行 `npm ci`、`npm run dev`，可管理后台服务并读取 ROS 与系统状态。构建、配置及当前功能范围见 [管理端说明](../../app/management/README.md)。

构建管理端后，从仓库根目录选择入口。桌面快捷方式与 `run-real-ui.sh` 打开 Electron 管理界面，操作台自动连接 ROS 网关与关节驱动，新驱动以只读模式启动，已有驱动保持原状态。收到有效关节反馈后，三维视图自动同步实际姿态。打开下方卡片的“使能”开关才会准备运动驱动并使能电机，关闭开关则请求失能。开关位置在驱动确认后更新，连接与操作失败使用弹窗提示。macOS 开发预览不能启动 Linux / ROS 真机后台。完整后台服务仍可通过 RT_Cli 管理。

| 用途 | 命令 |
| --- | --- |
| 启动全部真机后台模块 | `sudo rt set 1` |
| 打开 Electron 管理端 | `./rebotarm_ros2_mvp/run-real-ui.sh` |
| 读取真机驱动模式 | `./rebotarm_ros2_mvp/real-arm-control.sh status` |
| 请求驱动保持当前姿态 | `./rebotarm_ros2_mvp/real-arm-control.sh hold` |
| 在 RViz 中查看真机关节状态 | `./rebotarm_ros2_mvp/desktop-control.sh real-view` |
| 用 Arm 102 控制模拟机械臂 | `./rebotarm_ros2_mvp/desktop-control.sh sim-arm102` |

### RtCli terminal

On a Jetson with the ROS workspace and device SDKs installed, run these commands from the directory containing the ARM64 package.

```bash
sudo apt install ./rt-cli_0.1.0_arm64.deb
sudo rt
```

The installer adds `/usr/bin/rt` and records the operator account, workspace and SDK path in `/etc/default/rt-cli`. It checks the desktop checkout at `~/Desktop/RoboTending/rebotarm_ros2_mvp`, the legacy `~/rebotarm_ros2_mvp`, and `~/RoboTending/rebotarm_ros2_mvp`. The default SDK path is `~/miniforge3/envs/rebot_arm/lib/python3.12/site-packages` under the operator account. Custom paths can be set in that file. Package upgrades preserve it.

`sudo rt` starts the backend and shows the RtCli menu. Choose **1. Help**, **2. Restart services**, or **3. Stop services**. Enter `q` to leave the menu. Restart and stop target the configured workspace's driver, MoveIt launcher, Tag tracker, camera, Arm 102 input and follower processes. The camera and Arm 102 input are shared with simulation.

Use `sudo rt set 1` or `rt start` for a one-shot startup. Use `rt status` to read the current drive mode. The services run as the configured station operator.

Use `rt restart` and `rt stop` for non-interactive service management from the desktop backend.

To build the package on Ubuntu 24.04 ARM64, run the following in `app/RT_Cli`. The package is written to the parent directory.

```bash
sudo apt install build-essential debhelper cargo rustc
dpkg-buildpackage -b -us -uc
```

现场脚本将真机驱动放在 ROS 域 43，仿真放在域 42。Arm 102 的输入桥和真机跟随节点分开实现。软件零位、限位与姿态保持由真机驱动执行。快捷方式的进程日志保存在 `${XDG_STATE_HOME:-~/.local/state}/rebotarm-desktop/`。

[管理端源码](../../app/management) · [Arm 102 遥操作](../../ros/src/robotending/robotending/teleop) · [真机驱动](../../ros/src/robotending/robotending/arm/real_arm.py)
