# RoboTending 管理端

独立桌面应用采用 Electron、React、TypeScript、shadcn/ui、Tailwind CSS 和 CSS。
Go 提供管理 API，Rust 通过 RT_Cli、ROS CLI 和操作系统接口读取状态、执行站点操作。

RoboTending 字标使用本地内置的 Cinzel Decorative Regular，来自 Google Fonts。侧栏中文使用 [霞鹜文楷 TC](https://github.com/lxgw/LxgwWenkaiTC) v1.530 的 Regular 和 Medium 字重，其余区域中文使用系统黑体字体栈（苹方、微软雅黑、思源黑体等），拉丁文字使用 Inter。两款本地字体均采用 SIL OFL 1.1 许可证，字体源文件与来源记录位于 `desktop/src/packages/ui/lib/fonts`，许可证位于 `desktop/public/licenses`，随前端产物一起打包；字体注册入口为 `desktop/src/packages/ui/typography.css`，运行时无需访问外部字体服务。

```text
Electron renderer → preload → Electron main → Go HTTP API → Rust bridge
                                                            ├─ RT_Cli
                                                            ├─ ROS 2
                                                            └─ OS

Browser dev → Vite /api proxy → Go HTTP API → Rust bridge
```

当前操作台上方显示两个并排的圆角视区：左侧夹爪相机，右侧 B601-DM 三维模型；下方卡片与侧栏共用液态玻璃样式，最左侧提供“使能”滑动开关（蓝色开启、灰色关闭），中间为机械臂速度输入区，用浅灰阴影细线与连接列表隔开；右侧为标定和雷达卡片。页面按窗口高度分配上下区域；只有雷达左侧的按钮列表在容不下时滚动，雷达和整个右侧页面保持固定。右侧使用 Three.js 和 URDFLoader，支持拖动旋转、滚轮缩放、方向键平移、加减键缩放及 Home / 按钮重置视角；有六轴反馈时同步实际姿态，离线首次打开时标为“模型预览”，反馈中断后保留最后姿态并显示中断状态。这里提供模型可视化，不运行 MuJoCo 物理仿真。相机未连接时显示等待状态。操作失败与三维视图加载错误通过弹窗展示；关闭三维错误弹窗后可用“查看错误”重新打开，相机未连接等常态不会反复弹窗。旧的参数与模式按钮已从当前页面移除，后端协议保留。

进入操作台时自动发送一次 `connect` 请求，Go 在站点操作锁内通过 Rust 的 `observe` 调用选定工作区的 `desktop-control.sh real-monitor`。启动器仅补齐 ROS 网关与只读关节驱动；已有驱动直接复用，不重启、不切换模式、不发送使能或运动指令。Go 等待有效关节反馈后返回状态，三维视图随约每 250 ms 的状态读取同步实际姿态。连接阶段受 90 秒总期限限制，反馈等待最多 15 秒；失败使用弹窗，状态轮询继续，后续反馈恢复时自动恢复显示。开发模式的 React StrictMode 不会重复发送这次连接请求。该路径不依赖相机、MoveIt、Tag 追踪或 Arm 102。

打开“使能”开关后，Go 请求 Rust 调用 `desktop-control.sh real-connect`，准备处于失能状态的 `--motion` 驱动；已有运动驱动会复用，只读驱动会切换到支持显式使能的驱动。Go 等待新鲜关节反馈与 ROS 的可使能状态，然后仅发送一次 `enable` 请求，经网关调用 `/rebotarm/enable`。只有驱动切换到已使能模式且反馈有效时，开关才显示开启及“使能”；接受请求不代表成功。准备阶段最长受 90 秒总期限限制，反馈等待 15 秒、使能确认 8 秒。打开或更新软件不会自动使能电机。

关闭开关仅发送一次 `disable`，经网关调用 `/rebotarm/disable`；此路径不启动或重启服务。Go 在 20 秒总期限内等待有效反馈确认失能（确认阶段最多 8 秒），然后显示“未使能”。请求处理中锁定开关，画面与姿态继续刷新。失败不自动重试，故障或反馈中断时保留最后确认的开关位置并标出实际状态，不把断线当成失能。macOS 开发预览不能启动 Linux / ROS 机械臂服务；启动器会明确提示在目标机操作，Linux 缺少 `flock` 时则提示安装 `util-linux`。

驱动重启后若 CAN 仍报告任一电机使能，发布 `unmanaged` 状态，开关保持开启并提示先失能；不自动接管或改变电机扭矩，也不允许取料。显式关闭开关会向关节和夹爪发送失能命令，即使新进程尚未持有控制权；只有随后收到全部电机失能反馈才显示未使能。

模型来自仓库 `src/robotending_core/robotending_core/arm/assets/B601-DM`；构建时自动复制 URDF 和视觉网格到前端静态资源中，运行时无需外网。三维视图按交互、尺寸变化和关节反馈重绘，不运行持续空转的渲染循环。

## 运行

需要 Node.js 22.12+、Go 1.22+ 和 Rust stable。运行目标为 Linux Jetson，macOS 可用于开发界面及后端。构建产物使用本机架构，Jetson ARM64 版本需在 Linux ARM64 环境构建。

在仓库根目录运行以下命令。

```bash
cd app/management/desktop
npm ci
npm run dev
```

`npm run dev` 启动浏览器开发服务，访问 `http://127.0.0.1:5173/`，支持前端热更新。
Vite 自动启动 Go 后端，并在本地代理中添加认证令牌，浏览器调用实际管理 API。
启动 Electron 开发窗口使用 `npm run dev:desktop`。两种开发方式默认使用相同端口，分别运行即可。

启动前会构建 Go 服务、Rust bridge 和 RT_Cli，并放入 `desktop/resources`。
开发启动自动查找仓库中的 `rebotarm_ros2_mvp`。安装版优先使用随包更新的 `/opt/robotending/share/robotending/launchers`，找不到时才查找操作员家目录内的
`Desktop/RoboTending`、`RoboTending` 和 `rebotarm_ros2_mvp`。

可用环境变量指定实际站点配置。

```bash
export ROBOTENDING_LEGACY_WORKSPACE=/path/to/RoboTending/rebotarm_ros2_mvp
export ROBOTENDING_DEVICE_PYTHONPATH=/path/to/device/site-packages
npm run dev
```

RT_Cli 默认优先使用 `/usr/bin/rt`，它会加载 `/etc/default/rt-cli` 的站点配置。
其余环境使用随管理端构建的 RT_Cli。`RT_CLI_BIN` 可覆盖可执行文件路径。
使用安装的 `rt` 时，请将管理端的工作区变量设为 `/etc/default/rt-cli` 中相同的路径，
确保 ROS 查询和启停指向同一站点。使能准备由 Rust 直接调用选定工作区的启动器，避免旧版系统 RT_Cli 不支持新入口。以安装时配置的非 root 操作员账户运行桌面应用。

## 构建与校验

```bash
cd app/management/desktop
npm run build
npm start
npm run package
```

`npm run package` 输出当前平台可运行的应用目录至 `desktop/release`，包含 Go、Rust 和 RT_Cli 可执行文件。ROS、SDK 和站点工作区由目标设备提供。

Electron 窗口默认最大化；打包后的应用在运行期间保持系统和屏幕唤醒。Ubuntu 工作站的签名更新包同时包含桌面与 ROS，安装或升级后自动打开管理端、桌面登录时自启，并设置持久禁止睡眠/休眠及 GNOME 不息屏。安装与电源设置边界、适用平台及恢复方式见 [自动部署说明](../../deploy/develop/README.md)。这些系统设置不在浏览器开发模式中应用。

```bash
cd app/management/server
go test -race ./...
cd ../bridge
cargo test --locked
cd ../desktop
npm run check
```

Go 仅监听随机的本机回环端口。Node 运行模块生成每次启动的认证令牌。Electron 渲染进程通过命名 IPC 请求操作，浏览器开发通过仅监听本机的 Vite 代理请求操作。令牌保留在 Node 进程中。Go 校验动作并互斥执行，状态读取期限为 12 秒，启停操作期限为 90 秒。超时会终止本次调用的进程组，站点可能已经完成部分启动步骤，需刷新状态后处理。超时响应会明确报告失败，后台不会自动重试启停。

关闭应用时，Go 等待已接受的启停操作结束。RT_Cli 启动的常驻站点进程使用现有站点启动脚本管理。服务重启和停止需要界面确认，操作结果在当前会话内保留最近 30 条。

渲染模块通过 `src/packages` 下的根入口导入，`lib` 为私有实现。`npm run check` 包含 TypeScript 和 dependency-cruiser 边界检查。Go `internal` 包封装 API 与桥接执行，Rust `station` 模块封装系统调用。

桌面快捷方式使用的 `rebotarm_ros2_mvp/run-real-ui.sh` 已指向 Electron。
部署独立应用时可将 `RT_MANAGER_EXECUTABLE` 设置为应用可执行文件路径。
原 Tk 界面与包已删除，运动编排及其回归测试迁入 `ros/src/robotending`。首次升级需重新运行 colcon 构建。已有工作区中的旧 `robotending_operator` 安装缓存可在设备升级时清理。


## ROS 操作节点

下方连接区域的 CAN 下拉菜单从 ROS 驱动读取 Ubuntu 设备列表，每 3 秒刷新，
也可手动刷新。支持已启动的 SocketCAN 与已识别的 HDSC DM USB-CAN；选择由
ROS 保存，重启后沿用。仅在未使能且无任务时允许切换，切换不使能电机。
错误使用弹窗显示。给 Rust CLI 预留的服务和 socket 协议见
[CAN API](../../ros/src/robotending/CAN_API.md)。

`rt start` 的真机后台启动流程会启动 `operator_gateway`，也可在已加载工作区的终端运行以下命令。

```bash
ROS_DOMAIN_ID=43 ros2 run robotending operator_gateway
```

节点复用原有 ROS 服务、MoveIt 动作和单次接近算法，通过权限为 `0600` 的 Unix socket 提供状态与操作请求。默认路径是 `${XDG_STATE_HOME:-~/.local/state}/rebotarm-desktop/operator.sock`，可使用 `RT_OPERATOR_SOCKET` 同时配置节点和管理端。两者使用同一操作员账户运行。

所有请求在 ROS executor 线程校验和执行。界面约每 250 ms 读取状态，相机由节点编码为 JPEG。关闭窗口或连续 3 秒失去操作台连接时，节点对正在进行的归零、单次接近、停稳微调请求保持。持续跟踪模式沿用 ROS 驱动的状态管理。服务回复、运动结果和复测结果通过界面反馈区域显示。

在 ROS Jazzy 工作区构建并加载后运行迁移回归。

```bash
python3 -m pytest ros/src/robotending/test/test_snapshot.py ros/src/robotending/test/test_operator_requests.py
```

`test_snapshot.py` 对复杂停稳复测状态使用局部内部替身，沿用迁移前的回归用例。`test_operator_requests.py` 对请求校验使用无设备适配器，验证拒绝无效参数及不可用操作。

## 摄像头与检测

CAN 下方的摄像头列表来自 ROS 对 Ubuntu V4L2 的枚举。选择后，ROS 释放旧设备并打开新设备，同一图像源同时进入 AprilTag 解码和 YOLO11n 检测；切换时清除旧画面与结果。前端显示 ROS 带框画面，物体为红框、AprilTag 0、2 为绿框，不显示物体类别。摄像头选择框下只有分辨率下拉框，选项由设备能力生成（480p/720p/1080p），同步调整采集和 YOLO 推理尺寸。右上角 FPS 统计最近一秒实际加载的不同画面；图像独立于关节状态轮询。所用 Tag 编码沿用站点配置，默认 25h9。模型随安装包提供，无需启动时下载。

相机服务独立于机械臂反馈和 MoveIt；切换设备要求机械臂失能或只读。其他摄像头的识别结果仅用于预览，不能直接套用夹爪相机外参发出机械臂运动。服务、主题以及 Go/Rust CLI 请求见 [Camera API](../../ros/src/robotending/CAMERA_API.md)。安装资源路径不会再被用作可写配置目录；安装版软件零点保存在用户的 `~/.local/state/robotending`。

## 夹具取放

雷达左侧提供“收料”“上料”“取料（测试）”。标定时只需手动放置标点并确认保存，不要求相机已经看到 AprilTag。测试只要求夹具位置已标定，收料和上料分别需要对应料盘。点击取料后，ROS 按标点方向抬高、低头查找 Tag，获取稳定定位后才进入夹取；手动标点不充当夹持高度或姿态。任务运行时显示实际阶段与独立停止按钮。启动器只准备无界面的 MoveIt，运动、视觉微调、夹持接触及碰撞检查由 ROS 执行。详细动作、CAD 尺寸、停止与中断恢复协议见 [Handling API](../../ros/src/robotending/HANDLING_API.md)。

取放速度输入框从本地 MySQL 读取，首次默认基准 14°/s，可设置 1–14°/s，按回车保存。
前端通过 Go 的 `handling_settings` / `handling_settings_save` API 读写，
Go 使用本机 Unix socket 和现有 `auth_socket` 账户，不向渲染层传递数据库凭据。
ROS 在每次取放开始前读取并固定该速度；普通转移受驱动 10°/s 限速，精细接近使用半速，基准 14 时最高 7°/s、17.5 mm/s。
保存不会触发使能、移动或改变正在执行的任务。数据库读取失败后自动重试，
保存失败会提示错误，不会以未保存的输入值启动运动。
