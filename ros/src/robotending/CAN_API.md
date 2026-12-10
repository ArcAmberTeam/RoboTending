# CAN 接口

`b601_dm_controller` 拥有 Linux 设备枚举、持久化选择和唯一的电机连接。
`operator_gateway` 异步调用 ROS 服务，Go 经 Rust bridge 将数据交给前端，
Go 和前端不重复扫描设备。

## ROS 服务（供 Rust CLI 等客户端使用）

接口由 `rebotarm_msgs` 生成，默认 `ROS_DOMAIN_ID=43`。

```bash
ros2 service call /rebotarm/can/list rebotarm_msgs/srv/ListCanInterfaces '{}'
ros2 service call /rebotarm/can/select rebotarm_msgs/srv/SelectCanInterface '{id: "socketcan:can0"}'
```

`ListCanInterfaces` 无请求字段，返回：

| 字段 | 含义 |
| --- | --- |
| `interfaces` | 当前枚举的 `CanInterface[]` |
| `selected_id` | 当前选择；设备拔出后仍保留，不自动改选 |
| `can_select` | 驱动现在是否允许切换 |
| `message` | 禁止切换的原因 |

每个接口含 `id`、`name`、`transport`、`endpoint`、`state`、`available`、
`reason`。调用者将 `id` 原样传回，不根据显示名拼接设备路径。

- `socketcan`：扫描 `/sys/class/net` 中 `type=280` 的接口，包括关闭和虚拟
  CAN。`state=up/down` 按 IFF_UP 判定；关闭的接口列出但不可选择。
- `dm-serial`：识别 USB 身份 `2e88:4603` 的 HDSC DM USB-CAN，优先使用
  `/dev/serial/by-id`；`state=ready/permission_denied`。普通串口不冒充 CAN。
- `available` 是设备访问状态，不代表电机已响应。

`SelectCanInterface` 请求为 `id`，返回 `success`、`message`、`selected_id`。
切换仅允许在只读或失能状态、无任务、未持有电机控制权且已知电机均失能时
进行；尚无反馈但驱动从未使能时可换接口恢复读取。驱动再次枚举并验证权限，
拒绝拔出或关闭的设备。切换关闭旧连接、持久化选择、清除旧反馈，下一轮采样
读取新接口。不使能电机、不修改波特率、不执行运动。成功回复仅确认设备选择。

配置写入 `${XDG_STATE_HOME:-~/.local/state}/robotending/can-selection.json`，
`ROBOTENDING_STATE_DIR` 可覆盖目录；不会写入安装目录。`real_arm --port ...`
仍显式覆盖配置，使用 DM serial。

## Go 和 Rust Unix socket 协议

Go `POST /v1/operator` 沿用已有本机认证，支持：

```json
{"action":"can_list"}
{"action":"can_select","interface":"socketcan:can0"}
```

Rust CLI 可通过 `RT_OPERATOR_SOCKET` 的逐行 JSON 协议调用，或原生调用上述
ROS 服务，无需依赖 Go/Electron。`rt-system-bridge operator` 已支持从标准输入
转发这两个动作。当前 RT_Cli 尚无新增用户命令，这里预留稳定的服务接口。

网关回复 `{"ok":true,"output":"","data":...}`；失败为 `ok=false` 和
`output`。列表 data 使用 `interfaces`、`selected`、`canSelect`、`message`；
选择成功使用 `{"accepted":true,"selected":"..."}`。Go 对选择和使能/连接
操作互斥，枚举保持可用。ROS 调用最多等待 2.5 秒，超时不自动重试选择，应
刷新当前选择。最终切换许可始终由驱动检查。

## 权限

安装包的 `70-robotending-can.rules` 仅给当前本地桌面用户授予上述 DM 适配器
的 `uaccess` 权限，不把设备设为全员可写。无桌面会话的站点需管理员给驱动
用户设置 `dialout` 或 ACL 权限。

参考：[Linux SocketCAN](https://docs.kernel.org/networking/can.html)、
[motorbridge SDK](https://github.com/motorbridge/motorbridge)。
