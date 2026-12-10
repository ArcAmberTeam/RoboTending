# 自动部署 develop 的桌面与 ROS 运行时

合入 `develop` 后，GitHub Actions 构建 Electron 管理端及 Go/Rust 后端，再在 Ubuntu 24.04 amd64 的 Jazzy 环境构建 ROS 工作区，运行回归测试，安装生成的 `robotending-runtime` 包，并检查仿真 launch 的参数。管理端和 ROS 装入同一个包，验签后一起更新。通过后，发布任务为该提交创建带签名的 GitHub prerelease。桌面仓库、GitHub 登录和入站 SSH 都不是工作站更新的依赖。

## 工作站

为 Ubuntu 24.04 amd64 配置带签名的 ROS 2 Jazzy APT 源。所需主机工具为 Python 3、OpenSSL、APT、dpkg 和 systemd。管理员从已核实的版本运行 `sudo bash deploy/develop/install.sh`，将更新器和签名公钥安装到系统目录。定时器开机后启动，此后每三分钟检查一次。更新器核对软件包签名、平台、提交号和递增版本，通过 APT 安装依赖和运行时。安装与升级均不使能电机；桌面操作台打开后会自动建立只读通信并显示关节姿态，已有驱动保持原状态。

安装包默认提供以下行为：

- Electron 安装在 `/opt/robotending-manager`，入口为 `/usr/bin/robotending-manager`，首次显示即最大化。
- `70-robotending-can.rules` 为当前本地桌面用户授予 HDSC DM USB-CAN（`2e88:4603`）的 `uaccess` 权限，升级时重新加载并触发规则。无桌面会话的站点仍需管理员配置驱动用户的 `dialout`/ACL 权限。
- 桌面登录时，`/etc/xdg/autostart/robotending-manager.desktop` 启动用户级 `robotending-manager.service`；需要已登录的图形桌面。机器若配置了桌面自动登录，开机即可进入操作台，本包不修改登录认证。
- 升级先通过用户服务正常关闭旧窗口，等待 Go 后端完成已接受的命令，再安装新版并打开窗口。无图形会话时等下次登录启动。用户服务启动命令失败会让安装配置阶段报错；应用运行错误可在用户服务日志中查看。
- `/usr/lib/systemd/sleep.conf.d/60-robotending.conf` 持久禁用睡眠、休眠、混合睡眠及先睡眠后休眠；GNOME 用户的空闲息屏时间设为 0，插电和电池模式的自动睡眠设为 `nothing`。Electron 运行时另持有系统和屏幕防休眠请求。

桌面行为由 `desktop/` 中的包安装脚本和用户服务负责；窗口和运行期间的防休眠由 Electron 主进程负责。网页、Go API、Rust 站点协议不获得电源设置或安装权限。当前签名发布通道仅支持 Ubuntu 24.04 amd64；Jetson ARM64 和 macOS 不会收到这个 Debian 包。浏览器开发服务不会注册系统自启或修改电脑电源设置。

```bash
# 在操作员桌面终端中执行
systemctl --user status robotending-manager.service
journalctl --user -u robotending-manager.service -n 30
/usr/bin/robotending-manager
```

需要取消默认自启时，可在用户的 `~/.config/autostart/robotending-manager.desktop` 中以同名桌面项设置 `Hidden=true`。需要恢复睡眠时，在 `/etc/systemd/sleep.conf.d/90-local.conf` 中将上述四个 `Allow*` 项改为 `yes`。GNOME 的用户电源偏好可在系统设置中恢复；下次启动管理端会重新应用默认值。卸载软件包会移除系统级睡眠配置，但已经写入的 GNOME 用户偏好仍需自行恢复。

```bash
systemctl status robotending-develop.timer
journalctl -u robotending-develop.service -n 30
dpkg-query -W -f='${Version} ${X-Robotending-Commit}\n' robotending-runtime
source /opt/robotending/setup.bash
ros2 pkg prefix robotending
/opt/robotending/share/robotending/launchers/run-ik-sim.sh --show-args
```

切换旧工作站时，待系统包安装并验证后，由原桌面用户运行 `systemctl --user disable --now robotending-develop.timer`。原工作区里的设备标定与本地文件由站点保管，部署器只更新软件包管理的文件。安装版的 ROS 启动文件、模型和 Python 模块位于 `/opt/robotending`。本机数据沿用 `ROBOTENDING_STATE_DIR`、`ROBOTENDING_CALIBRATION_DIR` 或用户状态目录的约定。

## 发布签名

签名私钥保存在 GitHub 环境 `develop-packages` 的 `ROS_DEB_SIGNING_KEY` 中，该环境只允许 `develop` 分支部署。对应的 RSA 公钥是 `signing-key.pem`。更换密钥时应通过管理渠道同步工作站信任的公钥。PR 构建仅测试，合并后的工作流负责签名。目标机仅接受当前 `develop` 提交的包。测试或验签失败时，已有安装继续使用。
