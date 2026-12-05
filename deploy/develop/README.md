# 部署开发分支到工作站桌面

`develop` 的 PR 进入 GitHub 托管的 ROS Jazzy 回归测试。合并后工作流测试实际合并提交，在 GitHub Deployments 的 `development` 环境发布通过测试的 SHA。工作站通过出站 HTTPS 每两分钟检查一次，将该版本同步到当前用户桌面的 `RoboTending/`。源代码更新和控制台启动是两个独立操作。

在使用 systemd 的 Linux 工作站上，以目标桌面用户运行 `bash deploy/develop/install.sh`。需要 Git、Python 3 和可访问 GitHub 的网络。需要开机后在用户登录前也部署时，由设备管理员启用该用户的 systemd lingering。

用 `systemctl --user status robotending-develop.timer` 查看定时器，用 `journalctl --user -u robotending-develop.service -n 15` 查看实际部署 SHA。已有桌面仓库应跟踪本项目的 `develop`；本机改动、目标文件冲突、分支分叉会停止本次更新，并在下一次定时运行时重试。
