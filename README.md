# 全场地巡查与翻地机器人

项目目标是制作一台能巡查并翻整整个作业场地的移动机器人。机器人按设定边界规划覆盖路线，为沿路线开展翻地作业提供导航基础。

当前仓库是基于 ROS1 的场地覆盖巡查控制系统，包含区域编辑、路线预览、扫描进度、断线后核对续扫状态和返回起点。翻地机构的控制与整机联调属于后续目标。

## 启动

Windows 需要 Python 3.11、Tkinter 和 OpenSSH。在项目目录中安装 Python 依赖：

    python -m pip install -r requirements.txt

- 原板使用「启动小车控制台.cmd」，在界面输入小车实际地址。按设备的 SSH 配置在本机准备 ~/.ssh/tarkbot_ed25519，并核验主机密钥。代码中的 192.0.2.x、198.51.100.x 和 203.0.113.x 是示例地址。
- Orin 新板使用「启动新板控制台.cmd」。在启动前设置 TARKBOT_ORIN_HOST 和 TARKBOT_ORIN_USER 为实际地址和账号。可用 TARKBOT_ORIN_SSH_KEY 指定本机 .ssh 下的密钥文件名，默认 tarkbot_orin_ed25519。主机密钥别名默认 tarkbot-orin，可通过 TARKBOT_ORIN_HOST_KEY_ALIAS 调整，需与本机 known_hosts 一致。

板端需要已配置的 ROS1、底盘、雷达和 car_patrol。新板入口负责选择 SSH 连接配置，板端仍需具备该设备可用的 car_dashboard/start_bridge.sh 和运行环境。随仓库提供的部署脚本沿用原板的路径配置。地图和扫描边界按现场环境在本机配置。

## 主要文件

- app.py 是桌面控制台入口。
- bridge.py 和 dashboard_point.launch 提供板端桥接与 ROS1 启动配置。
- patrol_integration/ 包含覆盖规划、导航和传感器门控模块。

## 版本与验证

main 整合了两个源码目录。Git 标签 scan-2.0-baseline 保留原先整理的全屋扫描 2.0 快照。统一版本加入了新板连接入口、断线后读取上次扫描进度的提示，并保留了地图保存错误信息的解码修复。

Windows 离线检查通过 123 项，另验证了 Orin 连接配置的读取。需要 ROS 的 test_auto_guard.py 和会连接实车的 test_manual_live.py、test_live_network_pause.py 未运行。此次整理未部署到小车。
