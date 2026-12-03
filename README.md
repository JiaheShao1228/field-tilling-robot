# 全场地巡查翻地机器人 · 1.0 最终版

`main` 是全屋扫描 1.0 最终版，包含新板连接入口。2.0 在独立的 [`scan-2.0` 开发分支](https://github.com/JiaheShao1228/field-tilling-robot/tree/scan-2.0)维护。

项目目标是让移动机器人按设定边界巡查整个作业场地，并为沿路线开展翻地提供导航基础。当前软件实现了扫描区域编辑、覆盖路线预览、进度查看、断线后核对续扫状态和返回起点。翻地控制与整机联调是后续开发目标。

## 实车巡查演示

[观看覆盖巡查与返回起点演示（MP4）](docs/field-coverage-demo.mp4)

录屏展示了小车沿覆盖路线巡查、实时更新进度并返回起点。该次运行结束时，控制台显示覆盖率 86.0%（目标 80%），回到起点的位置误差 0.06 m、朝向误差 2°。

## 软件环境

- Windows 桌面端使用 Python 3.11 和 Tkinter。离线验证需要 Pillow、NumPy、PyYAML 和 OpenCV，依赖列在 `requirements.txt` 中。
- 联机运行还需要 OpenSSH 和已部署的 ROS1 服务，以及 `car_patrol` 软件包。现场地址、登录和地图在各自环境中配置。

## 安装与启动

**新板启动** · 在 Windows 上双击 [启动新板控制台.cmd](启动新板控制台.cmd)，按新板配置打开控制台。新板上需先部署 ROS1 和 `car_patrol` 驱动。

在项目根目录打开 PowerShell，运行以下命令。控制台启动后，可以先查看界面，需要联机时再连接自己的设备。

```powershell
py -3.11 -m pip install -r requirements.txt
py -3.11 app.py
```

## 离线验证

以下命令运行不依赖 ROS 服务或实车连接的测试，覆盖路线规划、扫描区域、控制台状态和断线重连提示。测试运行在 Windows 桌面会话中。

```powershell
$exclude = @('test_auto_guard.py', 'test_live_network_pause.py', 'test_manual_live.py')
$modules = Get-ChildItem -File -Filter 'test_*.py' |
    Where-Object { $_.Name -notin $exclude } |
    ForEach-Object BaseName
py -3.11 -m unittest $modules
```

已用从 GitHub 下载的源码在 Windows 上通过 123 项离线测试。

## 主要文件

- `app.py` 是桌面控制台入口。
- `bridge.py` 和 `dashboard_point.launch` 提供 ROS1 服务桥接与启动配置。
- `patrol_integration/` 包含覆盖规划、导航和门控模块。
