# 全屋扫描 2.0

小车控制台的全屋扫描版本，支持扫描区域编辑、覆盖路线预览、扫描进度和回起点。

## 主要文件

- app.py 是桌面端入口。
- bridge.py 和 dashboard_point.launch 提供板端桥接及 ROS1 启动配置。
- patrol_integration/ 包含覆盖规划、导航和传感器门控模块。

## 本地运行

Windows 需要 Python 3.11、Tkinter 和 OpenSSH。打开项目目录后运行。

    python -m pip install -r requirements.txt
    python app.py

连接时在界面输入实际小车地址。代码中 192.0.2.x、198.51.100.x 和 203.0.113.x 是示例地址。按设备的 SSH 配置在本机准备 ~/.ssh/tarkbot_ed25519，并核验主机密钥。设备如使用 IP 别名发现，按本机 known_hosts 配置设置 app.py 里的 ROBOT_HOST_KEY_ALIAS。板端功能需要已配置 ROS1 Melodic、底盘、雷达和 car_patrol。部署脚本接受实际小车地址作为参数。

地图和扫描边界在本地另行配置。可用 python -m unittest test_controls test_coverage_core 运行离线测试。名字包含 live 或 smoke 的脚本可能联系实车，仅用于相应测试环境。
