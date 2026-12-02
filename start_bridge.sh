#!/bin/bash
set -e
patrol=/home/xtark/car_patrol
dashboard=/home/xtark/car_dashboard
mkdir -p /home/xtark/.ros/car_dashboard
exec 9>/home/xtark/.ros/car_dashboard/start.lock
flock -w 45 9 || {
  echo 'CARAPP {"type":"error","message":"Robot startup is busy"}'
  exit 1
}
nodes="$(bash "$patrol/ros1.sh" rosnode list 2>/dev/null || true)"
if ! printf '%s\n' "$nodes" | grep -qx '/tarkbot_robot' && \
   ! printf '%s\n' "$nodes" | grep -qx '/rplidarNode'; then
  # use_pose_ekf:=false 是必须的：这台车的 IMU 陀螺 z 轴有固定 +5 deg/s 零偏
  # （实测 0.0874 rad/s，标准差 0.0013，车完全静止），robot_pose_ekf 会把它
  # 当成真实转动融合进 odom，导致 map->odom->base 的朝向一直在转。AMCL 用这个
  # 里程计做预测就会不断被带偏，1 分钟内就滑到 90 度对称的错解上（实测偏
  # 0.87 m / 91 度，雷达-地图吻合从 94% 掉到 22%），表现为地图上小车位置乱跑、
  # 障碍点画偏、门控反复刹车。关掉 EKF 后 odom 直接来自轮式里程计，静止时
  # 位置和朝向都不变。
  nohup bash "$patrol/ros1.sh" roslaunch tarkbot_bringup bringup.launch \
    use_lidar:=true use_camera:=false use_web_video:=false use_pose_ekf:=false \
    >/home/xtark/.ros/car_dashboard/bringup.log 2>&1 </dev/null 9>&- &
fi
for attempt in $(seq 1 30); do
  nodes="$(bash "$patrol/ros1.sh" rosnode list 2>/dev/null || true)"
  if printf '%s\n' "$nodes" | grep -qx '/tarkbot_robot' && \
     printf '%s\n' "$nodes" | grep -qx '/rplidarNode'; then
    flock -u 9
    exec bash "$patrol/ros1.sh" /usr/bin/python -u "$dashboard/bridge.py"
  fi
  sleep 1
done
echo 'CARAPP {"type":"error","message":"Base or LiDAR did not start. Check bringup.log"}'
exit 1
