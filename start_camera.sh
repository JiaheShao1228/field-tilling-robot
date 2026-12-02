#!/bin/bash
set -e
patrol=/home/xtark/car_patrol
state_dir=/home/xtark/.ros/car_dashboard
log="$state_dir/camera.log"
mkdir -p "$state_dir"
exec 9>"$state_dir/camera.lock"
flock -w 8 9 || { echo 'Camera startup or shutdown is busy' >&2; exit 1; }

camera_running() {
  timeout 3 bash "$patrol/ros1.sh" rosnode list 2>/dev/null | grep -qx '/camera/driver'
}

if [ "${1:-start}" = stop ]; then
  if pgrep -f '[d]ashboard_(point_navigator|coverage_mission|chicken_vision).py' >/dev/null; then
    echo 'Camera is required by automatic navigation' >&2
    exit 1
  fi
  # Match only the Astra launch whose stdout is the dashboard's own log.
  for pid in $(pgrep -f '/[r]oslaunch astra_camera astra\.launch( |$)' || true); do
    [ "/proc/$pid/fd/1" -ef "$log" ] || continue
    kill -INT "$pid" 2>/dev/null || true
    for attempt in $(seq 1 60); do
      [ "/proc/$pid/fd/1" -ef "$log" ] || break
      sleep 0.2
    done
    if [ "/proc/$pid/fd/1" -ef "$log" ]; then
      echo 'Astra launch did not shut down' >&2
      exit 1
    fi
  done
  if ! nodes="$(timeout 3 bash "$patrol/ros1.sh" rosnode list 2>/dev/null)"; then
    echo 'Unable to confirm camera shutdown with ROS' >&2
    exit 1
  fi
  if printf '%s\n' "$nodes" | grep -qx '/camera/driver'; then
    echo 'Camera driver is still running outside dashboard control' >&2
    exit 1
  fi
  exit 0
fi

if camera_running; then
  exit 0
fi
# 已经有 astra launch 在跑就绝不再起第二路：两个驱动抢同一个 USB 设备会一起
# 报 "Resource busy"，结果谁都没有画面、小鸡视觉永远 STALE、整车不动。
# rosnode 里两路都注册成 /camera/driver，只按节点名查不出来，必须按进程查。
if pgrep -f '/[r]oslaunch astra_camera astra\.launch( |$)' >/dev/null; then
  exit 0
fi
nohup bash "$patrol/camera.sh" \
  >"$log" 2>&1 </dev/null 9>&- &
for attempt in $(seq 1 30); do
  if camera_running; then
    exit 0
  fi
  sleep 1
done
# 30 秒内没等到 /camera/driver 就明确失败：以前脚本会走完 for 循环、
# 以最后一条 sleep 的 0 状态退出，bridge 误判“相机已就绪”，于是视觉
# 小鸡判停在没有画面的情况下被悄悄关掉。
echo 'Camera driver did not start; see camera.log' >&2
exit 1
