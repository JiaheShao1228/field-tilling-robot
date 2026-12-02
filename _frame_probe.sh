#!/bin/bash
echo "=== 1. stop stuck auto launch ==="
pid=$(cat /home/xtark/.ros/car_dashboard/point_navigation.pid 2>/dev/null)
echo "pid file=$pid"
[ -n "$pid" ] && kill -INT $pid 2>/dev/null
sleep 3
for p in $(ps -ef | grep 'roslaunch' | grep 'dashboard_point.launch' | grep -v grep | awk '{print $2}'); do
  echo "kill leftover $p"; kill $p 2>/dev/null
done
sleep 2
ps -ef | grep dashboard_point.launch | grep -v grep || echo "auto launch stopped"

echo "=== 2. start Hector (static) ==="
nohup bash /home/xtark/car_patrol/ros1.sh roslaunch \
  /home/xtark/tarkbot/ros_ws/src/tarkbot_slam/launch/includes/tarkbot_hector.launch \
  > /tmp/hector_probe.log 2>&1 &
HEC=$!
sleep 7

echo "=== 3. read TF ==="
timeout 10 bash /home/xtark/car_patrol/ros1.sh /usr/bin/python -u -c "
import rospy,tf,math
rospy.init_node('hpos',anonymous=True)
l=tf.TransformListener(); rospy.sleep(2.0)
for p,c in [('map','base_footprint'),('odom','base_footprint')]:
  try:
    t,r=l.lookupTransform(p,c,rospy.Time(0))
    y=math.degrees(tf.transformations.euler_from_quaternion(r)[2])
    print('%s->%s x=%.3f y=%.3f yaw=%.1f'%(p,c,t[0],t[1],y))
  except Exception as e:
    print('%s->%s FAIL %s'%(p,c,str(e)[:60]))
" 2>&1

echo "=== 4. stop Hector ==="
kill -INT $HEC 2>/dev/null
sleep 2
for p in $(ps -ef | grep hector_mapping | grep -v grep | awk '{print $2}'); do echo "kill hector $p"; kill $p 2>/dev/null; done
sleep 1
echo done
