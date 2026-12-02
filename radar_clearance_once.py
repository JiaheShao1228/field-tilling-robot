#!/usr/bin/python
from __future__ import print_function
import json
import rospy
from std_msgs.msg import String

rospy.init_node('codex_clearance_once', anonymous=True)
for _ in range(3):
    message = rospy.wait_for_message('/car_patrol/safety_context', String, timeout=5)
    data = json.loads(message.data)
    points = data.get('points') or []
    front = [x - .13 for x, y in points if x > .13 and abs(y) <= .14]
    right = [-y - .119 for x, y in points if y < -.119 and -.13 <= x <= .40]
    left = [y - .119 for x, y in points if y > .119 and -.13 <= x <= .40]
    print('healthy=%s pose=%s points=%d front=%s right=%s left=%s' % (
        data.get('healthy'), data.get('pose'), len(points),
        round(min(front), 3) if front else None,
        round(min(right), 3) if right else None,
        round(min(left), 3) if left else None))
