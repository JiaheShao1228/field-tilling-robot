#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Send coverage prepare and watch generated lanes/route (read-only otherwise)."""
import json
import time

import rospy
from std_msgs.msg import String

rospy.init_node('prep_trigger', anonymous=True)
cmd_pub = rospy.Publisher('/car_dashboard/coverage_cmd', String, queue_size=1)
box = {'status': None}


def on_status(m):
    box['status'] = m.data


rospy.Subscriber('/car_dashboard/coverage_status', String,
                 on_status, queue_size=1)
time.sleep(2)
print('PREP before=%s' % box['status'])
cmd_pub.publish(String(json.dumps({'cmd': 'prepare'})))
print('PREP prepare sent')
start = time.time()
last = None
while not rospy.is_shutdown() and time.time()-start < 12:
    time.sleep(0.5)
    s = box['status']
    if s and s != last:
        last = s
        try:
            d = json.loads(s)
            detail = d.get('detail')
            if isinstance(detail, unicode):
                detail = detail.encode('ascii', 'replace')
            print('[%.1fs] phase=%s lanes=%s seg=%s home=%s detail=%s' % (
                time.time()-start, d.get('phase'), d.get('lanes'),
                d.get('total_segments'), d.get('home'), detail))
        except Exception:
            print('[%.1fs] raw=%s' % (time.time()-start, s[:120]))
