#!/usr/bin/python
"""Read-only ROS event stream for a brief raised-wheel network test."""
from __future__ import print_function
import json
import time

import rospy
from std_msgs.msg import String

seen = {}


def observe(kind):
    def callback(message):
        try:
            value = json.loads(message.data)
            if kind == 'actuator':
                value = dict(reason=value.get('reason'), output=value.get('output'),
                             network_ok=value.get('network_ok'),
                             route_ready=value.get('route_ready'))
            else:
                value = dict(state=value.get('state'), wanted=value.get('wanted'),
                             network_ok=value.get('network_ok'), gate_ok=value.get('gate_ok'))
            if value != seen.get(kind):
                seen[kind] = value
                print(json.dumps(dict(t=time.time(), kind=kind, data=value)))
        except (TypeError, ValueError):
            pass
    return callback


rospy.init_node('dashboard_live_test_monitor', anonymous=True)
rospy.Subscriber('/car_patrol/actuator_state', String, observe('actuator'), queue_size=1)
rospy.Subscriber('/car_dashboard/mission_status', String, observe('mission'), queue_size=1)
rospy.spin()
