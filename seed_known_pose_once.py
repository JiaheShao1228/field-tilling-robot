#!/usr/bin/python
from __future__ import print_function
import math
import time
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped

rospy.init_node('codex_seed_known_pose', anonymous=True)
pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
time.sleep(.7)
for _ in range(3):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.position.x = .594
    msg.pose.pose.position.y = .534
    yaw = 2.4339
    msg.pose.pose.orientation.z = math.sin(yaw / 2.)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.)
    msg.pose.covariance[0] = .0025
    msg.pose.covariance[7] = .0025
    msg.pose.covariance[35] = .04
    pub.publish(msg)
    time.sleep(.4)
print('SEEDED_KNOWN_STOP_POSE')
