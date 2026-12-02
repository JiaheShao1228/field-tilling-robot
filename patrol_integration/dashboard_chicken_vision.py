#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Yellow-chick detector ROS node.

Publishes /car_dashboard/chicken_vision_status for the safety gate.
"""
from __future__ import division
import json
import os
import threading
import time

import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from chicken_vision_core import VisionClearance, detect_bgr

rospy.init_node('dashboard_chicken_vision', anonymous=True)

h_min = int(rospy.get_param('~h_min', 20))
h_max = int(rospy.get_param('~h_max', 36))
s_min = int(rospy.get_param('~s_min', 90))
v_min = int(rospy.get_param('~v_min', 90))
min_area = int(rospy.get_param('~min_area', 150))
# The downward camera still sees the floor at this edge of the frame.
roi_top = float(rospy.get_param('~roi_top', 0.15))
# 地贴/胶带是细长条：外接框长宽比通常 >2.5，真小鸡接近方形（≈1）。填充率
# 再兜住斜放的短线段。2026-11-30 实测：黄胶带命中帧为 9x24~9x30，长宽比
# 2.67~3.67，加这两个门槛后不再判成小鸡。
max_aspect = float(rospy.get_param('~max_aspect', 2.2))
# 填充率低于 ~0.42 的“方框”基本是稀疏杂线：2026-11-30 实测黄胶带偶尔会和
# 阴影/第二条线连成 18x30、填充率 0.32 的块，只靠长宽比挡不住。真小鸡是实心
# 体，填充率 0.6~0.8。
min_fill = float(rospy.get_param('~min_fill', 0.42))
topic = rospy.get_param('~rgb_topic', '/camera/rgb/image_rect_color')
stale_after = float(rospy.get_param('~stale_after', 0.8))
release_hold = float(rospy.get_param('~release_hold', 1.))
# 降采样倍数：HSV 在 640x480 上要 0.6 s，超过新鲜度窗口，会让每一帧处理完就被
# 判过期丢掉，状态永远 STALE、车永远不动。2026-11-25 实测 stride=2 仍要 0.30 s，
# 加上图像传输的 0.21 s 后总年龄 0.51 s，刚好越过 0.50 s 上限——每一帧都被丢，
# gate 报 WAIT_CHICKEN_CAMERA、整车不动。stride=3 把耗时压到约 0.13 s，窗口同时
# 放宽到 0.8 s 留余量；min_area 由 detect() 按 N^2 等比折算，判定尺度不变。
stride = max(1, int(rospy.get_param('~stride', 3)))

bridge = CvBridge()
cv2.setNumThreads(1)
vis_pub = rospy.Publisher('/car_dashboard/chicken_visible', Bool,
                          queue_size=1, latch=True)
status_pub = rospy.Publisher('/car_dashboard/chicken_vision_status', String,
                             queue_size=1)
lock = threading.Lock()
clearance = VisionClearance(stale_after, release_hold)
last_published_state = None
last_metrics = {}


def publish_status(now, changes_only=False):
    global last_published_state
    status = clearance.status(now)
    update = (status, min(clearance.clear_frames, 2), clearance.retreat_clear())
    if changes_only and update == last_published_state:
        return
    last_published_state = update
    vis_pub.publish(Bool(data=status in ('CHICKEN', 'CLEARING')))
    payload = dict(state=status, visible_seconds=clearance.visible_seconds(),
                   blocked_seconds=clearance.blocked_seconds(),
                   clear_frames=update[1], retreat_clear=update[2],
                   last_detection_stamp=clearance.last_detection)
    payload.update(last_metrics)
    status_pub.publish(String(data=json.dumps(payload)))


def save_debug_frame(bgr, result, stamp):
    """Keep the first frame of each chicken event for field diagnosis."""
    folder = '/home/xtark/.ros/car_dashboard'
    try:
        if not os.path.isdir(folder):
            os.makedirs(folder)
        cv2.imwrite(os.path.join(folder, 'chicken_last.png'), bgr)
        payload = dict(stamp=stamp)
        payload.update(result)
        with open(os.path.join(folder, 'chicken_last.json'), 'w') as target:
            json.dump(payload, target, sort_keys=True)
        rospy.loginfo('Chicken debug frame saved: area=%d raw_area=%d '
                      'aspect=%.2f fill=%.2f',
                      result['area'], result['raw_area'],
                      result['aspect'], result['fill'])
    except Exception as exc:
        rospy.logwarn_throttle(10, 'Chicken debug save failed: %s', exc)


def on_image(msg):
    global last_metrics
    try:
        stamp = msg.header.stamp.to_sec()
        if stamp <= 0 or not -.2 <= rospy.Time.now().to_sec() - stamp <= stale_after:
            return
        bgr = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if bgr.size == 0:
            raise ValueError('empty RGB image')
        started = time.time()
        result = detect_bgr(bgr, h_min, h_max, s_min, v_min, min_area,
                            roi_top, stride, max_aspect, min_fill)
        cost = time.time() - started
        save_frame = False
        with lock:
            last_metrics = dict(area=result['area'], pixels=result['pixels'],
                                width=result['width'], height=result['height'],
                                aspect=result['aspect'], fill=result['fill'],
                                raw_area=result['raw_area'],
                                raw_width=result['raw_width'],
                                raw_height=result['raw_height'],
                                raw_aspect=result['raw_aspect'],
                                raw_fill=result['raw_fill'],
                                max_aspect=max_aspect, min_fill=min_fill)
            now = rospy.Time.now().to_sec()
            age = now - stamp
            if -.2 <= age <= stale_after:
                previous_obstacle = clearance.obstacle_since
                clearance.observe(stamp, result['chicken'])
                publish_status(now, changes_only=True)
                save_frame = (result['chicken'] and
                              clearance.obstacle_since != previous_obstacle)
            else:
                # 处理时间超过新鲜度窗口时不能拿这帧清刹车（fail-safe），但要
                # 明确叫出来：以前这里是静默丢弃，外部只看到 STALE，无从判断。
                rospy.logwarn_throttle(
                    5, 'Chicken vision frame dropped: processed in %.2fs but is '
                       'now %.2fs old (limit %.2fs); status stays STALE. '
                       'Lower ~stride or reduce robot CPU load.',
                    cost, age, stale_after)
        if save_frame:
            save_debug_frame(bgr, result, stamp)
    except Exception as exc:
        with lock:
            clearance.invalidate()
            publish_status(rospy.Time.now().to_sec(), changes_only=True)
        rospy.logwarn_throttle(3, 'Chicken vision frame rejected: %s', exc)


rospy.Subscriber(topic, Image, on_image, queue_size=1, buff_size=2**24)


def tick(_):
    with lock:
        publish_status(rospy.Time.now().to_sec())


rospy.Timer(rospy.Duration(0.1), tick)
rospy.loginfo('chicken vision ready on %s (H %d-%d S>=%d area>=%d stride=%d '
             'aspect<=%.2f fill>=%.2f)' %
             (topic, h_min, h_max, s_min, min_area, stride,
              max_aspect, min_fill))
rospy.spin()
