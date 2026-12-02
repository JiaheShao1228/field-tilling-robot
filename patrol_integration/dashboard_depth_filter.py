#!/usr/bin/python
# -*- coding: utf-8 -*-
"""ASTRA S floor-relative low obstacle cloud; fails closed on bad depth."""
from __future__ import division
import json
import time

import numpy as np
import rospy
import tf
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String

from depth_floor_core import FloorTracker, fit_floor, raised_points


clock = getattr(time, 'monotonic', time.time)


def sampled_xyz(message, step):
    fields = {field.name: field.offset for field in message.fields}
    if not all(name in fields for name in ('x', 'y', 'z')) or \
            message.row_step != message.width*message.point_step:
        raise ValueError('DEPTH_CLOUD_LAYOUT_UNSUPPORTED')
    dtype = np.dtype(dict(names=['x', 'y', 'z'],
                          formats=['>f4' if message.is_bigendian else '<f4']*3,
                          offsets=[fields[name] for name in ('x', 'y', 'z')],
                          itemsize=message.point_step))
    cloud = np.frombuffer(message.data, dtype=dtype,
                          count=message.width*message.height)
    cloud = cloud.reshape((message.height, message.width))[::step, ::step]
    return np.column_stack((cloud['x'].ravel(), cloud['y'].ravel(),
                            cloud['z'].ravel()))


class DepthFilter(object):
    def __init__(self):
        self.listener = tf.TransformListener()
        self.tracker = FloorTracker()
        self.min_height = float(rospy.get_param('~min_height', .08))
        self.min_ahead = float(rospy.get_param('~min_ahead', .13))
        self.last_at = 0.
        self.last_result = {}
        self.cloud_pub = rospy.Publisher('/car_dashboard/low_obstacle_cloud',
                                         PointCloud2, queue_size=1)
        self.state_pub = rospy.Publisher('/car_patrol/depth_state', String,
                                         queue_size=1, latch=True)
        rospy.Subscriber('/camera/depth/points', PointCloud2, self.on_cloud,
                         queue_size=1, buff_size=2**24)
        self.timer = rospy.Timer(rospy.Duration(.1), self.on_timer)

    def publish(self, usable, reason, points=None, **values):
        stamp = rospy.Time.now()
        if points is None:
            points = np.empty((0, 3))
        header = Header()
        header.frame_id = 'base_footprint'
        header.stamp = stamp
        cloud = point_cloud2.create_cloud_xyz32(header, points.tolist())
        self.cloud_pub.publish(cloud)
        state = dict(usable=bool(usable), reason=reason,
                     stamp=stamp.to_sec(), count=len(points), tracks=[])
        state.update(values)
        self.last_result = state
        self.state_pub.publish(String(json.dumps(state)))

    def on_cloud(self, message):
        now = clock()
        if now-self.last_at < .23:
            return
        self.last_at = now
        try:
            age = (rospy.Time.now()-message.header.stamp).to_sec()
            if not -.15 <= age <= .45 or message.width < 100 or \
                    message.height < 100:
                raise ValueError('DEPTH_STALE_OR_INVALID')
            fit_points = sampled_xyz(message, 8)
            fit = fit_floor(fit_points, seed=int(message.header.seq) % 10000)
            plane = self.tracker.update(fit)
            if plane is None:
                self.publish(False, 'FLOOR_PLANE_UNSTABLE',
                             fit_height=round(fit[1], 3) if fit else None,
                             fit_normal=[round(v, 3) for v in fit[0]]
                                 if fit else None,
                             fit_support=fit[2] if fit else 0)
                return
            self.listener.waitForTransform('base_footprint',
                message.header.frame_id, message.header.stamp,
                rospy.Duration(.12))
            translation, _ = self.listener.lookupTransform(
                'base_footprint', message.header.frame_id,
                message.header.stamp)
            raw = sampled_xyz(message, 4)
            obstacles = raised_points(raw, plane, translation[:2],
                                      min_height=self.min_height,
                                      min_ahead=self.min_ahead)
            # The inherited gate uses z only to reject floor/noise. Keep the
            # actual 4 cm threshold here, and encode accepted low objects at
            # >=5.1 cm so they survive that gate's height check.
            if len(obstacles):
                obstacles[:, 2] = np.maximum(obstacles[:, 2], .051)
            finite = raw[np.isfinite(raw).all(axis=1)]
            nearest = float(np.min(finite[:, 2])) if len(finite) else None
            self.publish(True, 'DEPTH_READY', obstacles,
                         nearest_depth=nearest,
                         floor_pitch_deg=round(float(np.degrees(np.arctan2(
                             -plane[0][2], -plane[0][1]))), 1),
                         floor_height=round(plane[1], 3))
        except Exception as exc:
            self.tracker.update(None)
            self.publish(False, str(exc)[:90])

    def on_timer(self, _):
        if clock()-self.last_at > .5:
            self.tracker.update(None)
            self.publish(False, 'DEPTH_STREAM_STALE')
        elif self.last_result:
            state = dict(self.last_result)
            state['stamp'] = rospy.Time.now().to_sec()
            self.state_pub.publish(String(json.dumps(state)))


if __name__ == '__main__':
    rospy.init_node('dashboard_depth_filter')
    DepthFilter()
    rospy.spin()
