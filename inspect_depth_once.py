#!/usr/bin/python
"""Read-only ASTRA point cloud diagnostic; never publishes motor commands."""
from __future__ import print_function
import math

import numpy as np
import rospy
import tf
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2


rospy.init_node('dashboard_depth_inspect', anonymous=True)
cloud = rospy.wait_for_message('/camera/depth/points', PointCloud2, timeout=8)
uvs = [(u, v) for v in range(0, cloud.height, 8)
       for u in range(0, cloud.width, 8)]
points = np.asarray(list(point_cloud2.read_points(
    cloud, field_names=('x', 'y', 'z'), skip_nans=False, uvs=uvs)), dtype=float)
uv = np.asarray(uvs)
valid = np.isfinite(points).all(axis=1) & (points[:, 2] > 0)
center = valid & (np.abs(points[:, 0]) < .18)
print('frame=%s width=%d height=%d valid=%d/%d' %
      (cloud.header.frame_id, cloud.width, cloud.height, valid.sum(), len(uvs)))
if valid.any():
    print('depth_metres_p01_p10_p50=%s' %
          np.percentile(points[valid, 2], [1, 10, 50]).round(3).tolist())
if center.any():
    print('center_nearest_depth=%.3f' % points[center, 2].min())
    for lo, hi in [(.2, .3), (.3, .4), (.4, .5), (.5, .6), (.6, .8), (.8, 1.2)]:
        print('center %.1f-%.1f m: %d samples' %
              (lo, hi, np.sum(center & (points[:, 2] >= lo) &
                               (points[:, 2] < hi))))
cloud_points = points[valid]
if len(cloud_points) >= 30:
    rng = np.random.RandomState(7)
    best = (0, None, None)
    for _ in range(300):
        trial = cloud_points[rng.choice(len(cloud_points), 3, replace=False)]
        normal = np.cross(trial[1]-trial[0], trial[2]-trial[0])
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[1] > 0:
            normal = -normal
        if normal[1] > -.65 or not -.72 < normal[2] < -.05 or \
                abs(normal[0]) > .30:
            continue
        offset = -np.dot(normal, trial[0])
        if not .05 < offset < .8:
            continue
        height = np.abs(cloud_points.dot(normal)+offset)
        count = int(np.sum(height < .025))
        if count > best[0]:
            best = (count, normal, offset)
    if best[1] is not None:
        height = cloud_points.dot(best[1])+best[2]
        print('floor_fit inliers=%d/%d normal=%s height=%.3f pitch_deg=%.1f' %
              (best[0], len(cloud_points), best[1].round(3).tolist(), best[2],
               math.degrees(math.atan2(-best[1][2], -best[1][1]))))
        for lo, hi in [(.4, .55), (.55, .7), (.7, .9), (.9, 1.2)]:
            sample = (cloud_points[:, 2] >= lo) & (cloud_points[:, 2] < hi) & \
                (np.abs(cloud_points[:, 0]) < .23)
            raised = sample & (height > .03) & (height < .16)
            print('depth %.2f-%.2f m: visible=%d raised_3_to_16cm=%d' %
                  (lo, hi, sample.sum(), raised.sum()))
listener = tf.TransformListener()
try:
    listener.waitForTransform('base_footprint', cloud.header.frame_id,
                              cloud.header.stamp, rospy.Duration(2))
    position, quaternion = listener.lookupTransform(
        'base_footprint', cloud.header.frame_id, cloud.header.stamp)
    rotation = tf.transformations.quaternion_matrix(quaternion)[:3, :3]
    body = points[valid].dot(rotation.T) + np.asarray(position)
    front = body[(body[:, 0] > .13) & (body[:, 0] < 1.0) &
                 (np.abs(body[:, 1]) < .23)]
    print('camera_in_base=%s' % [round(v, 3) for v in position])
    print('front_samples=%d' % len(front))
    for lo, hi in [(.13, .3), (.3, .43), (.43, .6), (.6, .9)]:
        area = front[(front[:, 0] >= lo) & (front[:, 0] < hi)]
        print('body_x %.2f-%.2f m: %d points; body_z p10/p50/p90=%s' %
              (lo, hi, len(area), np.percentile(area[:, 2], [10, 50, 90]).round(3).tolist()
               if len(area) else []))
except Exception as exc:
    print('TF_ERROR: %s' % exc)
