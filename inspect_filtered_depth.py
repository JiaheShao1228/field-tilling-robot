#!/usr/bin/python
"""Read-only summary of the filtered low-obstacle cloud."""
import collections
import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

rospy.init_node('inspect_filtered_depth', anonymous=True)
msg = rospy.wait_for_message('/car_dashboard/low_obstacle_cloud',
                             PointCloud2, timeout=5)
points = np.asarray(list(point_cloud2.read_points(
    msg, field_names=('x', 'y', 'z'), skip_nans=True)))
print('count', len(points))
if len(points):
    cells = collections.Counter((round(float(x)/.08)*.08,
                                 round(float(y)/.08)*.08)
                                for x, y, _ in points)
    print('top_cells', cells.most_common(15))
    print('closest_front', points[(points[:, 0] > .13) &
                                  (np.abs(points[:, 1]) < .20), 0].min()
          if np.any((points[:, 0] > .13) &
                    (np.abs(points[:, 1]) < .20)) else None)
