#!/usr/bin/python
"""Read-only RGB/depth diagnostic capture for camera coverage inspection."""
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

rospy.init_node('dashboard_depth_capture', anonymous=True)
bridge = CvBridge()
depth_message = rospy.wait_for_message('/camera/depth/image_rect', Image,
                                      timeout=8)
depth = bridge.imgmsg_to_cv2(depth_message, desired_encoding='passthrough')
if depth.dtype == np.uint16:
    metres = depth.astype(np.float32) / 1000.
else:
    metres = depth.astype(np.float32)
valid = np.isfinite(metres) & (metres > .2) & (metres < 3.0)
normalized = np.zeros(metres.shape, dtype=np.uint8)
normalized[valid] = np.clip((3.0-metres[valid])*255/2.8, 1, 255).astype(np.uint8)
colour = cv2.applyColorMap(normalized, cv2.COLORMAP_JET)
colour[~valid] = 0
cv2.imwrite('/home/xtark/car_dashboard/depth_diagnostic.png', colour)
print('depth_valid=%d/%d min=%.3f' %
      (valid.sum(), valid.size, metres[valid].min() if valid.any() else -1))
for x, y in [(245, 195), (245, 210), (320, 195), (245, 235)]:
    section = metres[max(0, y-8):y+8, max(0, x-8):x+8]
    sample = section[np.isfinite(section) & (section > .2) & (section < 3.)]
    print('depth_roi_%d_%d valid=%d median=%s' %
          (x, y, len(sample), round(float(np.median(sample)), 3)
           if len(sample) else None))
try:
    rgb_message = rospy.wait_for_message('/camera/rgb/image_rect_color', Image,
                                         timeout=3)
    rgb = bridge.imgmsg_to_cv2(rgb_message, desired_encoding='bgr8')
    cv2.imwrite('/home/xtark/car_dashboard/rgb_diagnostic.png', rgb)
    print('rgb_saved')
except Exception as exc:
    print('rgb_unavailable: %s' % exc)
