"""ROS interface shared by the coverage mission and the motion gates."""

OWNER_PARAM = '/car_dashboard/offline_scan_owner'
PERMISSION_TOPIC = '/car_dashboard/offline_scan_permission'
PC_LEASE = .65
LOCAL_LEASE = .35


def fresh(stamp, now, lease):
    return stamp > 0 and 0 <= now - stamp <= lease
