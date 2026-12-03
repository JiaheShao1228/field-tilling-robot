#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Point-to-point navigator with a fixed map and temporary route obstacles.

Independent of the earlier static navigator. It never publishes /cmd_vel:
velocity_gate and dashboard_watchdog remain the final safety chain.
"""
from __future__ import division
import json
import math
import threading
import time
from collections import namedtuple

import actionlib
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import (MoveBaseAction, MoveBaseFeedback,
                                MoveBaseResult)
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion

from coverage_core import swept_collision
from gate_core import (CHICKEN_BACKOFF_LIMIT, CHICKEN_BACKOFF_SPEED, CHICKEN_WAIT,
                       LIDAR_BACKOFF_LIMIT, LIDAR_BACKOFF_SPEED, LIDAR_DETOUR_WAIT,
                       forward_obstacle, monotonic_time)
from point_route_core import (BODY_HALF_LENGTH, BODY_HALF_WIDTH,
                              COVERAGE_GOAL_OFFSET, COVERAGE_REJOIN_RESULT,
                              FixedGrid, ObstacleClock,
                              limit_step, route_obstacles, wrap)
from scan_region import load_region

# The floor camera indicates presence in the strip ahead of the bumper.
# Its RGB detection does not measure depth or object width.
CHICKEN_FRONT_GAP = .05
CHICKEN_POSITION_MARGIN = .09


def chicken_footprint(points):
    margin = CHICKEN_POSITION_MARGIN
    offsets = ((0., 0.), (-margin, -margin), (-margin, margin),
               (margin, -margin), (margin, margin))
    return [(x+dx, y+dy) for x, y in points for dx, dy in offsets]


clock = monotonic_time
Avoidance = namedtuple('Avoidance', 'waiting countdown near gap marks '
                                    'checking pending unavailable reverse')
LidarRetreat = namedtuple('LidarRetreat', 'event origin started_at marks')


class PointNavigator(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.grid = None
        self.full_grid = None
        self.region_grid = None
        self.use_full_map = False
        self.region_polygon = load_region(rospy.get_param('~region_path', ''),
                                          rospy.get_param('~scan_map_name', ''))
        self.goal = None
        self.path = []
        self.plan_revision = 0
        self.last_plan_at = 0.
        self.context = None
        self.context_at = 0.
        self.gate = None
        self.gate_at = 0.
        self.phase = 'IDLE'
        self.detail = ''
        self.last_obstacle_payload = None
        self.last_obstacle_at = 0.
        self.wait = ObstacleClock(
            clear_seconds=float(rospy.get_param('~clear_seconds', 1.5)))
        self.coverage_goal = False
        self.coverage_goal_token = None
        self.work_row_context = None
        self.next_goal_chicken_marks = []
        self.next_goal_chicken_mark_at = {}
        self.use_chicken_vision = bool(rospy.get_param('~use_chicken_vision', False))
        self.reset_avoidance()
        self.stop_gap = max(0.05, float(rospy.get_param('~stop_gap', 0.15)))
        # 上限放宽到 0.16 m/s / 0.60 rad/s：launch 默认 0.12/0.45，留出调快余量。
        self.speed = min(.16, float(rospy.get_param('~speed', .12)))
        self.scan_speed = min(.16, max(self.speed, float(
            rospy.get_param('~scan_speed', self.speed))))
        self.turn = min(.60, float(rospy.get_param('~turn_speed', .45)))
        self.last_command = (0., 0.)
        self.last_tick_at = 0.
        # 路线上的阻挡持续满等待时间，使用最新障碍数据规划绕行。
        self.detour_wait = max(LIDAR_DETOUR_WAIT, float(
            rospy.get_param('~obstacle_detour_seconds', LIDAR_DETOUR_WAIT)))
        # 终点是否要求"精确落点"：回起点段由覆盖任务在 z 上标记，
        # 避免被吸附到 60cm 外的安全格，回不到原始位置。
        self.exact_goal = False
        self.cmd_pub = rospy.Publisher('/car_patrol/nav_cmd_vel', Twist,
                                       queue_size=1)
        self.status_pub = rospy.Publisher('/car_dashboard/point_nav_status',
                                          String, queue_size=1, latch=True)
        self.obstacle_pub = rospy.Publisher('/car_dashboard/route_obstacles',
                                            String, queue_size=1, latch=True)
        self.route_pub = rospy.Publisher('/car_patrol/route', Path,
                                         queue_size=1, latch=True)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)
        rospy.Subscriber('/car_patrol/safety_context', String,
                         self.on_context, queue_size=1)
        rospy.Subscriber('/car_patrol/gate', String, self.on_gate, queue_size=1)
        rospy.Subscriber('/car_patrol/actuator_state', String,
                         self.on_actuator, queue_size=1)
        rospy.Subscriber('/car_dashboard/coverage_status', String,
                         self.on_coverage_status, queue_size=1)
        self.server = actionlib.SimpleActionServer('/move_base', MoveBaseAction,
                                                   auto_start=False)
        self.server.register_goal_callback(self.on_goal)
        self.server.register_preempt_callback(self.on_cancel)
        self.server.start()
        self.timer = rospy.Timer(rospy.Duration(.10), self.tick)
        rospy.on_shutdown(self.shutdown)

    def on_map(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            return
        info = message.info
        q = info.origin.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        values = np.asarray(message.data).reshape(info.height, info.width)
        map_origin = (info.origin.position.x, info.origin.position.y, yaw)
        full_grid = FixedGrid(values, info.resolution, map_origin)
        region_grid = (FixedGrid(values, info.resolution, map_origin,
                                region_polygon=self.region_polygon)
                       if self.region_polygon else full_grid)
        with self.lock:
            self.full_grid, self.region_grid = full_grid, region_grid
            self.grid = full_grid if self.use_full_map else region_grid
            self.path = []
            self.next_goal_chicken_marks = []
            self.next_goal_chicken_mark_at = {}
            self.reset_avoidance()

    def on_context(self, message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            if self.context is not None and not data.get('healthy'):
                if self.path:
                    self.path = []  # Recovered AMCL must force a fresh A*.
                    self.detour_exit_blocked = self.detour_exit is not None
                    self.publish_path()
                # A transient sensor/pose drop keeps the blockage episode,
                # but cannot authorize a plan or motion with old data.
                self.wait.clear_since = None
            self.context, self.context_at = data, clock()

    def on_gate(self, message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.gate, self.gate_at = data, clock()

    def on_actuator(self, message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            output = data.get('output', ())
            if (self.detour_ready_at is None or len(output) != 3 or
                    not (output[0] > .001 or abs(output[2]) > .001)):
                return
            rospy.loginfo('First actuator motion %.2fs after detour plan',
                          clock()-self.detour_ready_at)
            self.detour_ready_at = None

    def on_coverage_status(self, message):
        try:
            data = json.loads(message.data)
            token = data.get('work_row_goal_token')
            row = np.asarray(data.get('work_row'),dtype=float)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.work_row_context = (token,row) if (
                token and row.shape==(2,2) and np.isfinite(row).all()) else None

    def reset_avoidance(self):
        self.wait.reset()
        self.detour_check_until = 0.
        self.detour_ready_at = None
        self.detour_exit = None
        self.rejoin_target = None
        self.detour_reason = ''
        self.detour_exit_blocked = False
        self.goal_started_at = clock()
        self.last_clear_scan = None
        self.handled_lidar_brake_at = None
        self.lidar_detour_marks = []
        self.lidar_recheck = False
        self.lidar_retreat = None
        self.lidar_retreat_attempt = None
        self.chicken_since = None
        self.chicken_point = None
        self.chicken_marks = []
        self.chicken_mark_at = {}
        self.chicken_previewed = False
        self.chicken_detour_due = False
        self.backoff_pose = None
        self.backoff_at = None
        self.backoff_target = None
        self.backoff_adjustment_used = False

    def on_goal(self):
        with self.lock:
            message = self.server.accept_new_goal()
            pose = message.target_pose
            p, q = pose.pose.position, pose.pose.orientation
            values = (p.x, p.y, q.x, q.y, q.z, q.w)
            if pose.header.frame_id.lstrip('/') != 'map' or not \
                    np.isfinite(values).all():
                self.goal = None
                self.path = []
                self.reset_avoidance()
                self.server.set_aborted(MoveBaseResult(), 'Invalid map goal')
                return
            self.goal = (p.x, p.y,
                         euler_from_quaternion([q.x, q.y, q.z, q.w])[2])
            # 扫描任务在原有目标类型上加偏移，点到点任务沿用原规则。
            # z=1: 精确回到进圈点；其它扫描目标只在红圈内寻路。
            marker = float(p.z)
            self.coverage_goal = COVERAGE_GOAL_OFFSET <= marker <= COVERAGE_GOAL_OFFSET+2.
            self.coverage_goal_token = (str(pose.header.stamp.to_nsec())
                                        if self.coverage_goal else None)
            if self.coverage_goal:
                marker -= COVERAGE_GOAL_OFFSET
            self.use_full_map = marker >= 1.5
            self.exact_goal = .5 < marker < 1.5
            self.grid = self.full_grid if self.use_full_map else self.region_grid
            self.path = []
            self.reset_avoidance()
            if self.coverage_goal and not self.use_full_map:
                self.chicken_marks = self.next_goal_chicken_marks
                self.chicken_mark_at = self.next_goal_chicken_mark_at
            self.next_goal_chicken_marks = []
            self.next_goal_chicken_mark_at = {}
            self.phase = 'PLANNING'
            self.detail = 'New goal; plan from current AMCL pose'
            self.publish_path()

    def on_cancel(self):
        with self.lock:
            self.goal = None
            self.path = []
            self.next_goal_chicken_marks = []
            self.next_goal_chicken_mark_at = {}
            self.reset_avoidance()
            self.phase = 'PAUSED'
            self.cmd_pub.publish(Twist())
            self.publish_path()
            self.publish_obstacles([])
            if self.server.is_active():
                self.server.set_preempted(MoveBaseResult(), 'Paused')

    def publish_path(self):
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = rospy.Time.now()
        for x, y in self.path:
            point = PoseStamped()
            point.header = message.header
            point.pose.position.x = x
            point.pose.position.y = y
            point.pose.orientation.w = 1.
            message.poses.append(point)
        self.route_pub.publish(message)

    def publish_obstacles(self, obstacles):
        payload = json.dumps(dict(
            points=[[round(p[0], 3), round(p[1], 3)] for p in obstacles],
            plan_revision=self.plan_revision))
        if payload == self.last_obstacle_payload and \
                clock()-self.last_obstacle_at < .5:
            return
        self.last_obstacle_payload = payload
        self.last_obstacle_at = clock()
        self.obstacle_pub.publish(String(payload))

    def plan(self, pose, now):
        self.last_plan_at = now
        goal = self.rejoin_target or self.goal
        remembered = chicken_footprint(self.chicken_marks)+self.lidar_detour_marks
        self.detour_exit = None
        if remembered:
            path, reason = self.detour_route(pose, remembered, check_departure=True,
                                            target=goal[:2])
            self.grid.planned_goal = path[-1] if path else None
            if len(path)>1:
                self.detour_exit = path[1]
            if not path:
                self.chicken_detour_due = bool(self.chicken_marks)
        else:
            path, reason = self.grid.plan(pose, goal, exact_goal=self.exact_goal,
                                          strict_endpoints=self.rejoin_target is not None)
        self.path = path
        self.plan_revision += 1
        self.publish_path()
        self.detail = reason
        self.phase = 'FOLLOWING' if path else 'NO_SAFE_ROUTE'
        return bool(path)

    def current_obstacles(self, pose, live_only=False, front_only=False):
        points = self.context.get('points', [])
        if live_only:
            points = points[:self.context.get('live_point_count', len(points))]
        body = np.asarray(points, dtype=float)
        if body.size == 0:
            return []
        body = body.reshape((-1, 2))
        if front_only:
            body = body[(body[:, 0] > 0.) &
                        (body[:, 0] <= BODY_HALF_LENGTH+self.stop_gap) &
                        (np.abs(body[:, 1]) <= BODY_HALF_WIDTH+.02)]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        world = body.dot(np.asarray([[c, s], [-s, c]])) + \
            np.asarray(pose[:2])
        return self.grid.dynamic(world)

    def live_route_marks(self, pose, route_marks):
        live_count = self.context.get('live_point_count')
        if live_count is None or not route_marks:
            return route_marks
        if not live_count:
            return []
        body = np.asarray(self.context['points'][:live_count], dtype=float).reshape((-1, 2))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        live = body.dot(np.asarray([[c, s], [-s, c]])) + np.asarray(pose[:2])
        delta = np.asarray(route_marks)[:, None, :] - live[None, :, :]
        supported = np.any(np.sum(delta*delta, axis=2) <= .035**2, axis=1)
        return [point for point, current in zip(route_marks, supported) if current]

    def safe_departure(self, pose, waypoint, body_points):
        x, y, yaw = pose
        dx, dy = waypoint[0]-x, waypoint[1]-y
        length = math.hypot(dx, dy)
        if not length:
            return True
        cell = self.grid.cell(pose)
        if not self.grid.inside(cell) or not self.grid.static_safe[cell]:
            return False
        turn = wrap(math.atan2(dy, dx)-yaw)
        if swept_collision(body_points, 0., 0., turn,
                           BODY_HALF_LENGTH, BODY_HALF_WIDTH, .015,
                           horizon=1.):
            return False
        c, s = math.cos(turn), math.sin(turn)
        rotated = body_points.dot([[c,-s],[s,c]])
        before_end = rotated.copy()
        before_end[:, 0] -= length
        return (not forward_obstacle(rotated, self.stop_gap) and
                not forward_obstacle(before_end, self.stop_gap) and
                not swept_collision(rotated, length, 0., 0.,
                                    BODY_HALF_LENGTH, BODY_HALF_WIDTH, .015,
                                    horizon=1.))

    def departure_points(self, pose, dynamic=(), live_shift=0.):
        points = self.context.get('points', [])
        live = points[:self.context.get('live_point_count', len(points))]
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        camera_points = self.chicken_marks[:]
        if self.chicken_point is not None:
            camera_points.append(self.chicken_point)
        remembered = set(chicken_footprint(camera_points)+self.lidar_detour_marks+
                         list(dynamic))
        live = [(px+live_shift,py) for px,py in live]
        body = np.asarray(live + [(c*(px-x)+s*(py-y), -s*(px-x)+c*(py-y))
                                 for px, py in remembered]).reshape((-1, 2))
        return body[np.sum(body*body,axis=1) <= .55**2]

    def detour_route(self, pose, dynamic, check_departure, live_shift=0., target=None):
        previous_goal = self.grid.planned_goal
        endpoint = target if target is not None else (previous_goal or self.goal[:2])
        path, reason = self.grid.plan(pose, endpoint, dynamic,
                                      exact_goal=self.exact_goal,
                                      strict_endpoints=True)
        if check_departure and (reason=='START_OCCUPIED' or len(path)>1):
            body = self.departure_points(pose, dynamic,live_shift)
            first_step_free = lambda point: self.safe_departure(pose, point, body)
            if not path or not first_step_free(path[1]):
                path, reason = self.grid.plan(
                    pose, endpoint, dynamic, exact_goal=self.exact_goal,
                    strict_endpoints=True, first_step_free=first_step_free)
                if path and len(path)>1 and not first_step_free(path[1]):
                    path, reason=[], 'NO_CLEAR_DEPARTURE'
                elif not path and reason=='NO_SAFE_ROUTE':
                    reason='NO_CLEAR_DEPARTURE'
        self.grid.planned_goal = previous_goal if target is not None else endpoint
        return path,reason

    def rejoin_route(self, pose, dynamic, live_shift=0.):
        context = self.work_row_context
        if (self.exact_goal or not self.coverage_goal or self.use_full_map or
                not context or context[0]!=self.coverage_goal_token or not dynamic):
            return [], 'GOAL_OCCUPIED'
        goal_cell = self.grid.cell(self.grid.planned_goal or self.goal[:2])
        if not self.grid.inside(goal_cell) or not self.grid.static_safe[goal_cell]:
            return [], 'GOAL_OCCUPIED'
        start,end = context[1]
        direction = end-start
        length = float(np.linalg.norm(direction))
        if length<self.grid.resolution:
            return [], 'GOAL_OCCUPIED'
        direction /= length
        offset = np.asarray(self.goal[:2])-start
        at_goal = float(np.dot(offset,direction))
        margin = self.grid.resolution*1.25
        if (not -margin <= at_goal <= length+margin or
                np.linalg.norm(offset-at_goal*direction)>margin):
            return [], 'GOAL_OCCUPIED'
        safe = self.grid.safe_with(dynamic)
        steps = np.linspace(0.,length,int(math.ceil(length/self.grid.resolution))+1)
        # Prefer a point ahead along the same work row, then the nearest point behind.
        order = sorted(steps,key=lambda d:(d<at_goal-self.grid.resolution*.5,abs(d-at_goal)))
        checked = set()
        reason = 'GOAL_OCCUPIED'
        for distance in order:
            point = start+distance*direction
            cell = self.grid.cell(point)
            if (cell in checked or not self.grid.inside(cell) or not safe[cell] or
                    np.linalg.norm(point-pose[:2])<.10):
                continue
            checked.add(cell)
            path,result = self.detour_route(
                pose,dynamic,check_departure=True,live_shift=live_shift,target=tuple(point))
            if path:
                return path,'PLANNED'
            if result=='NO_CLEAR_DEPARTURE':
                reason=result
            if len(checked)>=6:
                break
        return [],reason

    def try_detour(self, pose, dynamic, now, commit=True):
        """Find a safe route to the target or back onto its coverage row."""
        self.last_plan_at = now
        path,reason = self.detour_route(pose,dynamic,check_departure=commit)
        rejoined = False
        if commit and reason=='GOAL_OCCUPIED':
            path,reason = self.rejoin_route(pose,dynamic)
            rejoined = bool(path)
        if not path:
            if reason != self.detour_reason:
                rospy.loginfo('Detour rejected: %s', reason)
            self.detour_reason = reason
            return False
        if not commit:
            return True
        if rejoined:
            self.rejoin_target = self.grid.planned_goal = path[-1]
            rospy.loginfo('Temporary obstacle at coverage goal; rejoining work row at (%.2f, %.2f)',
                          *self.rejoin_target)
        self.path = path
        self.detour_exit = path[1] if len(path)>1 else None
        self.detour_exit_blocked = False
        self.detour_reason = ''
        self.wait.reset()
        self.detour_ready_at = clock()
        self.detour_check_until = self.detour_ready_at + 2.
        self.plan_revision += 1
        self.detail = 'COVERAGE_REJOIN' if self.rejoin_target is not None else 'DETOUR_PLANNED'
        self.publish_path()
        return True

    def radar_wait(self, pose, dynamic, gate, now):
        lidar_at = gate.get('lidar_brake_at')
        lidar_fresh = (gate.get('lidar_fresh', not gate) and
                       gate.get('map_state', 'READY') == 'READY')
        if lidar_fresh and gate.get('lidar_clear'):
            was_waiting = self.wait.blocked_since is not None
            self.wait.reset()
            self.lidar_recheck = False
            self.last_clear_scan = None
            if was_waiting and not self.chicken_detour_due and not self.detour_exit_blocked:
                self.detail = 'ROUTE_CLEAR'
                self.detour_reason = ''
            return False, None, []
        marks, _ = route_obstacles(self.path, pose, dynamic)
        live = self.live_route_marks(pose, marks)
        brake_matches = []
        if (lidar_fresh and lidar_at is not None and
                self.goal_started_at <= lidar_at <= now and
                lidar_at != self.handled_lidar_brake_at):
            # The gate may brake inside the body corridor before projection
            # puts that return on the planned path. Still filter mapped walls.
            original = self.grid.dynamic(gate.get('lidar_brake_points', []))
            if original:
                candidates = self.current_obstacles(pose, live_only=True, front_only=True)
                brake_matches = [(x,y) for x,y in candidates if any(
                    (x-ox)**2+(y-oy)**2 <= .10**2 for ox,oy in original)]
                if not live:
                    live = brake_matches
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        gap = float(min(c*(px-x)+s*(py-y)-BODY_HALF_LENGTH
                        for px, py in live)) if live else None
        near = lidar_fresh and gap is not None and gap <= self.stop_gap
        stamp = gate.get('lidar_stamp')
        if near:
            first = self.wait.blocked_since is None
            self.wait.update(True, now, preserve_elapsed=True)
            if first:
                if brake_matches:
                    self.wait.blocked_since = lidar_at
                rospy.loginfo('Temporary route obstacle stopped navigation; %.2fs since brake',
                              now-self.wait.blocked_since)
            self.lidar_recheck = False
        elif self.wait.blocked_since is not None and 'lidar_clear' not in gate:
            can_observe = lidar_fresh and gate.get('lidar_observed')
            if stamp != self.last_clear_scan and can_observe:
                if (self.last_clear_scan is not None and
                        not 0 < stamp-self.last_clear_scan <= .55):
                    self.wait.clear_since = None
                self.wait.update(False, now, preserve_elapsed=True)
                self.last_clear_scan = stamp
            elif not can_observe:
                # Missing observations cannot establish consecutive clearance.
                self.wait.clear_since = None
            self.lidar_recheck = self.wait.blocked_since is not None
        elif self.wait.blocked_since is not None:
            self.lidar_recheck = True
        return near, gap, live

    def backoff_progress(self, pose):
        x,y,yaw=self.backoff_pose
        return (x-pose[0])*math.cos(yaw)+(y-pose[1])*math.sin(yaw)

    def clearance_backoff_target(self, pose, obstacles, remaining):
        if self.backoff_pose is None:
            return None
        progress=self.backoff_progress(pose)
        available=min(remaining,CHICKEN_BACKOFF_LIMIT-progress)
        if available<.015:
            return None
        x,y,yaw=pose
        c,s=math.cos(yaw),math.sin(yaw)
        # Choose the shortest checked retreat, preserving the original goal.
        candidates=[d for d in (.05,.10,.15,.20,.25,.30) if d<available]+[available]
        for distance in candidates:
            predicted=(x-distance*c,y-distance*s,yaw)
            samples=np.linspace(0.,distance,max(2,int(math.ceil(distance/.015))+1))
            cells=[self.grid.cell((x-step*c,y-step*s)) for step in samples]
            if not all(self.grid.inside(cell) and self.grid.free[cell] for cell in cells):
                break
            path,reason=self.detour_route(predicted,obstacles,check_departure=True,
                                          live_shift=distance)
            if reason=='GOAL_OCCUPIED':
                path,_=self.rejoin_route(predicted,obstacles,live_shift=distance)
            if path:
                return progress+distance
        return None

    def backoff_request(self, pose, target=CHICKEN_BACKOFF_LIMIT):
        if self.backoff_pose is None:
            self.backoff_pose = pose
        if (target >= CHICKEN_BACKOFF_LIMIT and
                self.backoff_progress(pose) >= CHICKEN_BACKOFF_LIMIT):
            self.detour_reason = 'BACKOFF_LIMIT'
        return self.straight_backoff(pose, self.backoff_pose,
                                     min(target, CHICKEN_BACKOFF_LIMIT), CHICKEN_BACKOFF_SPEED)

    def straight_backoff(self, pose, origin, target, speed):
        x, y, yaw = origin
        dx, dy = pose[0]-x, pose[1]-y
        c, s = math.cos(yaw), math.sin(yaw)
        retreat = -dx*c-dy*s
        if retreat >= target:
            return 0.
        if abs(wrap(pose[2]-yaw)) > .10 or abs(-dx*s+dy*c) > .03:
            return 0.
        return -speed

    def camera_wait(self, pose, gate, now):
        if not (self.coverage_goal and self.use_chicken_vision):
            return 'CLEAR_CONFIRMED', None
        state = gate.get('chicken_state', 'STALE')
        if (self.backoff_pose is not None and self.backoff_at is None and
                (gate.get('chicken_retreat_started') or
                 gate.get('reason') == 'PASS_CHICKEN_BACKOFF')):
            self.backoff_at = now
        if state == 'CHICKEN':
            if self.backoff_at is not None:
                return state, 0.
            if self.chicken_since is None:
                self.chicken_since = now
                rospy.loginfo('Camera obstacle stopped navigation')
            if self.chicken_point is None:
                offset = BODY_HALF_LENGTH+CHICKEN_FRONT_GAP
                self.chicken_point = (pose[0]+offset*math.cos(pose[2]),
                                      pose[1]+offset*math.sin(pose[2]))
            elapsed = min(now-self.chicken_since, gate.get('chicken_seconds', 0.))
            return state, max(0., CHICKEN_WAIT-elapsed)
        if state == 'CLEAR_CONFIRMED':
            self.chicken_since = None
            if self.backoff_at is not None and self.chicken_point is not None:
                self.chicken_marks.append(self.chicken_point)
                self.chicken_mark_at[self.chicken_point] = now
                self.chicken_detour_due = True
                self.last_plan_at = 0.
            self.chicken_point = None
            self.chicken_previewed = False
            if not self.chicken_detour_due:
                self.backoff_pose = self.backoff_at = self.backoff_target = None
                self.backoff_adjustment_used = False
        return state, None

    def prune_chicken_marks(self, pose, now):
        """作废过期或已经落到车后的相机点式障碍。"""
        if not self.chicken_marks:
            return
        # A turn can put the point behind the heading before the wheels have
        # passed it. Keep it until the vehicle has passed with clearance.
        c, s = math.cos(pose[2]), math.sin(pose[2])
        kept = [
            (px, py) for px, py in self.chicken_marks
            if (now - self.chicken_mark_at.get((px, py), now) <= 30. and
                (c*(px-pose[0])+s*(py-pose[1]) > -.15 or
                 math.hypot(px-pose[0], py-pose[1]) <= .40))]
        self.chicken_marks = kept
        self.chicken_mark_at = {
            point: self.chicken_mark_at.get(point, now) for point in kept}

    def avoid_obstacles(self, pose, dynamic, gate, now):
        self.prune_chicken_marks(pose, now)
        near, gap, marks = self.radar_wait(pose, dynamic, gate, now)
        lidar_marks = marks
        if (self.lidar_detour_marks and gate.get('lidar_fresh')
                and gate.get('map_state','READY')=='READY'):
            # Keep an earlier obstacle while it is still in the lidar's
            # observations or memory, even after turning away from it.
            self.lidar_detour_marks = [(x,y) for x,y in self.lidar_detour_marks
                if any((x-px)**2+(y-py)**2 <= .08**2 for px,py in dynamic)]
        camera, vision_left = self.camera_wait(pose, gate, now)
        radar_left = (max(0., self.detour_wait-(now-self.wait.blocked_since))
                      if near else None)
        radar_due = radar_left == 0.
        camera_due = vision_left == 0.
        waiting = (self.wait.blocked_since is not None or
                   camera != 'CLEAR_CONFIRMED' or self.chicken_detour_due or
                   self.detour_exit_blocked)
        reverse = 0.
        unavailable = False
        countdowns = [left for left in (radar_left, vision_left) if left is not None]
        countdown = min(countdowns) if countdowns else None
        pending = countdown is not None
        known_obstacles = self.lidar_detour_marks+chicken_footprint(self.chicken_marks)
        if self.chicken_point is not None:
            known_obstacles += chicken_footprint([self.chicken_point])
            marks = marks + [self.chicken_point]
        lidar_event = gate.get('lidar_retreat_event_at')
        if (camera == 'CLEAR_CONFIRMED' and radar_due and
                lidar_event is not None and lidar_event >= self.goal_started_at and
                self.lidar_retreat is None and self.lidar_retreat_attempt != lidar_event):
            self.lidar_retreat = LidarRetreat(lidar_event, pose, now, tuple(lidar_marks))
            self.lidar_retreat_attempt = lidar_event
        if self.lidar_retreat is not None:
            retreat = self.lidar_retreat
            if camera == 'CLEAR_CONFIRMED':
                rear_refused = (gate.get('reason') == 'WAIT_LIDAR_REAR' and
                                now-retreat.started_at >= .55)
                if lidar_event == retreat.event and not rear_refused:
                    reverse = self.straight_backoff(
                        pose, retreat.origin, LIDAR_BACKOFF_LIMIT, LIDAR_BACKOFF_SPEED)
                    if reverse:
                        self.detail = 'LIDAR_BACKOFF'
                        return Avoidance(True, None, True, gap,
                                         list(retreat.marks)+self.chicken_marks,
                                         False, True, False, reverse)
                self.detour_exit_blocked = waiting = True
                self.last_plan_at = 0.
            self.lidar_retreat = None
        if camera == 'CHICKEN':
            if (radar_due and not camera_due and not self.chicken_previewed
                    and now-self.last_plan_at >= .75):
                rospy.loginfo('Detour check after obstacle wait (camera and radar)')
                obstacles = self.current_obstacles(pose, live_only=True)+known_obstacles
                self.try_detour(pose, obstacles, now, commit=False)
                self.chicken_previewed = True
            if camera_due:
                if gate.get('chicken_backoff_limited'):
                    self.detour_reason = 'BACKOFF_LIMIT'
                else:
                    reverse = self.backoff_request(pose,
                        self.backoff_target if self.backoff_target is not None else CHICKEN_BACKOFF_LIMIT)
                self.detail = 'CHICKEN_BACKOFF' if reverse else 'NO_SAFE_DETOUR'
                unavailable = not reverse or gate.get('reason') == 'WAIT_CHICKEN_REAR'
        elif camera == 'CLEAR_CONFIRMED' and (
                radar_due or self.chicken_detour_due or
                (self.detour_exit_blocked and self.wait.blocked_since is None)):
            if self.backoff_target is not None:
                if gate.get('chicken_clearance_backoff') and not gate.get('chicken_backoff_limited'):
                    reverse=self.backoff_request(pose,self.backoff_target)
                if reverse:
                    self.detail='CHICKEN_BACKOFF'
                    return Avoidance(True,None,near,gap,marks+self.chicken_marks,
                                     self.lidar_recheck,True,False,reverse)
                self.backoff_target=None
                self.last_plan_at=0.
            measured=self.context.get('measured',(0.,0.,0.))
            settling_reverse = self.chicken_detour_due or self.detail == 'LIDAR_BACKOFF'
            settled=not settling_reverse or abs(measured[0])<=.008
            if (settled and now-self.last_plan_at >= .75 and gate.get('lidar_fresh', not gate)
                    and gate.get('map_state','READY')=='READY'):
                if radar_due and self.detail != 'NO_SAFE_DETOUR':
                    rospy.loginfo('Detour attempt %.2fs after lidar brake',
                                  now-self.wait.blocked_since)
                obstacles = self.current_obstacles(pose, live_only=True)+known_obstacles
                if self.try_detour(pose, obstacles, now):
                    self.handled_lidar_brake_at = gate.get('lidar_brake_at')
                    if near:
                        x,y,yaw = pose
                        c,s = math.cos(yaw),math.sin(yaw)
                        close = [(px,py) for px,py in lidar_marks
                                 if c*(px-x)+s*(py-y) <= BODY_HALF_LENGTH+self.stop_gap]
                        self.lidar_detour_marks = self.grid.dynamic(
                            self.lidar_detour_marks+close)
                    rospy.loginfo('Detour planned for current goal')
                    self.chicken_detour_due = self.lidar_recheck = False
                    self.backoff_pose=self.backoff_at=self.backoff_target=None
                    self.backoff_adjustment_used=False
                    return Avoidance(False, None, False, None,
                                     self.chicken_marks, False, False, False, 0.)
                if (self.chicken_detour_due and self.detour_reason in
                        ('START_OCCUPIED','NO_CLEAR_DEPARTURE') and
                        not self.backoff_adjustment_used and
                        gate.get('chicken_clearance_backoff')):
                    self.backoff_adjustment_used=True
                    self.backoff_target=self.clearance_backoff_target(
                        pose,obstacles,gate.get('chicken_backoff_remaining',0.))
                    if self.backoff_target is not None:
                        rospy.loginfo('Camera detour needs %.1f cm of checked extra retreat',
                                      100*(self.backoff_target-self.backoff_progress(pose)))
                        reverse=self.backoff_request(pose,self.backoff_target)
                        self.detail='CHICKEN_BACKOFF'
                        return Avoidance(True,None,near,gap,marks+self.chicken_marks,
                                         self.lidar_recheck,True,False,reverse)
                self.detail = 'NO_SAFE_DETOUR'
            unavailable = self.detail == 'NO_SAFE_DETOUR'
        return Avoidance(waiting, countdown, near or camera == 'CHICKEN',
                         gap, marks + self.chicken_marks, self.lidar_recheck,
                         pending and not unavailable, unavailable, reverse)

    def work_row_speed(self, pose, vertices, nearest, error):
        context = self.work_row_context
        scan_speed = getattr(self, 'scan_speed', self.speed)
        if (scan_speed <= self.speed or not self.coverage_goal or not context or
                context[0] != self.coverage_goal_token or self.exact_goal or
                self.use_full_map or self.rejoin_target is not None or
                self.detail == 'DETOUR_PLANNED' or abs(error) > .10):
            return self.speed
        start, end = context[1]
        delta = end-start
        length = float(np.linalg.norm(delta))
        if length < .35:
            return self.speed
        direction = delta/length
        side = np.array([-direction[1], direction[0]])
        position = np.asarray(pose[:2])
        progress = float(np.dot(position-start, direction))
        heading = math.atan2(direction[1], direction[0])
        if (not 0. <= progress <= length-.35 or
                abs(wrap(heading-pose[2])) > .12 or
                abs(np.dot(position-start, side)) > .035):
            return self.speed
        upcoming = vertices[nearest:]-position
        along = upcoming.dot(direction)
        nearby = upcoming[(along >= -.02) & (along <= .35)]
        if not len(nearby) or np.any(np.abs(nearby.dot(side)) > .05):
            return self.speed
        return scan_speed

    def follow(self, pose, lookahead=.22):
        x, y, yaw = pose
        if self.detour_exit is not None:
            dx, dy = self.detour_exit[0]-x, self.detour_exit[1]-y
            departure_distance = math.hypot(dx, dy)
            if departure_distance > .024:
                if not self.safe_departure(pose, self.detour_exit, self.departure_points(pose)):
                    self.detour_exit_blocked = True
                    self.detour_reason = 'DEPARTURE_BECAME_BLOCKED'
                    return (0., 0.), False
                error = wrap(math.atan2(dy, dx)-yaw)
                if abs(error) > .12:
                    return (0., max(-self.turn, min(self.turn, error*1.2))), False
                return (min(self.speed,.045), max(-self.turn,min(self.turn,error))), False
            self.detour_exit = None
        # 目标可能被吸附到墙边最近的安全格（AMCL 车位偏进墙格时），
        # 到达距离要与吸附后的实际终点比较，否则永远判不到达。
        goal_xy = getattr(self.grid, 'planned_goal', None) or self.goal[:2]
        distance = math.hypot(goal_xy[0]-x, goal_xy[1]-y)
        if distance < .08:
            error = wrap(self.goal[2]-yaw)
            # 回起点时朝向也要回到出发时的朝向，容差收紧到约 7°。
            if abs(error) < .12:
                return (0., 0.), True
            return (0., max(-self.turn, min(self.turn, error*1.2))), False
        vertices = np.asarray(self.path, dtype=float)
        nearest = int(np.argmin(np.linalg.norm(vertices-np.asarray([x, y]), axis=1)))
        target = vertices[-1]
        travelled = 0.
        for index in range(nearest+1, len(vertices)):
            travelled += float(np.linalg.norm(vertices[index]-vertices[index-1]))
            target = vertices[index]
            if travelled >= lookahead:
                break
        error = wrap(math.atan2(target[1]-y, target[0]-x)-yaw)
        if abs(error) > .55:
            return (0., max(-self.turn, min(self.turn, error*.9))), False
        speed = min(self.work_row_speed(pose, vertices, nearest, error),
                    max(.02, distance*.5))
        return (speed, max(-self.turn, min(self.turn, error*1.3))), False

    def tick(self, _):
        with self.lock:
            now = clock()
            dt = now - self.last_tick_at if self.last_tick_at else .1
            self.last_tick_at = now
            dt = min(.5, max(.02, dt))
            output = Twist()
            countdown = None
            front_gap = None
            near = False
            detour_pending = False
            detour_unavailable = False
            route_marks = []
            checking_clearance = False
            following = False
            if self.goal is None:
                self.phase = 'IDLE'
            elif self.grid is None:
                self.phase = 'WAIT_MAP'
            elif self.context is None or now-self.context_at > .50 or \
                    not self.context.get('healthy') or \
                    self.context.get('pose') is None:
                self.phase = 'WAIT_LOCALIZATION_OR_SENSOR'
                self.wait.clear_since = None
            else:
                pose = tuple(self.context['pose'])
                dynamic = self.current_obstacles(pose)
                gate = (self.gate or {}) if 0 <= now-self.gate_at <= .50 else {}
                if self.path:
                    vertices = np.asarray(self.path, dtype=float)
                    deviation = float(np.min(np.linalg.norm(
                        vertices-np.asarray(pose[:2]), axis=1)))
                    if deviation > .22:
                        self.path = []
                        self.phase = 'PLANNING'
                if (not self.path and self.wait.blocked_since is None and
                        self.chicken_point is None and not self.chicken_detour_due and
                        not self.detour_exit_blocked and
                        now-self.last_plan_at >= .5):
                    self.plan(pose, now)
                decision = self.avoid_obstacles(pose, dynamic, gate, now)
                near, front_gap = decision.near, decision.gap
                route_marks, countdown = decision.marks, decision.countdown
                checking_clearance = decision.checking
                detour_pending, detour_unavailable = decision.pending, decision.unavailable
                if decision.waiting:
                    self.phase = 'OBSTACLE_WAIT'
                    output.linear.x = decision.reverse
                elif self.path:
                    points = []
                    if self.chicken_marks:
                        x, y, yaw = pose
                        c, s = math.cos(yaw), math.sin(yaw)
                        points = [(c*(px-x)+s*(py-y), -s*(px-x)+c*(py-y))
                                  for px, py in chicken_footprint(self.chicken_marks)]
                    camera_near = any(px*px+py*py <= .55**2 for px, py in points)
                    (linear, angular), done = self.follow(
                        pose, lookahead=.10 if camera_near else .22)
                    # Check the command after acceleration limits, since that
                    # is what the wheels will receive through the gate.
                    pivot = self.detour_exit is not None and linear == 0. and angular != 0.
                    previous = (0., 0.) if pivot and self.last_command[1]*angular < 0. else self.last_command
                    normal_segment = linear <= self.speed
                    linear, angular = limit_step(previous, (linear, angular), dt)
                    if pivot:
                        linear = 0.
                    if normal_segment:
                        linear = min(linear, self.speed)
                    if camera_near:
                        linear = min(linear, .045)
                    blocked = swept_collision(
                        points, linear, 0., angular,
                        BODY_HALF_LENGTH, BODY_HALF_WIDTH, .015)
                    if blocked or self.detour_exit_blocked:
                        if blocked:
                            self.chicken_detour_due = True
                        self.detail = 'NO_SAFE_DETOUR'
                        self.phase = 'OBSTACLE_WAIT'
                        detour_unavailable = True
                    elif done:
                        if self.coverage_goal and self.chicken_marks:
                            self.next_goal_chicken_marks = self.chicken_marks[:]
                            self.next_goal_chicken_mark_at = dict(self.chicken_mark_at)
                        self.goal = None
                        self.path = []
                        self.phase = 'GOAL_REACHED'
                        result = (COVERAGE_REJOIN_RESULT if self.rejoin_target is not None
                                  else 'Goal reached')
                        self.server.set_succeeded(MoveBaseResult(), result)
                        self.publish_path()
                    else:
                        self.last_command = (linear, angular)
                        output.linear.x = linear
                        output.angular.z = angular
                        following = True
                        self.phase = 'FOLLOWING'
                        feedback = MoveBaseFeedback()
                        feedback.base_position.header.frame_id = 'map'
                        feedback.base_position.header.stamp = rospy.Time.now()
                        feedback.base_position.pose.position.x = pose[0]
                        feedback.base_position.pose.position.y = pose[1]
                        self.server.publish_feedback(feedback)
            if not following:
                # 停车/等待/规划时命令直接归零，同时重置爬升基准。
                self.last_command = (0., 0.)
            self.cmd_pub.publish(output)
            self.publish_obstacles(route_marks)
            self.status_pub.publish(String(json.dumps(dict(
                phase=self.phase, detail=self.detail,
                obstacle_present=near,
                checking_clearance=checking_clearance,
                detour_pending=(detour_pending or
                                (following and now < self.detour_check_until)),
                detour_unavailable=detour_unavailable,
                detour_reason=self.detour_reason,
                rejoin_target=list(self.rejoin_target) if self.rejoin_target is not None else None,
                countdown=round(countdown, 1) if countdown is not None else None,
                front_gap=round(front_gap, 3) if front_gap is not None else None,
                route_obstacles=len(route_marks), plan_revision=self.plan_revision,
                goal=list(self.goal) if self.goal else None,
                output=[output.linear.x, getattr(output.linear, 'y', 0.),
                        output.angular.z]))))

    def shutdown(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(.03)


if __name__ == '__main__':
    rospy.init_node('dashboard_point_navigator')
    PointNavigator()
    rospy.spin()
