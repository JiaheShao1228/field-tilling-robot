"""Exercise the ROS mission callbacks with in-memory messages and no robot."""
import importlib.util
import json
import sys
import threading
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest


SCRIPTS = Path(__file__).parent / 'patrol_integration'


@pytest.fixture
def missions(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    ros = {name: ModuleType(name) for name in ('actionlib', 'rospy', 'rosgraph')}
    messages = {
        'actionlib_msgs': ('GoalStatus',),
        'geometry_msgs': ('Point', 'PoseStamped', 'PoseWithCovarianceStamped', 'Twist'),
        'move_base_msgs': ('MoveBaseAction', 'MoveBaseGoal'),
        'nav_msgs': ('OccupancyGrid', 'Odometry'),
        'sensor_msgs': ('LaserScan',),
        'std_msgs': ('Empty', 'Int8', 'String'),
        'visualization_msgs': ('Marker', 'MarkerArray'),
    }
    for package, names in messages.items():
        namespace = ros[package + '.msg'] = ModuleType(package + '.msg')
        for name in names:
            setattr(namespace, name, lambda data=None: SimpleNamespace(data=data))
    ros['actionlib_msgs.msg'].GoalStatus = SimpleNamespace(
        PENDING=0, ACTIVE=1, PREEMPTING=6, RECALLING=7, SUCCEEDED=3)
    # The original relay is installed on the board. This test only exercises
    # the dashboard's no-heartbeat branch, which must bypass the relay.
    ros['actuator_watchdog'] = ModuleType('actuator_watchdog')
    ros['actuator_watchdog'].relay_decision = Mock(
        side_effect=AssertionError('relay called without heartbeat'))
    loaded = []
    with patch.dict(sys.modules, ros):
        for name in ('dashboard_point_mission', 'dashboard_coverage_mission',
                     'dashboard_watchdog'):
            spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + '.py'))
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            loaded.append(module)
    return loaded


def status_at(module, now, gate='BRAKE_OBSTACLE', nav=None, heartbeat_age=0,
              coverage_goal=False, action_state=1, action_text=''):
    node = module.PointMission.__new__(module.PointMission)
    node.lock = threading.RLock()
    node.goal = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(
        x=1., y=2., z=3. if coverage_goal else 0.)))
    node.goal_token = None
    node.client = SimpleNamespace(get_state=lambda: action_state,
                                  get_goal_status_text=lambda: action_text)
    node.wanted = node.sent = True
    node.completed = node.manual_pause = False
    node.coverage_rejoined = False
    node.state = 'NAVIGATING'
    node.heartbeat_at, node.gate_at = now - heartbeat_age, now
    node.offline_at = 0.
    node.gate = {'healthy': True, 'reason': gate}
    node.nav_status, node.nav_status_at = nav or {'phase': 'FOLLOWING'}, now
    statuses = []
    node.mode_pub = SimpleNamespace(publish=lambda message: None)
    node.status_pub = SimpleNamespace(publish=statuses.append)
    with patch.object(module, 'clock', return_value=now):
        node.tick(None)
    return statuses[-1]


def coverage_node(module, entry_required=False, index=0):
    node = module.CoverageMission.__new__(module.CoverageMission)
    node.lock = threading.RLock()
    node.phase, node.index = 'RUNNING', index
    node.offline_prepare_until = 0.
    node.offline_arm_until = node.offline_started = node.offline_report_until = 0.
    node.route = [(1., 2., 0.), (2., 2., 0.), (2., 3., 0.), (0., 0., 0.)]
    node.entry_required, node.grid = entry_required, None
    node.last_goal_key = node.route[index][:2]
    node.goal_token = None
    node.map_name = ''
    node.active_work_row, node.deferred_rows = None, []
    node.mission_at = None
    node.chicken_since = None
    node.chicken_segment_skipped = False
    node.sent_at, node.arrived_at = 9., 0.
    node.travel_tick_at, node.travel_elapsed = node.sent_at, 0.
    node.obstacle_wait, node.travel_timeout = 5., 240.
    node.skipped = node.max_skips = 0
    node.obstacle_blocked_at = None
    node.status = lambda: None
    sent = []
    def send_goal(pose, exact=False, transit=False):
        node.last_goal_key = pose[:2]
        node.arrived_at = 0.
        sent.append((pose, exact))
    node.send_goal = send_goal
    return node, sent


def update(module, coverage, moment, status):
    with patch.object(module, 'clock', return_value=moment):
        coverage.on_mission(status)
        coverage.tick(None)


def test_unavoidable_obstacle_skips_the_segment_after_the_wait(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    coverage.save_progress = lambda: None
    nav = dict(phase='OBSTACLE_WAIT', goal=[1., 2., 0.],
               obstacle_present=True, detour_unavailable=True)
    for i in range(10):
        now = 10. + i / 2.
        update(scan, coverage, now, status_at(point, now, nav=nav))
    assert coverage.index == 0 and not sent and coverage.skipped == 0
    update(scan, coverage, 15., status_at(point, 15., nav=nav))
    assert coverage.index == 1 and coverage.skipped == 1
    assert coverage.sent_at == 0.
    assert '跳过第 1/4 段' in coverage.detail
    # 跳过之后下一拍就发下一段目标，不再原地等。
    update(scan, coverage, 15.5, status_at(point, 15.5, nav=nav))
    assert sent and sent[-1][0][:2] == coverage.route[1][:2]


def test_unavoidable_obstacle_never_skips_entry_or_home(missions):
    point, scan = missions[:2]
    for entry, index in ((True, 0), (False, 3)):
        coverage, sent = coverage_node(scan, entry_required=entry, index=index)
        coverage.save_progress = lambda: None
        nav = dict(phase='OBSTACLE_WAIT', goal=[1., 2., 0.],
                   obstacle_present=True, detour_unavailable=True)
        for i in range(14):
            now = 10. + i / 2.
            data = json.loads(status_at(point, now, nav=nav).data)
            data['goal'] = list(coverage.last_goal_key)
            update(scan, coverage, now, SimpleNamespace(data=json.dumps(data)))
        assert coverage.index == index and not sent
        assert coverage.detail == '障碍无法绕开，但进圈/返航段必须保留'


def test_no_safe_route_also_skips_instead_of_waiting_four_minutes(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    coverage.save_progress = lambda: None
    nav = dict(phase='NO_SAFE_ROUTE', goal=[1., 2., 0.])
    for i in range(10):
        now = 10. + i / 2.
        update(scan, coverage, now, status_at(point, now, nav=nav))
    assert coverage.travel_elapsed == 0.
    update(scan, coverage, 15., status_at(point, 15., nav=nav))
    assert coverage.index == 1 and coverage.skipped == 1
    assert '跳过第 1/4 段' in coverage.detail
    # 进圈段仍然绝不跳过。
    entry, entry_sent = coverage_node(scan, entry_required=True)
    entry.save_progress = lambda: None
    for i in range(20):
        now = 20. + i / 2.
        update(scan, entry, now, status_at(point, now, nav=nav))
    assert entry.index == 0 and not entry_sent


def test_gate_only_radar_stop_keeps_goal_for_one_minute(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    for i in range(121):
        now = 10. + i / 2.
        status = status_at(point, now)
        assert json.loads(status.data)['stop_code'] == 'ROUTE_OBSTACLE_WAIT'
        assert json.loads(status.data)['motion_mode'] == 'NAV'
        update(scan, coverage, now, status)
        assert not sent
    assert coverage.index == 0
    assert coverage.skipped == 0
    assert coverage.travel_elapsed == 0.


def test_coverage_preserves_blocked_goal_until_arrival(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    nav = dict(phase='OBSTACLE_WAIT', goal=[1., 2., 0.],
               obstacle_present=True, detour_pending=True)
    for i in range(13):
        now = 10. + i / 2.
        update(scan, coverage, now, status_at(point, now, nav=nav))
        assert not sent
    assert coverage.travel_elapsed == 0.
    # The gate can still report the old brake briefly after the new path is set.
    nav['phase'] = 'FOLLOWING'
    update(scan, coverage, 16.5, status_at(point, 16.5, nav=nav))
    assert not sent
    nav.update(phase='OBSTACLE_WAIT', detour_pending=False, detour_unavailable=True)
    update(scan, coverage, 17., status_at(point, 17., nav=nav))
    assert coverage.index == coverage.skipped == 0
    update(scan, coverage, 17.5, status_at(point, 17.5, gate='PASS'))
    assert coverage.index == coverage.skipped == 0
    arrived = json.loads(status_at(point, 18., gate='PASS').data)
    arrived.update(state='ARRIVED', stop_code='GOAL_REACHED', completed=True)
    update(scan, coverage, 18., SimpleNamespace(data=json.dumps(arrived)))
    assert coverage.index == 1
    assert coverage.skipped == 0
    assert not sent


@pytest.fixture
def navigator_module(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    for name in ('actionlib', 'rospy', 'geometry_msgs.msg', 'nav_msgs.msg',
                 'move_base_msgs.msg', 'std_msgs.msg', 'tf.transformations'):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    for name, messages in {
        'geometry_msgs.msg': ('PoseStamped',),
        'nav_msgs.msg': ('Path', 'OccupancyGrid'),
        'move_base_msgs.msg': ('MoveBaseAction', 'MoveBaseFeedback', 'MoveBaseResult'),
        'std_msgs.msg': ('String',),
        'tf.transformations': ('euler_from_quaternion',),
    }.items():
        for message in messages:
            setattr(sys.modules[name], message, Mock())
    sys.modules['geometry_msgs.msg'].Twist = lambda: SimpleNamespace(
        linear=SimpleNamespace(x=0., y=0.), angular=SimpleNamespace(z=0.))
    sys.modules['rospy'].Time = SimpleNamespace(now=lambda: 0.)
    sys.modules['rospy'].loginfo = Mock()
    sys.modules['rospy'].loginfo_throttle = Mock()
    spec = importlib.util.spec_from_file_location(
        'test_point_navigator', SCRIPTS / 'dashboard_point_navigator.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def navigation_node(nav, narrow=False, camera=False, goal=(3.025, 2.025, 0.)):
    values = np.zeros((80, 100), dtype=np.int8)
    if narrow:
        values[:34] = values[47:] = 100
    node = nav.PointNavigator.__new__(nav.PointNavigator)
    node.grid = nav.FixedGrid(values, .05, (0., 0., 0.))
    pose = (1.025, 2.025, 0.)
    node.goal, node.plan_revision, node.exact_goal = goal, 0, True
    node.wait = nav.ObstacleClock(clear_seconds=1.5)
    node.detour_wait, node.detour_check_until = 5., 0.
    node.speed, node.scan_speed = .12, .12
    node.stop_gap, node.last_tick_at, node.last_command = .15, 0., (0., 0.)
    node.lock = threading.RLock()
    node.coverage_goal, node.use_chicken_vision = camera, camera
    node.work_row_context, node.coverage_goal_token = None, None
    node.use_full_map = False
    node.gate, node.gate_at = None, 0.
    node.context = {'healthy': True, 'pose': pose}
    node.publish_path = node.publish_obstacles = Mock()
    node.cmd_pub, node.status_pub, node.server = Mock(), Mock(), Mock()
    node.follow = Mock(return_value=((.05, 0.), False))
    with patch.object(nav, 'clock', return_value=8.):
        node.reset_avoidance()
    node.plan(pose, 8.)
    return node


@pytest.mark.parametrize('protected', [None, 'home', 'entry', 'old-row'])
def test_occupied_coverage_goal_rejoins_its_work_row_only(navigator_module, protected):
    nav = navigator_module
    node = navigation_node(nav, camera=True, goal=(3.025, 2.025, 0.))
    pose = (2.325, 2.025, 0.)
    node.exact_goal = protected == 'home'
    node.use_full_map = protected == 'entry'
    node.work_row_context = ('old' if protected == 'old-row' else 'current',
                             np.array([(2.025, 2.025), (3.525, 2.025)]))
    node.coverage_goal_token = 'current'
    node.chicken_marks = [(3.025, 2.025)]
    obstacle = nav.chicken_footprint(node.chicken_marks)
    assert node.try_detour(pose, obstacle, 10.) == (protected is None)
    if protected is None:
        assert node.rejoin_target[0] > 3.025
        assert node.rejoin_target[1] == pytest.approx(2.025)
        assert node.goal == (3.025, 2.025, 0.)
        assert node.grid.safe_with(obstacle)[node.grid.cell(node.rejoin_target)]
        assert node.plan(pose, 11.)
        assert node.path[-1] == node.rejoin_target
    else:
        assert node.detour_reason == 'GOAL_OCCUPIED'
        assert node.rejoin_target is None


@pytest.mark.parametrize('narrow', [False, True])
def test_continuous_route_obstacle_triggers_detour_or_safe_wait(navigator_module, narrow):
    nav = navigator_module
    node = navigation_node(nav, narrow=narrow)
    original_goal = node.goal
    node.current_obstacles = Mock(return_value=[(1.275, 2.025)])
    blocked_path = node.path[:]
    for moment in (10., 12., 14.9, 15.):
        node.context_at = moment
        with patch.object(nav, 'clock', return_value=moment):
            node.tick(None)
        if moment < 15.:
            assert node.phase == 'OBSTACLE_WAIT'
            assert node.path == blocked_path
            assert node.cmd_pub.publish.call_args.args[0].linear.x == 0.
    assert node.goal == original_goal
    if narrow:
        assert node.phase == 'OBSTACLE_WAIT'
        assert node.detail == 'NO_SAFE_DETOUR'
        assert node.path == blocked_path
        assert node.cmd_pub.publish.call_args.args[0].linear.x == 0.
    else:
        assert node.phase == 'FOLLOWING'
        assert node.detail == 'DETOUR_PLANNED'
        assert node.path != blocked_path
        assert node.path[-1] == original_goal[:2]


def observe_navigation_message(nav, node, moment, *, points=(), retained=(), pose=None, **gate):
    node.context_at = node.gate_at = moment
    node.context.update(healthy=True, points=list(points)+list(retained),
                        live_point_count=len(points))
    if pose is not None:
        node.context['pose'] = pose
    node.gate = dict(lidar_fresh=True, lidar_observed=True, lidar_stamp=moment)
    node.gate.update(gate)
    with patch.object(nav, 'clock', return_value=moment):
        node.tick(None)
    return node.cmd_pub.publish.call_args.args[0]


def observe_navigation(nav, node, moment, **kwargs):
    return observe_navigation_message(nav, node, moment, **kwargs).linear.x


def test_gate_only_lidar_brake_sets_the_five_second_origin(navigator_module):
    nav = navigator_module
    node = navigation_node(nav, goal=(1.025, 3.025, 1.57))
    node.try_detour = Mock(wraps=node.try_detour)
    brake = dict(lidar_brake_at=10., lidar_brake_points=[(1.285, 1.985)])
    assert observe_navigation(nav, node, 10.3, points=[(.26, -.04)], **brake) == 0.
    assert node.wait.blocked_since == 10.
    # A brief missing return keeps the brake's start, but cannot trigger a plan.
    assert observe_navigation(nav, node, 14.8, lidar_observed=False, **brake) == 0.
    assert observe_navigation(nav, node, 14.99, points=[(.26, -.04)], **brake) == 0.
    node.try_detour.assert_not_called()
    observe_navigation(nav, node, 15., points=[(.26, -.04)], **brake)
    node.try_detour.assert_called_once()
    assert node.detail == 'DETOUR_PLANNED'


def test_black_cell_does_not_start_the_temporary_timer(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    pose = (1.025, 2.025, 0.)
    values = np.zeros((80, 100), dtype=np.int8)
    values[40, 25] = 100
    node.grid = nav.FixedGrid(values, .05, (0., 0., 0.))
    node.try_detour = Mock(wraps=node.try_detour)
    point = (.25, 0.)
    brake = dict(lidar_brake_at=10., lidar_brake_points=[(1.275, 2.025)])
    for moment in (10., 14.9, 15.):
        observe_navigation(nav, node, moment, points=[point], pose=pose, **brake)
    assert node.wait.blocked_since is None
    node.try_detour.assert_not_called()


def test_fresh_clearance_restarts_the_current_goal_without_waiting_again(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    original_goal, revision = node.goal, node.plan_revision
    assert observe_navigation(nav, node, 10., points=[(.25, 0.)],
                              lidar_clear=False) == 0.
    assert observe_navigation(nav, node, 10.2, lidar_clear=False) == 0.
    assert observe_navigation(nav, node, 10.3, lidar_clear=True) > 0.
    assert node.goal == original_goal
    assert node.plan_revision == revision
    assert node.phase == 'FOLLOWING'


def test_lidar_obstacle_waits_two_seconds_then_retreats_and_replans(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    node.detour_wait = 2.
    node.try_detour = Mock(wraps=node.try_detour)
    goal = node.goal
    brake = dict(lidar_brake_at=10., lidar_brake_points=[(1.285, 2.025)],
                 lidar_retreat_event_at=10.)
    for stamp in (10.1, 11.99):
        assert observe_navigation(nav,node,stamp,points=[(.26,0.)],**brake) == 0.
    cmd=observe_navigation_message(nav,node,12.,points=[(.26,0.)],**brake)
    assert (cmd.linear.x,cmd.linear.y,cmd.angular.z) == (-.05,0.,0.)
    node.try_detour.assert_not_called()
    assert observe_navigation(nav,node,13.,pose=(.965,2.025,0.),
                              points=[(.32,0.)],lidar_clear=True,**brake) == -.05
    observe_navigation(nav,node,15.2,pose=(.865,2.025,0.),
                       points=[(.42,0.)],lidar_clear=True,**brake)
    node.try_detour.assert_called_once()
    assert node.lidar_retreat is None
    assert node.detail == 'DETOUR_PLANNED' and node.goal == goal


def test_lidar_retreat_releases_when_obstacle_moves_away(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    node.detour_wait = 2.
    brake = dict(lidar_brake_at=10., lidar_brake_points=[(1.285, 2.025)],
                 lidar_retreat_event_at=10.)
    observe_navigation(nav,node,10.,points=[(.26,0.)],**brake)
    assert observe_navigation(nav,node,12.,points=[(.26,0.)],**brake) == -.05
    assert observe_navigation(nav,node,12.3,lidar_clear=True) >= 0.
    assert node.lidar_retreat is None


def test_lidar_detour_uses_a_checked_pivot_before_forward_motion(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    node.follow = nav.PointNavigator.follow.__get__(node)
    node.speed, node.turn = .12, .45
    assert observe_navigation(nav, node, 10., points=[(.26, 0.)]) == 0.
    assert observe_navigation(nav, node, 15., points=[(.26, 0.)]) == 0.
    command = node.cmd_pub.publish.call_args.args[0]
    assert abs(command.angular.z) > .05
    assert node.detour_exit is not None
    assert node.detail == 'DETOUR_PLANNED'


def test_cruise_boost_is_limited_to_straight_aligned_work_rows(navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    node.speed, node.scan_speed = .12, .16
    node.exact_goal = False
    node.coverage_goal_token = 'work'
    node.work_row_context = ('work', np.array([(1., 2.), (3., 2.)]))
    pose = (1.5, 2., 0.)
    path = np.array([(1.50,2.),(1.55,2.),(1.70,2.),(1.80,2.)])
    assert node.work_row_speed(pose, path, 0, .03) == .16
    assert node.work_row_speed(pose, path, 0, .12) == .12
    assert node.work_row_speed((1.5,2.06,0.), path,0,.03) == .12
    bent = np.array([(1.50,2.),(1.55,2.),(1.70,2.08),(1.80,2.11)])
    assert node.work_row_speed(pose, bent, 0, .03) == .12
    node.rejoin_target=(2.,2.)
    assert node.work_row_speed(pose, path, 0, .03) == .12


def test_person_on_the_detour_triggers_a_new_plan_to_the_same_goal(navigator_module):
    nav = navigator_module
    node = navigation_node(nav)
    node.try_detour = Mock(wraps=node.try_detour)
    goal = node.goal
    first = dict(lidar_brake_at=10., lidar_brake_points=[(1.285, 2.025)])
    observe_navigation(nav, node, 10., points=[(.26, 0.)], **first)
    assert observe_navigation(nav, node, 15., points=[(.26, 0.)], **first) > 0.
    assert len(node.lidar_detour_marks) == 1
    original = node.lidar_detour_marks[0]
    revision = node.plan_revision

    x, y = node.path[4]
    dx, dy = np.subtract(node.path[5], (x,y))
    yaw = np.arctan2(dy,dx)
    c,s = np.cos(yaw),np.sin(yaw)
    second_point = (x+.26*c, y+.26*s)
    old_in_body = ((original[0]-x)*c+(original[1]-y)*s,
                   -(original[0]-x)*s+(original[1]-y)*c)
    second = dict(lidar_brake_at=18., lidar_brake_points=[second_point])
    for moment in (18.2, 22.9):
        assert observe_navigation(nav, node, moment, pose=(x,y,yaw),
                                  points=[(.26,0.)], retained=[old_in_body],
                                  **second) == 0.
        assert node.plan_revision == revision
    observe_navigation(nav, node, 23., pose=(x,y,yaw), points=[(.26,0.)],
                       retained=[old_in_body], **second)
    assert node.try_detour.call_count == 2
    obstacles = node.try_detour.call_args.args[1]
    np.testing.assert_allclose(obstacles, [second_point,original])
    assert node.plan_revision == revision+1
    assert node.goal == goal and node.path[-1] == goal[:2]


def test_camera_and_radar_use_one_detour_with_both_obstacles(navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    node.try_detour = Mock(wraps=node.try_detour)
    radar, chicken = (1.285, 2.025), (1.205, 2.025)
    obstacle = [radar]+nav.chicken_footprint([chicken])
    brake = dict(lidar_brake_at=10., lidar_brake_points=[radar])
    observe_navigation(nav, node, 10., points=[(.26, 0.)],
                       chicken_state='CLEAR_CONFIRMED', **brake)
    for moment in (11., 14.9, 15.):
        assert observe_navigation(nav, node, moment, points=[(.26, 0.)],
                                  chicken_state='CHICKEN',
                                  chicken_seconds=moment-11., **brake) == 0.
    preview = node.try_detour.call_args
    assert preview.kwargs == {'commit': False}
    np.testing.assert_allclose(preview.args[1], obstacle)
    assert observe_navigation(nav, node, 16., points=[(.26, 0.)],
                              chicken_state='CHICKEN', chicken_seconds=5., **brake) == -.07
    backed_pose = (.825, 2.025, 0.)
    assert observe_navigation(nav, node, 19.1, pose=backed_pose, points=[(.46, 0.)],
                              chicken_state='CLEARING', **brake) == 0.
    assert observe_navigation(nav, node, 19.5, pose=backed_pose, points=[(.46, 0.)],
                              chicken_state='STALE', **brake) == 0.
    assert observe_navigation(nav, node, 21., pose=backed_pose, points=[(.46, 0.)],
                              chicken_state='CLEAR_CONFIRMED',
                              chicken_retreat_started=True, **brake) > 0.
    assert node.detail == 'DETOUR_PLANNED'
    assert node.path[-1] == node.goal[:2]
    actual = node.try_detour.call_args
    assert not actual.kwargs
    np.testing.assert_allclose(actual.args[1], obstacle)
    np.testing.assert_allclose(node.chicken_marks, [chicken])
    assert node.try_detour.call_count == 2


def test_chicken_reappearing_after_a_short_clear_does_not_restart_the_backoff_wait(
        navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    assert observe_navigation(nav, node, 10., chicken_state='CHICKEN') == 0.
    assert observe_navigation(nav, node, 15., chicken_state='CHICKEN',
                              chicken_seconds=5.) == -.07
    observe_navigation(nav, node, 15.1, chicken_state='CHICKEN',
                       chicken_seconds=5.1, chicken_retreat_started=True)
    pose = (.995, 2.025, 0.)
    assert observe_navigation(nav, node, 16., pose=pose, chicken_state='CLEARING',
                              chicken_retreat_started=True) == 0.
    assert observe_navigation(nav, node, 18., pose=pose, chicken_state='CHICKEN',
                              chicken_seconds=.1, chicken_retreat_started=True) == -.07
    assert observe_navigation(nav, node, 18.2, pose=pose, chicken_state='CHICKEN',
                              chicken_retreat_started=True, chicken_backoff_limited=True) == 0.
    assert node.detour_reason == 'BACKOFF_LIMIT'


def test_camera_obstacle_at_scan_start_retains_the_same_countdown(navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    node.try_detour = Mock(wraps=node.try_detour)
    assert observe_navigation(nav, node, 10., chicken_state='CHICKEN',
                              chicken_seconds=40.) == 0.
    assert observe_navigation(nav, node, 12., chicken_state='CLEARING') == 0.
    assert observe_navigation(nav, node, 12.6, chicken_state='CHICKEN',
                              chicken_seconds=42.6) == 0.
    assert observe_navigation(nav, node, 14.95, chicken_state='CLEARING') == 0.
    assert observe_navigation(nav, node, 15.0, chicken_state='STALE') == 0.
    message = observe_navigation_message(nav, node, 15.2, chicken_state='CHICKEN',
                                         chicken_seconds=45.2)
    assert (message.linear.x, message.linear.y, message.angular.z) == (-.07, 0., 0.)
    node.try_detour.assert_not_called()


def test_camera_backoff_only_adds_a_checked_retreat_when_departure_is_blocked(
        navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    original_goal = node.goal
    assert observe_navigation(nav, node, 10., chicken_state='CHICKEN') == 0.
    assert observe_navigation(nav, node, 15., chicken_state='CHICKEN',
                              chicken_seconds=5.) == -.07
    observe_navigation(nav, node, 15.1, chicken_state='CHICKEN',
                       chicken_seconds=5.1,chicken_retreat_started=True)
    backed_pose = (.975, 2.025, 0.)
    # The chick has left the camera, but the first retreat is too short
    # to turn beside its last estimated position.
    approval = dict(chicken_retreat_started=True,chicken_clearance_backoff=True,
                    chicken_backoff_remaining=.25)
    assert observe_navigation(nav, node, 18., pose=backed_pose,
                              chicken_state='CLEAR_CONFIRMED', **approval) == -.07
    target = node.backoff_target
    assert .05 < target <= .30 and node.goal == original_goal
    assert observe_navigation(nav, node, 19., pose=backed_pose,
                              chicken_state='CLEARING', **approval) == 0.
    progressed = (1.025-target-.001, 2.025, 0.)
    assert observe_navigation(nav, node, 20., pose=progressed,
                              chicken_state='CLEAR_CONFIRMED', **approval) > 0.
    assert node.detail == 'DETOUR_PLANNED'
    assert node.path[-1] == original_goal[:2]


def test_stale_chicken_marks_expire_after_thirty_seconds_and_once_passed(
        navigator_module):
    nav = navigator_module
    node = navigation_node(nav, camera=True)
    pose = (1.025, 2.025, 0.)
    node.chicken_marks = [(1.4, 2.025), (1.6, 2.025), (0.8, 2.025), (0.6, 2.025)]
    node.chicken_mark_at = {(1.4, 2.025): 10., (1.6, 2.025): 5.,
                            (0.8, 2.025): 39., (0.6, 2.025): 39.}
    node.prune_chicken_marks(pose, 40.)
    assert node.chicken_marks == [(1.4, 2.025), (0.8, 2.025)]
    assert set(node.chicken_mark_at) == set(node.chicken_marks)


def test_red_marks_require_current_sensor_support(navigator_module):
    nav = navigator_module.PointNavigator.__new__(navigator_module.PointNavigator)
    pose = (1., 2., np.pi/2.)
    marks = [(1., 2.25), (1., 2.40)]
    nav.context = {'live_point_count': 1, 'points': [(0.25, 0.), (0.40, 0.)]}
    assert nav.live_route_marks(pose, marks) == [marks[0]]
    nav.context['live_point_count'] = 0
    assert nav.live_route_marks(pose, marks) == []


@pytest.mark.parametrize('gate,nav,heartbeat_age,code', [
    ('PASS', {'phase': 'OBSTACLE_WAIT', 'obstacle_present': False}, 0, 'ROUTE_OBSTACLE_WAIT'),
    ('BRAKE_STABILISING', None, 0, 'MOVING'),
    ('BRAKE_CHICKEN_VISION', None, 0, 'CHICKEN_DETECTED'),
    ('BRAKE_OBSTACLE', None, 2, 'NETWORK_LOST'),
])
def test_clear_or_other_stop_does_not_skip(missions, gate, nav, heartbeat_age, code):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    for i in range(10):
        now = 10. + i / 2.
        update(scan, coverage, now, status_at(point, now))
    status = status_at(point, 15., gate, nav, heartbeat_age)
    assert json.loads(status.data)['stop_code'] == code
    assert not json.loads(status.data)['route_obstacle_present']
    update(scan, coverage, 15., status)
    update(scan, coverage, 15.5, status_at(point, 15.5))
    assert coverage.index == coverage.skipped == 0
    assert not sent


def test_stale_status_cannot_skip(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    update(scan, coverage, 10., status_at(point, 10.))
    with patch.object(scan, 'clock', return_value=15.):
        coverage.tick(None)
    assert not sent
    update(scan, coverage, 15.1, status_at(point, 15.1))
    assert coverage.index == coverage.skipped == 0


def test_previous_goal_status_does_not_freeze_current_segment(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan, index=2)
    for i in range(11):
        now = 10. + i / 2.
        update(scan, coverage, now, status_at(point, now))
    assert coverage.travel_elapsed > 0.
    assert not sent


@pytest.mark.parametrize('entry,index', [(True, 0), (False, 3)])
def test_entry_and_return_targets_are_preserved(missions, entry, index):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan, entry_required=entry, index=index)
    for i in range(11):
        now = 10. + i / 2.
        status = status_at(point, now)
        data = json.loads(status.data)
        data['goal'] = list(coverage.last_goal_key)
        update(scan, coverage, now, SimpleNamespace(data=json.dumps(data)))
    assert coverage.index == index
    assert coverage.skipped == 0
    assert not sent


def test_chicken_keeps_scan_goal_armed_and_never_skips(missions):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    for i in range(29):
        now = 10. + i / 2.
        data = json.loads(status_at(point, now, 'BRAKE_CHICKEN_VISION',
                                    coverage_goal=True).data)
        data['goal'] = list(coverage.route[coverage.index][:2])
        assert data['motion_mode'] == 'NAV'
        update(scan, coverage, now, SimpleNamespace(data=json.dumps(data)))
        assert not sent
    assert coverage.index == coverage.skipped == 0
    assert coverage.phase == 'RUNNING'
    assert coverage.travel_elapsed == 0.


@pytest.mark.parametrize('entry,index', [(True, 0), (False, 3)])
def test_chicken_cannot_skip_entry_or_home(missions, entry, index):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan, entry_required=entry, index=index)
    for i in range(16):
        now = 10. + i / 2.
        data = json.loads(status_at(point, now, 'BRAKE_CHICKEN_VISION').data)
        data['goal'] = list(coverage.last_goal_key)
        update(scan, coverage, now, SimpleNamespace(data=json.dumps(data)))
    assert coverage.index == index
    assert coverage.phase == 'RUNNING'
    assert not sent


@pytest.mark.parametrize('gate,code', [
    ('WAIT_CHICKEN_CAMERA', 'CHICKEN_CAMERA_STALE'),
    ('WAIT_CHICKEN_CLEAR', 'CHICKEN_CLEARING'),
])
def test_camera_wait_freezes_travel_without_skipping(missions, gate, code):
    point, scan = missions[:2]
    coverage, sent = coverage_node(scan)
    for i in range(500):
        now = 10. + i / 2.
        status = status_at(point, now, gate)
        data = json.loads(status.data)
        assert data['stop_code'] == code
        assert data['motion_mode'] == 'STOP'
        update(scan, coverage, now, status)
    assert coverage.phase == 'RUNNING'
    assert coverage.travel_elapsed == 0.
    assert not sent


def test_route_timeout_revokes_motion_and_cancels_old_goal(missions):
    point, scan = missions[:2]
    coverage, _ = coverage_node(scan)
    node = point.PointMission.__new__(point.PointMission)
    node.lock = threading.RLock()
    node.wanted = node.sent = True
    node.goal = object()
    actions = []
    node.mode_pub = SimpleNamespace(publish=lambda msg: actions.append(msg.data))
    node.client = SimpleNamespace(cancel_goal=lambda: actions.append('cancel'))
    coverage.abort_pub = SimpleNamespace(publish=node.on_coverage_abort)
    update(scan, coverage, 250., status_at(point, 250., 'PASS'))
    node.on_resume(None)
    assert coverage.phase == 'FAILED'
    assert coverage.detail.startswith('TRAVEL_TIMEOUT')
    assert coverage.failure_stop_requested
    assert actions == ['STOP', 'cancel']
    assert node.goal is None
    assert not node.wanted


def test_zero_command_alone_cannot_confirm_stationary(missions, monkeypatch):
    _, _, watchdog = missions
    node = watchdog.DashboardWatchdog.__new__(watchdog.DashboardWatchdog)
    node.lock = threading.RLock()
    node.command = (0., 0., 0.)
    node.command_at = node.audit_at = node.heartbeat_at = 0.
    node.offline_at = 0.
    node.odom_stamp = 0.
    node.stationary_since = None
    node.route = False
    node.speed, node.turn = .05, .30
    node.recovery_status = {}
    node.pub = SimpleNamespace(publish=lambda msg: None)
    states = []
    node.state = SimpleNamespace(publish=lambda msg: states.append(json.loads(msg.data)))
    now = [10.]

    def twist(linear=0.):
        return SimpleNamespace(linear=SimpleNamespace(x=linear, y=0.),
                               angular=SimpleNamespace(z=0.))

    monkeypatch.setattr(watchdog, 'Twist', twist)
    monkeypatch.setattr(watchdog, 'clock', lambda: now[0])
    monkeypatch.setattr(watchdog.rospy, 'Time', SimpleNamespace(
        now=lambda: SimpleNamespace(to_sec=lambda: now[0])), raising=False)

    def odom_at(moment, linear):
        now[0] = moment
        node.on_odom(SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: moment)),
            twist=SimpleNamespace(twist=twist(linear))))
        node.tick(None)
        return states[-1]['stationary']

    node.tick(None)
    assert not states[-1]['stationary']
    assert not odom_at(10., .05)
    assert not odom_at(10.1, 0.)
    assert odom_at(10.45, 0.)
    now[0] = 11.
    node.tick(None)
    assert not states[-1]['stationary']
    assert not states[-1]['odom_fresh']


def checkpoint_mission(scan, tmp_path):
    node, sent = coverage_node(scan)
    node.checkpoint_path = str(tmp_path / 'scan_checkpoint.json')
    node.map_name = 'room_checkpoint_test'
    node.map = (np.zeros((80, 80), dtype=np.int16), .05, (0., 0., 0.))
    node.region_path = str(tmp_path / 'region.json')
    node.region_polygon = [(0.2, 0.2), (3.8, 0.2), (3.8, 3.8), (0.2, 3.8)]
    with open(node.region_path, 'w') as target:
        json.dump(dict(map_name=node.map_name, polygon=node.region_polygon), target)
    node.home = node.launch_pose = (1., 1., 1.2)
    node.route[-1] = node.home
    node.entry_path = node.return_path = []
    node.spacing, node.clearance, node.coverage_radius = .35, .24, .119
    node.coverage_target, node.mop_up_rounds = .8, 0
    node.latest_pose, node.heartbeat_at = ((1.2, 1.3, .3), 10.), 10.
    node.checkpoint = node.restore_id = None
    node.publish_lanes = lambda: None
    node.grid = node.make_coverage_grid(node.home)
    return node, sent


def test_checkpoint_restarts_at_next_segment_only_after_confirm(missions, tmp_path):
    _, scan, _ = missions
    original, _ = checkpoint_mission(scan, tmp_path)
    original.grid.mark(1., 1.)
    original.goal_token = 'current-goal'
    original.active_work_row = ((.65, 2.), (1., 2.))
    arrival = json.loads(status_at(missions[0], 10., 'PASS', coverage_goal=True,
                                   action_state=3, action_text='COVERAGE_REJOIN').data)
    assert arrival['coverage_rejoined'] and arrival['goal'] == [1., 2.]
    update(scan, original, 10., SimpleNamespace(data=json.dumps(
        dict(arrival, goal_token='old-goal'))))
    assert original.index == 0 and original.checkpoint is None
    assert original.deferred_rows == []
    update(scan, original, 10.1, SimpleNamespace(data=json.dumps(
        dict(arrival, goal_token='current-goal'))))
    assert original.index == 1 and original.checkpoint['index'] == 1
    assert original.deferred_rows == [((.65, 2.), (1., 2.))]

    restarted, sent = checkpoint_mission(scan, tmp_path)
    restarted.phase, restarted.sent_at = 'IDLE', 0.
    token = original.checkpoint['id']
    with patch.object(scan, 'clock', return_value=10.2):
        restarted.restore_progress(token, start=True)
        assert restarted.phase == 'IDLE'
        restarted.restore_progress(token)
        assert restarted.deferred_rows == original.deferred_rows
        restarted.start()
        restarted.tick(None)
        assert restarted.phase == 'RESTORED' and not sent
        assert restarted.index == 1 and restarted.home == original.home
        np.testing.assert_array_equal(restarted.grid.visited, original.grid.visited)
        restarted.restore_progress(token, start=True)
        assert restarted.phase == 'RUNNING'
        restarted.send_goal = lambda pose, **flags: sent.append(pose)
        restarted.tick(None)
        assert sent == [original.route[1]]


@pytest.mark.parametrize('change', ['map', 'region', 'pose'])
def test_checkpoint_refuses_changed_map_region_or_stale_pose(missions, tmp_path, change):
    _, scan, _ = missions
    original, _ = checkpoint_mission(scan, tmp_path)
    original.save_progress()
    restarted, sent = checkpoint_mission(scan, tmp_path)
    restarted.phase = 'IDLE'
    if change == 'map':
        restarted.map[0][5, 5] = 100
    elif change == 'region':
        restarted.region_polygon[0] = (0.4, 0.4)
    else:
        restarted.latest_pose = ((1.2, 1.3, .3), 7.)
    with patch.object(scan, 'clock', return_value=10.2):
        restarted.restore_progress(original.checkpoint['id'])
    assert restarted.phase == 'IDLE' and restarted.restore_error and not sent


def test_deferred_rows_are_checked_even_above_global_target(missions, tmp_path):
    scan = missions[1]
    node, _ = checkpoint_mission(scan, tmp_path)
    node.index, node.sent_at = len(node.route)-1, 0.
    node.deferred_rows = [((.8, 1.3), (1.2, 1.3))]
    node.grid.visited[:] = node.grid.eligible
    row, col = node.grid.to_cell(1., 1.3)
    node.grid.visited[row, col] = False
    assert node.grid.ratio > node.coverage_target
    assert node.deferred_coverage_mask().sum() == 1
    with patch.object(scan, 'clock', return_value=10.1):
        node.tick(None)
    assert node.mop_up_rounds == 1
    assert node.route[-1] == node.home
    assert node.index < len(node.route)-1
    assert node.checkpoint['total'] == len(node.route)


def test_checkpoint_is_cleared_after_verified_return(missions, tmp_path):
    _, scan, _ = missions
    node, _ = checkpoint_mission(scan, tmp_path)
    node.save_progress()
    node.index = len(node.route)
    node.latest_pose = (node.home, 10.)
    with patch.object(scan, 'clock', return_value=10.2):
        node.tick(None)
    assert node.phase == 'INCOMPLETE'
    assert scan.read_checkpoint(node.checkpoint_path) is None
    assert node.checkpoint is None


def test_offline_scan_arms_while_connected_and_starts_after_disconnect(missions, monkeypatch):
    _, scan, _ = missions
    node, sent = coverage_node(scan)
    node.phase, node.heartbeat_at, node.stationary_at = 'PREPARED', 10., 10.
    node.latest_pose, node.mission_at = ((1., 1., 0.), 10.), 10.
    node.mission_data = {'gate_ok': True, 'wanted': False}
    node.offline_timeout = 3600.
    node.offline_pub = Mock()
    node.resume_pub = Mock()
    node.send_goal = lambda pose, **flags: sent.append(pose)
    monkeypatch.setattr(scan.rospy, 'set_param', Mock(), raising=False)
    with patch.object(scan, 'clock', return_value=10.1):
        node.arm_offline()
        node.tick(None)
        assert node.offline_arm_until and node.phase == 'PREPARED'
        assert not sent
        node.offline_pub.publish.assert_not_called()
    with patch.object(scan, 'clock', return_value=10.7):
        node.tick(None)
        assert node.phase == 'RUNNING'
        assert sent == [node.route[0]]
        node.offline_pub.publish.assert_called_once()
        node.resume_pub.publish.assert_not_called()


def test_one_click_offline_prepares_selected_map_from_fresh_pose(missions, tmp_path, monkeypatch):
    _, scan, _ = missions
    node, _ = checkpoint_mission(scan, tmp_path)
    node.phase = 'IDLE'
    node.home = None
    node.stationary_at = node.mission_at = 10.
    node.mission_data = {'gate_ok': True, 'wanted': False}
    node.offline_pub = Mock()
    monkeypatch.setattr(scan.rospy, 'set_param', Mock(), raising=False)
    with patch.object(scan, 'clock', return_value=10.1):
        node.request_offline_preparation('other_map')
        assert node.offline_error and not node.offline_prepare_until
        node.request_offline_preparation(node.map_name)
        node.tick(None)
        assert node.phase == 'IDLE' and node.home is None
    node.latest_pose = ((1.2, 1.3, .3), 10.15)
    with patch.object(scan, 'clock', return_value=10.2):
        node.tick(None)
    assert node.phase == 'PREPARED' and node.offline_arm_until
    assert node.home == (1.2, 1.3, .3)
    node.offline_pub.publish.assert_not_called()


def test_offline_motion_requires_fresh_local_permission(missions, monkeypatch):
    _, _, watchdog = missions
    relay = Mock(return_value=((.05, 0., 0.), 'PASS'))
    monkeypatch.setattr(watchdog, 'relay_decision', relay)
    args = ((.12, 0., 0.), 10., 10.1, True, 10., 0., .12, .45)
    assert watchdog.guarded_decision(*args)[0] == (0., 0., 0.)
    assert watchdog.guarded_decision(*args, offline_at=10.)[0] == (.05, 0., 0.)
    assert relay.call_args.args[-2:] == (.05, .30)
    assert watchdog.guarded_decision(*args, offline_at=9.)[0] == (0., 0., 0.)


def test_reverse_requires_recent_gate_approval_and_network_permission(missions, monkeypatch):
    _, _, watchdog = missions
    monkeypatch.setattr(watchdog, 'relay_decision',
                        lambda command, *args: (command, 'PASS'))
    args = ((-.03, 0., 0.), 10., 10.1, True, 10., 10., .12, .45)
    assert watchdog.guarded_decision(*args)[0] == (0., 0., 0.)
    assert watchdog.guarded_decision(*args, chicken_backoff_at=9.8)[0] == (0., 0., 0.)
    assert watchdog.guarded_decision(*args, chicken_backoff_at=10.)[0] == (-.03, 0., 0.)
    disconnected = args[:5] + (0.,) + args[6:]
    assert watchdog.guarded_decision(*disconnected, chicken_backoff_at=10.)[0] == (0., 0., 0.)
    fast = ((-.07, 0., 0.),)+args[1:]
    assert watchdog.guarded_decision(*fast, chicken_backoff_at=10.) == (
        (-.07, 0., 0.), 'PASS_CHICKEN_BACKOFF')
    assert watchdog.guarded_decision(*args, chicken_backoff_at=10.,
                                     backoff_reason='PASS_LIDAR_BACKOFF') == (
        (-.03, 0., 0.), 'PASS_LIDAR_BACKOFF')
    forward = ((.07, 0., 0.),)+args[1:]
    assert watchdog.guarded_decision(*forward)[0] == (.07, 0., 0.)
    too_fast = ((-.08, 0., 0.),)+args[1:]
    assert watchdog.guarded_decision(*too_fast, chicken_backoff_at=10.)[0] == (0., 0., 0.)


def test_automatic_watchdog_rejects_lateral_commands(missions):
    _, _, watchdog = missions
    args = (10., 10.1, True, 10., 10., .12, .45)
    for command in ((0., .04, 0.), (.02, -.04, 0.), (-.05, .04, 0.)):
        assert watchdog.guarded_decision(command, *args) == (
            (0., 0., 0.), 'STOP_LATERAL_COMMAND')


def test_offline_beep_requires_return_and_fresh_stationary_feedback(missions, monkeypatch):
    _, scan, _ = missions
    node, _ = coverage_node(scan)
    node.home = (0., 0., 0.)
    node.latest_pose = (node.home, 10.)
    node.grid = SimpleNamespace(ratio=.85)
    node.index = len(node.route)
    node.coverage_target = .8
    node.checkpoint_owned = False
    node.offline_started, node.offline_timeout = 5., 3600.
    node.stationary_at = 9.9
    node.offline_pub, node.beep_pub = Mock(), Mock()
    monkeypatch.setattr(scan.threading, 'Thread', lambda target: SimpleNamespace(start=target))
    monkeypatch.setattr(scan.time, 'sleep', Mock())
    with patch.object(scan, 'clock', return_value=10.1):
        node.tick(None)
        node.tick(None)
        node.beep_pub.publish.assert_not_called()
    node.stationary_at = 10.2
    with patch.object(scan, 'clock', return_value=10.25):
        node.tick(None)
        node.tick(None)
    assert node.phase == 'COMPLETE'
    assert [call.args[0].data for call in node.beep_pub.publish.call_args_list] == [1, 0]
