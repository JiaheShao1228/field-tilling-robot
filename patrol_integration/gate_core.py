# -*- coding: utf-8 -*-
"""Emergency braking envelope. Normal obstacle avoidance belongs to move_base."""
from __future__ import division
import math
import os
import numpy as np
from coverage_core import swept_collision

try:
    from time import monotonic as monotonic_time
except ImportError:
    def monotonic_time():
        # ROS1 runs Python 2 on Linux, where times() includes elapsed real time.
        return os.times()[4]


CHICKEN_WAIT = 5.
LIDAR_DETOUR_WAIT = 2.
LIDAR_BACKOFF_LIMIT = .15
LIDAR_BACKOFF_SPEED = .05
CHICKEN_BACKOFF_SPEED = .07
CHICKEN_BACKOFF_INTERMEDIATE = .05
CHICKEN_CREEP_SPEED = .03
CHICKEN_BACKOFF_LIMIT = .30
CHICKEN_BACKOFF_HORIZON = 1.5
CHICKEN_CLEARANCE_BACKOFF_LEASE = 6.


class BackoffBudget(object):
    def __init__(self, limit=CHICKEN_BACKOFF_LIMIT):
        self.limit = limit
        self.reset()

    def reset(self):
        self.distance = 0.
        self.speed = 0.
        self.last_output_at = None

    def pending(self, now):
        # The watchdog expires stale negative commands after .18 s.
        return (min(.18, max(0., now-self.last_output_at))*self.speed
                if self.last_output_at is not None else 0.)

    def record_output(self, now, linear):
        self.distance += self.pending(now)
        self.speed = max(0., -linear)
        self.last_output_at = now if self.speed else None

    def exhausted_at(self, now):
        return self.remaining_at(now) == 0.

    def remaining_at(self, now):
        return max(0., self.limit - self.distance - self.pending(now))

# 车头前向判停距离（米，从车头前缘起算）：见下方 FORWARD_GAP（15 cm）。
# 历史上的 SAFE_GAP（车身四周统一 4 cm 硬底线）已停用：它只服务于旧的
# 整车扫掠判据，现判停只认车头正前方走廊，四周贴得很近不再停车。


def finite(values): return all(not(math.isnan(v) or math.isinf(v)) for v in values)


class BrakeLatch(object):
    def __init__(self): self.blocked=False; self.since=None; self.stamp=0

    def update(self,reason,now,stamp):
        if reason.startswith('BRAKE'):
            self.blocked=True; self.since=None; self.stamp=stamp
            return reason
        if not self.blocked: return reason
        if not reason.startswith('PASS') or stamp<=self.stamp:
            self.since=None
            return 'BRAKE_WAIT_CLEAR_SCAN'
        if self.since is None: self.since=now
        if now-self.since<.05: return 'BRAKE_STABILISING'
        self.blocked=False; self.since=None
        return reason


def observed_direction(observed,angle):
    if not observed: return False
    for delta in [-.15,0,.15]:
        index=int(((angle+delta+math.pi)%(2*math.pi))/(2*math.pi)*len(observed))%len(observed)
        if not observed[index]: return False
    return True


def bounded(command,speed,turn_speed):
    vx,vy,omega=command
    if not finite(command): raise ValueError('invalid velocity')
    # Both planners are configured for forward/reverse/yaw only.
    if abs(vy)>.003: raise ValueError('unexpected sideways command')
    vy=0.
    if vx>speed: vx=speed
    if vx<-min(.05,speed): vx=-min(.05,speed)
    omega=max(-turn_speed,min(turn_speed,omega))
    return vx,vy,omega


def separating_command(points,command,measured):
    """A stopped car inside the buffer may slowly increase actual clearance.

    Preserve the planner's requested curvature. Never choose an independent
    direction, move through a return, or permit an initially near gap to shrink.
    """
    if math.hypot(measured[0],measured[1])>.035 or abs(measured[2])>.21: return None
    if measured[0]*command[0]+measured[1]*command[1]<-1e-5 or measured[2]*command[2]<-1e-4: return None
    points=np.asarray(points,dtype=float).reshape((-1,2))
    if not len(points): return None
    vx,vy,w=command
    factor=1.
    if math.hypot(vx,vy)>.03: factor=min(factor,.03/math.hypot(vx,vy))
    if abs(w)>.20: factor=min(factor,.20/abs(w))
    vx,vy,w=vx*factor,vy*factor,w*factor
    # The emergency margin is not an inescapable fence. During separation,
    # retain actual body clearance and require improvement instead of approach.
    if swept_collision(points,vx,vy,w,.130,.119,.005,horizon=.8): return None
    mvx,mvy,mw=measured
    if swept_collision(points,mvx,mvy,mw,.130,.119,.005,horizon=.30): return None
    def gaps(cx,cy,a):
        x,y=points[:,0]-cx,points[:,1]-cy
        c,s=math.cos(a),math.sin(a)
        return np.hypot(np.maximum(np.abs(c*x+s*y)-.130,0),
                        np.maximum(np.abs(-s*x+c*y)-.119,0))
    initial=gaps(0,0,0); near=initial<=.10
    if not np.any(near): return None
    high=initial.copy()
    for t in np.linspace(0,.8,13):
        a=w*t
        if abs(w)<1e-6: cx,cy=vx*t,vy*t
        else:
            cx=(vx*math.sin(a)+vy*(math.cos(a)-1))/w
            cy=(vx*(1-math.cos(a))+vy*math.sin(a))/w
        distances=gaps(cx,cy,a)
        if np.any(distances[near]<high[near]-.0005): return None
        high=np.maximum(high,distances)
    if distances.min()<initial.min()+.002: return None
    return vx,vy,w


BODY_HALF_LENGTH=.130
BODY_HALF_WIDTH=.119
# 车头前缘 15 cm 内判停；侧面/后面不参与前进判停。
# 10 cm 在实车上余量不够：0.12 m/s 下从雷达发现到轮子真正停住还要走 3~4 cm，
# 停车后再被人从旁边塞进一把椅子，10 cm 就会贴上去。15 cm 留出这段制动距离。
FORWARD_GAP=.15
REAR_GAP=.05
LANE_MARGIN=.02


def forward_mask(points,gap=FORWARD_GAP):
    ahead,across=points[:,0],points[:,1]
    lane=np.abs(across)<=BODY_HALF_WIDTH+LANE_MARGIN
    return lane&(ahead>0.)&(ahead<=BODY_HALF_LENGTH+gap)


def forward_points(points,gap=FORWARD_GAP):
    points=np.asarray(points,dtype=float).reshape((-1,2))
    return points[forward_mask(points,gap)]


def forward_obstacle(points,gap=FORWARD_GAP):
    """车头正前方走廊内是否有障碍（从车头前缘往前 gap 米）。"""
    return bool(len(forward_points(points,gap)))


class FrontClearance(object):
    def __init__(self):
        self.count=0
        self.stamp=None

    def observe(self, scan_fresh, stamp, observed, blocked, blocked_sectors):
        front=observed[29:43]
        covered=(len(front)==14 and sum(front)>=10 and any(front[5:9]) and
                 all(any(observed[(index+offset)%72] for offset in (-1,0,1))
                     for index in blocked_sectors))
        if not scan_fresh:
            return False, False
        if blocked or not covered:
            self.count=0
        elif stamp!=self.stamp:
            continuous=self.stamp is not None and 0 < stamp-self.stamp <= .50
            self.count=self.count+1 if continuous else 1
        self.stamp=stamp
        return covered,self.count>=2


def rear_obstacle(points,gap=REAR_GAP):
    """车尾正后方走廊内是否有障碍（仅倒车时用）。"""
    points=np.asarray(points,dtype=float).reshape((-1,2))
    if not len(points):return False
    ahead,across=points[:,0],points[:,1]
    lane=np.abs(across)<=BODY_HALF_WIDTH+LANE_MARGIN
    return bool(np.any(lane&(ahead<0.)&(ahead>=-BODY_HALF_LENGTH-gap)))


def chicken_backoff_clear(points, observed, measured, scan_age,
                          speed=CHICKEN_BACKOFF_SPEED, separating=False):
    """Check observed rear space and the next braking footprint at low speed."""
    if not (len(observed) == 72 and all(observed[:10]) and all(observed[-10:])
            and 0 <= scan_age <= .50 and 0 < speed <= CHICKEN_BACKOFF_SPEED
            and -(CHICKEN_BACKOFF_SPEED+.02) <= measured[0] <= .008
            and abs(measured[1]) <= .03 and abs(measured[2]) <= .10
            and np.isfinite(points).all()):
        return False
    if separating:
        # The slow escape may move away from a return just outside the front
        # bumper. Check the measured motion against every point first.
        points = np.asarray(points, dtype=float).reshape((-1, 2))
        if swept_collision(points, measured[0], measured[1], measured[2],
                           BODY_HALF_LENGTH, BODY_HALF_WIDTH, .005, horizon=.50):
            return False
        points = points[points[:, 0] <= BODY_HALF_LENGTH+.005]
    return not swept_collision(points, -max(speed, -measured[0]), 0., 0.,
                               BODY_HALF_LENGTH, BODY_HALF_WIDTH, .025,
                               horizon=CHICKEN_BACKOFF_HORIZON)


def rear_lidar_observation(ranges, first_angle, step, minimum, maximum,
                           translation, rotation):
    """Measure the car's rear sector from the independent full lidar scan."""
    ranges = np.asarray(ranges, dtype=float)
    if len(ranges)*abs(step) < 5.5 or not finite(
            (first_angle, step, minimum, maximum)):
        raise ValueError('invalid full lidar scan')
    valid = np.isfinite(ranges) & (ranges > minimum) & (ranges < maximum)
    # 扇区覆盖按"有没有这束光"计算，而不是按"有没有有限回波"。激光在
    # 量程内没有物体时返回 inf，那是明确的"量程内无物"，不能据此永久
    # 拒绝倒车（旧逻辑让车在空旷处也报 CHICKEN_REAR_BLOCKED）。
    angles = first_angle+np.arange(len(ranges))*step
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    rays = rays.dot(np.asarray(rotation, dtype=float)[:2, :2].T)
    directions = np.arctan2(rays[:, 1], rays[:, 0])
    sectors = (((directions+math.pi) % (2*math.pi))*36/math.pi).astype(int) % 72
    rear = (sectors < 10) | (sectors >= 62)
    observed = np.bincount(sectors[rear], minlength=72)>0
    nearby = rear & valid & (ranges < .55)
    points = rays[nearby]*ranges[nearby, None]+np.asarray(translation)[:2]
    return observed.tolist(), points.tolist()


def emergency_command(points,command,measured,observed,age,speed=.10,turn_speed=.5,
                      depth_points=None,stop_gap=None):
    """Emergency braking.

    points: 雷达/地图记忆点。
    depth_points: 深度相机得到的低矮障碍（小鸡），stop_gap 启用时改用
                  "车头走廊距离阈值"判停，使停车距离可由参数控制。
    默认 stop_gap=None 时行为与历史版本完全一致（向后兼容）。

    判停方向：前进只看车头正前方 stop_gap（默认 15cm），倒车看正后方 5cm。侧面、后面
    即使贴得很近也不停车，原地转向也不会因侧向点被刹停。
    """
    if not np.isfinite(np.asarray(points,dtype=float)).all(): return (0.,0.,0.),'WAIT_DATA'
    if not finite(measured) or math.isnan(age) or math.isinf(age) or age<-.2 or age>.8:
        return (0.,0.,0.),'WAIT_DATA'
    try: cmd=bounded(command,speed,turn_speed)
    except ValueError: return (0.,0.,0.),'INVALID_COMMAND'
    blocked=False
    if max(abs(v) for v in cmd+tuple(measured))<.002:
        return cmd,'PASS_ZERO'
    # 雷达高障碍与导航器共用车头停车距离；侧面与后方不影响前进。
    radar_gap=FORWARD_GAP if stop_gap is None else max(.05,float(stop_gap))
    if max(cmd[0],measured[0])>.005 and forward_obstacle(points,radar_gap):
        blocked=True
    if min(cmd[0],measured[0])<-.005 and rear_obstacle(points):
        blocked=True
    # 低矮障碍（小鸡）近距判停：只看车头走廊内的深度点距离。
    chicken=False
    if stop_gap is not None and depth_points is not None:
        dp=np.asarray(depth_points,dtype=float).reshape((-1,2))
        if len(dp) and np.isfinite(dp).all():
            ahead=dp[:,0]; across=dp[:,1]
            corridor=(np.abs(across)<=.119+.02)&(ahead>0)
            near=corridor&(ahead<=.130+float(stop_gap))
            if np.any(near):
                chicken=True; blocked=True
    if blocked:
        # 小鸡近距停车直接停住，不做缓慢脱离，避免追着会动的鸡挪动。
        if chicken: return (0.,0.,0.),'BRAKE_CHICKEN'
        separation=separating_command(points,cmd,measured)
        if separation is not None: return separation,'PASS_SEPARATING'
        return (0.,0.,0.),'BRAKE_OBSTACLE'
    return cmd,'PASS'


def recovery_command(points,measured,observed,age,speed=.10):
    """Exclusive short straight backoff, only after the navigation goal cancels.

    A new goal alone cannot escape a planner whose padded footprint already
    touches a wall. Check real body clearance over the retreat instead.
    """
    if not finite(measured) or math.isnan(age) or math.isinf(age) or not -.2<=age<=.8:
        return (0.,0.,0.),'WAIT_RECOVERY_DATA'
    if math.hypot(measured[0],measured[1])>.035 or abs(measured[2])>.08:
        return (0.,0.,0.),'WAIT_RECOVERY_BRAKING'
    points=np.asarray(points,dtype=float).reshape((-1,2))
    if not np.isfinite(points).all(): return (0.,0.,0.),'WAIT_RECOVERY_DATA'
    if not len(points): return (0.,0.,0.),'WAIT_RECOVERY_NO_NEAR_OBSTACLE'
    def gaps(cx):
        return np.hypot(np.maximum(np.abs(points[:,0]-cx)-.130,0),
                        np.maximum(np.abs(points[:,1])-.119,0))
    initial=gaps(0); nearest=int(np.argmin(initial))
    if initial.min()>.12: return (0.,0.,0.),'WAIT_RECOVERY_NO_NEAR_OBSTACLE'
    # Prefer leaving the nearest front/rear obstacle; side-only corridors
    # default to retracing the incoming direction, never turning in place.
    sign=1 if points[nearest,0]<-.135 else -1
    for direction in [sign,-sign]:
        vx=direction*min(.03,speed)
        if measured[0]*vx<-1e-5: continue
        if abs(measured[1])>.012: continue
        if swept_collision(points,vx,0,0,.130,.119,.005,horizon=2.): continue
        if swept_collision(points,measured[0],measured[1],measured[2],.130,.119,.005,horizon=.3): continue
        # Sliding along parallel walls may keep the same minimum gap. It must
        # never reduce that gap, including around the initial body corners.
        if any(gaps(vx*t).min()<initial.min()-.0005 for t in np.linspace(0,2.,21)): continue
        return (vx,0.,0.),'PASS_RECOVERY_FORWARD' if vx>0 else 'PASS_RECOVERY_REVERSE'
    return (0.,0.,0.),'WAIT_RECOVERY_NO_SAFE_DIRECTION'


def cloud_xyz(msg,stride=4):
    """Read only sampled organised-cloud pixels, respecting row padding/endian."""
    fields={f.name:f for f in msg.fields}
    if msg.height<=0 or msg.width<=0: return np.empty((0,3))
    endian='>' if msg.is_bigendian else '<'
    for name in ('x','y','z'):
        if name not in fields or fields[name].datatype!=7 or fields[name].offset+4>msg.point_step:
            raise ValueError('PointCloud2 requires float32 x,y,z fields')
    if msg.row_step<msg.width*msg.point_step or len(msg.data)<msg.height*msg.row_step:
        raise ValueError('Truncated or invalid PointCloud2')
    dtype=np.dtype(dict(names=['x','y','z'],formats=[endian+'f4']*3,
                        offsets=[fields[n].offset for n in ('x','y','z')],itemsize=msg.point_step))
    view=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
    sampled=view[::stride,::stride]
    return np.column_stack([sampled[n].ravel() for n in ('x','y','z')]).astype(float)
