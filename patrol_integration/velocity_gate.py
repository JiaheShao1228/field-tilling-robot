#!/usr/bin/python
# -*- coding: utf-8 -*-
from __future__ import division
import json
import math
import threading
import time
import numpy as np
import rospy
import tf
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped,PolygonStamped,Point32
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import String,Header
from std_srvs.srv import Empty
from gate_core import emergency_command,recovery_command,cloud_xyz,finite,BrakeLatch
from gate_core import (CHICKEN_BACKOFF_HORIZON, CHICKEN_BACKOFF_SPEED,
                       CHICKEN_BACKOFF_INTERMEDIATE, CHICKEN_CREEP_SPEED,
                       CHICKEN_CLEARANCE_BACKOFF_LEASE, CHICKEN_WAIT,
                       LIDAR_BACKOFF_LIMIT, LIDAR_BACKOFF_SPEED, LIDAR_DETOUR_WAIT,
                       BackoffBudget,
                       FrontClearance, chicken_backoff_clear,
                       forward_mask, forward_obstacle, forward_points,
                       monotonic_time, rear_lidar_observation)
from depth_core import CrossingGovernor
from chicken_vision_core import RETREAT_MISS_GRACE, vision_brake_reason
from map_guard import KnownMap,HazardMemory,checked_command
from localisation_core import (ScanMapMatcher, MatchStability, MotionLocalisation,
                               map_to_odom, transform_pose)
from localisation_check import range_fit


class UnverifiedMapPose(ValueError):
    pass

clock=monotonic_time


class DepthMemory(object):
    """Short-lived odom-frame memory of depth-only obstacles.

    Keeps a low obstacle in the planner while the camera looks away during
    a detour, independent of speed. A point is kept while the car stays
    inside camera range and cleared as soon as the camera should have seen
    it and did not: inside the expected FOV with no fresh point nearby
    means the object is gone. Points beyond camera range are dropped.
    """
    def __init__(self,cell=.05,max_points=600,keep_radius=2.5):
        self.cell=cell;self.max_points=max_points;self.keep_radius=keep_radius
        self.points=np.empty((0,2));self.at=0.
    def update(self,points_odom,pose_odom,now):
        fresh=np.asarray(points_odom,dtype=float).reshape((-1,2))
        combined=np.vstack([self.points,fresh]) if len(self.points) else fresh
        if len(combined):
            keys=np.floor(combined/self.cell).astype(np.int64)
            _,idx=np.unique(keys,axis=0,return_index=True)
            combined=combined[idx]
        pose=np.asarray(pose_odom,dtype=float)
        yaw=pose[2] if len(pose)>2 else 0.
        c,s=math.cos(yaw),math.sin(yaw)
        rel=combined-pose[:2]
        along=rel[:,0]*c+rel[:,1]*s
        across=np.abs(-rel[:,0]*s+rel[:,1]*c)
        rng=np.hypot(rel[:,0],rel[:,1])
        # Expected visible: 0.70..2.5m inside the camera half-FOV (~32deg).
        # There with no fresh point nearby -> the object is gone: clear it.
        seen=(rng>=.70)&(rng<=self.keep_radius)&(along>0.)&(across<=.62*along)
        keep=(rng<=self.keep_radius)&(~seen)
        self.points=combined[keep][-self.max_points:]
        self.at=now
    def body(self,position,yaw,now):
        if not len(self.points) or now-self.at>1.0:return np.empty((0,2))
        c,s=math.cos(yaw),math.sin(yaw)
        return (self.points-np.asarray(position)[:2]).dot(np.array([[c,-s],[s,c]]))


class Gate(object):
    def __init__(self):
        self.lock=threading.RLock(); self.listener=tf.TransformListener()
        self.speed=float(rospy.get_param('~speed',.10)); self.turn=float(rospy.get_param('~turn_speed',.5))
        self.normal_speed=min(self.speed,float(rospy.get_param('~normal_speed',self.speed)))
        # 深度低矮障碍(小鸡)停车距离：车头前缘到此距离即停。None 表示保持历史行为。
        self.stop_gap=rospy.get_param('~stop_gap',None)
        if self.stop_gap is not None: self.stop_gap=max(0.05,float(self.stop_gap))
        self.depth=bool(rospy.get_param('~use_depth',False))
        self.command=(0.,0.,0.); self.measured=(0.,0.,0.)
        self.command_at=self.enabled_at=self.odom_at=self.scan_at=self.depth_at=0
        self.raw_odom_at=0
        self.enabled=False; self.points=[]; self.depth_points=[]; self.observed=[]
        self.recovery=False; self.recovery_at=0
        self.scan_stamp=self.depth_stamp=rospy.Time(0)
        self.last_reason=None
        self.latch=BrakeLatch()
        self.depth_state_required=bool(rospy.get_param('~depth_state_required',False))
        self.depth_state={}; self.depth_state_at=0.; self.crossing=CrossingGovernor()
        self.use_chicken_vision=bool(rospy.get_param('~use_chicken_vision',False))
        self.chicken_status='STALE'; self.chicken_at=None; self.chicken_seconds=0.
        self.chicken_retreat_clear=False
        self.chicken_recent_until=0.
        self.chicken_backoff_at=None
        self.chicken_backoff_budget=BackoffBudget()
        self.chicken_backoff_report_until=0.
        self.chicken_clearance_since=None
        self.rear_scan=None
        self.lidar_brake_at=None; self.front_clearance=FrontClearance()
        self.lidar_brake_rearmed=False
        self.lidar_brake_points=[]
        self.lidar_brake_sectors=set()
        self.lidar_retreat_event=None
        self.lidar_retreat_budget=BackoffBudget(LIDAR_BACKOFF_LIMIT)
        self.depth_memory=DepthMemory(); self.depth_failed_since=0.
        self.map_enabled=bool(rospy.get_param('~use_known_map',True))
        self.known_map=None;self.local_cov=None;self.hazards=HazardMemory();self.scan_world=np.empty((0,2))
        self.alignment_world=np.empty((0,2));self.matcher=None;self.match_stability=MatchStability()
        self.initial_seed=None;self.initial_seed_odom=None;self.fit_quality={};self.fit_stamp=None;self.localisation_mode='WAIT'
        self.map_fingerprint=None;self.last_context_obj=None;self.last_context_at=0.
        self.verify_motion_pose = rospy.get_param('~verify_motion_pose', False)
        self.motion_localisation = MotionLocalisation()
        self.alignment_scan = None
        self.next_alignment_at = 0.
        self.route_required=bool(rospy.get_param('~require_actuator_watchdog',True))
        self.actuator_ready=False;self.actuator_at=0.
        self.pub=rospy.Publisher('/car_patrol/gated_cmd_vel',Twist,queue_size=1)
        self.memory_pub=rospy.Publisher('/car_patrol/remembered_obstacles',PointCloud2,queue_size=1)
        self.context_pub=rospy.Publisher('/car_patrol/safety_context',String,queue_size=1)
        self.footprint_pub=rospy.Publisher('/car_patrol/footprint',PolygonStamped,queue_size=1)
        self.last_context=0.
        self.localisation_update=rospy.ServiceProxy('/request_nomotion_update',Empty)
        self.status=rospy.Publisher('/car_patrol/gate',String,queue_size=1,latch=True)
        rospy.Subscriber('/car_patrol/nav_cmd_vel',Twist,self.on_command,queue_size=1)
        rospy.Subscriber('/car_patrol/motion_mode',String,self.on_mode,queue_size=1)
        rospy.Subscriber('/tarkbot_odom_raw',Odometry,self.on_odom,queue_size=1)
        # 底盘用 use_pose_ekf:=false 启动时，驱动只发 /odom，/tarkbot_odom_raw
        # 根本没有发布者（实测 rostopic info 里 Publishers: None）。原本只订阅
        # raw 会让 odom_at 永远不刷新 → healthy=False → WAIT_SENSOR_DATA →
        # 车一动不动。所以两路都订阅：raw 活着时（旧配置）仍以 raw 为准。
        rospy.Subscriber('/odom',Odometry,self.on_odom_fallback,queue_size=1)
        rospy.Subscriber('/scan',LaserScan,self.on_scan,queue_size=1)
        if self.map_enabled:
            rospy.Subscriber('/map',OccupancyGrid,self.on_map,queue_size=1)
            rospy.Subscriber('/amcl_pose',PoseWithCovarianceStamped,self.on_localisation,queue_size=1)
            rospy.Subscriber('/initialpose',PoseWithCovarianceStamped,self.on_initialpose,queue_size=1)
        if self.route_required:
            rospy.Subscriber('/car_patrol/actuator_state',String,self.on_actuator,queue_size=1)
        if self.depth:
            rospy.Subscriber(rospy.get_param('~depth_topic'),PointCloud2,self.on_depth,queue_size=1,buff_size=2**24)
        if self.depth_state_required:
            rospy.Subscriber('/car_patrol/depth_state',String,self.on_depth_state,queue_size=1)
        if self.use_chicken_vision:
            rospy.Subscriber('/car_dashboard/chicken_vision_status',String,self.on_chicken,queue_size=1)
        rospy.Subscriber('/tarkbot_scan_full',LaserScan,self.on_rear_scan,queue_size=1)
        rospy.on_shutdown(self.shutdown)
        self.timer=rospy.Timer(rospy.Duration(.05),self.tick)
        self.localisation_timer=rospy.Timer(rospy.Duration(1.),self.refresh_localisation)

    def on_command(self,msg):
        with self.lock: self.command=(msg.linear.x,msg.linear.y,msg.angular.z); self.command_at=clock()

    def on_actuator(self,msg):
        try:
            state=json.loads(msg.data)
            with self.lock:self.actuator_ready=bool(state.get('route_ready',False));self.actuator_at=clock()
        except (ValueError,TypeError):pass

    def on_map(self,msg):
        if msg.header.frame_id.lstrip('/')!='map':return
        import hashlib
        q=msg.info.origin.orientation;p=msg.info.origin.position
        yaw=tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]
        fingerprint=hashlib.sha256(np.asarray(msg.data,dtype=np.int8).tobytes()).hexdigest()
        with self.lock:
            if fingerprint==self.map_fingerprint:return
            self.map_fingerprint=fingerprint
            model=KnownMap(np.asarray(msg.data).reshape(msg.info.height,msg.info.width),msg.info.resolution,(p.x,p.y,yaw))
            self.known_map=model;self.matcher=ScanMapMatcher(model);self.match_stability.reset();self.fit_stamp=None
            self.motion_localisation.reset()
            self.last_context_obj=None

    def on_initialpose(self,msg):
        seed=None;seed_odom=None
        if msg.header.frame_id.lstrip('/')=='map':
            p=msg.pose.pose.position;q=msg.pose.pose.orientation
            yaw=tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]
            if np.isfinite([p.x,p.y,yaw]).all():seed=(p.x,p.y,yaw)
            if seed is not None:
                try:
                    op,oq=self.listener.lookupTransform('odom','base_footprint',rospy.Time(0))
                    oyaw=tf.transformations.euler_from_quaternion(oq)[2]
                    seed_odom=(op[0],op[1],oyaw)
                except Exception:pass
        with self.lock:
            self.local_cov=None;self.initial_seed=seed;self.initial_seed_odom=seed_odom
            self.match_stability.reset();self.fit_stamp=None;self.localisation_mode='WAIT'
            self.motion_localisation.reset()
            self.last_context_obj=None

    def refresh_localisation(self,_):
        # AMCL normally updates after motion. While confidence is insufficient
        # the gate stops the car, so request a sensor-only update to avoid a
        # stationary startup deadlock. Never fabricate covariance or move here.
        with self.lock:
            # 位姿新鲜度的常规刷新由 bridge.localization_loop 负责；这里
            # 只在完全没收到 /amcl_pose（刚发 initialpose）时兜底。两边同时
            # 高频请求会让 AMCL 反复做 no-motion 重采样，协方差被压到 0。
            bad=self.local_cov is None
            stationary=(0<=clock()-self.odom_at<=.55 and math.hypot(self.measured[0],self.measured[1])<.008 and abs(self.measured[2])<.04)
            needed=self.map_enabled and self.known_map is not None and bad and stationary
        if not needed:return
        try:
            rospy.wait_for_service('/request_nomotion_update',timeout=.1)
            self.localisation_update()
        except Exception as exc:rospy.logwarn_throttle(5,'Waiting for AMCL stationary update service: %s',exc)

    def on_localisation(self,msg):
        if msg.header.frame_id.lstrip('/')!='map':return
        cov=np.asarray(msg.pose.covariance).reshape(6,6)
        try:
            xy=(cov[:2,:2]+cov[:2,:2].T)/2
            vals=np.linalg.eigvalsh(xy)
            # AMCL 在车完全静止、反复做 no-motion 更新后，粒子云会收敛到
            # 极小方差；浮点误差会让 cov[5,5] 变成 -1e-13 这种微负值。
            # 之前这里用 cov[5,5]<0 严格判非法，会把"已经收敛"误判成
            # "没有有效 /amcl_pose"，门控永远等定位，车一步都不走。
            # 和 xy 一样给 1e-8 容差，并把负噪声钳到 0。
            if not np.isfinite(cov).all() or min(vals)<-1e-8 or cov[5,5]<-1e-8:
                raise ValueError('invalid covariance')
            value=(math.sqrt(max(0.,max(vals))),math.sqrt(max(0.,cov[5,5])))
        except Exception:value=None
        with self.lock:self.local_cov=value

    def map_context(self):
        self.localisation_mode='WAIT'
        if self.known_map is None:raise ValueError('map not received')
        if self.local_cov is None:raise ValueError('waiting for valid /amcl_pose after initial pose')
        # Fixed-map traversal: trust the AMCL pose directly. Inflate map
        # clearance with the real covariance and slow down when uncertain.
        # The live lidar swept check and the map footprint check still stop
        # actual wall contact, so a single ambiguous scan no longer halts.
        # 协方差分级在拿到位姿之后统一处理（见下面的 AMCL_LOW_LASER_ONLY 分支）。
        stamp=self.listener.getLatestCommonTime('map','base_footprint')
        # AMCL 只在运动或收到 no-motion 请求时发布 map->odom TF。车停着时
        # bridge 约 0.8 s 请求一次，TF 年龄最大接近 1.1 s；车一动，AMCL 每
        # 3 cm 就会更新（update_min_d=0.03），所以这里放到 1.5 s：
        # 既不会把正常静止等待误判成 stale，也不会接受真的失联的 TF。
        if not -.15<=(rospy.Time.now()-stamp).to_sec()<=1.5:raise ValueError('localisation TF stale')
        p,q=self.listener.lookupTransform('map','base_footprint',stamp)
        pose=(p[0],p[1],tf.transformations.euler_from_quaternion(q)[2])
        op,oq=self.listener.lookupTransform('odom','base_footprint',stamp)
        yaw=tf.transformations.euler_from_quaternion(oq)[2];c,s=math.cos(yaw),math.sin(yaw)
        if getattr(self,'verify_motion_pose',False):
            self.check_motion_alignment(pose, (op[0],op[1],yaw), clock())
        if self.initial_seed is not None and self.initial_seed_odom is None:
            self.initial_seed_odom=(op[0],op[1],yaw)
        matrix=np.array([[c,-s],[s,c]])
        current=(self.scan_world-np.asarray(op)[:2]).dot(matrix)
        memory=self.hazards.body_points(op,yaw)
        live_points=current.tolist()
        retained_points=memory.tolist()
        # 协方差分级（2026-11-25 改）：
        #   0.60/0.50 以内：正常，按地图窄带保护；
        #   超过 0.60：地图先验不可信，但位姿大方向还在 → 不停车，只把 map
        #              置空（门控只用雷达 15 cm 前向判停）并限速继续走；
        #   超过 2.0/1.5：位姿已经彻底崩坏，才真正停车。
        # 以前 >0.90 就直接 raise → 门控 healthy=False → 整车停下等 AMCL 收敛。
        # 可 AMCL 只有动起来才能靠新激光收敛，停着等反而更慢；用户也明确要求
        # "在行进中校准、不要为了校准停车"。降到最低速前进即可自我修正，而
        # 贴墙/贴障碍仍由雷达扫掠判据兜底，不会因为放开协方差就撞上去。
        if self.local_cov[0]>.60 or self.local_cov[1]>.50:
            if self.local_cov[0]>2.0 or self.local_cov[1]>1.5:
                raise ValueError('AMCL uncertainty too large for fixed-map traversal')
            self.localisation_mode=('AMCL_MOVING_RECOVERY'
                if self.local_cov[0]>.90 or self.local_cov[1]>.75
                else 'AMCL_LOW_LASER_ONLY')
            return dict(map=None,pose=pose,margin=.06,
                speed_limit=min(self.speed,.04 if self.localisation_mode=='AMCL_MOVING_RECOVERY' else .05),
                observed=self.observed,points=live_points+retained_points,
                live_point_count=len(live_points))
        # stop_gap 模式（停车等待小鸡）下不注入深度记忆点：车停下时相机
        # 一直看着前方，不需要短时记忆；否则小鸡走后记忆点会变成"影子"
        # 障碍，车重新起步时又被自己记住的点刹停。雷达记忆(hazards)保留。
        depth_mem=(self.depth_memory.body(op,yaw,clock())
                   if self.stop_gap is None else np.empty((0,2)))
        # 地图足迹保持原来的协方差自适应膨胀(2.5~6cm)：它比雷达更早停(格子
        # 量化+膨胀)，抬到 4cm 会让贴墙起点的车一开始就被判"地图障碍"卡住。
        # 地图窄带只查 5cm（见 map_guard.corridor_free），车头正前方 15cm
        # 的主判据由雷达 gate_core.forward_obstacle 负责。
        estimated_margin=min(.025+self.local_cov[0]+.177*self.local_cov[1],.06)
        if self.local_cov[0]>.20 or self.local_cov[1]>.35:
            self.localisation_mode='AMCL_LOW';speed_limit=min(self.speed,.05)
        else:
            self.localisation_mode='AMCL';speed_limit=self.speed
        return dict(map=self.known_map,pose=pose,margin=estimated_margin,speed_limit=speed_limit,observed=self.observed,
            points=live_points+retained_points+depth_mem.tolist(),
            live_point_count=len(live_points))

    def check_motion_alignment(self, pose, odom, now):
        scan = self.alignment_scan
        if scan is None or not -.15 <= (rospy.Time.now()-scan[0].header.stamp).to_sec() <= .8:
            raise UnverifiedMapPose('ALIGNMENT_CHECKING')
        message, laser_odom = scan
        stamp = message.header.stamp.to_sec()
        fit = None
        if now >= self.next_alignment_at and stamp != self.motion_localisation.last_scan:
            laser_pose = transform_pose(map_to_odom(pose, odom), laser_odom)
            fit = range_fit(self.known_map, message.ranges, message.angle_min,
                            message.angle_increment, laser_pose, stride=3,
                            min_beams=80, step=.04)
            self.fit_quality = fit or {}
            self.next_alignment_at = now + .28
        else:
            stamp = self.motion_localisation.last_scan
        stationary = (math.hypot(*self.measured[:2]) < .02 and
                      abs(self.measured[2]) < .06 and
                      self.local_cov[0] <= .20 and self.local_cov[1] <= .35)
        if not self.motion_localisation.update(pose, odom, stamp, now, fit, stationary):
            raise UnverifiedMapPose(self.motion_localisation.reason)

    def on_depth_state(self,msg):
        try:
            value=json.loads(msg.data)
            with self.lock: self.depth_state=value; self.depth_state_at=clock()
        except (ValueError,TypeError): pass

    def on_chicken(self,msg):
        recent_for=0.
        try:
            data=json.loads(msg.data)
            status=data['state']
            seconds=float(data.get('blocked_seconds',data.get('visible_seconds',0.)))
            retreat_clear=data.get('retreat_clear') is True
            if not finite((seconds,)) or seconds < 0:
                return
            stamp=data.get('last_detection_stamp')
            if stamp is not None:
                age=(rospy.Time.now()-rospy.Time.from_sec(float(stamp))).to_sec()
                if 0 <= age < RETREAT_MISS_GRACE:
                    recent_for=RETREAT_MISS_GRACE-age
        except (ValueError, TypeError, KeyError, OverflowError):
            status, seconds, retreat_clear=msg.data, 0., False
        with self.lock:
            newly_blocked=(status=='CHICKEN' and self.chicken_status!='CHICKEN')
            reversing=self.chicken_backoff_budget.speed > 0.
            hold_reverse=(status=='CLEARING' and recent_for > 0. and
                          not retreat_clear)
            stop_backoff=reversing and status!='CHICKEN' and not hold_reverse
            self.chicken_status=status; self.chicken_seconds=seconds
            self.chicken_retreat_clear=retreat_clear
            self.chicken_at=clock()
            self.chicken_recent_until=self.chicken_at+recent_for
            if (newly_blocked and not reversing) or stop_backoff:
                self.chicken_backoff_budget.record_output(self.chicken_at,0.)
                self.pub.publish(Twist())

    def observe_lidar_front(self, scan_fresh):
        close=forward_points(self.points, self.stop_gap or .15)
        observed,clear=self.front_clearance.observe(
            scan_fresh,self.scan_stamp.to_sec(),self.observed,close.size>0,
            self.lidar_brake_sectors)
        if clear:
            self.lidar_brake_at=None
            self.lidar_brake_points=[]
            self.lidar_brake_sectors.clear()
        return close, observed, clear

    def record_lidar_brake(self, close, now, context):
        x,y,yaw=context['pose']
        c,s=math.cos(yaw),math.sin(yaw)
        self.lidar_brake_points=(close.dot([[c,s],[-s,c]])+[x,y]).tolist()
        self.lidar_brake_sectors=set(int((math.atan2(py,px)+math.pi)*36/math.pi)%72
                                     for px,py in close)
        self.lidar_brake_at=now
        self.lidar_brake_rearmed=False

    def chicken_backoff(self, command, points, context, map_reason, now, scan_age):
        if (self.chicken_seconds < CHICKEN_WAIT and self.chicken_backoff_at is None):
            return 0.
        if self.chicken_backoff_budget.exhausted_at(now):
            return 0.
        reverse=self.checked_backoff(command,points,context,map_reason,now,scan_age)
        if reverse and self.chicken_backoff_at is None:
            self.chicken_backoff_at=now
            rospy.loginfo('Chicken backoff released at %.2f m/s after %.2fs of camera obstruction',
                          -reverse,self.chicken_seconds)
        return reverse

    def lidar_retreat_evidence(self, now, scan_fresh, context, map_reason):
        if not (self.enabled and not self.recovery and scan_fresh and
                context and map_reason=='READY' and context.get('map') is not None):
            return None
        gap=self.stop_gap or .15
        if self.lidar_retreat_event is None:
            since, marks=self.lidar_brake_at,self.lidar_brake_points
            if (since is None or not marks or now-since < LIDAR_DETOUR_WAIT or
                    context['map'].corridor_kind(context['pose'],1.,gap)
                    is not None):
                return None
            reach=.130+gap
        else:
            since, marks=self.lidar_retreat_event
            reach=.55
        # Match current returns, including beyond the braking corridor while
        # retreating. Obstacle memory alone cannot keep reverse enabled.
        body=np.asarray(context['points'][:context['live_point_count']],dtype=float).reshape((-1,2))
        body=body[(body[:,0]>0.) & (body[:,0]<=reach) &
                  (np.abs(body[:,1])<=.119+.04)]
        if not body.size:
            return None
        x,y,yaw=context['pose']
        c,s=math.cos(yaw),math.sin(yaw)
        live=body.dot([[c,s],[-s,c]])+[x,y]
        delta=live[:,None,:]-np.asarray(marks)[None,:,:]
        if not np.any(np.sum(delta*delta,axis=2)<=.09**2):
            return None
        return since, marks

    def checked_backoff(self, command, points, context, map_reason, now, scan_age):
        vx, vy, turn=command
        if not (-CHICKEN_BACKOFF_SPEED <= vx < -.001 and vy == turn == 0.):
            return 0.
        observed=self.observed
        if self.rear_scan is not None:
            stamp, received, rear_observed, rear_points=self.rear_scan
            rear_age=(rospy.Time.now()-stamp).to_sec()
            if 0 <= now-received <= .50 and 0 <= rear_age <= .50:
                observed=rear_observed
                points=points+rear_points
                scan_age=rear_age
        if map_reason != 'READY' or not context or context.get('map') is None:
            return 0.
        known_map=context['map']
        x,y,yaw=context['pose']
        options = [(-vx, False)]
        if -vx > CHICKEN_BACKOFF_INTERMEDIATE:
            options.append((CHICKEN_BACKOFF_INTERMEDIATE, False))
        options.append((min(-vx, CHICKEN_CREEP_SPEED), True))
        for speed, separating in options:
            if not chicken_backoff_clear(points,observed,self.measured,scan_age,
                                         speed,separating):
                continue
            lookahead=max(speed,-self.measured[0])*CHICKEN_BACKOFF_HORIZON
            rear_pose=(x-lookahead*math.cos(yaw),y-lookahead*math.sin(yaw),yaw)
            if (known_map.motion_free(context['pose'],(-speed,0.,0.),
                                      self.measured,scan_age,context['margin'])
                    and known_map.footprint_free(rear_pose,context['margin'])):
                return -speed
        return 0.

    def finish_chicken_backoff(self, now):
        self.chicken_backoff_report_until=now+.5
        self.chicken_backoff_at=None
        self.chicken_clearance_since=None
        self.chicken_backoff_budget.reset()

    def on_mode(self,msg):
        if msg.data not in ('STOP','NAV','BACKOFF'): return
        with self.lock:
            self.enabled=msg.data!='STOP'; self.recovery=msg.data=='BACKOFF'
            self.enabled_at=self.recovery_at=clock()

    def on_odom(self,msg):
        self.raw_odom_at=clock()
        self.apply_odom(msg)

    def on_odom_fallback(self,msg):
        # /odom 是驱动的轮式里程计（EKF 关闭后 twist 由驱动直接填）。
        # raw 还在发时不用它，避免两路交替覆盖 measured。
        if clock()-self.raw_odom_at<=.5:return
        self.apply_odom(msg)

    def apply_odom(self,msg):
        values=(msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z)
        if finite(values):
            with self.lock: self.measured=values; self.odom_at=clock()

    def matrix(self,frame,stamp):
        age=(rospy.Time.now()-stamp).to_sec()
        if stamp.to_sec()<=0 or not -.2<=age<=.8: raise ValueError('sensor timestamp stale')
        # Compensate source-time observations to the latest body through odom.
        self.listener.waitForTransformFull('base_footprint',rospy.Time(0),frame,stamp,'odom',rospy.Duration(.2))
        p,q=self.listener.lookupTransformFull('base_footprint',rospy.Time(0),frame,stamp,'odom')
        return np.asarray(p),tf.transformations.quaternion_matrix(q)[:3,:3]

    def on_rear_scan(self,msg):
        if msg._connection_header.get('callerid') != '/rplidarNode':
            return
        try:
            received=clock()
            age=(rospy.Time.now()-msg.header.stamp).to_sec()
            if not 0 <= age <= .50:
                return
            p,rotation=self.matrix(msg.header.frame_id,msg.header.stamp)
            observed,points=rear_lidar_observation(
                msg.ranges,msg.angle_min,msg.angle_increment,
                msg.range_min,msg.range_max,p,rotation)
            with self.lock:
                if self.rear_scan is None or msg.header.stamp > self.rear_scan[0]:
                    self.rear_scan=(msg.header.stamp,received,observed,points)
        except Exception as exc:
            rospy.logwarn_throttle(3,'Rear lidar observation rejected: %s',exc)

    def brake_for_live_scan(self, points, stamp):
        with self.lock:
            age=(rospy.Time.now()-stamp).to_sec()
            if (not self.enabled or self.recovery or not 0 <= age <= .45 or
                    stamp <= self.scan_stamp or
                    max(self.command[0],self.measured[0]) <= .005 or
                    not forward_obstacle(points,self.stop_gap or .15)):
                return
            # Stop on current lidar returns before updating the map, obstacle
            # memory or waiting for the next gate tick. Keep the latch closed
            # until a later scan confirms clearance.
            self.latch.update('BRAKE_OBSTACLE',clock(),stamp.to_sec())
            self.pub.publish(Twist())

    def limit_scan_cruise(self, command, points, scan_fresh, lidar_observed,
                          context, map_reason):
        if command[0] <= self.normal_speed:
            return command
        if (scan_fresh and lidar_observed and map_reason=='READY' and context and
                context.get('map') is not None and not forward_obstacle(points,.30) and
                context['map'].corridor_free(context['pose'],gap=.30)):
            return command
        return self.normal_speed,command[1],command[2]

    def on_scan(self,msg):
        try:
            p,rotation=self.matrix(msg.header.frame_id,msg.header.stamp)
            if len(msg.ranges)*abs(msg.angle_increment)<5.5: raise ValueError('360 degree scan required')
            observed=[False]*72; points=[]; source_points=[]; alignment_points=[]; count=0
            for i,r in enumerate(msg.ranges):
                # No return is unknown, not positive evidence of free travel.
                # In particular a near wall disappearing into +Inf must not
                # authorise continued reverse/forward motion.
                if math.isnan(r) or math.isinf(r) or r<=msg.range_min or r>=msg.range_max: continue
                a=msg.angle_min+i*msg.angle_increment
                ray=np.dot(rotation,[math.cos(a),math.sin(a),0])
                observed[int(((math.atan2(ray[1],ray[0])+math.pi)%(2*math.pi))/(2*math.pi)*72)%72]=True
                count+=1
                if .35<r<8.:alignment_points.append((r*math.cos(a),r*math.sin(a),0.))
                if r>2.5: continue
                xyz=ray*r+p; points.append((xyz[0],xyz[1]))
                source_points.append((r*math.cos(a),r*math.sin(a),0.))
            if count<20: raise ValueError('too few laser returns')
            self.brake_for_live_scan(points,msg.header.stamp)
            if getattr(self,'map_enabled',False):
                op,oq=self.listener.lookupTransform('odom',msg.header.frame_id,msg.header.stamp)
                wr=tf.transformations.quaternion_matrix(oq)[:3,:3]
                world=np.dot(np.asarray(source_points).reshape((-1,3)),wr.T)+np.asarray(op)
                stride=max(1,int(math.ceil(len(alignment_points)/720.)))
                fit_world=np.dot(np.asarray(alignment_points[::stride]).reshape((-1,3)),wr.T)+np.asarray(op)
                with self.lock:
                    self.scan_world=world[:,:2]
                    self.alignment_world=fit_world[:,:2]
                    if getattr(self,'verify_motion_pose',False):
                        self.alignment_scan = (msg, (op[0],op[1],math.atan2(wr[1,0],wr[0,0])))
                    self.hazards.update(world[:,:2],op,math.atan2(wr[1,0],wr[0,0]),msg.ranges,
                        msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,
                        scan_stamp=msg.header.stamp.to_sec())
                    remembered=self.hazards.points.copy()
                # Mark-only cloud still needs the real moving sensor origin:
                # publishing in odom would clip range about the odom origin.
                bp,bq=self.listener.lookupTransform('odom','base_footprint',msg.header.stamp)
                byaw=tf.transformations.euler_from_quaternion(bq)[2];bc,bs=math.cos(byaw),math.sin(byaw)
                local=(remembered-np.asarray(bp)[:2]).dot(np.array([[bc,-bs],[bs,bc]]))
                header=Header();header.frame_id='base_footprint';header.stamp=msg.header.stamp
                xyz=np.column_stack([local,np.full(len(local),.10)])
                self.memory_pub.publish(point_cloud2.create_cloud_xyz32(header,xyz.tolist()))
            with self.lock:
                self.points,self.observed,self.scan_stamp,self.scan_at=points,observed,msg.header.stamp,clock()
        except Exception as exc:
            rospy.logwarn_throttle(3,'Laser observation rejected: %s',exc)

    def on_depth(self,msg):
        try:
            p,rotation=self.matrix(msg.header.frame_id,msg.header.stamp)
            xyz=cloud_xyz(msg)
            xyz=xyz[np.isfinite(xyz).all(axis=1)]
            if len(xyz)<10:
                # Camera alive but the scene is inside the 0.6m minimum-range
                # blind zone (wall / obstacle right in front): not a sensor
                # failure. Record a healthy empty observation so the freshness
                # gate stays green; the near field is owned by lidar + map
                # guard. A truly dead stream stops publishing messages and
                # still trips freshness -> grace window -> lidar-only degrade.
                with self.lock:
                    self.depth_points=[]; self.depth_stamp=msg.header.stamp; self.depth_at=clock()
                rospy.logwarn_throttle(10,'Depth scene within blind zone; lidar owns near-field')
                return
            body=np.dot(xyz,rotation.T)+p
            mask=(body[:,2]>.05)&(body[:,2]<.65)&(np.hypot(body[:,0],body[:,1])<2.5)
            body=body[mask,:2]
            if len(body):
                keys=np.floor(body/.025).astype(np.int32)
                _,indexes=np.unique(keys[:,0]*100000+keys[:,1],return_index=True)
                body=body[indexes]
            mem_odom=None;mem_pose=None
            try:
                dop,dq=self.listener.lookupTransform('odom','base_footprint',msg.header.stamp)
                dyaw=tf.transformations.euler_from_quaternion(dq)[2]
                dc,ds=math.cos(dyaw),math.sin(dyaw)
                mem_odom=np.asarray(body,dtype=float).dot(np.array([[dc,ds],[-ds,dc]]))+np.asarray(dop)[:2]
                mem_pose=(dop[0],dop[1],dyaw)
            except Exception:
                mem_odom=None
            with self.lock:
                self.depth_points=body.tolist(); self.depth_stamp=msg.header.stamp; self.depth_at=clock()
                if mem_odom is not None: self.depth_memory.update(mem_odom,mem_pose,clock())
        except Exception as exc: rospy.logwarn_throttle(3,'Depth observation rejected: %s',exc)

    def tick(self,_):
        with self.lock:
            now=clock(); scan_age=(rospy.Time.now()-self.scan_stamp).to_sec()
            healthy=(self.scan_at>0 and now-self.scan_at<=.8 and -.2<=scan_age<=.8 and now-self.odom_at<=.8)
            reason='PASS'; output=(0.,0.,0.)
            if self.depth:
                depth_age=(rospy.Time.now()-self.depth_stamp).to_sec()
                depth_fresh=(self.depth_at>0 and now-self.depth_at<=.8 and -.2<=depth_age<=.8)
                if depth_fresh:
                    self.depth_failed_since=0
                    healthy=healthy and True
                    scan_age=max(scan_age,depth_age)
                else:
                    if self.depth_failed_since<=0: self.depth_failed_since=now
                    if now-self.depth_failed_since<=2.:
                        healthy=False   # grace window: depth must come back
                    else:
                        # Depth stream dead (bad tilt / driver issue): degrade to
                        # lidar-only patrol instead of parking the car forever.
                        # Stale depth points/memory are dropped so the planner
                        # is not blocked by ghosts from a dead sensor.
                        healthy=healthy and True
                        self.depth_points=[]; self.depth_stamp=rospy.Time(0); self.depth_at=0
                        self.depth_memory.points=np.empty((0,2))
                        rospy.logwarn_throttle(30,'Depth stream unavailable; degraded to lidar-only obstacle avoidance')
            if self.depth_state_required:
                state_age=rospy.Time.now().to_sec()-self.depth_state.get('stamp',0)
                healthy=healthy and self.depth_state.get('usable',False) and now-self.depth_state_at<=.30 and -.1<=state_age<=.30
            context=None;map_reason='MAP_DISABLED';support=False;points=self.points+self.depth_points
            live_point_count=len(points)
            if getattr(self,'map_enabled',False):
                try:
                    context=self.map_context();self.last_context_obj=context;self.last_context_at=now
                    scan_count=context['live_point_count']
                    points=context['points'][:scan_count]+self.depth_points+context['points'][scan_count:]
                    live_point_count=scan_count+len(self.depth_points)
                    map_reason='READY' if context.get('map') is not None else 'READY_LASER_ONLY'
                except UnverifiedMapPose as exc:
                    self.last_context_obj=None
                    healthy=False;map_reason=str(exc)
                except Exception as exc:
                    # Tolerate a single dropped frame on a fixed map: one late
                    # AMCL update should not stall the whole velocity chain.
                    if self.last_context_obj is not None and now-self.last_context_at<=.5:
                        context=self.last_context_obj;points=context['points']+self.depth_points;map_reason='READY_STALE'
                        live_point_count=0
                    else:
                        healthy=False;map_reason=str(exc)
            if getattr(self,'route_required',False):
                healthy=healthy and self.actuator_ready and now-self.actuator_at<=1.0
            vision_reason=vision_brake_reason(self.use_chicken_vision,
                self.chicken_status,self.chicken_at,now,
                backoff_started=self.chicken_backoff_at is not None,
                retreat_clear=self.chicken_retreat_clear,
                retreat_recent=now < self.chicken_recent_until)
            scan_fresh=bool(0 <= scan_age <= .55 and
                            self.scan_at > 0 and now-self.scan_at <= .45)
            close,lidar_observed,lidar_clear=self.observe_lidar_front(scan_fresh)
            drive_points=points
            if lidar_clear and map_reason=='READY' and self.command[0] >= 0.:
                # Fresh rays removed the front blockage. Keep live returns and
                # side/rear memory; only shadow points in the forward strip
                # retire from the forward gate for this snapshot.
                remembered=np.asarray(points[live_point_count:],dtype=float).reshape((-1,2))
                shadows=forward_mask(remembered,self.stop_gap or .15)
                drive_points=points[:live_point_count]+remembered[~shadows].tolist()
            if not self.enabled:
                self.finish_chicken_backoff(now)
                self.chicken_backoff_report_until=0.
                self.lidar_retreat_event=None
                self.lidar_retreat_budget.reset()
            elif (vision_reason is None and self.chicken_retreat_clear
                  and self.chicken_backoff_at is not None):
                if self.chicken_clearance_since is None:
                    self.chicken_clearance_since=now
                    rospy.loginfo('Camera confirmed clear after %.2f m of reverse commands',
                                  self.chicken_backoff_budget.distance)
                elif now-self.chicken_clearance_since>CHICKEN_CLEARANCE_BACKOFF_LEASE:
                    self.finish_chicken_backoff(now)
            elif vision_reason=='BRAKE_CHICKEN_VISION':
                self.chicken_clearance_since=None
            clearance_backoff=(self.chicken_clearance_since is not None and
                               now-self.chicken_clearance_since<=CHICKEN_CLEARANCE_BACKOFF_LEASE
                               and vision_reason is None and self.chicken_retreat_clear)
            lidar_retreat=None
            if (vision_reason is None and not clearance_backoff and
                    not self.lidar_retreat_budget.exhausted_at(now) and
                    not self.chicken_backoff_budget.exhausted_at(now)):
                lidar_retreat=self.lidar_retreat_evidence(now,scan_fresh,context,map_reason)
            lidar_reason=None
            speed_limit=context.get('speed_limit',self.speed) if context else self.speed
            if getattr(self,'context_pub',None) is not None and now-self.last_context>=.10:
                payload=dict(healthy=bool(healthy and context is not None),points=points,
                    live_point_count=live_point_count,
                    pose=context['pose'] if context else None,margin=context['margin'] if context else None,
                    lidar_stamp=self.scan_stamp.to_sec(),
                    measured=self.measured,sensor_age=scan_age,speed_limit=speed_limit,observed=self.observed)
                self.context_pub.publish(String(json.dumps(payload)));self.last_context=now
                if context:
                    polygon=PolygonStamped();polygon.header.frame_id='map';polygon.header.stamp=rospy.Time.now()
                    px,py,yaw=context['pose'];co,si=math.cos(yaw),math.sin(yaw)
                    for bx,by in [(-.130,-.119),(-.130,.119),(.130,.119),(.130,-.119)]:
                        polygon.polygon.points.append(Point32(px+co*bx-si*by,py+si*bx+co*by,.02))
                    self.footprint_pub.publish(polygon)
            if not healthy:
                if getattr(self,'map_enabled',False) and context is None:reason='WAIT_MAP_LOCALISATION'
                elif getattr(self,'route_required',False) and (not self.actuator_ready or now-self.actuator_at>1.0):reason='WAIT_ACTUATOR_ROUTE'
                else:reason='WAIT_SENSOR_DATA'
            elif not self.enabled or now-self.enabled_at>.55: reason='DISABLED_OR_HEARTBEAT'
            elif self.recovery:
                if now-self.recovery_at>.35: reason='WAIT_RECOVERY_HEARTBEAT'
                else:
                    if context:
                        output,reason,support=checked_command(points,(0.,0.,0.),self.measured,self.observed,
                            scan_age,speed_limit,self.turn,context,True,
                            depth_points=self.depth_points,stop_gap=self.stop_gap)
                    else:
                        output,reason=recovery_command(points,self.measured,self.observed,scan_age,speed_limit)
                    stamp=self.scan_stamp.to_sec()
                    if self.depth and self.depth_failed_since<=0 and self.depth_at>0: stamp=min(stamp,self.depth_stamp.to_sec())
                    if reason.startswith(('PASS','BRAKE')): reason=self.latch.update(reason,now,stamp)
                    else: self.latch.since=None
                    if not reason.startswith('PASS'): output=(0.,0.,0.)
                    elif self.depth_state_required:
                        output,crossing_reason=self.crossing.apply(output,self.depth_state.get('tracks',[]),now)
                        if crossing_reason=='YIELD_MOVING_DEPTH': reason='BRAKE_YIELD_MOVING_DEPTH'
            elif now-self.command_at>.35: reason='WAIT_NAV_COMMAND'
            elif abs(self.command[1]) > .001: reason='WAIT_NAV_COMMAND'
            elif self.command[0] < -.001:
                reverse=0.
                reason='WAIT_CHICKEN_REAR' if vision_reason or clearance_backoff else 'WAIT_LIDAR_REAR'
                if scan_fresh and 0 <= now-self.odom_at <= .35:
                    if vision_reason=='BRAKE_CHICKEN_VISION' or clearance_backoff:
                        reverse=self.chicken_backoff(self.command,points,context,
                                                     map_reason,now,scan_age)
                        if reverse:
                            reason='PASS_CHICKEN_BACKOFF'
                    elif (lidar_retreat is not None and
                          -LIDAR_BACKOFF_SPEED <= self.command[0] < -.001):
                        reverse=self.checked_backoff(self.command,points,context,
                                                     map_reason,now,scan_age)
                        if reverse:
                            if self.lidar_retreat_event is None:
                                rospy.loginfo('Lidar backoff released %.2fs after brake at %.2f m/s',
                                              now-lidar_retreat[0],-reverse)
                            self.lidar_retreat_event=lidar_retreat
                            reason='PASS_LIDAR_BACKOFF'
                if reverse:
                    output=(reverse,0.,0.)
            else:
                requested=self.limit_scan_cruise(self.command,drive_points,scan_fresh,
                                                 lidar_observed,context,map_reason)
                crossing_reason='PASS'
                if self.depth_state_required:
                    requested,crossing_reason=self.crossing.apply(requested,self.depth_state.get('tracks',[]),now)
                if context:
                    output,reason,support=checked_command(drive_points,requested,self.measured,self.observed,
                        scan_age,speed_limit,self.turn,context,
                        depth_points=self.depth_points,stop_gap=self.stop_gap)
                else:
                    output,reason=emergency_command(drive_points,requested,self.measured,self.observed,scan_age,speed_limit,self.turn,
                        depth_points=self.depth_points,stop_gap=self.stop_gap)
                lidar_reason=reason
                stamp=self.scan_stamp.to_sec()
                if self.depth: stamp=min(stamp,self.depth_stamp.to_sec())
                reason=self.latch.update(reason,now,stamp)
                if not reason.startswith('PASS'): output=(0.,0.,0.)
                elif crossing_reason=='YIELD_MOVING_DEPTH': reason='BRAKE_YIELD_MOVING_DEPTH'
            if vision_reason and reason != 'PASS_CHICKEN_BACKOFF':
                output=(0.,0.,0.)
                if healthy and (reason != 'WAIT_CHICKEN_REAR' or
                                vision_reason != 'BRAKE_CHICKEN_VISION'):
                    reason=vision_reason
            stationary_front=(self.enabled and not self.recovery and
                              self.command[0]>=0. and
                              max(abs(v) for v in self.command+self.measured)<=.008 and
                              self.lidar_brake_at is None)
            if ((lidar_reason=='BRAKE_OBSTACLE' or stationary_front) and
                    scan_fresh and len(close)
                    and context and (self.lidar_brake_at is None or
                                     self.lidar_brake_rearmed)):
                self.record_lidar_brake(close,now,context)
            elif output[0] > .01:
                # The new route has actually been released. Its next forward
                # brake is a new event even if the previous obstacle is nearby.
                self.lidar_brake_rearmed=True
                if self.lidar_retreat_event is not None:
                    self.lidar_retreat_event=None
                    self.lidar_retreat_budget.reset()
                    if self.chicken_backoff_at is None:
                        self.chicken_backoff_budget.reset()
            msg=Twist(); msg.linear.x,msg.linear.y,msg.angular.z=output
            self.pub.publish(msg)
            sent_at=clock()
            self.chicken_backoff_budget.record_output(
                sent_at,output[0] if reason in ('PASS_CHICKEN_BACKOFF','PASS_LIDAR_BACKOFF') else 0.)
            self.lidar_retreat_budget.record_output(
                sent_at,output[0] if reason=='PASS_LIDAR_BACKOFF' else 0.)
            if clearance_backoff and (output[0]>.001 or abs(output[2])>.001):
                self.finish_chicken_backoff(now)
                clearance_backoff=False
            nearest=None
            if points:
                pp=np.asarray(points)
                nearest=float(np.hypot(np.maximum(np.abs(pp[:,0])-.130,0),np.maximum(np.abs(pp[:,1])-.119,0)).min())
            if context and context.get('map') is not None:
                gap=context['map'].clearance(context['pose'])
                nearest=gap if nearest is None else min(nearest,gap)
            self.status.publish(String(json.dumps(dict(healthy=bool(healthy),reason=reason,
                requested=self.command,output=output,measured=self.measured,depth_enabled=self.depth,
                map_state=map_reason,map_supported=support,
                map_pose=context['pose'] if context is not None else None,
                motion_pose_verified=getattr(self,'verify_motion_pose',False),
                localisation_sigma=self.local_cov if getattr(self,'map_enabled',False) else None,
                localisation_mode=getattr(self,'localisation_mode','UNKNOWN'),scan_match=getattr(self,'fit_quality',{}),speed_limit=speed_limit,
                nearest_body_gap=nearest,
                remembered_points=len(self.hazards.points) if getattr(self,'map_enabled',False) else 0,
                depth_reason=self.depth_state.get('reason','POINTCLOUD_MODE') if self.depth_state_required else 'NOT_IMAGE_MODE',
                chicken_vision=bool(self.use_chicken_vision),
                chicken_state=({'BRAKE_CHICKEN_VISION':'CHICKEN',
                                'WAIT_CHICKEN_CLEAR':'CLEARING',
                                'WAIT_CHICKEN_CAMERA':'STALE'}.get(
                                    vision_reason,'CLEAR_CONFIRMED')),
                chicken_seconds=self.chicken_seconds if vision_reason=='BRAKE_CHICKEN_VISION' else 0.,
                chicken_retreat_started=(self.chicken_backoff_at is not None or
                                         now < self.chicken_backoff_report_until),
                chicken_clearance_backoff=clearance_backoff,
                chicken_backoff_remaining=self.chicken_backoff_budget.remaining_at(clock()),
                chicken_backoff_limited=self.chicken_backoff_budget.exhausted_at(clock()),
                lidar_brake_at=self.lidar_brake_at,
                lidar_brake_points=self.lidar_brake_points,
                lidar_retreat_event_at=lidar_retreat[0] if lidar_retreat is not None else None,
                lidar_fresh=scan_fresh,
                lidar_observed=lidar_observed,
                lidar_clear=lidar_clear and map_reason=='READY',
                lidar_front_blocked=bool(scan_fresh and len(close)),
                lidar_stamp=self.scan_stamp.to_sec(),
                chicken_visible=(vision_reason=='BRAKE_CHICKEN_VISION')
                if self.use_chicken_vision else None))))
            if reason!=self.last_reason:
                if reason.startswith('BRAKE'):
                    rospy.logwarn('Emergency gate: %s (map=%s nearest=%s points=%d)',
                        reason,map_reason,
                        'n/a' if nearest is None else '%.2f'%nearest,len(points))
                self.last_reason=reason
            if reason=='WAIT_MAP_LOCALISATION':rospy.logwarn_throttle(3,'Map protection waiting: %s',map_reason)

    def shutdown(self):
        for _ in range(3): self.pub.publish(Twist()); time.sleep(.03)


if __name__=='__main__':
    rospy.init_node('patrol_velocity_gate'); Gate(); rospy.spin()
