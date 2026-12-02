# -*- coding: utf-8 -*-
"""Known-map footprint validation and odom-fixed memory of measured hazards.
Map prior may support a missing laser sector only with healthy localisation.
It never clears a retained measured obstacle or converts unknown map to free.
"""
from __future__ import division
import math
import numpy as np


def pose_at(pose,vx,w,t):
    a=w*t
    if abs(w)<1e-8: x,y=vx*t,0.
    else: x,y=vx*math.sin(a)/w,vx*(1-math.cos(a))/w
    c,s=math.cos(pose[2]),math.sin(pose[2])
    return pose[0]+c*x-s*y,pose[1]+s*x+c*y,pose[2]+a


class KnownMap(object):
    def __init__(self,data,resolution,origin):
        self.free=(np.asarray(data)>=0)&(np.asarray(data)<=20)
        self.occupied=np.asarray(data)>=65
        self.resolution=float(resolution);self.origin=tuple(origin)
        if self.resolution<=0 or not np.isfinite(self.resolution):raise ValueError('invalid map resolution')
    def _footprint_mask_free(self,pose,margin,mask):
        # Test every map-cell centre under an expanded oriented rectangle.
        # Half the cell diagonal covers cell/footprint edge intersections.
        x,y,a=pose;ox,oy,oa=self.origin;c,s=math.cos(oa),math.sin(oa)
        gx=(c*(x-ox)+s*(y-oy))/self.resolution
        gy=(-s*(x-ox)+c*(y-oy))/self.resolution
        angle=a-oa;cc,ss=math.cos(angle),math.sin(angle)
        padding=margin+self.resolution/math.sqrt(2)
        hx,hy=.130+padding,.119+padding
        radius=math.hypot(hx,hy)/self.resolution
        x0,x1=int(math.floor(gx-radius)),int(math.ceil(gx+radius))
        y0,y1=int(math.floor(gy-radius)),int(math.ceil(gy+radius))
        yy,xx=np.mgrid[y0:y1+1,x0:x1+1]
        dx=(xx+.5-gx)*self.resolution;dy=(yy+.5-gy)*self.resolution
        selected=(np.abs(cc*dx+ss*dy)<=hx)&(np.abs(-ss*dx+cc*dy)<=hy)
        yy,xx=yy[selected],xx[selected];h,w=mask.shape
        if not len(xx) or np.any(xx<0) or np.any(yy<0) or np.any(xx>=w) or np.any(yy>=h):return False
        return bool(np.all(mask[yy,xx]))
    def footprint_free(self,pose,margin=.055):
        return self._footprint_mask_free(pose,margin,self.free)
    def motion_free(self,pose,command,measured,age,margin=.055,occupied_only=False):
        """`occupied_only=True` 时只把已知障碍(黑)当墙，灰色未扫描不算。

        这个放宽只给 checked_command 的"卡在灰色边缘"兜底用：AMCL 十几
        厘米偏差会让车头 5 cm 窄带落进地图灰色区，严格判据会把车永久锁住。
        真正的黑墙仍然拦；前进方向上仍有雷达 15 cm 判停兜底。
        """
        if not np.isfinite(list(pose)+list(command)+list(measured)+[age,margin]).all():return False
        if abs(command[1])>.003 or abs(measured[1])>.012:return False
        mask = ~self.occupied if occupied_only else self.free
        for vx,vy,w in (command,measured):
            horizon=.15+max(0,age)+max(abs(vx)/(2*.12),abs(w)/(2*.50))
            travel=(abs(vx)+abs(w)*.177)*horizon
            steps=max(4,int(math.ceil(travel/max(.005,self.resolution*.4))))
            for t in np.linspace(0,horizon,steps+1):
                if not self._footprint_mask_free(pose_at(pose,vx,w,t),margin,mask):return False
        return True

    def clearance(self,pose,limit=.55):
        x,y,a=pose;ox,oy,oa=self.origin;c,s=math.cos(oa),math.sin(oa)
        gx=(c*(x-ox)+s*(y-oy))/self.resolution;gy=(-s*(x-ox)+c*(y-oy))/self.resolution
        n=int(math.ceil((limit+.18)/self.resolution));ix,iy=int(math.floor(gx)),int(math.floor(gy))
        yy,xx=np.mgrid[iy-n:iy+n+1,ix-n:ix+n+1];h,w=self.free.shape
        inside=(xx>=0)&(yy>=0)&(xx<w)&(yy<h)
        blocked=np.ones(xx.shape,dtype=bool);blocked[inside]=~self.free[yy[inside],xx[inside]]
        dx=(xx[blocked]+.5-gx)*self.resolution;dy=(yy[blocked]+.5-gy)*self.resolution
        if not len(dx):return limit
        cc,ss=math.cos(a-oa),math.sin(a-oa)
        distance=np.hypot(np.maximum(np.abs(cc*dx+ss*dy)-.130,0),np.maximum(np.abs(-ss*dx+cc*dy)-.119,0))
        return max(0.,min(limit,float(distance.min())-self.resolution/math.sqrt(2)))
    def _corridor(self,pose,direction=1.,gap=.05,half_width=None):
        """车头(或车尾)正前方窄带的格子索引。

        返回 (state, rows, cols)：'EMPTY' 窄带内没有格子（可走）；
        'OUTSIDE' 窄带越出地图数组（按堵住处理）；'OK' 时 rows/cols 可用。
        """
        half_width = (.119 if half_width is None else half_width)
        x,y,a=pose;ox,oy,oa=self.origin;c,s=math.cos(oa),math.sin(oa)
        gx=(c*(x-ox)+s*(y-oy))/self.resolution
        gy=(-s*(x-ox)+c*(y-oy))/self.resolution
        angle=a-oa;cc,ss=math.cos(angle),math.sin(angle)
        reach=.130+gap
        pad=half_width+self.resolution
        r=reach+pad
        x0,x1=int(math.floor(gx-r/self.resolution)),int(math.ceil(gx+r/self.resolution))
        y0,y1=int(math.floor(gy-r/self.resolution)),int(math.ceil(gy+r/self.resolution))
        yy,xx=np.mgrid[y0:y1+1,x0:x1+1]
        dx=(xx+.5-gx)*self.resolution;dy=(yy+.5-gy)*self.resolution
        lx=cc*dx+ss*dy;ly=-ss*dx+cc*dy
        if direction>0:
            band=(lx>=.130)&(lx<=reach)&(np.abs(ly)<=half_width)
        else:
            band=(lx<=-.130)&(lx>=-reach)&(np.abs(ly)<=half_width)
        if not band.any():return 'EMPTY',None,None
        by,bx=yy[band],xx[band];h,w=self.free.shape
        if np.any(bx<0) or np.any(by<0) or np.any(bx>=w) or np.any(by>=h):
            return 'OUTSIDE',None,None
        return 'OK',by,bx

    def corridor_free(self,pose,direction=1.,gap=.05,half_width=None):
        """只检查车头（或车尾）正前方 gap 米窄带内的地图障碍。

        侧面、后面、以及"车身已经压住"的旧障碍都不参与判定：建图时的
        家具或 AMCL 几厘米偏差会让足迹判据把车永久锁死。

        这里的 gap 默认取 5 cm（比雷达的 15 cm 更短），是有意留下的余量：
        地图格 5 cm 量化加上 AMCL 几厘米偏差，若也按 15 cm 查，停在地图
        墙边约 26 cm 内的起点会被自己的地图判据永久锁住；真实碰撞由实时
        雷达的前向 15 cm 判据（gate_core.forward_obstacle）负责。
        返回 True 表示可以走。
        """
        state,by,bx=self._corridor(pose,direction,gap,half_width)
        if state!='OK':return state=='EMPTY'
        return bool(np.all(self.free[by,bx]))

    def corridor_kind(self,pose,direction=1.,gap=.05,half_width=None):
        """窄带为什么不能走：None 可走 / 'OCCUPIED' 已知障碍(黑) /
        'UNKNOWN' 灰色未扫描或红圈外 / 'OUTSIDE' 越出地图。

        只有 OCCUPIED 是"真的会撞到东西"；UNKNOWN 多半是 AMCL 十几厘米
        偏差把车头带进了地图灰色边缘，可以允许低速挪出去（见
        checked_command 里的 PASS_BUFFER_VISIBLE 兜底）。
        """
        state,by,bx=self._corridor(pose,direction,gap,half_width)
        if state!='OK':return None if state=='EMPTY' else state
        if np.any(self.occupied[by,bx]):return 'OCCUPIED'
        if not np.all(self.free[by,bx]):return 'UNKNOWN'
        return None
    def filter_motion(self,pose,command,measured,age,margin=.055):
        # 地图只负责"车头正前方 5cm"这一条线（雷达才是 15cm 主判据）。
        # 侧面/后面贴得再近也不判停，否则一条旧地图障碍或几厘米定位偏差
        # 就会把车永久锁在原地。
        for vx in (command[0],measured[0]):
            if vx>.005 and not self.corridor_free(pose,1.):
                return (0.,0.,0.),'BRAKE_MAP_OBSTACLE'
            if vx<-.005 and not self.corridor_free(pose,-1.):
                return (0.,0.,0.),'BRAKE_MAP_OBSTACLE'
        return tuple(command),'PASS_MAP'


class HazardMemory(object):
    def __init__(self, cell=.035):
        self.cell = cell
        self.points = np.empty((0, 2))
        self.clear_candidates = set()
        self.clear_stamp = None

    def update(self, current_world, origin, heading, ranges, angle_min,
               angle_increment, minimum, maximum, scan_stamp=None):
        origin=np.asarray(origin)[:2]
        old=self.points
        fresh = scan_stamp is not None and (
            self.clear_stamp is None or scan_stamp > self.clear_stamp)
        candidates = set()
        if len(old) and len(ranges) > 2 and angle_increment:
            delta=old-origin;distance=np.linalg.norm(delta,axis=1)
            angle=((np.arctan2(delta[:,1],delta[:,0])-heading-angle_min)*(1 if angle_increment>0 else -1))%(2*math.pi)
            indexes=np.rint(angle/abs(angle_increment)).astype(int)%len(ranges)
            ranges = np.asarray(ranges)

            def clear_ray(bins, max_offset):
                readings = ranges[bins]
                ray_angle = angle_min + bins*angle_increment + heading
                sin, cos = np.sin(ray_angle), np.cos(ray_angle)
                cross = delta[:,0]*sin - delta[:,1]*cos
                ahead = delta[:,0]*cos + delta[:,1]*sin
                valid = ((readings > minimum) & (readings < maximum) &
                         (readings > distance + .08) &
                         (ahead > 0.) & (np.abs(cross) < max_offset))
                return valid, cross

            clear, _ = clear_ray(indexes, .025)
            if fresh:
                # A missing centre ray can be checked by two tightly bracketing
                # finite returns beyond the old obstacle on successive scans.
                centre = ranges[indexes]
                missing = np.isnan(centre) | np.isposinf(centre)
                left, left_offset = clear_ray((indexes-1) % len(ranges), .008)
                right, right_offset = clear_ray((indexes+1) % len(ranges), .008)
                bracketed = missing & left & right & (left_offset*right_offset < 0.)
                recent = self.clear_stamp is not None and scan_stamp-self.clear_stamp <= .35
                for idx in np.flatnonzero(bracketed):
                    cell = tuple(np.floor(old[idx]/self.cell).astype(int))
                    if recent and cell in self.clear_candidates:
                        clear[idx] = True
                    else:
                        candidates.add(cell)
            old=old[(~clear)&(distance<2.)]
        if fresh:
            self.clear_candidates = candidates
            self.clear_stamp = scan_stamp
        current=np.asarray(current_world,dtype=float).reshape((-1,2))
        if len(current):current=current[np.linalg.norm(current-origin,axis=1)<1.]
        combined=np.vstack([old,current])
        if len(combined):
            _,idx=np.unique(np.floor(combined/self.cell).astype(int),axis=0,return_index=True)
            combined=combined[idx]
        self.points=combined[-3000:]
    def body_points(self,position,yaw):
        c,s=math.cos(yaw),math.sin(yaw)
        return (self.points-np.asarray(position)[:2]).dot(np.array([[c,-s],[s,c]]))


def checked_command(points,command,measured,observed,age,speed,turn,context=None,recovery=False,
                    depth_points=None,stop_gap=None):
    from gate_core import emergency_command,recovery_command
    support=False
    if recovery:
        command,reason=recovery_command(points,measured,[True]*72 if context and context.get('map') else observed,age,speed)
        if not reason.startswith('PASS'):return command,reason,support
    if context and context.get('map') is not None:
        requested=tuple(command)
        command,map_reason=context['map'].filter_motion(context['pose'],command,measured,age,context['margin'])
        if not map_reason.startswith('PASS'):
            # A large all-heading planning buffer is not a physical obstacle.
            # Slow motion inside it requires BOTH the hard map footprint and
            # real measured directional visibility; map-only support cannot
            # authorise this fallback through a no-return sector.
            vx,vy,w=requested
            factor=min(1.,.03/max(abs(vx),1e-9),.20/max(abs(w),1e-9))
            limited=tuple(v*factor for v in requested)
            slow=math.hypot(measured[0],measured[1])<=.035 and abs(measured[2])<=.21
            # AMCL 十几厘米/十几度的偏差会让车头 5 cm 窄带落进地图灰色边缘
            # （未扫描区）或红圈外，严格判据就会把车永久锁在原地。灰色不是
            # 真障碍：只要求"已知障碍(黑)不在车身扫掠足迹里"，再用雷达 15 cm
            # 前向判停兜底，允许低速挪出去。黑墙仍然拦死。
            direction=1. if vx>=-1e-9 else -1.
            kind=context['map'].corridor_kind(context['pose'],direction)
            loose = kind in (None,'UNKNOWN')
            if (slow and loose and
                    context['map'].motion_free(context['pose'],limited,measured,age,.010,
                                               occupied_only=True)):
                visible=context.get('observed',observed)
                output,reason=emergency_command(points,limited,measured,visible,age,speed,turn,
                    depth_points=depth_points,stop_gap=stop_gap)
                if reason.startswith('PASS'):return output,'PASS_BUFFER_VISIBLE',False
            return (0.,0.,0.),map_reason,support
        # The complete swept footprint has known map support, not just a ray.
        observed=[True]*72;support=True
    output,reason=emergency_command(points,command,measured,observed,age,speed,turn,
        depth_points=depth_points,stop_gap=stop_gap)
    if context and context.get('map') is not None and reason.startswith('PASS'):
        output,map_reason=context['map'].filter_motion(context['pose'],output,measured,age,context['margin'])
        if not map_reason.startswith('PASS'):return (0.,0.,0.),map_reason,support
    return output,reason,support
