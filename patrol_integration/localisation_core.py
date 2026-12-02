"""Scan/map consistency as additional evidence, not a replacement for localisation.
Uses occupied-cell distances, wide bearing support, local pose discrimination,
a user-supplied initial-pose anchor and multiple distinct laser frames.
"""
from __future__ import division
import math
import numpy as np
from coverage_core import dilate,disk_offsets


def wrap(a):return (a+math.pi)%(2*math.pi)-math.pi

def map_to_odom(pose,odom):
    a=wrap(pose[2]-odom[2]);c,s=math.cos(a),math.sin(a)
    return np.array([pose[0]-c*odom[0]+s*odom[1],pose[1]-s*odom[0]-c*odom[1],a])


def transform_pose(transform, pose):
    x, y, heading = transform
    px, py, yaw = pose
    c, s = math.cos(heading), math.sin(heading)
    return (x+c*px-s*py, y+s*px+c*py, wrap(heading+yaw))


class MotionLocalisation(object):
    """Reject changes that the odometry and current lidar cannot explain."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.accepted = None
        self.candidate = None
        self.ready = False
        self.reason = 'ALIGNMENT_CHECKING'
        self.last_scan = None
        self.last_good = None
        self.good = self.bad = 0
        self.first_good = None

    @staticmethod
    def shifted(reference, pose, odom, distance, angle):
        expected = transform_pose(reference, odom)
        return (math.hypot(expected[0]-pose[0], expected[1]-pose[1]) > distance or
                abs(wrap(expected[2]-pose[2])) > angle)

    def update(self, pose, odom, scan_stamp, now, fit, stationary):
        transform = map_to_odom(pose, odom)
        if self.ready and self.shifted(self.accepted, pose, odom, .15, .20):
            self.ready = False
            self.reason = 'AMCL_POSE_JUMP'
            self.candidate = None
            self.good = self.bad = 0
            return False
        if scan_stamp == self.last_scan:
            return self.ready
        self.last_scan = scan_stamp
        if self.ready:
            if fit and fit['ok'] >= .45 and fit['bad'] <= .30:
                self.last_good = now
                self.accepted = transform
                self.bad = 0
            else:
                self.bad += 1
                if self.bad >= 3 or now-self.last_good > 1.0:
                    self.ready = False
                    self.reason = 'AMCL_SCAN_MISMATCH'
                    self.candidate = None
                    self.good = 0
            return self.ready
        recovery = self.reason != 'ALIGNMENT_CHECKING'
        passed = fit and fit['ok'] >= (.58 if recovery else .45) and \
            fit['bad'] <= (.22 if recovery else .25)
        if recovery and self.shifted(self.accepted, pose, odom, .18, .24):
            passed = False
        if not stationary or not passed:
            self.candidate = None
            self.good = 0
            return False
        if self.candidate is None or self.shifted(self.candidate, pose, odom, .08, .10):
            self.candidate = transform
            self.first_good = now
            self.good = 0
        self.good += 1
        if self.good >= 3 and now-self.first_good >= .60:
            self.accepted = transform
            self.last_good = now
            self.bad = 0
            self.ready = True
            self.reason = 'READY'
        return self.ready


class ScanMapMatcher(object):
    def __init__(self,model,limit=.30):
        self.model=model;self.limit=limit
        self.field=np.full(model.free.shape,limit,dtype=np.float32)
        for offset in sorted(disk_offsets(limit,model.resolution),key=lambda v:v[0]*v[0]+v[1]*v[1]):
            hit=dilate(model.occupied,[offset]);distance=math.hypot(*offset)*model.resolution
            np.minimum(self.field,np.where(hit,distance,limit),out=self.field)
    def distances(self,points):
        points=np.asarray(points,dtype=float).reshape((-1,2));ox,oy,a=self.model.origin;c,s=math.cos(a),math.sin(a)
        delta=points-[ox,oy]
        x=np.floor((c*delta[:,0]+s*delta[:,1])/self.model.resolution).astype(int)
        y=np.floor((-s*delta[:,0]+c*delta[:,1])/self.model.resolution).astype(int)
        h,w=self.field.shape;inside=(x>=0)&(y>=0)&(x<w)&(y<h)
        result=np.full(len(points),self.limit);result[inside]=self.field[y[inside],x[inside]]
        return result
    def _distance_at(self,points,pose):
        c,s=math.cos(pose[2]),math.sin(pose[2]);world=points.dot(np.array([[c,s],[-s,c]]))+np.asarray(pose[:2])
        return self.distances(world)
    def score(self,body,pose):
        points=np.asarray(body,dtype=float).reshape((-1,2));ranges=np.linalg.norm(points,axis=1)
        points=points[np.isfinite(points).all(axis=1)&(ranges>.35)&(ranges<8.)]
        if len(points)>720:points=points[::int(math.ceil(len(points)/720.))]
        result=dict(good=False,count=len(points),inlier_ratio=0.,median_m=None,reason='TOO_FEW_ALIGNMENT_RETURNS')
        if len(points)<60:return result
        distance=self._distance_at(points,pose);matched=distance<=.10
        ratio=float(np.mean(matched));median=float(np.median(distance))
        angle=np.sort(np.arctan2(points[matched,1],points[matched,0]))
        gap=float(np.max(np.diff(np.r_[angle,angle[0]+2*math.pi]))) if len(angle) else 2*math.pi
        span=np.ptp(points[matched],axis=0) if matched.any() else np.zeros(2)
        result.update(inlier_ratio=ratio,median_m=median,largest_bearing_gap_rad=gap)
        if ratio<.70 or median>.06:result['reason']='SCAN_MAP_MISMATCH';return result
        if gap>math.pi or min(span)<.8:result['reason']='INSUFFICIENT_DIRECTIONS';return result
        cost=float(np.mean(np.minimum(distance,.20)));contrasts=[]
        for dx,dy,da in [(.15,0,0),(0,.15,0),(0,0,.10)]:
            alternatives=[]
            for sign in [-1,1]:
                shifted=(pose[0]+sign*dx,pose[1]+sign*dy,pose[2]+sign*da)
                alternatives.append(float(np.mean(np.minimum(self._distance_at(points,shifted),.20))))
            contrasts.append(min(alternatives)-cost)
        result['local_contrast_m']=contrasts
        if min(contrasts)<.008:result['reason']='LOCALLY_AMBIGUOUS_MATCH';return result
        result.update(good=True,reason='SCAN_MATCH_GOOD',margin=.025+self.model.resolution*.5+median)
        return result


class MatchStability(object):
    def __init__(self):self.reset()
    def reset(self):
        self.anchor=None;self.last_stamp=None;self.since=None;self.count=0;self.last_good=None
        self.acquired=False;self.ready=False;self.reason='WAIT_DISTINCT_SCANS';self.margin=.08
    def update(self,quality,stamp,now,pose,odom,seed,seed_odom=None):
        transform=map_to_odom(pose,odom)
        if self.anchor is not None:
            if np.linalg.norm(transform[:2]-self.anchor[:2])>.10 or abs(wrap(transform[2]-self.anchor[2]))>.12:
                self.reset();self.reason='MAP_ODOM_JUMP';return False
        if self.last_stamp is not None and stamp<=self.last_stamp:return self.ready and now-(self.last_good or 0)<=.30
        self.last_stamp=stamp
        if not -.10<=now-stamp<=.55:
            self.ready=False;self.reason='ALIGNMENT_DATA_STALE';return False
        if not self.acquired:
            if seed is None:
                self.reason='SET_INITIAL_POSE_ONCE';return False
            reference=map_to_odom(seed,seed_odom) if seed_odom is not None else np.asarray(seed)
            current=transform if seed_odom is not None else np.asarray(pose)
            if np.linalg.norm(current[:2]-reference[:2])>.25 or abs(wrap(current[2]-reference[2]))>.35:
                self.reason='INITIAL_POSE_DISAGREES';return False
        if not quality.get('good',False):
            self.count=0;self.since=None
            self.ready=self.acquired and self.last_good is not None and now-self.last_good<=.30
            self.reason=quality.get('reason','BAD_SCAN_MATCH');return self.ready
        if self.anchor is None:self.anchor=transform.copy()
        self.last_good=now;self.margin=quality['margin'];self.count+=1
        if self.since is None:self.since=stamp
        if self.count>=5 and stamp-self.since>=.79:self.ready=True;self.acquired=True
        self.reason='SCAN_MATCH_CONFIRMED' if self.ready else 'WAIT_DISTINCT_SCANS'
        # Track only small accepted corrections; an abrupt change remains gated.
        if self.ready:self.anchor=transform.copy()
        return self.ready
