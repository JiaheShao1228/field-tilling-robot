"""Metric depth decoding and short-lived geometric motion tracks (no YOLO)."""
from __future__ import division
import math
from collections import deque
import numpy as np


def depth_array(msg):
    encoding=msg.encoding.upper()
    if encoding not in ('16UC1','32FC1'): raise ValueError('Depth must be 16UC1 mm or 32FC1 metres')
    size=2 if encoding=='16UC1' else 4
    if msg.width<=0 or msg.height<=0 or msg.step<msg.width*size or len(msg.data)<msg.height*msg.step:
        raise ValueError('Invalid or truncated depth image')
    dtype=('>' if msg.is_bigendian else '<')+('u2' if size==2 else 'f4')
    result=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.step,size)).astype(float)
    if size==2: result*=.001
    result[(~np.isfinite(result)) | (result<=0)]=np.nan
    return result


def project_depth(msg,info,translation,rotation,rectified=True,stride=4):
    depth=depth_array(msg)
    if info.width<=0 or info.height<=0: raise ValueError('CameraInfo has invalid dimensions')
    matrix=info.P if rectified and len(info.P)>=12 and info.P[0]>0 else info.K
    if len(matrix)==12: fx,fy,cx,cy=matrix[0],matrix[5],matrix[2],matrix[6]
    else: fx,fy,cx,cy=matrix[0],matrix[4],matrix[2],matrix[5]
    sx,sy=msg.width/float(info.width),msg.height/float(info.height)
    fx,fy,cx,cy=fx*sx,fy*sy,cx*sx,cy*sy
    if not all(np.isfinite([fx,fy,cx,cy])) or fx<=0 or fy<=0: raise ValueError('Camera intrinsics invalid')
    stride=max(stride,int(math.ceil(math.sqrt(msg.width*msg.height/12000.))))
    vv,uu=np.mgrid[0:msg.height:stride,0:msg.width:stride]
    x,y=(uu-cx)/fx,(vv-cy)/fy
    if not rectified and len(info.D) and any(abs(v)>1e-10 for v in info.D):
        if info.distortion_model not in ('plumb_bob','rational_polynomial'):
            raise ValueError('Unsupported raw-depth distortion model; use rectified image')
        d=list(info.D)+[0.]*8; xd,yd=x.copy(),y.copy()
        for _ in range(6):
            r=x*x+y*y
            radial=(1+d[0]*r+d[1]*r*r+d[4]*r*r*r)/(1+d[5]*r+d[6]*r*r+d[7]*r*r*r)
            nx=(xd-2*d[2]*x*y-d[3]*(r+2*x*x))/radial
            y=(yd-d[2]*(r+2*y*y)-2*d[3]*x*y)/radial
            x=nx
    ranges=depth[::stride,::stride]
    valid=np.isfinite(ranges)&(ranges>=.12)&(ranges<=4.)
    rays=np.column_stack([x.ravel(),y.ravel(),np.ones(x.size)])
    if not np.isfinite(rays).all(): raise ValueError('Depth projection has invalid rays')
    rotation=np.asarray(rotation,dtype=float).reshape(3,3); translation=np.asarray(translation,dtype=float)
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all(): raise ValueError('Camera TF invalid')
    body_rays=np.dot(rays,rotation.T)
    # Look at measured rays whose ground intersection lies on the forward
    # travel corridor, not black windows high above the ground horizon.
    floor_t=np.full(len(rays),np.nan)
    down=body_rays[:,2]<-.02
    floor_t[down]=-translation[2]/body_rays[down,2]
    floor_x=translation[0]+floor_t*body_rays[:,0]
    floor_y=translation[1]+floor_t*body_rays[:,1]
    corridor=(floor_x>.20)&(floor_x<1.10)&(np.abs(floor_y)<.25)&(floor_t>0)
    flat=valid.ravel()
    fraction=float(flat.mean())
    corridor_fraction=float(flat[corridor].mean()) if np.count_nonzero(corridor)>=8 else 0.
    optical=rays[flat]*ranges.ravel()[flat,None]
    body=np.dot(optical,rotation.T)+translation
    obstacles=body[(body[:,2]>.05)&(body[:,2]<.65)&(np.hypot(body[:,0],body[:,1])<2.5)]
    usable=len(optical)>=20 and fraction>=.12 and corridor_fraction>=.30
    return dict(optical=optical,body=body,obstacles=obstacles,usable=bool(usable),
                valid_fraction=fraction,corridor_valid_fraction=corridor_fraction,
                reason='OK' if usable else 'UNKNOWN_FORWARD_DEPTH')


class DepthContinuity(object):
    def __init__(self): self.last_good=None; self.good_count=0; self.trusted=False
    def update(self,valid,now):
        if valid:
            self.good_count+=1; self.last_good=now
            if self.good_count>=2: self.trusted=True
        else: self.good_count=0
        usable=self.trusted and self.last_good is not None and now-self.last_good<=.25
        if not usable: self.trusted=False
        return usable


def clusters(points,cell=.08):
    points=np.asarray(points,dtype=float).reshape((-1,3))
    if not len(points): return []
    keys=np.floor(points[:,:2]/cell).astype(int)
    buckets={}
    for i,key in enumerate(keys): buckets.setdefault((int(key[0]),int(key[1])),[]).append(i)
    remaining=set(buckets); results=[]
    while remaining:
        first=remaining.pop(); queue=deque([first]); indexes=list(buckets[first])
        while queue:
            x,y=queue.popleft()
            for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
                item=(x+dx,y+dy)
                if item in remaining: remaining.remove(item); queue.append(item); indexes.extend(buckets[item])
        selected=points[indexes]
        if len(selected)<3: continue
        low,high=selected[:,:2].min(axis=0),selected[:,:2].max(axis=0)
        extent=high-low
        if max(extent)>.75: continue  # Still collision points; do not track a wall as one bird.
        results.append(dict(position=(low+high)/2,radius=max(.10,min(.30,float(np.linalg.norm(extent)/2))),
                            height=float(np.median(selected[:,2]))))
    return results


class MotionTracks(object):
    def __init__(self): self.tracks=[]; self.next_id=1
    def update(self,points_world,now):
        detections=clusters(points_world); used=set(); updated=[]
        for detection in detections:
            candidates=[]
            for i,track in enumerate(self.tracks):
                dt=now-track['stamp']
                if i in used or not 0<dt<=.45: continue
                predicted=track['position']+track['velocity']*dt
                distance=float(np.linalg.norm(detection['position']-predicted))
                if distance<max(.22,1.5*dt): candidates.append((distance,i))
            if candidates:
                _,i=min(candidates); old=self.tracks[i]; used.add(i); dt=now-old['stamp']
                observed=(detection['position']-old['position'])/dt
                speed=float(np.linalg.norm(observed))
                if speed>1.5: observed*=1.5/speed
                detection.update(id=old['id'],velocity=.55*observed+.45*old['velocity'],hits=old['hits']+1,stamp=now)
            else:
                detection.update(id=self.next_id,velocity=np.zeros(2),hits=1,stamp=now); self.next_id+=1
            updated.append(detection)
        updated.extend(t for i,t in enumerate(self.tracks) if i not in used and now-t['stamp']<=.30)
        self.tracks=updated[:24]
        return self.tracks


def tracks_in_body(tracks,position,yaw,now):
    c,s=math.cos(yaw),math.sin(yaw); world_to_body=np.array([[c,s],[-s,c]])
    result=[]
    for item in tracks:
        age=now-item['stamp']
        if age>.30: continue
        p=np.dot(world_to_body,item['position']+age*item['velocity']-np.asarray(position)[:2])
        v=np.dot(world_to_body,item['velocity'])
        result.append(dict(id=item['id'],x=float(p[0]),y=float(p[1]),vx=float(v[0]),vy=float(v[1]),
                           radius=float(item['radius']),height=float(item['height']),hits=item['hits'],age=age))
    return result


def prediction_points(tracks):
    result=[]
    for item in tracks:
        if item['hits']<3 or np.linalg.norm(item['velocity'])<.08: continue
        for t in [.25,.50]:
            centre=item['position']+item['velocity']*t
            for angle in np.linspace(0,2*math.pi,12,endpoint=False):
                result.append([centre[0]+item['radius']*math.cos(angle),
                               centre[1]+item['radius']*math.sin(angle),item['height']])
    return np.asarray(result,dtype=float).reshape((-1,3))

class CrossingGovernor(object):
    """Yield to geometric moving clusters; restore speed gradually after clearance.

    This is a limiter, never a steering or reverse controller. Unknown classes
    are obstacles too. Tracking cannot guarantee avoidance of a sudden intrusion.
    """
    def __init__(self):
        self.scale=1.; self.clear_since=None; self.last=None

    def apply(self,command,tracks,now):
        vx,vy,w=command
        risk=False
        for item in tracks:
            if item.get('hits',0)<3 or item.get('age',1)>.30: continue
            if math.hypot(item['vx'],item['vy'])<.08: continue
            for t in np.linspace(0,1.,16):
                a=w*t
                cx=vx*t if abs(w)<1e-6 else vx*math.sin(a)/w
                cy=vy*t if abs(w)<1e-6 else vx*(1-math.cos(a))/w
                dx=item['x']+item['vx']*t-cx; dy=item['y']+item['vy']*t-cy
                c,s=math.cos(a),math.sin(a)
                gap=math.hypot(max(abs(c*dx+s*dy)-.130,0),max(abs(-s*dx+c*dy)-.119,0))
                if gap<item['radius']+.045:
                    risk=True; break
            if risk: break
        dt=.05 if self.last is None else max(0,min(.2,now-self.last)); self.last=now
        if risk: self.scale=0.; self.clear_since=None
        else:
            if self.clear_since is None: self.clear_since=now
            if now-self.clear_since>=.30: self.scale=min(1.,self.scale+dt/.8)
        return tuple(v*self.scale for v in command),('YIELD_MOVING_DEPTH' if self.scale==0 else 'PASS_DEPTH_LIMIT')
