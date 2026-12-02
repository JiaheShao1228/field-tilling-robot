# -*- coding: utf-8 -*-
"""Pure geometry, long-lane scheduling and recoverable progress supervision."""
from __future__ import division
import math
import numpy as np
from coverage_core import dilate,disk_offsets


def wrap(angle): return (angle+math.pi)%(2*math.pi)-math.pi


def working_mask(grid,clearance):
    n=int(math.ceil(clearance/grid.resolution))+1
    padded=np.pad(grid.free,n,mode='constant',constant_values=False)
    blocked=dilate(~padded,disk_offsets(clearance,grid.resolution))
    return ~blocked[n:-n,n:-n] & grid.reachable


def configure_working_region(grid,clearance):
    """Count floor swept from allowed work centres, not excluded safety edges.

    Passage connectivity remains unchanged. Coverage is still marked only by
    actual travel; an inaccessible or failed lane never becomes visited.
    """
    grid.work_safe=working_mask(grid,clearance)
    if np.any(grid.work_safe):
        grid.eligible=dilate(grid.work_safe,grid.cover_offsets)&grid.free
        grid.visited &= grid.eligible
        grid.total=int(grid.eligible.sum())


def coverage_cells(mask):
    """Sweep-line split/merge decomposition of known work space.

    Original implementation of the published boustrophedon decomposition
    principle; no IPA source is copied. Split/merge events start a new cell.
    """
    labels=np.full(mask.shape,-1,dtype=int);previous=[];next_id=0
    for y in range(mask.shape[0]):
        xs=np.flatnonzero(mask[y])
        groups=np.split(xs,np.flatnonzero(np.diff(xs)>1)+1) if len(xs) else []
        intervals=[(int(g[0]),int(g[-1])) for g in groups if len(g)]
        parents=[[i for i,(lo,hi,ident) in enumerate(previous) if max(lo,a)<=min(hi,b)] for a,b in intervals]
        children=[sum(i in p for p in parents) for i in range(len(previous))]
        current=[]
        for (a,b),pp in zip(intervals,parents):
            if len(pp)==1 and children[pp[0]]==1:ident=previous[pp[0]][2]
            else:ident=next_id;next_id+=1
            labels[y,a:b+1]=ident;current.append((a,b,ident))
        previous=current
    return labels


def make_lanes(grid, spacing=.35, phase=0, axis='horizontal'):
    step=max(1,int(round(spacing/grid.resolution)))
    offset=(phase*(max(1,step//2)))%step
    lanes=[]
    mask=getattr(grid,'work_safe',grid.reachable)
    if axis=='auto':
        ys,xs=np.nonzero(mask)
        axis='vertical' if len(ys) and ys.max()-ys.min()>1.2*(xs.max()-xs.min()) else 'horizontal'
    if axis not in ('horizontal','vertical'):
        raise ValueError('Unknown scan axis')
    oriented=mask if axis=='horizontal' else mask.T
    cells=coverage_cells(oriented)
    for row in range(offset,oriented.shape[0],step):
        positions=np.flatnonzero(oriented[row])
        if not len(positions):continue
        groups=np.split(positions,np.flatnonzero(np.diff(positions)>1)+1)
        for group in groups:
            first,last=int(group[0]),int(group[-1])
            a,b=(grid.to_world(row,first),grid.to_world(row,last)) if axis=='horizontal' else \
                (grid.to_world(first,row),grid.to_world(last,row))
            lanes.append(dict(id=len(lanes),a=a,b=b,row=row,axis=axis,
                              cell=int(cells[row,first]),
                              length=math.hypot(b[0]-a[0],b[1]-a[1])))
    if not lanes:
        # Tiny rooms do not become permanent "no long corridor" failures.
        yy,xx=np.nonzero(grid.reachable)
        if len(yy)<2: raise ValueError('Known safe area has no usable motion targets')
        a=grid.to_world(int(yy[0]),int(xx[0])); k=int(np.argmax((yy-yy[0])**2+(xx-xx[0])**2))
        b=grid.to_world(int(yy[k]),int(xx[k]))
        lanes=[dict(id=0,a=a,b=b,row=int(yy[0]),axis=axis,
                    length=math.hypot(b[0]-a[0],b[1]-a[1]))]
    return lanes


def finish_targets(grid, route, home, max_targets=80, initial_visited=None,
                   target=1.0, required=None):
    """Add short mop-up visits after the serpentine pass for edge slivers.

    Stops as soon as the predicted coverage reaches ``target`` (0..1) and
    never raises: an unreachable sliver must not abort the whole preview or
    freeze the UI at "正在生成扫描路线".
    This is a geometric preview. Live coverage is measured from AMCL travel,
    never from the preview or from merely submitting a goal.
    """
    target=min(1.,max(0.,float(target)))
    eligible=grid.eligible if required is None else grid.eligible & required
    predicted=(np.zeros_like(grid.eligible,dtype=bool) if initial_visited is None
               else np.asarray(initial_visited,dtype=bool).copy())
    h,w=predicted.shape
    total=max(1,int(eligible.sum()))

    def coverage():
        return float((predicted & eligible).sum())/total

    def mark_cell(y,x):
        if not (0<=y<h and 0<=x<w and grid.reachable[y,x]):return
        for dy,dx in grid.cover_offsets:
            yy,xx=y+dy,x+dx
            if 0<=yy<h and 0<=xx<w and eligible[yy,xx]:
                predicted[yy,xx]=True

    previous=home[:2]
    for target_point in route:
        distance=math.hypot(target_point[0]-previous[0],target_point[1]-previous[1])
        steps=max(1,int(math.ceil(distance/(grid.resolution*.5))))
        for index in range(steps+1):
            t=index/float(steps)
            y,x=grid.to_cell(previous[0]+t*(target_point[0]-previous[0]),
                             previous[1]+t*(target_point[1]-previous[1]))
            mark_cell(y,x)
        previous=target_point[:2]

    if coverage()>=target:
        return []
    centres=np.argwhere(grid.reachable)
    fill=[]
    while np.any(eligible & ~predicted) and coverage()<target:
        best=None
        for y,x in centres:
            gain=sum(1 for dy,dx in grid.cover_offsets
                     if 0<=y+dy<h and 0<=x+dx<w and
                     eligible[y+dy,x+dx] and not predicted[y+dy,x+dx])
            if gain<=0:continue
            wx,wy=grid.to_world(int(y),int(x))
            distance=math.hypot(wx-previous[0],wy-previous[1])
            score=(gain,-distance)
            if best is None or score>best[0]:best=(score,int(y),int(x),wx,wy)
        if best is None or len(fill)>=max_targets:
            break
        _,y,x,wx,wy=best
        fill.append((wx,wy))
        mark_cell(y,x)
        previous=(wx,wy)
    return fill


class Scheduler(object):
    def __init__(self,lanes):
        self.lanes=lanes
        self.done=set()
        self.cursor=0
        # Fixed boustrophedon order: rows remain in map order and alternate
        # direction. Split segments on an obstacle row are visited in sweep
        # direction too; A* supplies the short connection around fixed walls.
        rows={}
        for index,lane in enumerate(lanes):rows.setdefault(lane.get('row',index),[]).append(lane)
        self.sequence=[]
        for row_index,row in enumerate(sorted(rows)):
            group=sorted(rows[row],key=lambda lane:min(
                lane['a'][1 if lane.get('axis')=='vertical' else 0],
                lane['b'][1 if lane.get('axis')=='vertical' else 0]))
            if row_index%2:group=list(reversed(group))
            for lane in group:
                a,b=lane['a'],lane['b']
                direction=1 if lane.get('axis')=='vertical' else 0
                if (a[direction]>b[direction])!=bool(row_index%2):a,b=b,a
                self.sequence.append((lane,a,b,math.atan2(b[1]-a[1],b[0]-a[0])))
        self.initialized=False
        self.reset()

    def reset(self):
        self.cursor=0;self.done=set()

    def fail(self,lane,pose,now,target=None):
        if not self.initialized:self.initialized=True
        if self.cursor<len(self.sequence) and self.sequence[self.cursor][0]['id']==lane['id']:
            self.cursor+=1

    def complete(self,lane):
        if not self.initialized:self.initialized=True
        self.done.add(lane['id'])
        if self.cursor<len(self.sequence) and self.sequence[self.cursor][0]['id']==lane['id']:
            self.cursor+=1

    @property
    def pass_complete(self): return self.cursor>=len(self.sequence)

    def choose(self,pose,now,grid=None):
        if not self.initialized and self.sequence:
            choices=[]
            for i,(lane,a,b,heading) in enumerate(self.sequence):
                choices.extend([(math.hypot(a[0]-pose[0],a[1]-pose[1]),i,False),
                                (math.hypot(b[0]-pose[0],b[1]-pose[1]),i,True)])
            _,index,from_end=min(choices)
            if from_end:
                self.sequence=[(lane,b,a,wrap(heading+math.pi))
                               for lane,a,b,heading in reversed(self.sequence)]
                index=len(self.sequence)-1-index
            self.sequence=self.sequence[index:]+self.sequence[:index]
            self.initialized=True
        if self.cursor>=len(self.sequence):return None
        lane,start,end,heading=self.sequence[self.cursor]
        return dict(lane=lane,start=start,end=end,yaw=heading,revisit=False,transit=False)


class Progress(object):
    def __init__(self,turn_speed):
        self.timeout=max(10.,math.pi/turn_speed+2)
        self.reset()

    def reset(self):
        self.anchor=self.previous=None; self.since=None; self.turn=0; self.brake_since=None

    def update(self,pose,now,braking=False):
        if self.anchor is None: self.anchor=self.previous=pose; self.since=now
        self.turn+=abs(wrap(pose[2]-self.previous[2]))
        self.previous=pose
        if math.hypot(pose[0]-self.anchor[0],pose[1]-self.anchor[1])>=.08:
            self.anchor=pose; self.since=now; self.turn=0
        if not braking: self.brake_since=None
        elif self.brake_since is None: self.brake_since=now
        if self.brake_since is not None and now-self.brake_since>=3: return 'live obstacle blocks this route'
        if self.turn>1.4*math.pi: return 'turning without translation; try another area'
        if now-self.since>self.timeout: return 'no translation progress; try another area'
        return None
