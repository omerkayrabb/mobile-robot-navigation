#!/usr/bin/env python3
"""Room-exit exploration in encoder odometry; independent of AMCL pose."""
import heapq
import math
from collections import defaultdict
from hw3_logic import clamp, wrap, scan_points, escape_command, arc_position


def line_cells(a, b):
    x,y=a; ex,ey=b
    dx,dy=abs(ex-x),-abs(ey-y)
    sx,sy=(1 if x<ex else -1),(1 if y<ey else -1)
    err=dx+dy
    while True:
        yield x,y
        if (x,y)==(ex,ey):break
        e=2*err
        if e>=dy:err+=dy;x+=sx
        if e<=dx:err+=dx;y+=sy


class RoomExplorer:
    def __init__(self, resolution=0.10):
        self.res=resolution
        self.grid={}
        self.visits=defaultdict(int)
        self.last_visit=None
        self.last_map_pose=None
        self.last_map_time=-1e9
        self.last_plan=-1e9
        self.goal=None
        self.path=[]
        self.free=set()
        self.blocked=set()
        self.blacklist=[]
        self.anchor=None
        self.mode='BUILD_LOCAL_MAP'
        self.frontier_count=0
        r=math.ceil(.225/self.res)
        self.inflation=[(x,y) for x in range(-r,r+1) for y in range(-r,r+1)
                        if math.hypot(x*self.res,y*self.res)<=.225]
        # Footprint radius + small pad: used only around the robot's own cell,
        # where the full planning inflation would wrongly declare the start blocked.
        rh=math.ceil(.13/self.res)
        self.hard_inflation=[(x,y) for x in range(-rh,rh+1) for y in range(-rh,rh+1)
                             if math.hypot(x*self.res,y*self.res)<=.13]

    def cell(self,x,y):return int(math.floor(x/self.res)),int(math.floor(y/self.res))
    def center(self,c):return (c[0]+.5)*self.res,(c[1]+.5)*self.res

    def integrate(self,scan,pose,laser_pose,now):
        if now-self.last_map_time < .5:return
        x,y,a=pose
        if self.last_map_pose is not None:
            ox,oy,oa=self.last_map_pose
            if math.hypot(x-ox,y-oy)<.06 and abs(wrap(a-oa))<.10 and now-self.last_map_time<3:return
        tx,ty,la=laser_pose
        lx=x+math.cos(a)*tx-math.sin(a)*ty
        ly=y+math.sin(a)*tx+math.cos(a)*ty
        start=self.cell(lx,ly)
        free,hits=set(),set()
        for i,r in enumerate(scan.ranges):
            if r==float('inf'):r=scan.range_max
            if not math.isfinite(r) or r<scan.range_min or r>scan.range_max:continue
            hit=r<min(8.,scan.range_max-.05)
            r=min(r,8.)
            theta=a+la+scan.angle_min+i*scan.angle_increment
            end=self.cell(lx+r*math.cos(theta),ly+r*math.sin(theta))
            cells=list(line_cells(start,end))
            free.update(cells[:-1] if hit else cells)
            if hit:hits.add(end)
        for c in free-hits:self.grid[c]=max(-5,self.grid.get(c,0)-1)
        for c in hits:self.grid[c]=min(6,self.grid.get(c,0)+3)
        self.last_map_pose=pose;self.last_map_time=now

    def plan(self,pose,now):
        start=self.cell(pose[0],pose[1])
        occupied={c for c,v in self.grid.items() if v>0}
        self.blocked={(x+dx,y+dy) for x,y in occupied for dx,dy in self.inflation}
        self.free={c for c,v in self.grid.items() if v<0 and c not in self.blocked}
        risk={}
        offsets=[(dx,dy,max(0.,1.-math.hypot(dx,dy)*self.res/.55))
                 for dx in range(-5,6) for dy in range(-5,6)]
        for x,y in occupied:
            for dx,dy,value in offsets:
                c=(x+dx,y+dy)
                if value>risk.get(c,0.):risk[c]=value
        self.last_plan=now
        self.blacklist=[(g,t) for g,t in self.blacklist if now-t<60.]
        if start not in self.free:
            # The start cell is often "not free" only because (a) it was never
            # crossed by a ray yet (laser is offset from base center) or (b) it
            # lies inside the 0.225 m planning inflation near a wall. Neither
            # means the robot is trapped: relax around the robot with the real
            # footprint radius, and let the risk cost pull the path off the wall.
            hard={(x+dx,y+dy) for x,y in occupied for dx,dy in self.hard_inflation}
            reach=math.ceil(.40/self.res)
            for dx in range(-reach,reach+1):
                for dy in range(-reach,reach+1):
                    c=(start[0]+dx,start[1]+dy)
                    if (math.hypot(dx,dy)*self.res<=.40 and self.grid.get(c,0)<0
                            and c not in hard):
                        self.free.add(c)
            if start not in hard:
                self.free.add(start)
        if start not in self.free:
            # Genuinely inside the footprint margin of an obstacle.
            self.path=[];self.mode='LOCAL_CLEARANCE';return
        self.mode='PLAN'  # never leave a stale LOCAL_CLEARANCE label behind
        # Dijkstra over known free space; never plan through an unobserved cell.
        dist={start:0.};parent={start:None};queue=[(0.,start)]
        steps=[(dx,dy,math.hypot(dx,dy)*self.res) for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy]
        while queue:
            d,c=heapq.heappop(queue)
            if d!=dist[c]:continue
            for dx,dy,cost in steps:
                n=(c[0]+dx,c[1]+dy)
                if n not in self.free:continue
                if dx and dy and ((c[0]+dx,c[1]) not in self.free or (c[0],c[1]+dy) not in self.free):continue
                nd=d+cost*(1.+5.*risk.get(n,0.))
                if nd<dist.get(n,float('inf')):
                    dist[n]=nd;parent[n]=c;heapq.heappush(queue,(nd,n))
        if self.goal in dist:
            gx,gy=self.center(self.goal)
            if math.hypot(gx-pose[0],gy-pose[1])>.30 and not self.avoided(self.goal):
                target=self.goal;self.mode='FOLLOW_GOAL'
            else:target=None
        else:target=None
        if target is None:
            frontiers={c for c in dist if dist[c]>.45 and self.is_frontier(c)}
            candidates=[]
            while frontiers:
                seed=frontiers.pop();cluster=[seed];pending=[seed]
                while pending:
                    c=pending.pop()
                    for dx,dy,_ in steps:
                        n=(c[0]+dx,c[1]+dy)
                        if n in frontiers:frontiers.remove(n);cluster.append(n);pending.append(n)
                if len(cluster)<3:continue
                usable=[c for c in cluster if not self.avoided(c)]
                if not usable:continue
                c=min(usable,key=lambda p:dist[p])
                wx,wy=self.center(c)
                visit=sum(self.visits.get((int(math.floor(wx/.4))+dx,int(math.floor(wy/.4))+dy),0)
                          for dx in (-1,0,1) for dy in (-1,0,1))
                score=dist[c]+2.*risk.get(c,0.)-.025*min(len(cluster),40)+.7*visit
                candidates.append((score,c))
            self.frontier_count=len(candidates)
            if candidates:target=min(candidates)[1];self.mode='EXPLORE_FRONTIER'
            else:
                # Observe occluded corners from a new reachable vantage point.
                options=[]
                for c,d in dist.items():
                    if d<.8 or self.avoided(c):continue
                    wx,wy=self.center(c)
                    key=(int(math.floor(wx/.4)),int(math.floor(wy/.4)))
                    options.append((self.visits.get(key,0)*3.-.3*min(d,10.)-.7*math.hypot(wx,wy),c))
                target=min(options)[1] if options else None
                self.mode='NEW_VIEWPOINT' if target else 'NO_REACHABLE_FRONTIER'
        self.goal=target;self.path=[]
        if target is not None:
            c=target
            while c is not None:self.path.append(c);c=parent[c]
            self.path.reverse()

    def is_frontier(self,c):
        x,y=c
        return any((x+dx,y+dy) not in self.grid for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)))

    def avoided(self,c):
        return any(math.hypot(c[0]-g[0],c[1]-g[1])*self.res<.6 for g,_ in self.blacklist)

    def command(self,scan,pose,laser_pose,now, integrate=True):
        if integrate:self.integrate(scan,pose,laser_pose,now)
        x,y,yaw=pose
        visit=(int(math.floor(x/.4)),int(math.floor(y/.4)))
        if visit!=self.last_visit:self.visits[visit]+=1;self.last_visit=visit
        if self.anchor is None:self.anchor=(now,x,y)
        elif math.hypot(x-self.anchor[1],y-self.anchor[2])>.20:self.anchor=(now,x,y)
        elif now-self.anchor[0]>18.:
            if self.goal is not None:self.blacklist.append((self.goal,now))
            self.goal=None;self.path=[];self.last_plan=-1e9;self.anchor=(now,x,y)
        if now-self.last_plan>2. or not self.path:self.plan(pose,now)
        if not self.path and self.mode=='LOCAL_CLEARANCE':
            return escape_command(scan_points(scan,laser_pose),scan,laser_pose[2])
        if not self.path:
            # A scan rotation can expose a doorway; the outer safety filter checks it.
            return 0.,.35
        start=self.cell(x,y)
        target=None
        for c in self.path:
            wx,wy=self.center(c)
            d=math.hypot(wx-x,wy-y)
            if d<=.65 and all(p in self.free for p in line_cells(start,c)):
                target=(wx,wy)
            elif target is not None:break
        if target is None:
            self.path=[];return 0.,0.
        if math.hypot(target[0]-x,target[1]-y)<.04:
            if self.goal is not None:self.blacklist.append((self.goal,now))
            self.goal=None;self.path=[];return 0.,0.
        error=wrap(math.atan2(target[1]-y,target[0]-x)-yaw)
        w=clamp(1.5*error,-.5,.5)
        v=0. if abs(error)>.55 else min(.13*max(.4,math.cos(error)), math.hypot(target[0]-x,target[1]-y))
        for t in (.1,.2,.3,.4,.5,.6):
            bx,by=arc_position(v,w,t)
            c=self.cell(x+math.cos(yaw)*bx-math.sin(yaw)*by,
                        y+math.sin(yaw)*bx+math.cos(yaw)*by)
            if c not in self.free:
                v=0.;break
        return v,w
