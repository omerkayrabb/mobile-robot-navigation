import math,sys,time
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hw3_explorer import RoomExplorer
from hw3_logic import wrap,arc_position,scan_points,motion_clear,escape_command

# A 5x4 m office, 0.8 m doorway, corridor, and optional desk. No ground truth
# coordinates are exposed to the explorer; it receives only synthetic LiDAR/odom.
walls=[(0,0,5,0),(0,0,0,4),(0,4,5,4),(5,0,5,1.6),(5,2.4,5,4),
       (5,1.6,5,1),(5,2.4,5,3),(5,1,12,1),(5,3,12,3),(12,1,12,3)]
def scan_world(x,y,yaw,segments):
    angles=np.arange(360)*math.pi/180+yaw
    ux,uy=np.cos(angles),np.sin(angles)
    lx,ly=x-.032*math.cos(yaw),y-.032*math.sin(yaw)
    ranges=np.full(360,15.)
    for x1,y1,x2,y2 in segments:
        vx,vy=x2-x1,y2-y1
        denom=ux*vy-uy*vx
        with np.errstate(divide='ignore',invalid='ignore'):
            t=((x1-lx)*vy-(y1-ly)*vx)/denom
            u=((x1-lx)*uy-(y1-ly)*ux)/denom
        ranges=np.where((abs(denom)>1e-10)&(t>=.12)&(u>=0)&(u<=1),np.minimum(ranges,t),ranges)
    return NS(ranges=ranges.tolist(),angle_min=0.,angle_increment=math.pi/180,range_min=.12,range_max=15.)
def collision_distance(x,y,segments):
    distances=[]
    for x1,y1,x2,y2 in segments:
        vx,vy=x2-x1,y2-y1
        u=max(0,min(1,((x-x1)*vx+(y-y1)*vy)/(vx*vx+vy*vy)))
        distances.append(math.hypot(x-x1-u*vx,y-y1-u*vy))
    return min(distances)
def run(start,desk=False,verbose=False,door_width=.8,noise=0.):
    segments=[tuple((2.-door_width/2 if v==1.6 else 2.+door_width/2 if v==2.4 else v) for v in seg) for seg in walls]
    rng=np.random.default_rng(24)
    if desk:segments += [(2,1,3,1),(3,1,3,2),(3,2,2,2),(2,2,2,1)]
    x,y,yaw=start;x0,y0,a0=start
    explorer=RoomExplorer();dt=.2;mind=10.;recovery=False
    for step in range(1800):
        now=step*dt
        scan=scan_world(x,y,yaw,segments)
        if noise: scan.ranges=np.clip(np.asarray(scan.ranges)+rng.normal(0,noise,360),.12,15.).tolist()
        dx,dy=x-x0,y-y0
        odom=(math.cos(a0)*dx+math.sin(a0)*dy,-math.sin(a0)*dx+math.cos(a0)*dy,wrap(yaw-a0))
        v,w=explorer.command(scan,odom,(-.032,0.,0.),now)
        points=scan_points(scan,(-.032,0.,0.))
        closest=min((math.hypot(*p) for p in points),default=10.)
        if closest<.20:recovery=True
        if recovery and closest>=.25:recovery=False
        if recovery:v,w=escape_command(points,scan)
        choices=[(v*s,w*s) for s in (1.,.5,.25)]+[(0.,w)]
        v,w=next(((v,w) for v,w in choices if motion_clear(points,v,w)),(0.,0.))
        bx,by=arc_position(v,w,dt)
        x+=math.cos(yaw)*bx-math.sin(yaw)*by
        y+=math.sin(yaw)*bx+math.cos(yaw)*by
        yaw=wrap(yaw+w*dt)
        mind=min(mind,collision_distance(x,y,segments))
        if mind<.105:raise AssertionError(('collision',start,now,mind))
        if verbose and step%100==0:print(round(now),round(x,2),round(y,2),explorer.mode,explorer.goal,len(explorer.grid),'vw',round(v,2),round(w,2),'near',round(closest,3),'yaw',round(yaw,2),'path',explorer.path[:3],'start',explorer.cell(odom[0],odom[1]),flush=True)
        if x>5.45 and 1.1<y<2.9:
            print('PASS',start,'desk',desk,'exit_seconds',round(now,1),'minimum_clearance',round(mind,3),flush=True)
            return True
    print('FAIL',start,'desk',desk,'last',x,y,explorer.mode,flush=True)
    return False
if __name__=='__main__':
    cases=[((1.,1.,0.),False,.8,0),((1.,3.,2.4),False,.8,0),
           ((4.,.6,-1.5),False,.8,0),((1.,1.,.7),True,.8,0),
           ((.7,3.3,-.8),True,.8,.005),((3.7,3.2,math.pi),False,.6,.005),
           ((.8,.8,1.7),False,.6,0),((4.,2.,2.8),True,.7,.005)]
    results=[run(start,desk,'--verbose' in sys.argv,width,noise) for start,desk,width,noise in cases]
    assert all(results),results
