#!/usr/bin/env python3
"""Check a proposed AMCL pose against the static map and actual laser rays."""
import math
import numpy as np


class MapConsistency:
    def __init__(self,msg):
        self.res=msg.info.resolution
        self.w,self.h=msg.info.width,msg.info.height
        self.ox,self.oy=msg.info.origin.position.x,msg.info.origin.position.y
        q=msg.info.origin.orientation
        self.oa=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.grid=np.asarray(msg.data,dtype=np.int16).reshape(self.h,self.w)
        occupied=self.grid>=65
        self.near=np.zeros_like(occupied)
        radius=int(math.ceil(.25/self.res))
        for dy in range(-radius,radius+1):
            for dx in range(-radius,radius+1):
                if math.hypot(dx,dy)*self.res>.25:continue
                ys,ye=max(0,-dy),min(self.h,self.h-dy)
                xs,xe=max(0,-dx),min(self.w,self.w-dx)
                self.near[ys+dy:ye+dy,xs+dx:xe+dx] |= occupied[ys:ye,xs:xe]

    def cells(self,x,y):
        dx,dy=x-self.ox,y-self.oy
        ix=np.floor((math.cos(self.oa)*dx+math.sin(self.oa)*dy)/self.res).astype(int)
        iy=np.floor((-math.sin(self.oa)*dx+math.cos(self.oa)*dy)/self.res).astype(int)
        valid=(ix>=0)&(ix<self.w)&(iy>=0)&(iy<self.h)
        return ix,iy,valid

    def score(self,scan,pose,laser_pose):
        x,y,a=pose;tx,ty,la=laser_pose
        ids=np.arange(0,len(scan.ranges),4)
        ranges=np.asarray(scan.ranges)[ids]
        valid=np.isfinite(ranges)&(ranges>=max(.20,scan.range_min))&(ranges<min(14.8,scan.range_max-.05))
        ids,ranges=ids[valid],ranges[valid]
        if len(ids)<20:return 0.,0.
        angle=a+la+scan.angle_min+ids*scan.angle_increment
        lx=x+math.cos(a)*tx-math.sin(a)*ty
        ly=y+math.sin(a)*tx+math.cos(a)*ty
        ex,ey=lx+ranges*np.cos(angle),ly+ranges*np.sin(angle)
        ix,iy,valid=self.cells(ex,ey)
        hits=np.zeros(len(ids),dtype=bool)
        hits[valid]=self.near[iy[valid],ix[valid]]
        fractions=np.array([.2,.4,.6,.8])[:,None]
        rx=lx+fractions*(ex-lx);ry=ly+fractions*(ey-ly)
        ix,iy,valid=self.cells(rx.ravel(),ry.ravel())
        clear=np.zeros(valid.shape,dtype=bool)
        clear[valid]=(self.grid[iy[valid],ix[valid]]>=0)&(self.grid[iy[valid],ix[valid]]<65)
        return float(hits.mean()),float(clear.mean())
