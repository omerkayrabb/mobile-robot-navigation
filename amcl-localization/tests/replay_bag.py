#!/usr/bin/env python3
"""Offline scan-motion check; requires rosbags, does not run AMCL or command ROS."""
import argparse,json,math,sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hw3_scan_motion import ScanMotion

def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
parser=argparse.ArgumentParser()
parser.add_argument('bag',type=Path)
parser.add_argument('--robot',default='omer_bekar_tb3')
parser.add_argument('--laser-x',type=float,required=True,help='Actual base_scan TF offset in metres')
parser.add_argument('--laser-y',type=float,default=0.)
parser.add_argument('--laser-yaw',type=float,default=0.)
a=parser.parse_args();odom=[];scans=[]
with AnyReader([a.bag]) as reader:
    for c,t,b in reader.messages():
        if c.topic=='/'+a.robot+'/odom':
            m=reader.deserialize(b,c.msgtype);p=m.pose.pose
            odom.append([stamp(m),p.position.x,p.position.y,yaw(p.orientation)])
        elif c.topic=='/'+a.robot+'/scan':
            scans.append(reader.deserialize(b,c.msgtype))
o=np.asarray(odom);o[:,3]=np.unwrap(o[:,3]);motion=ScanMotion();errors=[];worst_streak=0;processed=0
for scan in scans:
    t=stamp(scan)
    if t<o[0,0] or t>o[-1,0]:continue
    raw=[np.interp(t,o[:,0],o[:,i]) for i in (1,2,3)]
    motion.update(scan,raw,(a.laser_x,a.laser_y,a.laser_yaw),t)
    processed+=1;errors.append(motion.error);worst_streak=max(worst_streak,motion.bad_streak)
print(json.dumps({'processed_scans':processed,'accepted_updates':motion.accepted,
                  'rejected_updates':motion.rejected,'longest_rejection_streak':worst_streak,
                  'median_matching_residual_m':float(np.median(errors)),
                  'p95_matching_residual_m':float(np.quantile(errors,.95)),
                  'limitations':'Offline odometry interpolation; no TF replay, AMCL replay, new path execution or ground truth.'},indent=2))
