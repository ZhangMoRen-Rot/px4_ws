#!/usr/bin/env python3
"""分析一个 ROS bag：阶段时间、水平误差、偏航误差、pose 间隔和 LAND 后偏移。
用法: python3 analyze_yaw3.py <bag_dir>
"""
import sys, math, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import open_db
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from gazebo_msgs.msg import ModelStates
from px4_msgs.msg import VehicleOdometry, TrajectorySetpoint
import numpy as np
bag=sys.argv[1]; con=open_db(bag)
topics=dict(con.execute('select id,name from topics'))
rows=con.execute("select topic_id,timestamp,data from messages order by timestamp").fetchall()
logs=[]; ms=[]; sps=[]; ods=[]; poses=[]
def yaw_q(x,y,z,w): return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi
def unwrap_deg(deg): return np.degrees(np.unwrap(np.radians(np.array(deg))))
for tid,t,data in rows:
 nm=topics[tid]; tt=t/1e9
 if nm=='/rosout':
  m=deserialize_message(data,Log)
  if any(k in m.msg for k in ['捕获','开始下降','到达可见','保持低空','末段','落点','上锁','任务结束','标记恢复','失败','开始对准','跟踪稳定']): logs.append((tt,m.msg))
 elif nm=='/gazebo/model_states':
  m=deserialize_message(data,ModelStates); d={n:p for n,p in zip(m.name,m.pose)}
  if 'turtlebot3_waffle' in d and 'iris_downcam' in d:
   c=d['turtlebot3_waffle']; u=d['iris_downcam']
   ms.append((tt,c.position.x,c.position.y,c.position.z,yaw_q(c.orientation.x,c.orientation.y,c.orientation.z,c.orientation.w),u.position.x,u.position.y,u.position.z,yaw_q(u.orientation.x,u.orientation.y,u.orientation.z,u.orientation.w)))
 elif nm=='/fmu/out/vehicle_odometry':
  m=deserialize_message(data,VehicleOdometry); q=m.q
  ods.append((tt,m.position[0],m.position[1],m.position[2],yaw_q(q[1],q[2],q[3],q[0])))
 elif nm=='/fmu/in/trajectory_setpoint':
  m=deserialize_message(data,TrajectorySetpoint)
  sps.append((tt,m.position[0],m.position[1],m.position[2],m.yaw,m.velocity[0],m.velocity[1]))
 elif nm=='/aruco/pose':
  from geometry_msgs.msg import PoseStamped
  m=deserialize_message(data,PoseStamped); poses.append((tt,m.pose.position.x,m.pose.position.y,m.pose.position.z))
msa=np.array(ms); oda=np.array(ods); spa=np.array(sps)
# sort by time
for a in [msa,oda,spa]:
 pass
# unwrap yaw
msa_c=np.column_stack([msa[:,0],unwrap_deg(np.degrees(msa[:,4])),unwrap_deg(np.degrees(msa[:,8]))])
# unwrap cmd: drop nan
sf=np.isfinite(spa[:,4]); spt=spa[sf,0]; spc=unwrap_deg(np.degrees(spa[sf,4])); spvx=spa[sf,5]; spvy=spa[sf,6]
# unwrap odom
odc=unwrap_deg(np.degrees(oda[:,4]))
def stats(a):
 a=np.asarray(a); return f'n={len(a)} med={np.median(a):.2f} p95={np.percentile(a,95):.2f} min={np.min(a):.2f} max={np.max(a):.2f}' if len(a) else 'none'
# phases
def find(k): return next((t for t,s in logs if k in s and t>1790000000),None)
t_desc=find('开始下降'); t_hold=find('到达可见高度'); t_final=find('开始末段下降'); t_land=find('转 PX4 LAND'); t_disarm=find('已落地并上锁')
print('phase times',t_desc,t_hold,t_final,t_land,t_disarm)
def phase(name,a,b):
 if a is None or b is None: return
 sel=msa[(msa[:,0]>=a)&(msa[:,0]<b)]
 if len(sel)==0: print(name,'none'); return
 herr=np.hypot(sel[:,5]-sel[:,1],sel[:,6]-sel[:,2])*100
 cmd=90.0-np.interp(sel[:,0],spt,spc); cart=np.interp(sel[:,0],msa[:,0],msa_c[:,1]); drone=np.interp(sel[:,0],msa[:,0],msa_c[:,2])
 print(f'{name} xy cm n={len(sel)} med={np.median(herr):.2f} p95={np.percentile(herr,95):.2f} max={herr.max():.2f}')
 print('  cmd-cart deg',stats(np.degrees(wrap(np.radians(cmd-cart)))))
 print('  drone-cart deg',stats(np.degrees(wrap(np.radians(drone-cart)))))
 print('  drone-cmd deg',stats(np.degrees(wrap(np.radians(drone-cmd)))))
 print('  yaw start/end deg cmd %.1f->%.1f cart %.1f->%.1f drone %.1f->%.1f'%(cmd[0],cmd[-1],cart[0],cart[-1],drone[0],drone[-1]))
phase('DESC',t_desc,t_hold); phase('HOLD',t_hold,t_final); phase('FINAL',t_final,t_land)
# overall active yaw window
if len(spt):
 sel=msa[(msa[:,0]>=spt[0])&(msa[:,0]<=spt[-1])]
 cmd=90.0-np.interp(sel[:,0],spt,spc); cart=np.interp(sel[:,0],msa[:,0],msa_c[:,1]); drone=np.interp(sel[:,0],msa[:,0],msa_c[:,2])
 print('ACTIVE',spt[0],spt[-1])
 print('  cmd-cart deg',stats(np.degrees(wrap(np.radians(cmd-cart)))))
 print('  drone-cart deg',stats(np.degrees(wrap(np.radians(drone-cart)))))
 print('  drone-cmd deg',stats(np.degrees(wrap(np.radians(drone-cmd)))))
# poses/gaps
pt=np.sort(np.array([p[0] for p in poses])); gaps=np.diff(pt)
print('pose n',len(pt),'gap med',round(np.median(gaps),3),'max',round(gaps.max(),3),'gaps>0.5',[(round(pt[i],2),round(gaps[i],2)) for i in range(len(gaps)) if gaps[i]>0.5][:10])
# LAND phase offset
if t_land and t_disarm:
 sel=msa[(msa[:,0]>=t_land)&(msa[:,0]<=t_disarm)]
 herr=np.hypot(sel[:,5]-sel[:,1],sel[:,6]-sel[:,2])*100; dz=(sel[:,7]-sel[:,3])*100
 print('LAND xy cm',stats(herr),'dz cm',stats(dz))
