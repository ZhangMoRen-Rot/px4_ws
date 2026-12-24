#!/usr/bin/env python3
"""分析捕获目标后启动过渡段：setpoint 位置/速度/加速度/偏航/角速度。
用法: python3 analyze_startup.py [bag_dir]  （省略时取 ~/px4_ws/bags 下最新目录）
"""
import sys, math, os, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import open_db
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from px4_msgs.msg import VehicleOdometry, TrajectorySetpoint, VehicleStatus
from geometry_msgs.msg import PoseStamped
import numpy as np
bag=sys.argv[1] if len(sys.argv)>1 else sorted(glob.glob(os.path.expanduser('~/px4_ws/bags/*')))[-1]
con=open_db(bag)
topics=dict(con.execute('select id,name from topics'))
rows=con.execute("select topic_id,timestamp,data from messages order by timestamp").fetchall()
logs=[]; sps=[]; ods=[]; poses=[]
for tid,t,data in rows:
    nm=topics[tid]; tt=t/1e9
    if nm=='/rosout':
        m=deserialize_message(data,Log)
        if any(k in m.msg for k in ['捕获','开始下降','到达可见','保持低空','末段','落点','上锁','任务结束','失败','开始对准','跟踪稳定','已爬升','开始搜索']):
            logs.append((tt,m.msg))
    elif nm=='/fmu/in/trajectory_setpoint':
        m=deserialize_message(data,TrajectorySetpoint)
        sps.append((tt,*m.position,*m.velocity,*m.acceleration,m.yaw,m.yawspeed))
    elif nm=='/fmu/out/vehicle_odometry':
        m=deserialize_message(data,VehicleOdometry)
        ods.append((tt,*m.position,*m.velocity,m.q[0],m.q[1],m.q[2],m.q[3]))
    elif nm=='/aruco/pose':
        m=deserialize_message(data,PoseStamped)
        poses.append((tt,m.pose.position.x,m.pose.position.y,m.pose.position.z))
logs.sort(); sps=np.array(sps); ods=np.array(ods); poses=np.array(poses)
for t,s in logs: print(f'{t:.2f} {s}')
# first pose time and capture time
t_cap=next((t for t,s in logs if '捕获' in s), None)
t_desc=next((t for t,s in logs if '开始下降' in s), None)
t_align=next((t for t,s in logs if '开始对准' in s), None)
print('t_align,cap,desc',t_align,t_cap,t_desc,'pose first',poses[0,0] if len(poses) else None)
if t_cap is None: sys.exit()
# setpoint samples around t_cap -1 to +8 s
sel=(sps[:,0]>=t_cap-1)&(sps[:,0]<=t_cap+8)
ss=sps[sel]
print('sp cols: t,pos3,vel3,acc3,yaw,yawspeed')
print('n',len(ss))
# print stats per window
for name,a,b in [('pre',t_cap-1,t_cap),('0-1s',t_cap,t_cap+1),('1-2s',t_cap+1,t_cap+2),('2-4s',t_cap+2,t_cap+4),('4-8s',t_cap+4,t_cap+8)]:
    q=ss[(ss[:,0]>=a)&(ss[:,0]<b)]
    if not len(q): continue
    vel=np.hypot(q[:,4],q[:,5]); acc=np.hypot(q[:,7],q[:,8]); yaw=np.degrees(np.unwrap(np.arctan2(np.sin(q[:,10]),np.cos(q[:,10]))))
    print(f'{name}: v med {np.median(vel):.3f} max {vel.max():.3f} ; a med {np.median(acc):.3f} p95 {np.percentile(acc,95):.3f} max {acc.max():.3f} ; yawrange {yaw.min():.1f}..{yaw.max():.1f} ; yawrate med {np.median(q[:,11]):.3f} minmax {q[:,11].min():.2f},{q[:,11].max():.2f}')
# print first 60 samples after capture every sample for velocity/acc/pos/yaw
print('\nsamples after t_cap:')
for r in ss[ss[:,0]>=t_cap-0.2][:80]:
    print(f'{r[0]-t_cap:6.2f} pos=({r[1]:6.2f},{r[2]:6.2f},{r[3]:5.2f}) v=({r[4]:6.2f},{r[5]:6.2f}) a=({r[7]:6.2f},{r[8]:6.2f}) yaw={np.degrees(r[10]):6.1f} yr={r[11]:5.2f}')
