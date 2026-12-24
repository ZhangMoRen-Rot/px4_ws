#!/usr/bin/env python3
"""列出 bag 中 topic 时间范围、任务日志、setpoint/odom 时间范围。
用法: python3 check_bag_times.py [bag_dir]  （省略时取 ~/px4_ws/bags 下最新目录）
"""
import sys, os, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import open_db
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from px4_msgs.msg import TrajectorySetpoint, VehicleOdometry
bag=sys.argv[1] if len(sys.argv)>1 else sorted(glob.glob(os.path.expanduser('~/px4_ws/bags/*')))[-1]
con=open_db(bag); topics=dict(con.execute('select id,name from topics'))
rows=con.execute("select topic_id,timestamp,data from messages order by timestamp").fetchall()
logs=[]; sp=[]; od=[]; topic_times={}
for tid,t,data in rows:
    nm=topics[tid]; tt=t/1e9
    topic_times.setdefault(nm,[tt,tt,0]); topic_times[nm][0]=min(topic_times[nm][0],tt); topic_times[nm][1]=max(topic_times[nm][1],tt); topic_times[nm][2]+=1
    if nm=='/rosout':
        m=deserialize_message(data,Log)
        if '[MISSION]' in m.msg or '偏航' in m.msg or '任务' in m.msg or '下降' in m.msg or '落点' in m.msg or '捕获' in m.msg:
            logs.append((tt,m.msg.strip().replace('\n',' | ')))
    elif nm=='/fmu/in/trajectory_setpoint': sp.append(tt)
    elif nm=='/fmu/out/vehicle_odometry': od.append(tt)
print('topic ranges:')
for k,v in topic_times.items(): print(k, v)
print('logs',len(logs))
for t,s in logs[:40]: print(f'{t:.2f} {s[:160]}')
print('sp range',min(sp),max(sp),'n',len(sp))
print('od range',min(od),max(od),'n',len(od))
