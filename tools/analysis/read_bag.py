#!/usr/bin/env python3
"""快速查看 bag 中的关键日志和 /aruco/pose、model_states 数量。
用法: python3 read_bag.py <bag_dir>
"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import *
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Clock
bag=sys.argv[1]; con=open_db(bag)
topics=dict(con.execute('select id,name from topics'))
rows=con.execute("select m.topic_id,m.timestamp,m.data from messages m where m.topic_id in (select id from topics where name in ('/rosout','/aruco/pose','/gazebo/model_states'))").fetchall()
logs=[]; poses=[]; ms=[]
for tid,t,data in rows:
    nm=topics[tid]
    if nm=='/rosout':
        try: m=deserialize_message(data,Log)
        except Exception as e: continue
        if any(k in m.msg for k in ['捕获','开始下降','到达可见','保持低空','末段','落点','上锁','任务','标记恢复','丢弃野值','失败','开始对准','跟踪稳定','下降中','升至','标记恢复']):
            logs.append((t/1e9,m.name,m.msg))
    elif nm=='/aruco/pose':
        try:
            m=deserialize_message(data,PoseStamped)
            poses.append((t/1e9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.position.x,m.pose.position.y,m.pose.position.z))
        except Exception as e: print('poseerr',e)
    elif nm=='/gazebo/model_states':
        try:
            m=deserialize_message(data,ModelStates)
            d={n:p for n,p in zip(m.name,m.pose)}
            if 'iris_downcam' in d and 'turtlebot3_waffle' in d:
                ms.append((t/1e9,d['turtlebot3_waffle'].position.x,d['turtlebot3_waffle'].position.y,d['turtlebot3_waffle'].position.z,d['iris_downcam'].position.x,d['iris_downcam'].position.y,d['iris_downcam'].position.z))
        except Exception as e: print('mserr',e)
logs.sort()
for t,n,s in logs: print(f'{t:.2f} [{n}] {s}')
print('poses',len(poses),'models',len(ms))
