#!/usr/bin/env python3
"""离线对比 /aruco/pose 板姿态偏航与 Gazebo 真值小车偏航。
用法: python3 yaw_pose_check.py <bag_dir>
"""
import sys, math, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import open_db
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import TrajectorySetpoint
import numpy as np

def quat_to_R(q):
    x,y,z,w=q
    n=x*x+y*y+z*z+w*w
    if n<1e-12: return np.eye(3)
    s=2.0/n
    return np.array([
        [1-s*(y*y+z*z), s*(x*y-z*w), s*(x*z+y*w)],
        [s*(x*y+z*w), 1-s*(x*x+z*z), s*(y*z-x*w)],
        [s*(x*z-y*w), s*(y*z+x*w), 1-s*(x*x+y*y)]])

def yaw_R(R): return math.atan2(R[1,0],R[0,0])
def wrapd(a): return (a+180)%360-180
# static base_link -> camera_down_link
q_bc=(0.0,0.7071080798594735,0.0,0.7071054825112363)
R_bc=quat_to_R(q_bc)
bag=sys.argv[1]; con=open_db(bag); topics=dict(con.execute('select id,name from topics'))
rows=con.execute('select topic_id,timestamp,data from messages order by timestamp').fetchall()
logs=[]; ms=[]; poses=[]; sps=[]
for tid,t,data in rows:
    nm=topics[tid]; tt=t/1e9
    if nm=='/rosout':
        m=deserialize_message(data,Log)
        if any(k in m.msg for k in ['捕获','开始下降','到达可见','末段','转 PX4 LAND','已落地并上锁']): logs.append((tt,m.msg))
    elif nm=='/gazebo/model_states':
        m=deserialize_message(data,ModelStates); d={n:p for n,p in zip(m.name,m.pose)}
        if 'turtlebot3_waffle' in d and 'iris_downcam' in d:
            c=d['turtlebot3_waffle']; u=d['iris_downcam']
            Rc=quat_to_R((c.orientation.x,c.orientation.y,c.orientation.z,c.orientation.w))
            Ru=quat_to_R((u.orientation.x,u.orientation.y,u.orientation.z,u.orientation.w))
            ms.append((tt,yaw_R(Rc),Ru,c.position.x,c.position.y,u.position.x,u.position.y))
    elif nm=='/aruco/pose':
        m=deserialize_message(data,PoseStamped); o=m.pose.orientation
        poses.append((tt,o.x,o.y,o.z,o.w,m.pose.position.x,m.pose.position.y,m.pose.position.z))
    elif nm=='/fmu/in/trajectory_setpoint':
        m=deserialize_message(data,TrajectorySetpoint); sps.append((tt,m.yaw,m.velocity[0],m.velocity[1]))
sps=np.array(sps)
# For poses compute board yaw in world ENU using nearest model_states drone R (store separately)
ms_t=np.array([a[0] for a in ms]); ms_cart=np.array([a[1] for a in ms]); ms_drone=np.array([a[2] for a in ms])
# easier: interpolate/nearest R
pose_rows=[]
for p in poses:
    tt=p[0]; j=np.argmin(np.abs(ms_t-tt)); R_wb=ms_drone[j]
    R_board_cam=quat_to_R(p[1:5])
    R_wc=R_wb@R_bc
    R_wboard=R_wc@R_board_cam
    yaw=yaw_R(R_wboard)
    # board normal (z axis) in world
    z=R_wboard[:,2]
    pose_rows.append((tt,math.degrees(yaw),z[0],z[1],z[2],p[5],p[6],p[7],ms_cart[j]))
pr=np.array(pose_rows)
tcap=next(t for t,s in logs if '捕获' in s)
print('tcap',tcap,'n_pose',len(pr))
# logs
for t,s in logs:
    if t>=tcap: print('log',round(t-tcap,2),s.strip())
# early print every .25 sec using nearest pose and cart
if __import__('os').environ.get('SUMMARY')!='1': print('\nEARLY: dt pose_yaw_ENU cart_yaw_ENU err(drone? board-cart) normal_z | veldir_NED_deg | cmd_ENU')
for dt in np.arange(0,12.01,0.25):
    t=tcap+dt
    if len(pr)==0: break
    i=np.argmin(np.abs(pr[:,0]-t)); j=np.argmin(np.abs(ms_t-t))
    if abs(pr[i,0]-t)>0.3: continue
    cart=math.degrees(ms_cart[j]); py=pr[i,1]; err=wrapd(py-cart)
    # cmd and vel dir from sp nearest
    if len(sps):
        k=np.argmin(np.abs(sps[:,0]-t)); vx,vy=sps[k,2],sps[k,3]
        cmd=90-math.degrees(sps[k,1]) if np.isfinite(sps[k,1]) else float('nan')
        vd=math.degrees(math.atan2(vy,vx)) if np.isfinite(vx) and np.isfinite(vy) else float('nan')
    else: cmd=vd=float('nan')
    print(f'{dt:5.2f} {py:7.1f} {cart:7.1f} {err:7.1f} nz={pr[i,4]:6.2f} | {vd:7.1f} | {cmd:7.1f}')
# stats whole active and by phases
t_desc=next((t for t,s in logs if '开始下降' in s and t>tcap),None)
t_hold=next((t for t,s in logs if '到达可见' in s and t>tcap),None)
t_final=next((t for t,s in logs if '开始末段' in s and t>tcap),None)
t_land=next((t for t,s in logs if '转 PX4 LAND' in s and t>tcap),None)
def st(name,a,b):
    if a is None or b is None: return
    sel=pr[(pr[:,0]>=a)&(pr[:,0]<b)]
    if len(sel)==0: print(name,'none'); return
    err=np.array([wrapd(e) for e in sel[:,1]-np.degrees(sel[:,8])])
    print(f'{name} n={len(err)} boardYaw-cart med={np.median(err):.2f} mean={np.mean(err):.2f} std={np.std(err):.2f} p95abs={np.percentile(np.abs(err),95):.2f} maxabs={np.max(np.abs(err)):.2f} normal_z med={np.median(sel[:,4]):.3f}')
st('EARLY0-5',tcap,tcap+5); st('DESC',t_desc,t_hold); st('HOLD',t_hold,t_final); st('FINAL',t_final,t_land)
if __import__('os').environ.get('SUMMARY')!='1': print('\nFULL every 0.5s: dt board_yaw cart_yaw err normal_z')
for t in np.arange(tcap, tcap+31, 0.5):
    i=np.argmin(np.abs(pr[:,0]-t)); j=np.argmin(np.abs(ms_t-t))
    if abs(pr[i,0]-t)>0.3: continue
    print(f'{t-tcap:5.1f} {pr[i,1]:7.1f} {math.degrees(ms_cart[j]):7.1f} {wrapd(pr[i,1]-math.degrees(ms_cart[j])):7.1f} {pr[i,4]:6.2f}')
