import rclpy, time, subprocess, sys, os, signal
from rclpy.node import Node
from rcl_interfaces.msg import Log
PAUSE = float(sys.argv[1]) if len(sys.argv)>1 else 4.5
class D(Node):
    def __init__(self):
        super().__init__('loss_driver')
        self.create_subscription(Log,'/rosout',self.cb,100)
        self.paused=False; self.pause_t=0.0; self.resumed_t=0.0; self.done=False; self.t0=time.time()
        self.create_timer(0.05,self.tick)
    def cb(self,m):
        s=m.msg
        if any(k in s for k in ['丢失','重捕','重新捕获','标记','开始下降','到达','末段','LAND','降落','上锁','任务','安全降落','超时','重置']):
            print(f'{time.time()-self.t0:6.2f} [{m.name}] {s}', flush=True)
        if not self.paused and '到达可见高度' in s:
            self.paused=True; self.pause_t=time.time()
            r=subprocess.run(['pgrep','-x','aruco_detector'],capture_output=True,text=True)
            print('HOLD detected, detector pids:', r.stdout.strip(), flush=True)
            subprocess.run(['pkill','-STOP','-x','aruco_detector'])
            print('STOP sent', flush=True)
        if not self.done and any(k in s for k in ['已落地并上锁','任务结束','转安全降落']):
            print('DONE event', s, flush=True); self.done=True; self.done_t=time.time()
    def tick(self):
        now=time.time()
        if self.paused and self.resumed_t==0 and now-self.pause_t>=PAUSE:
            subprocess.run(['pkill','-CONT','-x','aruco_detector'])
            self.resumed_t=now; print(f'CONT sent after {PAUSE}s', flush=True)
        if self.done and now-self.done_t>1.5:
            raise SystemExit(0)
        if self.resumed_t>0 and now-self.resumed_t>80:
            print('TIMEOUT waiting mission end', flush=True); raise SystemExit(2)
        if now-self.t0>110:
            print('GLOBAL TIMEOUT', flush=True); raise SystemExit(3)
rclpy.init(); n=D()
try: rclpy.spin(n)
except SystemExit as e:
    print('driver exit', e.code, flush=True)
finally:
    subprocess.run(['pkill','-CONT','-x','aruco_detector'],stderr=subprocess.DEVNULL)
    try: n.destroy_node(); rclpy.shutdown()
    except Exception: pass
