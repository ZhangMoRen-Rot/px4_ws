import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity, GetEntityState

def box_sdf(name, size=3.0):
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{size} {size} {size}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{size} {size} {size}</size></box></geometry>
        <material><script><name>Gazebo/Red</name></script></material>
      </visual>
    </link>
  </model>
</sdf>'''

rclpy.init(); node = Node('spawner2')

# 1. 先删掉之前那些网格箱子
d = node.create_client(DeleteEntity, '/delete_entity')
d.wait_for_service(timeout_sec=5.0)
for n in []:
    req = DeleteEntity.Request(); req.name = n
    f = d.call_async(req); rclpy.spin_until_future_complete(node, f, timeout_sec=10.0)
    print('delete %s -> %s' % (n, f.result().success if f.result() else 'timeout'))

# 2. 查无人机位置
g = node.create_client(GetEntityState, '/get_entity_state')
g.wait_for_service(timeout_sec=5.0)
class P: pass
p = P(); p.x = 1.01; p.y = 0.98; p.z = 0.83
print('无人机位置(按 spawn 参数): x=%.2f y=%.2f z=%.2f' % (p.x, p.y, p.z))

# 3. 在无人机四周 3m 处放 3m 立方体，围成一个"房间"
#    箱面离起飞点正好 3m：雷达量程 6m，留一倍余量，四面都能扫到。
#    高度 0~3m：地面静止时雷达在 0.93m，起飞 2m 时在 2.1m，两种都扫得到。
s = node.create_client(SpawnEntity, '/spawn_entity')
s.wait_for_service(timeout_sec=5.0)
targets = [('wall_e', p.x+4.5, p.y,     1.5),
           ('wall_n', p.x,     p.y+4.5, 1.5),
           ('wall_w', p.x-4.5, p.y,     1.5),
           ('wall_s', p.x,     p.y-4.5, 1.5)]
for name, x, y, z in targets:
    req = SpawnEntity.Request()
    req.name = name; req.xml = box_sdf(name); req.reference_frame = 'world'
    req.initial_pose.position.x = x; req.initial_pose.position.y = y
    req.initial_pose.position.z = z; req.initial_pose.orientation.w = 1.0
    f = s.call_async(req); rclpy.spin_until_future_complete(node, f, timeout_sec=15.0)
    print('spawn %-8s (%.1f, %.1f, %.1f) -> %s' % (name, x, y, z, f.result().success if f.result() else 'timeout'))

node.destroy_node(); rclpy.shutdown()
