# 快速上手 / 从零恢复环境

这份文档面向“很久以后回来”或“换一台机器重新搭起来”的场景。按顺序做完，应该能恢复到当前已验证的状态：官方 TurtleBot3 Waffle 顶着混合多尺度 ArUco 停机坪绕圈，无人机从 4.0 m 起飞、视觉跟踪、分段下降到 0.2 m、转 PX4 LAND、触地并上锁。

> 约定：本文默认仓库在 `~/px4_ws`，PX4 在 `~/PX4-Autopilot`，Gazebo 模型在 `~/.gazebo/models`。路径不同时改 `run_sim.sh` 和 launch 文件。

## 1. 已验证的环境

| 组件 | 版本/位置 | 备注 |
|---|---|---|
| 系统 | Ubuntu 20.04 | 当前开发机 |
| ROS 2 | Foxy | `/opt/ros/foxy` |
| PX4 | v1.14.4，`~/PX4-Autopilot` | 需要自定义机型 `1014_gazebo-classic_iris_downcam` |
| Gazebo | Classic 11 | `gzserver`/`gzclient` |
| OpenCV | 4.2 | 含 `cv::aruco`；`aruco2` 已 vendored 到仓库 |
| Micro XRCE-DDS Agent | `/opt/px4-dds/bin/MicroXRCEAgent` | `run_sim.sh` 也回退查找 `~/ros2-src/...` |
| TurtleBot3 | `ros-foxy-turtlebot3-gazebo` 2.2.3、`ros-foxy-turtlebot3-description` 2.1.1 | 用官方 Waffle 模型 |
| 分析脚本 | `tools/analysis/` | 需要 `rclpy`、`numpy`、`px4_msgs`、`gazebo_msgs` |

如果 ROS 2、PX4、Gazebo 已经能用，可以直接跳到第 3 节“恢复自定义文件”。

## 2. 系统依赖

```bash
sudo apt update
sudo apt install -y \
  ros-foxy-gazebo-ros-pkgs \
  ros-foxy-tf2-ros \
  ros-foxy-gazebo-msgs \
  ros-foxy-turtlebot3-gazebo \
  ros-foxy-turtlebot3-description \
  python3-colcon-common-extensions \
  python3-numpy \
  tmux

# 确认 TurtleBot3 官方包
dpkg -l | grep turtlebot3
ls /opt/ros/foxy/share/turtlebot3_gazebo/models/turtlebot3_waffle
```

PX4 v1.14.4 需要提前编译好 SITL：

```bash
cd ~/PX4-Autopilot
git describe --tags --always          # 期望 v1.14.4
make px4_sitl_default
ls build/px4_sitl_default/bin/px4
```

Micro XRCE-DDS Agent：

```bash
ls -l /opt/px4-dds/bin/MicroXRCEAgent
# 如果不存在，可用 PX4 的 uXRCE-DDS Agent 构建，或修改 run_sim.sh 里的 AGENT 路径
```

## 3. 恢复自定义 PX4 / Gazebo 文件

仓库里的 `reference/px4/` 保存了当前环境用到的自定义副本。它们不属于 ROS 工作区，需要手动放回对应位置。

### 3.1 自定义 PX4 机型

```bash
cp ~/px4_ws/reference/px4/airframes/1014_gazebo-classic_iris_downcam \
   ~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/
```

这个机型文件包含几处重要修正：

- `EKF2_DECL_TYPE=0`、`EKF2_MAG_DECL=2.5637`：让 PX4 磁偏角与 Gazebo 仿真磁场一致，减少航向固定偏差。
- `CAL_ACC0_XOFF/YOFF/ZOFF=0`：清掉残留加速度计校准偏移，避免 EKF 误判倾斜。
- 该机型是 Iris + 下视相机，无雷达/前视相机。

复制后重新编译 PX4 SITL，让 ROMFS 包含新机型：

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

### 3.2 下视相机和 Iris 模型

```bash
mkdir -p ~/.gazebo/models
cp -r ~/px4_ws/reference/px4/models/iris_downcam ~/.gazebo/models/
cp -r ~/px4_ws/reference/px4/models/down_cam    ~/.gazebo/models/
```

`iris_downcam` 本身只是把 PX4 的 `iris` 与 `down_cam` 组合起来，所以还需要 `~/.gazebo/models/iris`：

```bash
if [ ! -d ~/.gazebo/models/iris ]; then
  cp -r ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris \
        ~/.gazebo/models/
fi
```

然后去掉 `iris` 的 IMU 随机游走和上电偏置（当前环境里已做过）：

```bash
cd ~/.gazebo/models/iris
patch -p1 --dry-run < ~/px4_ws/reference/px4/iris_sdf_noise_zero.patch
patch -p1 < ~/px4_ws/reference/px4/iris_sdf_noise_zero.patch
```

如果补丁提示已经应用（`Reversed (or previously applied)`），说明 `iris.sdf` 已经处理过，可以跳过。关键效果是以下四项为 `0.0`：

```xml
<gyroscopeRandomWalk>0.0</gyroscopeRandomWalk>
<gyroscopeTurnOnBiasSigma>0.0</gyroscopeTurnOnBiasSigma>
<accelerometerRandomWalk>0.0</accelerometerRandomWalk>
<accelerometerTurnOnBiasSigma>0.0</accelerometerTurnOnBiasSigma>
```

`down_cam` 是 640×480、15 Hz、水平视场 1.133437 rad 的下视相机；`run_sim.sh` 通过 `sitl_run.sh` 把 `iris_downcam` 生成在 `(1.01, 0.98, 0.83)`，与 `world → local_origin` 的静态平移 `(1.01, 0.98, 0.04)` 对齐。

### 3.3 环境变量

在 `~/.bashrc` 中加入（当前机器已配置）：

```bash
source /home/zhang/px4_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH="/opt/ros/foxy/share/turtlebot3_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
```

注意：`run_sim.sh` 是在 tmux 会话里启动 Gazebo 的，tmux server 的环境不一定等于当前 shell。脚本已经显式把 `~/.gazebo/models` 和 `/opt/ros/foxy/share/turtlebot3_gazebo/models` 写进 tmux 命令行，所以不要依赖外部 `export`。

常用别名（可选，当前 `.bashrc` 中已有）：

```bash
alias sb='source ~/px4_ws/install/setup.bash'
alias px4_launch='ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0'
alias move_pad='python3 ~/px4_ws/tools/move_pad.py'
alias rec='~/px4_ws/tools/record.sh'
```

## 4. 编译工作区与安装模型

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select px4_msgs px4_practice px4_try
source install/setup.bash

# 把 assets/ 下的模型安装到 ~/.gazebo/models
# 当前包括：aruco_pad、asphalt_plane、turtlebot3_waffle_aruco
./assets/install_models.sh

# 校验仓库模型与已安装模型一致
./assets/install_models.sh --check
```

只改 `px4_try` 时可以：

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select px4_try
```

注意：`assets/` 下每个包含 `model.sdf` 的目录都会被安装到 `~/.gazebo/models`。`iris_downcam` 用的是 `iris_downcam.sdf`，所以放在 `reference/px4/models/` 里手动安装，不放进 `assets/`。

## 5. 运行一次完整动态降落

### 5.1 启动仿真（无界面）

```bash
cd ~/px4_ws
./run_sim.sh --headless --car
```

等待约 7–8 秒。脚本会创建 tmux 会话 `sim`：

- `gazebo`：`gzserver` + PX4 SITL（`--headless` 不启动 `gzclient`）
- `agent`：`MicroXRCEAgent udp4 -p 8888`
- `win1`–`win4`：已 source 好 ROS 工作区的空窗口

### 5.2 在 tmux 中启动小车、录包和任务

```bash
# 让小车绕圈：默认 R=0.50 m, v=0.15 m/s, ω=0.30 rad/s
tmux send-keys -t sim:win1 'python3 ~/px4_ws/tools/move_pad.py' C-m

# 录包
tmux send-keys -t sim:win2 'bash ~/px4_ws/tools/record.sh' C-m

# 启动检测器 + 控制器 + 任务状态机
tmux send-keys -t sim:win3 'DISPLAY= ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0' C-m
```

也可以 `tmux attach -t sim` 后在三个窗口里手动输入。`DISPLAY=` 用来避免无界面环境下 `rqt_console` 弹窗/报错；RViz 可由 `rviz:=false` 关闭，`rqt_console` 目前仍无条件启动。

### 5.3 预期日志顺序

正常一次完整任务（约 45–80 秒，取决于搜索和下降）：

```text
==>请求流
==>请求切 offboard
==>切 offboard 成功,解锁
==>解锁成功,开始爬升
==>已爬升至指定高度,开始任务
   [MISSION] 捕获标记,开始对准
   [MISSION] 跟踪稳定,开始下降并保持跟踪
   [MISSION] 到达可见高度,保持低空跟踪
   [MISSION] 低空跟踪稳定,开始末段下降
   [MISSION] 到达末段高度,转 PX4 LAND
发送降落指令
==>已落地并上锁
落点校验: 转 PX4 LAND 时水平误差 x.x cm, 最后目标(...)
任务结束
```

正常落地靠 PX4 land detector + `COM_DISARM_LAND` 自动上锁；若触发了近距视觉 disarm 请求，会先看到 WARN `近距视觉确认后超时未自动上锁,主动发送上锁兜底`（当前 `param2=0` 非强制，仅在 PX4 接受时生效，详见 architecture.md 第 10 节）。

如果中途丢目标，还会看到 `追踪中丢失,保持高度等待重捕` / `下降中丢失,暂停下降等待重捕`、`重捕超时,爬升到安全高度继续搜索`、`重新捕获标记,重置滤波器并平滑接入` 等日志。详见 [architecture.md](architecture.md)。

### 5.4 结束

在 `win3`、`win2`、`win1` 中分别 `Ctrl-C`，然后：

```bash
cd ~/px4_ws
./stop_sim.sh
```

bag 默认保存在 `~/px4_ws/bags/MMDD_HHMM/`。

## 6. 带界面运行

```bash
cd ~/px4_ws
./run_sim.sh --car
```

其他启动参数：

```bash
./run_sim.sh --headless --car     # 无界面
./run_sim.sh --car --sw           # GUI + 软件渲染
./run_sim.sh --headless           # 静态板 landing.world
```

如果不想让小车在 PX4 转入 LAND 时停下，保持默认即可（`stop_on_land=False`）。需要停车时：

```bash
python3 ~/px4_ws/tools/move_pad.py --ros-args -p stop_on_land:=true
```

## 7. 跑完看什么

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

# 最新 bag
BAG=$(ls -dt ~/px4_ws/bags/* | head -1)

# 快速看日志和阶段
python3 tools/analysis/read_bag.py "$BAG"
python3 tools/analysis/analyze_yaw3.py "$BAG"
python3 tools/analysis/analyze_startup.py "$BAG"

# 板姿态偏航离线校验
python3 tools/analysis/yaw_pose_check.py "$BAG"
```

完整指标定义、重复实验和结果见 [analysis.md](analysis.md)。

## 8. 快速自检清单

- [ ] `./run_sim.sh --headless --car` 后 `tmux ls` 能看到 `sim`，`/tmp/px4_sim.log` 无 mesh/model 错误。
- [ ] `./assets/install_models.sh --check` 全部 `OK`。
- [ ] `move_pad.py` 启动后小车按半径约 0.5 m 绕圈，不是原地转。
- [ ] launch 日志出现 `捕获标记`，随后 `开始下降` → `到达可见高度` → `末段` → `转 PX4 LAND` → `已落地并上锁`。
- [ ] 录包包含 `/aruco/pose`、`/fmu/in/trajectory_setpoint`、`/gazebo/model_states`、`/rosout`。
- [ ] 结束后 `./stop_sim.sh`，确认无残留 `gzserver`/`px4`/`MicroXRCEAgent`。

遇到问题先看 [troubleshooting.md](troubleshooting.md)。
