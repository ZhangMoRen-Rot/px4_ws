# PX4 移动平台视觉跟踪与自主降落仿真

基于 **ROS 2 Foxy + PX4 v1.14.4 SITL + Gazebo Classic 11** 的无人机视觉跟踪与动态平台自主降落项目。

无人机通过下视相机识别移动小车顶部的 ArUco 停机坪，完成目标跟踪、偏航跟随、分段下降和触地上锁。当前版本已在仿真中完成不同初始相位、速度和半径的重复降落验证。

## 文档导航

- [docs/final_report.md](docs/final_report.md)：项目完整报告（目标、架构、实验结论、限制与教学路线）
- [docs/quickstart.md](docs/quickstart.md)：从零恢复环境、编译、运行、预期日志
- [docs/architecture.md](docs/architecture.md)：数据流、TF/坐标约定、话题、KF、状态机、安全策略
- [docs/tuning.md](docs/tuning.md)：完整参数表、调参顺序、历史实验结论
- [docs/analysis.md](docs/analysis.md)：bag 内容、指标定义、分析脚本、10 次重复实验
- [docs/troubleshooting.md](docs/troubleshooting.md)：常见故障与踩坑记录
- [docs/handover.md](docs/handover.md)：项目交接、关键决策、已知限制与后续路线
- [reference/px4/README.md](reference/px4/README.md)：自定义 PX4 机型/下视相机模型/IMU 噪声补丁的恢复方法

## 当前能力

- 下视相机检测固定在小车顶部的混合多尺度 ArUco 停机坪
- 6 状态匀加速卡尔曼滤波估计目标位置、速度和加速度
- 目标做圆周运动时的水平跟踪与加速度前馈
- 从板姿态直接提取目标偏航，并前馈目标角速度
- 分段下降：高空跟踪 → 低空保持 → 末段下降 → PX4 LAND
- 短时丢帧冻结、中长时丢帧重捕、爬升搜索和失败安全降落
- 启动平滑过渡，避免刚捕获目标时位置、速度和偏航跳变
- 转 PX4 LAND 后以 PX4 自动上锁为主（land detector + `COM_DISARM_LAND`）；代码保留近距视觉 disarm 请求兜底意图，但当前 `param2=0` 非强制，PX4 未判定落地时不生效

## 系统架构

主要数据流：

```text
Gazebo /down_camera/image_raw
        │
        ▼
  aruco_detector
  标准 ArUco + fractal 联合 PnP
        │  /aruco/pose（板中心位姿）
        ▼
  mini_circle
  ├─ TF 转换：camera_link → base_link / local_origin
  ├─ 6 状态 CA-KF + 加速度相位超前
  ├─ 任务状态机 / 丢失重捕 / 降落逻辑
  └─ 偏航跟随 + yawspeed 前馈
        │  /fmu/in/trajectory_setpoint
        ▼
     PX4 SITL

move_pad.py ── /cmd_vel ──► turtlebot3_waffle（车顶固定停机坪）
```

- `tf_broadcaster` 提供 PX4 里程计与 ROS 坐标系之间的 TF
- `world → local_origin` 静态平移为 `(1.01, 0.98, 0.04)`，与 PX4 本地坐标原点对齐
- `base_link → camera_down_link` 外参为 `(0.108, 0, -0.01)`，绕 Y 轴旋转 90°
- PX4 使用 NED，Gazebo 真值使用 ENU；分析脚本负责坐标转换
- 跟踪控制器只使用 `/aruco/pose` 和机载里程计，不使用 Gazebo 真值

## 目录结构

```text
px4_ws/
├── assets/
│   ├── aruco_pad/                 # 停机坪模型、混合多尺度贴图与板布局
│   ├── turtlebot3_waffle_aruco/   # 官方 TurtleBot3 Waffle + 车顶固定停机坪
│   ├── asphalt_plane/             # 地面模型
│   └── install_models.sh          # 安装/校验 Gazebo 模型
├── docs/                          # 快速上手、架构、调参、分析、排障、交接文档
├── reference/px4/                 # 自定义 PX4 机型、下视相机模型、iris 补丁副本
├── src/
│   ├── px4_msgs/                  # PX4 ROS 2 消息
│   ├── px4_practice/              # tf_broadcaster 和早期练习代码
│   └── px4_try/
│       ├── src/aruco_detector.cpp # 多尺度 ArUco / fractal 检测与 PnP
│       ├── src/vision_servo.cpp   # CA-KF、相位超前、位置/速度/加速度输出
│       ├── src/mission_controller.cpp  # 单一状态机 + 正交 Recovery + SafetyPolicy 调用
│       ├── src/safety_policy.cpp       # 断流守卫与 LAND 视觉兜底策略
│       ├── src/mini_circle_node.cpp    # ROS 适配层：订阅/发布、TF、参数映射
│       ├── launch/mini_circle.launch.py
│       └── third_party/aruco2/    # vendored aruco2（Apache-2.0）
├── worlds/
│   ├── landing.world              # 静态停机坪世界
│   └── car_circle.world           # 动态小车目标世界
├── tools/
│   ├── move_pad.py                # 发布 /cmd_vel 驱动小车绕圈
│   ├── record.sh                  # 录制 ROS bag
│   ├── replay_abg.py              # 离线回放/分析
│   └── analysis/                  # bag 分析、启动平滑检查、重复实验、丢失测试
├── run_sim.sh                     # 一键启动 PX4 + Gazebo + DDS
└── stop_sim.sh                    # 停止仿真
```

## 环境依赖

本项目当前在以下环境中开发和验证：

- Ubuntu 20.04
- ROS 2 Foxy
- PX4-Autopilot v1.14.4，位于 `~/PX4-Autopilot`
- Gazebo Classic 11
- Micro XRCE-DDS Agent
- OpenCV 4.2（含 `cv::aruco`）
- `ros-foxy-turtlebot3-gazebo`、`ros-foxy-turtlebot3-description`
- Python 3、`rclpy`、`tf2_ros`、`gazebo_msgs`、`px4_msgs`

> 除了 ROS 工作区，当前环境还依赖自定义 PX4 机型 `1014_gazebo-classic_iris_downcam`、Gazebo 下视相机模型 `down_cam` / `iris_downcam`，以及 `~/.gazebo/models/iris` 的 IMU 噪声补丁。这些文件的副本在 `reference/px4/`，从零恢复步骤见 [docs/quickstart.md](docs/quickstart.md)。

脚本中默认使用以下路径：

```text
~/px4_ws
~/PX4-Autopilot
~/.gazebo/models
/opt/ros/foxy
```

如果目录位置不同，需要同步修改 `run_sim.sh` 和 launch 文件。

## 编译与模型安装

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select px4_msgs px4_practice px4_try
source install/setup.bash

# 安装/覆盖 Gazebo 模型到 ~/.gazebo/models
./assets/install_models.sh

# 检查模型是否与仓库一致
./assets/install_models.sh --check
```

仅修改 `px4_try` 时可以只编译该包：

```bash
colcon build --packages-select px4_try
```

## 运行仿真

### 1. 动态小车 + 无界面模式

```bash
cd ~/px4_ws
./run_sim.sh --headless --car
```

等待约 7–8 秒让 PX4、Gazebo 和 DDS 启动完成。`run_sim.sh` 会创建 tmux 会话 `sim`，包含 `gazebo`、`agent` 和 `win1–win4` 窗口。

在另外的终端或 tmux 窗口中启动目标运动、录包和任务节点：

```bash
# 终端 1：让小车绕圈（默认 R=0.50 m, v=0.15 m/s, ω=0.30 rad/s）
python3 ~/px4_ws/tools/move_pad.py

# 终端 2：录制 ROS bag
bash ~/px4_ws/tools/record.sh

# 终端 3：启动检测器、控制器和任务状态机
source /opt/ros/foxy/setup.bash
source ~/px4_ws/install/setup.bash
DISPLAY= ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0
```

说明：

- `DISPLAY=` 用于无界面环境下避免 rqt_console 弹窗/报错；launch 中 RViz 由 `rviz:=false` 控制是否启动，`rqt_console` 目前仍无条件启动（`DISPLAY=` 下它会启动失败退出，不影响主节点）。
- `takeoff_height:=4.0` 适合半径 0.5 m 的目标，保证 3.5–4.0 m 高度下停机坪完整在视场内。
- `move_pad.py` 退出时会发送零速度让小车停下。
- `move_pad.py` 默认 `stop_on_land=False`，即无人机转入 PX4 LAND 后小车继续运动；需要时可加参数开启停车：

```bash
python3 ~/px4_ws/tools/move_pad.py --ros-args -p stop_on_land:=true
```

### 2. 带界面模式

```bash
./run_sim.sh --car
```

也可以调整小车速度/半径：

```bash
python3 ~/px4_ws/tools/move_pad.py --ros-args -p speed:=0.15 -p radius:=0.50
```

注意：`worlds/car_circle.world` 中小车的初始 spawn 位置是按半径 0.5 m、圆心 `(1.01, 2.60)` 配置的。如果明显改变半径，需要同步调整世界文件中的初始位置，避免起点跳变。

### 3. 停止仿真

```bash
cd ~/px4_ws
./stop_sim.sh
```

录制的 bag 默认保存在 `~/px4_ws/bags/MMDD_HHMM/`。

## 停机坪与视觉布局

停机坪物理尺寸为 `0.5 × 0.5 m`，板面由混合多尺度 marker 组成：

| 元素 | 尺寸 | 板坐标中心 |
|---|---:|---|
| 标准 ArUco ID0 | 0.26 m | (-0.11, 0) |
| 标准 ArUco ID4–7 | 0.055 m | (±0.215, ±0.215) |
| `FRACTAL_4L_6` 面板 | 0.23 m | (+0.13, 0) |

对应贴图为：

```text
assets/aruco_pad/materials/textures/aruco_marker_hybrid.png
```

检测器逻辑：

1. 用 `cv::aruco::detectMarkers` 检测标准 ArUco marker，只保留本板 ID。
2. 用 aruco2 检测 `FRACTAL_4L_6`，取轮廓面积最大的 fractal。
3. 将标准 marker 四角和 fractal 内外角点转换到板坐标系。
4. 用最大 marker 做 `SOLVEPNP_IPPE_SQUARE` 初始化，再对所有点做联合 PnP 精化。
5. 根据重投影误差剔除异常 marker 组。
6. 输出板中心在 `camera_down_link` 下的位姿 `/aruco/pose`。

板布局参数同时硬编码在 `src/px4_try/src/aruco_detector.cpp` 和 `assets/aruco_pad/materials/scripts/board_layout.json` 中，修改板布局时需要同步更新。

## 关键参数

### 视觉伺服与 KF

定义在 `src/px4_try/include/px4_try/vision_servo.hpp` 的 `VisionServoParams`，通过 ROS 参数 `vision.*`（默认 YAML `src/px4_try/config/servo_params.yaml`）或 launch 参数 `servo_params_file` 覆盖：

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `vision.use_kalman` | `true` | 使用 6 状态 CA-KF；`false` 回退原始视觉位置（无速度/加速度前馈） |
| `vision.use_kf_position` | `true` | 位置目标使用 KF 滤波位置；`false` 回退原始视觉位置做 A/B |
| `vision.kf_q_jerk` | 0.01 | 连续白 jerk 过程噪声 |
| `vision.kf_r_std` | 0.02 | 位置测量噪声标准差（m） |
| `vision.kf_gate` | 9.21 | 2 自由度卡方 99% 新息门限 |
| `vision.kf_recover` | 3 | 连续拒绝多少次后重初始化 |
| `vision.kf_init_vel_p` | 0.02 | 冷启动速度方差 |
| `vision.kf_init_acc_p` | 0.0025 | 冷启动加速度方差 |
| `vision.acc_phase_lead` | 0.6 | 加速度相位超前时间（s），0 关闭 |
| `vision.predict_time` | 0.0 | 位置预测时间（s） |
| `vision.max_vel` | 0.5 | 输出速度硬限幅（m/s） |
| `vision.max_acc` | 0.30 | 输出加速度硬限幅（m/s²） |
| `VisionServo::kMaxStep`（编译期常量） | 0.35 | 相对当前里程计的最大位置步长（m） |

### 任务与降落参数

定义在 `src/px4_try/include/px4_try/mission_controller.hpp` 的 `ControllerConfig`（节点 declare 同名参数），并全部可通过 `mini_circle.launch.py` 覆盖；完整说明见 `docs/tuning.md` 1.2 节：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `takeoff_height` | 3.0（常用 4.0） | 起飞高度（m） |
| `search_timeout` | 5.0 | 搜索超时（s） |
| `search_climb_timeout` | 5.0 | 搜索重试爬升到位等待超时（s），超时直接 LAND |
| `retry_height` | 0.5 | 每次搜索重试升高高度（m） |
| `max_retries` | 3 | 搜索重试最大次数 |
| `research_timeout` | 1.0 | 到达重试高度后重新搜索超时（s） |
| `capture_confirm_frames` | 3 | 首次捕获连续确认帧数（相邻帧间隔 ≤0.2 s） |
| `arrive_dist` | 0.1 | 对准完成阈值（m） |
| `align_hold_time` | 2.0 | 连续对准多久后下降（s） |
| `align_timeout` | 20.0 | 对准总超时（s），超时转 LAND 报错 |
| `descend_rate` | 0.3 | 下降段速度（m/s） |
| `land_alt` | 1.2 | 低空保持高度（m） |
| `descent_timeout` | 20.0 | 下降段超时（s） |
| `hold_duration` | 2.0 | 低空保持多久后末段下降（s） |
| `hold_timeout` | 20.0 | 低空保持超时（s） |
| `final_descent` | `true` | 是否执行末段下降 |
| `final_descend_rate` | 0.2 | 末段下降速度（m/s） |
| `touchdown_alt` | 0.20 | 转 PX4 LAND 的高度（m） |
| `final_lost_timeout` | 0.5 | 末段盲降容忍时间（s） |
| `final_descent_timeout` | 15.0 | 末段下降超时（s） |
| `lost_hold_time` | 0.5 | 短时丢帧冻结等待时间（s） |
| `lost_retry_timeout` | 3.0 | 丢失后爬升/安全兜底时间（s） |
| `reacquire_total_timeout` | 15.0 | 重捕总超时（s） |
| `reacquire_climb_timeout` | 5.0 | 重捕爬升超时（s） |
| `close_land_dist` | 0.4 | 允许就近转 LAND 的最后视觉距离（m） |
| `reacquire_confirm_frames` | 3 | 重捕连续确认帧数 |
| `retry_alt` | 2.0 | 重捕爬升安全高度（m） |
| `marker_stale_timeout` | 0.5 | 标记超时判定（s） |
| `odom_stale_timeout` | 0.5 | 里程计断流判定（s） |
| `odom_lost_land_timeout` | 3.0 | 里程计断流后强制降落时间（s） |

### 小车运动

`tools/move_pad.py` 参数：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `mode` | `cart` | `cart` 差速小车，`pad` 旧静态板瞬移 |
| `center_x` / `center_y` | 1.01 / 2.60 | 圆周中心 |
| `radius` | 0.50 | 圆周半径（m） |
| `speed` | 0.15 | 线速度（m/s） |
| `stop_on_land` | `False` | PX4 AUTO_LAND 时是否停车 |

## 已验证结果

以下结果来自无界面仿真，目标为半径 0.5 m、速度 0.15 m/s 左右的移动小车，板固定在小车顶部。测试覆盖不同初始相位、速度 `0.10–0.20 m/s`、半径 `0.4/0.5 m`，共 10 次完整流程：

- **10/10 完整降落并上锁**
- 无任务失败、无降落超时

| 阶段 | 水平误差中位 | P95 |
|---|---:|---:|
| DESC 下降段（4.0 → 1.2 m） | 4.26 cm | 6.54 cm |
| HOLD 低空保持（1.2 m） | 3.17 cm | 3.91 cm |
| FINAL 末段下降（1.2 → 0.2 m） | 3.44 cm | 5.24 cm |

偏航跟随（末段）：

- `drone - cart` 中位约 `-3.29°`，范围 `-4.49° ~ -1.79°`
- `drone - cmd` 中位约 `-0.29°`，范围 `-0.64° ~ 0.09°`

落点偏移（落地后相对移动板中心）：

- 中位约 `5.65 cm`，范围 `2.06–12.95 cm`
- `v=0.10 m/s`：约 `2–7 cm`
- `v=0.15 m/s`：约 `3–8 cm`
- `v=0.20 m/s`：约 `12–13 cm`

落点偏移随速度增大主要因为转入 PX4 LAND 后无人机不再水平跟踪，而小车仍在继续运动；下降触地期间小车速度越大，落点滞后越大。

启动平滑性（捕获后 0–1 s）：

- 速度最大值中位约 `0.16 m/s`
- 加速度最大值中位约 `0.04 m/s²`

## 数据分析

录包在 `bags/`（不纳入 git）。常用离线分析：

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

BAG=$(ls -dt ~/px4_ws/bags/* | head -1)
python3 tools/analysis/read_bag.py "$BAG"
python3 tools/analysis/analyze_yaw3.py "$BAG"
python3 tools/analysis/analyze_startup.py "$BAG"
python3 tools/analysis/yaw_pose_check.py "$BAG"
```

自动重复 10 组实验：

```bash
python3 tools/analysis/repeat_yawpose_runs.py 0 5
python3 tools/analysis/repeat_yawpose_runs.py 5 10
```

完整指标定义、脚本说明和结果表见 [docs/analysis.md](docs/analysis.md)。

## 已知限制

1. **目前只验证了仿真环境**，尚未做真实无人机/真实相机/真实移动平台实验。
2. **当前稳定速度范围约 `0.10–0.20 m/s`**。速度提升到 `0.3 m/s` 以上时，需要重新设计目标预测与延迟补偿、LAND 交接策略、丢失处理和限幅逻辑，不能只改参数。
3. **高速下落点余量会下降**。`0.20 m/s` 时落点偏移已约 12–13 cm，接近板半宽 25 cm 的一半。
4. **相机内参为仿真理论值**（`fx=502.869, cx=320.5, cy=240.5`），换实物相机必须重新标定。
5. **板布局与相机外参存在硬编码**，修改停机坪或相机安装位置时需要同步更新检测器、launch 和世界模型。
6. **launch 中 `rqt_console` 目前仍无条件启动**，无界面运行需要设置 `DISPLAY=`（它会启动失败退出，不影响主节点）；RViz 已支持 `rviz:=false` 关闭。
7. **主动上锁兜底面向仿真**：正常落地依赖 PX4 land detector + `COM_DISARM_LAND` 自动上锁；代码保留近距视觉 disarm 请求兜底意图，但 `send_arm(false)` 的 `param2=0` 非强制，PX4 未判定 landed/maybe_landed 时不生效（详见 docs/architecture.md 第 10 节）。历史 10/10 结果是实验记录，真机迁移前需要结合高度、`vehicle_land_detected`、推力等条件重新设计安全策略。
8. **初始捕获偶发短暂丢失**：重复测试中有部分运行在刚捕获后约 1 秒出现短时丢失并触发重捕，但都能自动恢复并完成降落。

## 后续方向

- 提高目标速度时的预测、延迟补偿和 LAND 阶段交接策略
- 初始捕获连续确认，减少刚捕获时的短暂丢失
- 真机相机标定、时间同步、PnP 噪声评估
- 真机安全上锁条件与故障保护
- 参数外置与更完整的日志/可视化工具
- 根目录 LICENSE 与第三方依赖声明整理

## 第三方组件

- `src/px4_try/third_party/aruco2/`：来自 `rmsalinas/aruco2`，Apache-2.0，详见该目录下 `LICENSE` 与 `NOTICE.md`
- `assets/turtlebot3_waffle_aruco/`：基于官方 TurtleBot3 Waffle 模型修改，增加车顶固定停机坪
- `assets/asphalt_plane/`：Gazebo 模型数据库的沥青地面模型（Thomas Koletschka）
- `px4_msgs`：PX4 ROS 2 消息定义
