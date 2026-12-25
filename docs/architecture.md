# 系统架构与关键约定

本文记录节点、话题、坐标变换、控制链路、状态机和安全策略。读代码前先读这份，可以少踩很多坐标/时序坑。

## 1. 总体数据流

```text
Gazebo Classic
  ├─ iris_downcam + down_cam  ── /down_camera/image_raw ──► aruco_detector
  ├─ turtlebot3_waffle_aruco（车顶固定混合板）
  └─ /gazebo/model_states（仅离线分析真值用，控制器不订阅）

aruco_detector
  └─ /aruco/pose（板中心在 camera_down_link 下的位姿）

mini_circle
  ├─ 订阅 /fmu/out/vehicle_odometry、vehicle_status、vehicle_land_detected
  ├─ TF: camera_down_link → base_link → local_origin
  ├─ VisionServo：6 状态 CA-KF + 加速度相位超前 + 输出限幅
  ├─ MissionStateMachine / FlightStateMachine
  ├─ 偏航跟随：/aruco/pose 板姿态 → 目标 yaw / yawspeed
  └─ 发布 /fmu/in/offboard_control_mode、/fmu/in/trajectory_setpoint、/fmu/in/vehicle_command
        │
        ▼
PX4 SITL（Offboard 模式 + AUTO_LAND 末段）
```

小车由 `tools/move_pad.py` 通过 `/cmd_vel` 驱动；ArUco 板不是独立实体，而是直接写在 `turtlebot3_waffle_aruco` 模型 `base_link` 的 visual + collision 里，与车体刚性固定。

## 2. 节点与文件

| 文件 | 职责 |
|---|---|
| `src/px4_try/src/aruco_detector.cpp` | 订阅下视图像，检测标准 ArUco + fractal，联合 PnP，发布 `/aruco/pose` |
| `src/px4_try/src/mini_circle_node.cpp` | 主节点：TF、KF 调用、任务/飞行状态机、偏航、setpoint 发布、看门狗、LAND 处理 |
| `src/px4_try/src/vision_servo.cpp` | 6 状态 CA-KF、跳变门限、加速度相位超前、速度/加速度限幅、位置输出 |
| `src/px4_try/src/mission_state_machine.cpp` | 任务状态机：搜索、对准、下降、低空保持、末段、重捕、安全兜底 |
| `src/px4_try/src/flight_state_machine.cpp` | PX4 模式/解锁/起飞/任务/降落/上锁状态机 |
| `src/px4_practice/.../tf_broadcaster` | 把 PX4 odom 发布成 `world → base_link` TF（含 `use_sim_time`） |
| `src/px4_try/third_party/aruco2/` | vendored aruco2（Apache-2.0），提供 fractal marker 检测与 PnP 角点 |
| `tools/move_pad.py` | 默认发布 `/cmd_vel` 让 TurtleBot3 绕圈；`mode:=pad` 时回退旧静态板瞬移 |
| `tools/record.sh` | 录制分析所需话题 |
| `tools/analysis/` | 离线分析脚本（CDR 解析、误差/偏航/启动/重复实验） |

## 3. 坐标系与 TF 约定

这是项目最容易出错的部分，务必分清。

### 3.1 坐标轴

- **PX4 / `/fmu/out/vehicle_odometry` / `TrajectorySetpoint`**：NED，x 朝北（这里对应 Gazebo/ENU 的 +y？按当前静态平移和代码约定理解：节点里 `marker_wx_ = ENU y`、`marker_wy_ = ENU x`，即 PX4 local NED 的 x 对应 ENU y，y 对应 ENU x）。
- **Gazebo `model_states` / `world` TF**：ENU，x 朝东、y 朝北、z 朝上。
- **`local_origin`**：与 PX4 本地原点对齐的 ENU 系；`world → local_origin` 静态平移 `(1.01, 0.98, 0.04)`，无旋转。`world` 与 `local_origin` 只差固定平移，所以从 `world` 转到 `local_origin` 后，位置数值与 PX4 odom 可对齐。
- **`base_link`**：PX4 机体 FLU（x 前、y 左、z 上）；`tf_broadcaster` 由 PX4 odom 发布。
- **`camera_down_link`**：下视相机光学/机体系；`base_link → camera_down_link` 外参为 `(0.108, 0, -0.01)`，绕 Y 轴 +90°。相机光轴朝下（机体 -Z），图像上方对应机体 +X（车头方向）。

### 3.2 关键转换

`/aruco/pose` 回调只入队，10Hz tick 内 `drain_pose_queue()` 非阻塞消费：

1. 先 `canTransform(..., 0)` 检查 `base_link` / `local_origin` 是否就绪；未就绪留到下一拍，就绪后零超时 `transform()`，把板中心从 `camera_down_link` 转到 `base_link`：
   - `marker_dx_ = x`
   - `marker_dy_ = -y`（base_link FLU → 伺服使用的 FRD 水平方向）
2. 再转到 `local_origin`：
   - `marker_wx_ = ENU y`
   - `marker_wy_ = ENU x`
   - `last_marker_dist_` 用原始 `msg.pose.position` 三维模长
3. 每帧成功处理后 `marker_stamp = header.stamp`、`++detection_seq_` 并喂给 KF；`marker_get()` 只按 `now - marker_stamp <= marker_stale_timeout`（0.5 s）判定 `marker_detected_`，超时判丢失。

> 不要转到 `world` 来当目标点。`world` 与 `local_origin` 有 `(1.01, 0.98)` 的固定平移，直接拿 `world` 坐标会和 PX4 odom 差 1 米多。代码注释里记录过：曾导致跟踪误差从 15.7 cm 恶化到 127.9 cm。

### 3.3 偏航角约定

- PX4 `TrajectorySetpoint.yaw` 是 NED yaw。
- Gazebo 模型姿态是 ENU yaw；分析脚本里转换关系为 `yaw_ENU = 90° - yaw_NED`（弧度制 `π/2 - yaw_NED`）。
- `/aruco/pose` 的姿态是“板 → 相机”的旋转；在 `drain_pose_queue()` 处理每帧时取板 +x 轴方向（车头方向）转到 ENU yaw，再转为 NED yaw：
  - 由四元数旋转矩阵取 `R00, R10`，`yaw_enu = atan2(R10, R00)`
  - `yaw_ned = wrapPi(π/2 - yaw_enu)`
- 只有板法向 z 分量 > 0.85 时才认为姿态可信，避免平面姿态歧义。

## 4. 话题与 QoS

`mini_circle_node` 使用 `rclcpp::QoS(5).best_effort()`（兼容 PX4 uORB DDS 的 best-effort）。分析脚本读取 bag 时不受 QoS 影响。

| 话题 | 类型 | 发布/订阅 | 说明 |
|---|---|---|---|
| `/down_camera/image_raw` | `sensor_msgs/Image` | down_cam → detector | 640×480，15 Hz |
| `/aruco/pose` | `geometry_msgs/PoseStamped` | detector → mini_circle | 板中心在 `camera_down_link` 下；header stamp 用图像时间戳 |
| `/fmu/out/vehicle_odometry` | `px4_msgs/VehicleOdometry` | PX4 → mini_circle | 位置/速度/姿态；NED |
| `/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | PX4 → mini_circle | nav_state、arming_state、failsafe |
| `/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | PX4 → mini_circle | `landed`/`ground_contact` 等 |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | mini_circle → PX4 | 10 Hz 心跳 |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | mini_circle → PX4 | 位置/速度/加速度/偏航/角速度 |
| `/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | mini_circle → PX4 | 解锁/上锁/切模式/LAND |
| `/cmd_vel` | `geometry_msgs/Twist` | move_pad → TurtleBot3 | 线速度 + 角速度 |
| `/gazebo/model_states` | `gazebo_msgs/ModelStates` | Gazebo → 仅分析 | 真值；控制器不用 |
| `/clock`、`/tf`、`/tf_static`、`/rosout` | — | 录包/分析 | 仿真时间、坐标变换、日志 |

`tools/record.sh` 录制上述关键话题；新增话题时记得同步 `record.sh`。

## 5. 视觉检测器

### 5.1 混合板布局

物理板 0.5×0.5 m，板面贴图 `assets/aruco_pad/materials/textures/aruco_marker_hybrid.png`（2048×2048）：

| 元素 | 字典/类型 | 物理尺寸 | 板坐标中心 | 用途 |
|---|---|---:|---|---|
| 标准 ArUco ID0 | `DICT_4X4_50` | 0.26 m | (-0.11, 0) | 高空主 marker |
| 标准 ArUco ID4–7 | `DICT_4X4_50` | 0.055 m | (±0.215, ±0.215) | 四角几何约束 |
| `FRACTAL_4L_6` 面板 | aruco2 fractal | 面板 0.23 m，外框约 0.20294 m | (+0.13, 0) | 低空/近距离定位 |

板坐标定义：x 指向车头（base_link +X），y 指向左侧；贴图上方对应板 +y。`board_layout.json` 与 `aruco_detector.cpp` 的 `kBoardMarkers`、`kFractalCx/Cy` 必须同步。

### 5.2 检测与 PnP 流程

1. `cv::aruco::detectMarkers` 检测标准 ArUco，只保留本板 ID（0、4、5、6、7）。
2. `cv::aruco2::detectFractals(image, FRACTAL_4L_6)` 检测 fractal；取轮廓面积最大的一个，用 `getSolvePnpPoints()` 取得内外角点，并转换到板坐标。
3. 初始化：按轮廓面积从大到小尝试标准 marker 的 `SOLVEPNP_IPPE_SQUARE`，转换到板中心；如果标准 marker 都失败且 fractal 点数 ≥4，则用 fractal 角点 `SOLVEPNP_ITERATIVE` 初始化。
4. 联合精化：标准 marker 四角 + fractal 所有可见内外角点一起 `solvePnP(..., useExtrinsicGuess=true, SOLVEPNP_ITERATIVE)`。
5. 按组（每个标准 marker 一组、fractal 一组）计算重投影误差，超过 `max_reproj_err_` 的剔除最差组后重解。
6. 做深度/横向/重投影/非有限检查；输出 `camera_down_link` 下的板中心位姿，再做光学系到 ROS 系的转换。

关键鲁棒性处理：

- 初始位姿失败时会尝试下一个 marker，不会因为最大 marker 一帧失败就丢帧。
- `solvePnP` 出现 NaN 时回退上一组位姿；最终仍非有限则拒收，避免 NaN 进入 `/aruco/pose`。
- `min_marker_depth` 默认 0.05 m，允许末段贴近板面；其他门限：深度 max 10 m、横向 5 m、重投影 8 px。

## 6. 视觉伺服与 KF

### 6.1 输入

`VisionServo::step()` 输入：

- 当前 odom 位姿 `{x, y, z, yaw}`
- 板在 base_link 下的偏移 `{marker_dx_, marker_dy_}`
- 板在 local_origin 下的目标 `{marker_wx_, marker_wy_}`
- 图像时间戳 `marker_stamp`、当前时间、是否新样本、`ground_z_`、`target_altitude_`

只有 `new_sample && marker_stamp != last_stamp_` 才更新 `wx_/wy_` 和滤波器；节点以 10 Hz tick，但检测约 13–15 Hz，样本会合并到最近 tick。

### 6.2 6 状态 CA-KF

状态 `[px, py, vx, vy, ax, ay]`（NED/local_origin 水平系）：

- 模型：匀加速，F 按 dt 传播；Q 为连续白 jerk 离散化（`kKfQJerk=0.01`）。
- 测量：位置 `zx, zy`，H 取位置；`R = (kKfRStd)^2`，`kKfRStd=0.02 m`。
- 门限：2×2 新息协方差 + NIS，`kKfGate=9.21`（2 自由度卡方 99%）。
- 拒绝：NIS 超限时拒绝该帧，P 放大 1.5 倍；连续拒绝 `kKfRecover=3` 次时用当前测量重新初始化。
- 冷启动：位置方差 `R²`，速度方差 `kKfInitVelP=0.02`，加速度方差 `kKfInitAccP=0.0025`（早期版本用 1.0，导致启动尖峰，已改小）。
- dt 仅当 `0.02 < dt < 0.5` 时更新 KF，避免异常间隔破坏协方差。

### 6.3 相位超前与限幅

KF 输出后：

- 用 `speed=|v|`、`acc=|a|`、`cross = vx*ay - vy*ax` 估计旋转方向与角速度 `omega = min(acc/speed, 2.0)`。
- 若 `kAccPhaseLead > 0 && speed > 0.03 && acc > 0.005 && |cross| > 0.3*speed*acc`，把加速度向量绕水平面旋转 `phi = copysign(omega*kAccPhaseLead, cross)`，限幅 ±0.7 rad，保持幅值。这补偿 KF 加速度估计的相位滞后。
- 输出速度限幅 `±kMaxVel=0.5 m/s`；输出加速度限幅 `±kMaxAcc=0.30 m/s²`（只限输出，不回写 KF 状态）。
- 位置输出：`px = wx_ + vx_f_ * kPredictTime`，`kPredictTime=0`；再相对当前 odom 做最大步长限幅 `kMaxStep=0.35 m`，返回 `{odom.x+ex*k, odom.y+ey*k, ground_z-alt, vx_f_, vy_f_, ax_f_, ay_f_}`。

注意：

- 位置目标当前仍使用原始视觉位置 `wx_/wy_`（加 `kPredictTime` 预测），不是 KF 平滑位置；这是早期为隔离滤波器改动保留的行为。
- 加速度相位超前把径向偏外转移为切向滞后，单靠它不能同时消除两者；后来改用板姿态偏航、yawspeed 前馈和启动平滑后整体误差已到约 3–5 cm 量级。
- 实验过把 `kPredictTime` 设为 0.15 s，切向滞后下降但径向偏外增大，总误差变差，已回退为 0。

## 7. 偏航跟随

目标偏航优先直接使用板姿态，不再依赖速度方向 atan2：

1. `marker_get()` 中由 `/aruco/pose` 姿态计算 `board_yaw_ned_`，并按图像时间戳差分得到 `board_yaw_rate_`（一阶低通 tau=0.25 s，限幅 ±1.5 rad/s）。
2. 法向 z > 0.85 才算有效；丢失/转换失败时 `board_yaw_valid_=false`。
3. 在 `mo.servo` 分支中，若 `marker_detected_ && board_yaw_valid_`：
   - `target_yaw_` 以 tau=0.12 s 低通追踪 `board_yaw_ned_`，并用最大 1.0 rad/s 限速。
   - `target_yawspeed_` 以 tau=0.20 s 平滑追踪 `board_yaw_rate_`。
4. 板姿态短时不可信（<0.5 s）时保持目标并衰减前馈；超过 0.5 s 才退回旧的 KF 速度方向 `atan2(t_vy_, t_vx_)` 兜底。
5. 启动/重捕后前 1 s 不更新偏航目标（门控），等 KF 速度与板姿态稳定后再跟随；首次 `has_target_yaw_=false` 时从当前机体 yaw 初始化，避免跳变。
6. 发布 `TrajectorySetpoint.yaw = target_yaw_`、`yawspeed = target_yawspeed_`；位置/速度/加速度通道不受影响。

实测偏航误差（10 次重复，FINAL 段）：`drone-cart` 中位约 -3.3°，`drone-cmd` 约 -0.3°；启动阶段不再左右摆动。

## 8. 任务状态机

`MissionStateMachine` 状态：`SEARCHING`、`TRACKING`、`DESCENDING`、`HOLD`、`FINAL_DESCENT`、`REACQUIRE`、`RESEARCH`、`LOST`（其中 `LOST` 为保留/未走主路径）。`set()` 是私有迁移入口，外部只在 `start_mission` 上升沿调用 `start_search(now)`；节点不再直接指定任务状态。`FlightStateMachine` 进入 `LAND` 后，任务状态机自然不再 tick，不再需要 `LANDING` 占位状态。

### 8.1 正常流程

```text
SEARCHING
  ── 检测到目标 ──► TRACKING（开始对准，servo）
TRACKING
  ── 连续 3 点中值 dist < arrive_dist 且持续 align_hold_time(2s) ──► DESCENDING
DESCENDING（目标高度以 descend_rate 下降，同时 servo）
  ── alt <= land_alt + 0.05 (1.2m) ──► HOLD
HOLD（保持 1.2m 跟踪，hold_duration=2s，且中值误差 < arrive_dist）
  ──► FINAL_DESCENT（目标高度以 final_descend_rate 下降，同时 servo）
FINAL_DESCENT
  ── contact（vehicle_land_detected）或 alt <= touchdown_alt+0.05 (0.20m) ──► DONE
  ── DONE 后 FlightStateMachine 进入 LAND，发 NAV_LAND ──► 上锁
```

高度由节点积分：`target_altitude_` 在下降段按 `descend_rate` 递减并钳在 `land_alt`；末段按 `final_descend_rate` 递减并钳在 `touchdown_alt`。`alt = ground_z_ - odom.position[2]`。

### 8.2 丢失与重捕策略（方案 A）

短时丢帧（`now - last_detected_time_ <= lost_hold_time=0.5s`）：

- `TRACKING`：清 `aligning_`，冻结水平目标，不输出下降。
- `DESCENDING` / `HOLD`：冻结水平目标，暂停下降（不输出 `descend`），保持当前高度。
- `FINAL_DESCENT`：暂停下降，保持最后目标，不继续往板面压。

超过 `lost_hold_time`：

- `TRACKING` / `DESCENDING` / `HOLD` → `REACQUIRE`，日志“保持高度等待重捕”。
- `FINAL_DESCENT`：
  - 若最后视觉距离 `last_seen_dist < close_land_dist=0.4m`，允许就近转 PX4 LAND（走现有 LAND 兜底）。
  - 否则认为离板面还远，不允许盲降：进入 `REACQUIRE`，`climb_to_safe=true`，节点把目标高度提升到 `retry_alt=2.0m`，日志“末段丢失视觉且距离较远,爬升重捕”。

`REACQUIRE`：

- 每来一帧检测（按 `sample_id` 去重）累计 `reacquire_count_`；未检测到则清零。
- 连续 `reacquire_confirm_frames=3` 帧确认后：清中值滤波样本，回到 `TRACKING`，输出 `reset_filter=true`。节点收到后调用 `servo_.reset()`，清 `servo_started_`，并在 1 s smoothstep 内把位置/速度/加速度/偏航平滑接入，避免重捕瞬间跳变。
- 未重捕且已超过 `lost_retry_timeout=3.0s`：
  - 若高度还低于 `retry_alt - 0.05`，触发一次 `climb_to_safe`，进入爬升等待。
  - 到达安全高度后再等 `lost_retry_timeout` 仍无目标 → `DONE` error “重新捕获失败,转安全降落”。
  - 若高度已够，直接 `DONE` error “重捕超时,转安全降落”。
- 爬升重捕总超时 `lost_retry_timeout + 5s` 兜底。

> 说明：`DONE`（即使带 error）在飞行状态机里都会进入 `LAND` 并发送 PX4 `NAV_LAND`，作为最终安全兜底。

### 8.3 搜索失败

`SEARCHING` 超过 `search_timeout=5s` 且重试次数 < `max_retries=3` 时进入 `RESEARCH`，节点升高（`raise=true`）再搜索；`RESEARCH` 到 `alt_reached` 后等待 `research_timeout`，仍未捕获则继续重试；超过次数 `FAILED`。这段用于起飞后初始搜索；正常 4m 起飞一般 1s 内捕获。

## 9. 飞行状态机与 PX4 交互

`FlightStateMachine`：

```text
WAIT (1s)
 → STREAM (1s，持续发 OffboardControlMode + setpoint)
 → OFFBOARD_REQ（发切 OFFBOARD 命令，等 status.offboard）
 → ARM_REQ（发解锁命令，等 armed）
 → TAKEOFF（目标高度 target_altitude，等到 z 接近）
 → MISSION（任务状态机运行）
 → LAND（发 NAV_LAND，等 disarm）
 → DONE（任务结束，节点退出/关闭）
```

- 爬升/任务中如果 PX4 退出 Offboard，直接进入 `LAND` 并报错。
- 起飞超时 20 s → `LAND`。
- `LAND` 状态中 1 Hz 节流重发 `NAV_LAND`（当 `status_.nav_state != AUTO_LAND` 时）。
- 里程计看门狗：`odom_stale_timeout=0.5s` 没收到 odom 时，节点把连续断流秒数作为事实 `FlightInput.odom_stale_sec` 传入 `FlightStateMachine::tick`。状态机全局守卫在已解锁且断流超过 `odom_lost_land_timeout=3s` 时强制转 `LAND` 并输出 `force_land_event`；未超阈值时输出 `publish_setpoint=false` 冻结迁移。节点只负责继续发心跳、不发 setpoint、按 1Hz 重发 LAND；恢复后调用 rebase 补偿任务计时。
- 起飞点：第一帧 odom 的 x/y/z 作为 `start_x_/start_y_/ground_z_`。

## 10. 触地与主动上锁兜底

PX4 在仿真移动板上触地后，由于接触扰动/移动板影响，EKF 估计速度可能长时间不满足 `land_detector` 的静止条件，导致 `vehicle_land_detected.landed` 延迟很久甚至不触发（实测曾延迟约 28s）。因此节点在 `LAND` 状态有两层：

1. **正常兜底**：`vehicle_land_detected.landed && armed` 时发 `send_arm(false)`，日志“着陆检测 landed,发送上锁指令”。
2. **近距视觉确认兜底**：任务阶段（MISSION）记录 `land_close_time_`——当 `/aruco/pose` 位置模长 `< close_land_dist=0.4m`（实际用 `last_marker_dist_`）时刷新。进入 LAND 后，若 armed 且：
   - `now - fsm_.enter_time() > 3.5s`
   - `now - land_close_time_ > 2.0s`
   - 距上次 disarm 指令 > 1.0s

   则主动发 `send_arm(false)`，日志“近距视觉确认后 3.5s 未收到 landed,主动上锁兜底”。

这套兜底面向仿真验证；真机迁移前必须结合高度、推力、land_detected 和视觉置信度重新设计，避免空中误上锁。

## 11. 启动平滑

早期捕获瞬间的问题：位置目标直接跳到板位置（约 31 cm）、KF 冷启动速度/加速度尖峰、偏航用早期噪声速度 atan2 摆动。当前处理：

- 首次 `mo.servo` 记录 `servo_start_time_`、`servo_start_x_/y_`；之后 1 s 内用 smoothstep `s = u²(3-2u)`：
  - 位置目标从起始 odom 位置平滑过渡到 `t.tx/t.ty`
  - 速度、加速度前馈乘以 `s`
- KF 冷启动速度/加速度方差改小（见 6.2）。
- 输出加速度硬限幅 `kMaxAcc=0.30`。
- 偏航/角速度前馈在 `el > 1.0s` 后才开始更新，首次 `target_yaw_` 用当前机头 yaw。
- 重捕时 `reset_filter` 走同样的 1 s 平滑接入流程。

## 12. 小车模型与运动

- 模型：`assets/turtlebot3_waffle_aruco/`，基于官方 `turtlebot3_waffle` 复制，模型名/实例名仍为 `turtlebot3_waffle`，在 `base_link` 加了 ArUco 板 visual 和 collision（box 0.5×0.5×0.005，顶面 z=0.17）。保留官方底盘、轮子、caster、IMU、雷达、相机、`libgazebo_ros_diff_drive.so`。
- 世界：`worlds/car_circle.world`，小车初始 `(1.51, 2.60, 0.05, yaw=1.5708)`，圆心 `(1.01, 2.60)`，默认半径 0.5 m。
- `tools/move_pad.py` 默认 `mode=cart`：20 Hz 发布 `Twist(linear.x=speed, angular.z=speed/radius)`，默认 `speed=0.15`、`radius=0.50`、`omega=0.30`。
- `stop_on_land` 默认 `False`：PX4 进入 AUTO_LAND 时小车继续绕圈；设 `true` 则订阅 `/fmu/out/vehicle_status`，检测到 `NAVIGATION_STATE_AUTO_LAND` 后发零速度并保持停止。
- 旧 `mode:=pad` 仍保留：把独立 `aruco_pad` 实体按圆瞬移，用于静态板/早期测试。

## 13. 第三方组件

- `src/px4_try/third_party/aruco2/`：来自 `rmsalinas/aruco2`，Apache-2.0；为兼容 OpenCV 4.2 做了本地补丁（禁用 SIMD 分支、OpenCL program 判空、头文件路径）。详见该目录 `LICENSE` 与 `NOTICE.md`。
- `assets/turtlebot3_waffle_aruco/`：基于 ROBOTIS 官方 TurtleBot3 Waffle 模型（Apache-2.0）修改，增加车顶固定 ArUco 板；保留官方 LICENSE/NOTICE。
- `assets/asphalt_plane/`：Gazebo 模型数据库的沥青地面模型（Thomas Koletschka），用于给下视相机提供纹理地面。
- `px4_msgs`：PX4 ROS 2 消息定义。
