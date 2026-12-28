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
  ├─ 订阅 /fmu/out/vehicle_odometry、vehicle_status、/aruco/pose
  ├─ TF: camera_down_link → base_link → local_origin
  ├─ VisionServo：6 状态 CA-KF + 加速度相位超前 + 输出限幅
  ├─ MissionController：单一状态机 + 正交 Recovery + SafetyPolicy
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
| `src/px4_try/src/mini_circle_node.cpp` | ROS 适配层：订阅/发布、TF 队列、参数读取、执行 `ControllerOutput`；不保存任务/控制业务状态 |
| `src/px4_try/src/mission_controller.cpp` | 单一所有权控制器：主状态机、正交恢复 Recovery、偏航跟随、高度积分、setpoint 组装、LAND/DONE |
| `src/px4_try/src/safety_policy.cpp` | 无状态安全策略：里程计断流守卫（强降/冻结）、LAND 近距视觉兜底许可 |
| `src/px4_try/src/vision_servo.cpp` | 6 状态 CA-KF、跳变门限、加速度相位超前、速度/加速度限幅、位置输出 |
| `src/px4_try/src/mission_state_machine.cpp`、`flight_state_machine.cpp` | 方案 2 重构前的遗留对照代码，主节点已不再使用（仅保留单测） |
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

1. 先 `canTransform(..., 0)` 检查 `base_link` / `local_origin` 是否就绪；未就绪留到下一拍，就绪后零超时 `transform()`，把板中心从 `camera_down_link` 转到 `base_link`，填入 `VisualSample`：
   - `body_dx = x`
   - `body_dy_frd = -y`（base_link FLU → 伺服使用的 FRD 水平方向）
2. 再转到 `local_origin`，填入 `VisualSample`：
   - `world_x = ENU y`
   - `world_y = ENU x`
   - `dist_3d` 用原始 `msg.pose.position` 三维模长
3. 每帧成功转换后生成一个 `VisualSample`（附带 `stamp_sec = header.stamp`、`yaw_ned/yaw_valid`），通过 `ControllerInput.observations` 交给 `MissionController`；控制器按 `now - 最新帧 stamp <= marker_stale_timeout`（0.5 s）判定 `marker_detected_`，超时判丢失。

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
| `/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | PX4 发布（mini_circle 不订阅） | 当前节点未订阅；落地/上锁由 PX4 land detector + `COM_DISARM_LAND` 处理 |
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

`VisionServo` 接口拆成两步，由 `MissionController::tick()` 驱动：

- `update_measurement({obs.world_x, obs.world_y}, obs.stamp_sec)`：每帧新 `VisualSample` 喂一次 KF 与原始目标位置（按 `stamp_sec` 递增去重）。
- `predict({odom_x, odom_y, odom_z, yaw}, age, ground_z, target_altitude_)`：每拍在伺服分支用最近一帧状态外推，`age = now - last_obs_stamp_`，返回目标位置/前馈与当前高度对应的 `tx/ty`。

节点以 10 Hz tick，但检测约 13–15 Hz，多帧样本会合并到最近 tick 按时间戳顺序处理。

### 6.2 6 状态 CA-KF

状态 `[px, py, vx, vy, ax, ay]`（NED/local_origin 水平系）：

- 模型：匀加速，F 按 dt 传播；Q 为连续白 jerk 离散化（`vision.kf_q_jerk=0.01`）。
- 测量：位置 `zx, zy`，H 取位置；`R = (vision.kf_r_std)^2`，`vision.kf_r_std=0.02 m`。
- 门限：2×2 新息协方差 + NIS，`vision.kf_gate=9.21`（2 自由度卡方 99%）。
- 拒绝：NIS 超限时拒绝该帧，P 放大 1.5 倍；连续拒绝 `vision.kf_recover=3` 次时用当前测量重新初始化。
- 冷启动：位置方差 `R²`，速度方差 `vision.kf_init_vel_p=0.02`，加速度方差 `vision.kf_init_acc_p=0.0025`（早期版本用 1.0，导致启动尖峰，已改小）。
- dt 仅当 `0.02 < dt < 0.5` 时更新 KF，避免异常间隔破坏协方差。

### 6.3 相位超前与限幅

KF 输出后：

- 用 `speed=|v|`、`acc=|a|`、`cross = vx*ay - vy*ax` 估计旋转方向与角速度 `omega = min(acc/speed, 2.0)`。
- 若 `vision.acc_phase_lead > 0 && speed > 0.03 && acc > 0.005 && |cross| > 0.3*speed*acc`，把加速度向量绕水平面旋转 `phi = copysign(omega*vision.acc_phase_lead, cross)`，限幅 ±0.7 rad，保持幅值。这补偿 KF 加速度估计的相位滞后。
- 输出速度限幅 `±vision.max_vel=0.5 m/s`；输出加速度限幅 `±vision.max_acc=0.30 m/s²`（只限输出，不回写 KF 状态）。
- 位置输出：`px = px0 + vx * vision.predict_time`（默认 0；`px0` 由 `vision.use_kf_position` 决定取 `fx_` 或 `wx_`）；再相对当前 odom 做最大步长限幅 `VisionServo::kMaxStep=0.35 m`，返回 `{odom.x+ex*k, odom.y+ey*k, ground_z-alt, vx_f_, vy_f_, ax_f_, ay_f_}`。

注意：

- 位置目标默认使用 KF 滤波位置 `fx_/fy_`（`vision.use_kf_position=true`，使位置/速度/加速度同源），再加 `vision.predict_time` 预测；设为 `false` 时回退原始 `wx_/wy_` 做 A/B。
- 加速度相位超前把径向偏外转移为切向滞后，单靠它不能同时消除两者；后来改用板姿态偏航、yawspeed 前馈和启动平滑后整体误差已到约 3–5 cm 量级。
- 实验过把 `vision.predict_time` 设为 0.15 s，切向滞后下降但径向偏外增大，总误差变差，已回退为 0。

## 7. 偏航跟随

目标偏航优先直接使用板姿态，不再依赖速度方向 atan2：

1. 节点把 `/aruco/pose` 姿态转为板 +x 的 NED 偏航角（`yaw_ned`）并带 `yaw_valid` 填入 `VisualSample`；控制器按图像时间戳差分得到 `board_yaw_rate_`（一阶低通 tau=0.25 s，限幅 ±1.5 rad/s）。
2. 法向 z > 0.85 才算有效；丢失/转换失败时 `board_yaw_valid_=false`。
3. 在伺服输出分支中，若 `marker_detected_ && board_yaw_valid_`：
   - `target_yaw_` 以 tau=0.12 s 低通追踪 `board_yaw_ned_`，并用最大 1.0 rad/s 限速。
   - `target_yawspeed_` 以 tau=0.20 s 平滑追踪 `board_yaw_rate_`。
4. 板姿态短时不可信（<0.5 s）时保持目标并衰减前馈；超过 0.5 s 才退回旧的 KF 速度方向 `atan2(t_vy_, t_vx_)` 兜底。
5. 启动/重捕后前 1 s 不更新偏航目标（门控），等 KF 速度与板姿态稳定后再跟随；首次 `has_target_yaw_=false` 时从当前机体 yaw 初始化，避免跳变。
6. 发布 `TrajectorySetpoint.yaw = target_yaw_`、`yawspeed = target_yawspeed_`；位置/速度/加速度通道不受影响。

实测偏航误差（10 次重复，FINAL 段）：`drone-cart` 中位约 -3.3°，`drone-cmd` 约 -0.3°；启动阶段不再左右摆动。

## 8. 任务状态机（MissionController）

`MissionController` 是唯一的决策者，对外只有 `tick(ControllerInput) -> ControllerOutput`：输入本拍事实，输出动作/日志/setpoint。节点不再保存任务/控制业务状态。

主状态 `State`：`WAIT`、`STREAM`、`OFFBOARD_REQ`、`ARM_REQ`、`TAKEOFF`、`SEARCH`、`SEARCH_CLIMB`、`TRACK`、`DESCEND`、`HOLD`、`FINAL_DESCENT`、`LAND`、`DONE`。

丢失恢复不混进主状态，而是用正交子状态 `Recovery`：`INACTIVE`、`HOLD_WAIT`、`CLIMBING`、`SAFE_SEARCH`。

### 8.1 正常流程

```text
WAIT (1s)
 → STREAM (1s，持续发 OffboardControlMode + setpoint)
 → OFFBOARD_REQ（请求切 OFFBOARD，等 status.offboard；5s 超时：已解锁转 LAND，否则 DONE）
 → ARM_REQ（请求解锁，等 armed；5s 超时 → DONE）
 → TAKEOFF（目标高度 target_altitude，等 alt >= target - 0.1；20s 超时或掉出 Offboard → LAND）
 → SEARCH（连续 capture_confirm_frames=3 帧确认目标 → TRACK，开始算 align_timeout 总预算）
TRACK（servo；连续 3 点中值 dist < arrive_dist 持续 align_hold_time=2s → DESCEND）
DESCEND（目标高度以 descend_rate 下降，同时 servo；alt <= land_alt+0.05 → HOLD）
HOLD（保持 1.2m 跟踪；hold_duration=2s 且中值误差 < arrive_dist 且 alt <= land_alt+0.1 → FINAL_DESCENT）
FINAL_DESCENT（目标高度以 final_descend_rate 下降，同时 servo）
  ── alt <= touchdown_alt+0.05 (默认 0.25m = touchdown_alt 0.20m + 0.05m) 或 final_descent_timeout=15s ──► LAND
LAND（请求 PX4 NAV_LAND，停止发 setpoint，等待 !armed）
  ── 已落地并上锁 ──► DONE（2s 后节点退出）
```

高度由控制器积分：`target_altitude_` 在下降段按 `descend_rate` 递减并钳在 `land_alt`；末段按 `final_descend_rate` 递减并钳在 `touchdown_alt`。`alt = ground_z - odom_z`。`HOLD` 的 `hold_timeout=20s` 仅在 `final_descent && hold_duration>0` 时生效，超时仍未稳定则转 LAND 报错。

### 8.2 搜索与重试（SEARCH / SEARCH_CLIMB）

- `SEARCH`：超过 `search_timeout=5s` 且 `retry_count_ < max_retries=3`：`++retry_count_`，`target_altitude_ += retry_height=0.5`，转 `SEARCH_CLIMB`；否则 LAND 报错“搜索超时,超过最大重试次数”。
- `SEARCH_CLIMB` 前半段（`!climb_reached_`）：等 `alt_reached`（±0.15m）到达目标高度后置 `climb_reached_=true` 并重置计时；等待超过 `search_climb_timeout=5s` 仍未到位则直接 LAND 报错“重试爬升超时,直接降落”。
- `SEARCH_CLIMB` 后半段：到达重试高度后等 `research_timeout=1s` 仍未捕获，若 `retry_count_ < max_retries` 则再升 `retry_height` 继续爬升重试；否则 LAND 报错。
- 捕获连续确认：`SEARCH` 与 `SEARCH_CLIMB` 看到 `marker_detected_` 后不立即转 `TRACK`，需本拍新到帧连续累计 `capture_confirm_frames=3`（相邻帧图像时间戳间隔 ≤0.2s；目标不新鲜、断流恢复或切换状态清零；≤1 等价单帧即捕获）。确认满足才转 `TRACK` 并重置 `align_budget_start_sec_`（对准总预算起点）。未确认期间搜索/研究/爬升超时仍照常生效，不会卡死。`capture_confirm_frames` 由 `ControllerConfig` 定义，节点 declare，launch 可覆盖。

### 8.3 丢失恢复（正交 Recovery）

短时丢帧（`now - last_detected_sec_ <= lost_hold_time=0.5s`）：`marker_detected_` 为假导致伺服分支停止输出（水平目标冻结、前馈清零），但不进入恢复。

`TRACK`/`DESCEND`/`HOLD` 丢失超过 `lost_hold_time`：

- 进入 `Recovery::HOLD_WAIT`：保持当前高度，冻结水平目标（`servo_on=false`），不推进普通状态机。
- 恢复期间确认计数：只有 marker 仍新鲜的新观测才计数；相邻确认帧图像时间戳间隔 >0.2s 或新鲜度断掉则从 1 重新计数。
- 连续 `reacquire_confirm_frames=3` 帧确认 → `finish_recovery()`：回到 `TRACK`，清中值窗口，`servo_.reset()`，`servo_started_=false`，`has_target_yaw_=false`，置 `out.filter_reset=true`（节点清空未消费的视觉队列）；下一拍 servo 重新走 1s smoothstep。注意不重置 `align_budget_start_sec_`，不白送对准总预算。
- `HOLD_WAIT` 中 `now - last_detected_sec_ > lost_retry_timeout=3s`：
  - 高度还低于 `retry_alt - 0.05`：转 `Recovery::CLIMBING`，`target_altitude_ = max(target_altitude_, retry_alt=2.0)`，日志“重捕超时,爬升到安全高度继续搜索”；
  - 否则（已够高）→ LAND 报错“重捕超时,转安全降落”。
- `Recovery::CLIMBING`：`|alt - target_altitude_| < 0.15` → `Recovery::SAFE_SEARCH`；超过 `reacquire_climb_timeout=5s` 未到位 → LAND 报错。
- `Recovery::SAFE_SEARCH`：超过 `lost_retry_timeout=3s` 仍无目标 → LAND 报错“重新捕获失败,转安全降落”。
- 恢复总超时：`now - recovery_start_sec_ > reacquire_total_timeout=15s` → LAND 报错“重捕总超时,转安全降落”（优先于其他恢复分支）。

`FINAL_DESCENT` 丢失（`now - last_detected_sec_ > final_lost_timeout=0.5s`）：

- 若 `alt <= touchdown_alt + 0.05` → LAND“末段丢失视觉但已贴近板面高度,转 PX4 LAND”；
- 否则若 `last_dist_3d_ < close_land_dist=0.40m` → LAND“末段丢失视觉且已接近板面,转 PX4 LAND”；
- 否则进入 `Recovery::CLIMBING`（目标高度提到 `max(target_altitude_, retry_alt)`），日志“末段丢失视觉且距离较远,爬升重捕”。

### 8.4 安全策略与异常保护（SafetyPolicy）

`SafetyPolicy` 是无状态纯策略，只回答“允许/要求什么”，不持有状态、不发命令：

- **里程计断流守卫** `evaluate_odom_guard`：
  - G1（优先）：`state != LAND && state != DONE && armed && odom_stale_sec > odom_lost_land_timeout=3s` → `ForceLand`：控制器转 `LAND`、停止发 setpoint、报错“里程计断流超时,强制降落”并请求 NAV_LAND（auto_land 时不重复请求）。
  - G2：`odom_stale_sec > 0` 且非 `LAND/DONE` → `Freeze`：心跳照发，`setpoint.valid=false`，报 WARN“里程计断流,任务决策已冻结”；断流期间节点不消费视觉队列，恢复边沿清队列并置 `odom_resume_min_stamp_`。
  - 断流恢复时控制器平移各计时器（`state_enter_sec_`、`align_start_sec_`、`align_budget_start_sec_`、`last_detected_sec_`、`recovery_start_sec_`、`recovery_phase_enter_sec_`、`land_close_sec_`、`servo_start_sec_`、`last_board_yaw_time_`），并清连续对准/恢复确认计数，日志“里程计恢复,任务继续;断流时长不计入各状态超时”。
- **时间回跳**：tick 时间回跳 >0.5s 时把当前状态与任务级计时基准移到 `now` 并 `reset_vision_stream()`（清 KF、观测时间戳、世界位置/3D 距离记忆、中值窗口、`aligning_/align_start_sec_`、`servo_started_`、目标偏航、板偏航状态、`land_close_sec_`、恢复确认计数；保留任务级 `align_budget_start_sec_` 并同样移到 `now`），报 WARN；图像时间戳回跳由节点清队列并调用 `reset_vision_stream()`。
- **任务阶段掉出 Offboard**（`SEARCH/SEARCH_CLIMB/TRACK/DESCEND/HOLD/FINAL_DESCENT` 且 `!in.offboard`）→ 立即转 `LAND` 报错。
- **对准总超时**：`TRACK` 中误差仍大于阈值且 `now - align_budget_start_sec_ > align_timeout=20s` → LAND 报错“对准超时,误差仍大于阈值,任务失败”（`align_timeout<=0` 关闭）。
- **下降/末段/保持超时**：`descent_timeout=20s`、`hold_timeout=20s`、`final_descent_timeout=15s` 均转 LAND（保持超时仅在 final_descent 开启时）。
- **LAND 等待超时**：进入 LAND 后 30s 仍 armed，每 5s 打 WARN“降落超时,继续等待(不退出)”，不主动退出。
- **DONE 联锁**：2s 后若 !armed 退出节点；若仍 armed 则 1s 节流 WARN“任务结束但仍在解锁状态,等待上锁”。

## 9. 起飞/飞行状态与 PX4 交互

`WAIT → STREAM → OFFBOARD_REQ → ARM_REQ → TAKEOFF → SEARCH...` 都属于同一个 `MissionController` 主状态机，节点只按 `ControllerOutput` 执行：

- 每拍 `publish_offboard_mode=true`：心跳恒发（PX4 offboard failsafe 只看 OffboardControlMode 频率）。
- `request_offboard`：0.2s 节流发切 OFFBOARD 命令，等 `status.offboard`。
- `request_arm`：0.2s 节流发解锁命令，等 `armed`。
- `request_land`：1s 节流发 NAV_LAND（仅 `state==LAND && !status.auto_land_mode`）。
- `request_disarm`：1s 节流发上锁命令（仅视觉兜底启用且仍 armed）。
- `setpoint.valid=false`（LAND/DONE/AUTO_LAND/断流冻结）时不发 `TrajectorySetpoint`，避免用过期控制量抢 PX4 话题。
- 起飞点：节点/控制器使用 `ground_z` 与 `alt`；首拍记录 `last_sp_x_/last_sp_y_ = odom_x/odom_y`，非伺服拍保持上次水平目标只更新高度目标。

## 10. 触地与主动上锁兜底

PX4 在仿真移动板上触地后，由于接触扰动/移动板影响，EKF 估计速度可能长时间不满足 `land_detector` 的静止条件，导致 `vehicle_land_detected.landed` 延迟很久甚至不触发（实测曾延迟约 28s）。正常情况下依靠 PX4 land detector + `COM_DISARM_LAND`（默认 2s）自动上锁，`LAND` 状态等到 `!armed` 后转 `DONE` 并打“已落地并上锁”。

控制器另外保留一层近距视觉兜底意图（`SafetyPolicy::allow_land_close_fallback`）：任务阶段（`SEARCH/SEARCH_CLIMB/TRACK/DESCEND/HOLD/FINAL_DESCENT`）记录 `land_close_sec_`——当视觉样本 `dist_3d < close_land_dist=0.40m` 时刷新；进入 `LAND` 后若 armed 且 `land_close_sec_>0`、`now - state_enter_sec_ > 3.5s`、`now - land_close_sec_ > 2.0s`、`alt <= touchdown_alt + 0.25`，输出 `request_disarm=true`、`disarm_visual_fallback=true`，节点 1s 节流发 `send_arm(false)` 并打 WARN。

> 注意：当前 `send_arm(false)` 的 `param2` 保持 0（非强制上锁）。PX4 只在自身判定 landed/maybe_landed 时才接受该命令，因此视觉兜底在 PX4 未判定落地时实际不生效；正常落地靠 PX4 自动上锁。将来若改为 `param2=21196` 强制上锁，必须先加 `odom_stale_sec==0` 门控并补单测，防止断流旧低高度在空中切电机。这套兜底只面向仿真，真机迁移前必须重新设计上锁判据。

## 11. 启动平滑

早期捕获瞬间的问题：位置目标直接跳到板位置（约 31 cm）、KF 冷启动速度/加速度尖峰、偏航用早期噪声速度 atan2 摆动。当前处理：

- 首次进入伺服输出（`!servo_started_`）记录 `servo_start_sec_`、`servo_start_x_/servo_start_y_`，并用当前机体 yaw 初始化 `target_yaw_`；之后 1 s 内用 smoothstep `s = u²(3-2u)`：
  - 位置目标从起始 odom 位置平滑过渡到 `t.tx/t.ty`
  - 速度、加速度前馈乘以 `s`
- KF 冷启动速度/加速度方差改小（见 6.2）。
- 输出加速度硬限幅 `vision.max_acc=0.30`。
- 偏航/角速度前馈在 `el_ramp > 1.0s` 后才开始更新，首次 `target_yaw_` 用当前机头 yaw。
- 重捕时 `finish_recovery()` 置 `servo_started_=false` 并输出 `filter_reset=true`，下一拍重新走同样的 1 s 平滑接入流程。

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
