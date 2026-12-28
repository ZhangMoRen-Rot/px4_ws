# 动态移动平台视觉跟踪与自主降落项目报告

> 适用版本：`e7ce1c1` 之后（含视觉回调队列化、精确外推、参数 fail-fast，以及评审后对一阶低通回退路径的小修正）。
> 本文是面向结项/交接/自学的完整说明；更细的操作手册、参数表、排障记录见 `docs/` 下其余文档。

## 1. 项目目标与最终能力

### 1.1 目标

在 PX4 + ROS 2 Foxy + Gazebo Classic 仿真中，让带下视相机的无人机：

1. 从固定起飞点起飞到约 4 m；
2. 用机载下视相机检测地面移动小车顶部的 ArUco 板；
3. 在目标圆周运动时保持水平跟踪与偏航跟随；
4. 自动分段下降：高空跟踪 → 低空保持 → 末段下降；
5. 在接近板面时交接给 PX4 LAND，落到移动平台上并完成上锁。

控制器只使用机载视觉 `/aruco/pose` 和 PX4 里程计；Gazebo 真值只用于离线评估，不作为控制输入。

### 1.2 最终结果概览

- 移动平台：官方 TurtleBot3 Waffle + 顶部固定 0.5 m × 0.5 m 混合多尺度 ArUco 板；基准运动 `R=0.5 m`、`v=0.15 m/s`（约 `ω=0.30 rad/s`）。
- 基准 10 次重复实验（不同初始相位/速度/半径）：**10/10 完整降落并上锁**；DESC 中位误差中位数 4.26 cm（范围 2.06–5.86 cm），FINAL 中位中位数 3.44 cm（1.11–6.92 cm），FINAL 偏航 `drone-cart` 中位约 -3.3°。
- 最近一轮架构修正后两次 headless 完整降落：`1225_1014`、`1225_1016` 均成功，DESC 中位 2.85 / 2.53 cm，转 LAND 后约 3.6–3.8 s 主动上锁完成；offboard/setpoint 发布间隔中位约 0.101 s，最大 0.112–0.117 s。
- 已修复的关键工程问题：时间基不统一、视觉回调阻塞 TF、外推起点错误、异常状态机卡死、非法参数静默回退、移动板接触导致 PX4 上锁延迟。

## 2. 系统总览

### 2.1 数据流

```text
Gazebo（iris_downcam + 下视相机）
        │ /down_camera/image_raw (640×480, 15 Hz)
        ▼
aruco_detector（混合多尺度板检测 + 联合 PnP）
        │ /aruco/pose（板中心在 camera_down_link 下，图像时间戳）
        ▼
mini_circle_node
  ├─ /aruco/pose 回调：只入队
  ├─ 10 Hz tick：drain_pose_queue → TF → KF 更新 → predict 外推
  ├─ MissionController：单一状态机 WAIT/STREAM/OFFBOARD_REQ/ARM_REQ/TAKEOFF/SEARCH/SEARCH_CLIMB/TRACK/DESCEND/HOLD/FINAL_DESCENT/LAND/DONE
  ├─ 正交 Recovery：HOLD_WAIT/CLIMBING/SAFE_SEARCH + SafetyPolicy 安全策略
  └─ /fmu/in/trajectory_setpoint、/fmu/in/offboard_control_mode、/fmu/in/vehicle_command
        ▼
PX4（Offboard 位置+速度+加速度前馈 + 偏航/偏航角速度前馈）
        ▲
        │ /fmu/out/vehicle_odometry、/fmu/out/vehicle_status
        │
Gazebo / TurtleBot3：move_pad.py 发 /cmd_vel 让小车绕圈；板固定在车顶
```

### 2.2 代码模块职责

| 模块 | 文件 | 职责 |
|---|---|---|
| 主节点 | `src/px4_try/src/mini_circle_node.cpp` | ROS 适配层：订阅/发布、TF 队列、参数读取、执行 `ControllerOutput` |
| 控制器 | `mission_controller.*` | 唯一决策者：主状态机、正交 Recovery、KF 调用、偏航、高度积分、setpoint、LAND/DONE |
| 安全策略 | `safety_policy.*` | 无状态策略：里程计断流守卫、LAND 近距视觉兜底许可 |
| 遗留对照 | `mission_state_machine.*`、`flight_state_machine.*` | 方案 2 重构前代码，主节点不再使用 |
| 视觉伺服 | `vision_servo.*` | 6 状态 CA-KF、预测/外推、相位超前、限幅、参数结构体 |
| 检测器 | `aruco_detector.cpp` + `third_party/aruco2/` | 标准 ArUco + fractal marker 检测、联合 PnP、野值闸门 |
| 启动/配置 | `mini_circle.launch.py`、`config/servo_params.yaml` | 参数、仿真时钟、外参、节点启动 |
| 移动平台 | `tools/move_pad.py` | 发布 `/cmd_vel`；`stop_on_land` 默认关闭 |
| 仿真入口 | `run_sim.sh`、`stop_sim.sh`、`tools/record.sh` | headless/GUI 仿真、录包、停止 |
| 分析工具 | `tools/analysis/` | bag 解析、阶段指标、启动平滑、偏航验证、重复实验 |

## 3. 坐标系统与 TF

这是整个项目最容易出错、也最值得先学会的部分。

- Gazebo `world`：ENU（x 东、y 北、z 天）。
- PX4 `local_origin`：起飞点原点，ENU；`world → local_origin` 静态平移 `(1.01, 0.98, 0.04)`。
- `base_link`：ROS/TF 中为 FLU（x 前、y 左、z 上）；视觉伺服内部距离用 FRD 水平方向（y 取反）。
- PX4 odom/控制：NED（x 北、y 东、z 地）。
- 相机：`base_link → camera_down_link` 外参 `(0.108, 0, -0.01)`，绕 Y 轴 +90°；图像上方对应机头 +X。

关键转换：

1. `/aruco/pose` 位置在 `camera_down_link`；转到 `base_link` 得 `VisualSample.body_dx = x`、`body_dy_frd = -y`；转到 `local_origin` 后 `world_x = ENU y`、`world_y = ENU x`。
2. **必须用 `local_origin` 而不是 `world`**：两者有约 1 m 固定偏移；历史错误曾让误差从 15.7 cm 恶化到 127.9 cm。
3. 偏航直接取板 +x 轴（车头方向）：由 `/aruco/pose` 姿态经 TF 转到 `local_origin`，取旋转矩阵第一列得 `yaw_enu`，再 `yaw_ned = wrapPi(π/2 - yaw_enu)`。板法向 z > 0.85 才认为姿态可信。

## 4. 感知：混合多尺度停机坪与检测器

### 4.1 板布局

板尺寸 0.5 m × 0.5 m，板面贴图 `aruco_marker_hybrid.png`（2048×2048）：

- 标准 ArUco ID0：边长 0.26 m，中心 `(-0.11, 0)`，负责高空；
- 标准 ArUco ID4–7：边长 0.055 m，四角 `(±0.215, ±0.215)`，补充中空几何约束；
- `FRACTAL_4L_6` 面板：面板边长 0.23 m，中心 `(+0.13, 0)`，外框物理边长约 0.20294 m，负责低空贴板时仍能提供角点。

布局设计考虑了下视相机相对机体的 +0.108 m 前向偏移：低空视野中心偏向板前部，因此 fractal 面板放在前部。板在模型中同时有 visual 和 collision（0.5×0.5×0.005 m，顶面 z=0.17 m）。

### 4.2 检测与 PnP

- 标准 marker 用 OpenCV `cv::aruco::detectMarkers`；
- fractal 用 vendored `aruco2` 的 `detectFractals(..., FRACTAL_4L_6)`，取轮廓面积最大的一个；
- 初始位姿：按轮廓面积从大到小尝试 `SOLVEPNP_IPPE_SQUARE`，转回板中心；
- 联合精化：所有标准 marker 角点 + fractal 可见内外角点一起 `solvePnP(..., SOLVEPNP_ITERATIVE)`；
- 按组剔除重投影误差最大的 marker，再精化；
- 出口闸门：最小深度、最大深度、横向偏移、平均重投影误差、非有限值检查。

低空合成验证：约 0.07 m 仍能检测；最后几厘米可能因视野/距离丢失，因此末段采用短盲降 + LAND 交接。

## 5. 状态估计、外推与输出

### 5.1 6 状态 CA-KF

状态 `[px, py, vx, vy, ax, ay]`，位置测量 `/aruco/pose` 水平位置：

- 过程模型：匀加速 F；连续白 jerk 离散化 Q（`dt^5/20` 等系数）；
- 测量噪声 `R = kf_r_std² I`，默认 `kf_r_std=0.02 m`；
- 新息 2×2 协方差 + NIS 门限（默认 9.21，2 自由度 99%）；
- 拒绝时协方差 ×1.5；连续 3 次拒绝用当前测量重初始化；
- 长间隔 `dt >= 0.5 s` 直接用当前测量重初始化，避免旧状态被连续 NIS 拒绝后才恢复；
- 启动初值协方差：速度 `0.02`、加速度 `0.0025`，避免冷启动速度/加速度尖峰。

### 5.2 外推与相位超前

- 视觉帧按图像时间戳逐帧喂 KF；
- 10 Hz tick 中 `age = now_sec - marker_stamp`，按匀加速模型外推到当前 tick（最多 0.45 s）；
- 位置默认使用 KF 位置 `fx_/fy_`（`use_kf_position=true`），速度/加速度也用 KF 状态；
- 加速度相位超前：按 `ω = min(acc/speed, 2.0)` 旋转加速度向量方向，旋转角 `ω * acc_phase_lead`，限幅 ±0.7 rad，保持幅值；
- 输出硬限幅：速度 ±0.5 m/s、加速度 ±0.30 m/s²（`vision.max_vel`/`vision.max_acc`）；位置目标相对 odom 最多领先 `VisionServo::kMaxStep=0.35 m`；
- 启动/重捕后 1 s smoothstep 平滑位置与前馈；偏航 1 s 门控。

### 5.3 偏航与 yawspeed

- 目标偏航直接跟板 +x 姿态（tau=0.12 s 低通 + 最大 1.0 rad/s 限速）；
- `yawspeed` 前馈来自板偏航角速度差分（tau=0.20 s 低通）；
- 板姿态不可信超过 0.5 s 才退回 KF 速度方向 `atan2(vy,vx)` 兜底。

### 5.4 时间与实时架构

- 节点统一 `use_sim_time`：仿真 true，真机 false；tick 用节点时钟 timer。
- `/aruco/pose` 回调只入队（过滤非法/重复时间戳；队列上限 15；大幅回跳清队列并重置）。
- 10 Hz tick 内 `drain_pose_queue()` 用 `canTransform(..., 0)` 非阻塞检查 TF；就绪后零超时转换，过期 >0.25 s 丢弃；绝不阻塞单线程 executor。
- 视觉新鲜度只看最近成功处理帧的 `marker_stamp`，不看回调到达时间，防止 TF 断链时误判有目标。
- `vision.*` 参数通过 YAML/ROS 只读参数启动读取一次；非法值 fail-fast，节点 FATAL 退出。

## 6. 任务状态机与安全策略

- **单一所有权控制器**：`MissionController::tick()` 是唯一决策点，主状态 `WAIT → STREAM → OFFBOARD_REQ → ARM_REQ → TAKEOFF → SEARCH → TRACK → DESCEND → HOLD → FINAL_DESCENT → LAND → DONE`，另含 `SEARCH_CLIMB`（搜索重试爬升）。节点 `mini_circle_node` 只做 ROS 适配（订阅/发布、TF 打包 `VisualSample`、参数读取、执行 `ControllerOutput`），不保存任务/控制状态。
- **正交丢失恢复**：`Recovery = INACTIVE / HOLD_WAIT / CLIMBING / SAFE_SEARCH`，不把重捕/丢失混进主状态。
- **无状态安全策略**：`SafetyPolicy::evaluate_odom_guard` 决定断流冻结（G2）或强制转 `LAND`（G1，已解锁且断流超过 `odom_lost_land_timeout=3 s`，`LAND/DONE` 不受守卫拦截）；`allow_land_close_fallback` 决定 LAND 近距视觉兜底上锁许可。真正状态切换/日志/动作仍由 `MissionController` 完成。

关键策略：

1. **对准**：TRACK 中连续 3 点中值误差 < `arrive_dist` 持续 `align_hold_time` 才下降；`align_timeout=20 s` 是从首次捕获进入 TRACK 起的总预算（恢复重入不重置），超时未稳定则转 PX4 LAND 报错（`<=0` 关闭）。
2. **下降**：DESCEND 降到 `land_alt=1.2 m` 进入 HOLD；下降中丢视觉短时冻结、暂停下降。
3. **低空保持**：HOLD 更新中值窗口，`hold_duration=2 s` 且误差稳定后进入 FINAL_DESCENT；`hold_timeout=20 s` 超时兜底（仅在 `final_descent && hold_duration>0` 时生效）。
4. **末段**：FINAL_DESCENT 以 `final_descend_rate=0.2 m/s` 降到 `touchdown_alt=0.20 m` 交接 PX4 LAND；短时丢视觉容忍 `final_lost_timeout=0.5 s`，超时后若已贴近板面高度或最后 3D 距离 <`close_land_dist=0.4 m` 才允许转 LAND，否则进入 `Recovery::CLIMBING` 爬升重捕；`final_descent_timeout=15 s` 超时转 LAND。
5. **丢失重捕**：TRACK/DESCEND/HOLD 丢失超过 `lost_hold_time=0.5 s` 进入 `Recovery::HOLD_WAIT`；超过 `lost_retry_timeout=3 s` 且高度不足则转 `CLIMBING` 爬到 `retry_alt=2.0 m` 后进入 `SAFE_SEARCH`；总超时 `reacquire_total_timeout=15 s`、爬升超时 `reacquire_climb_timeout=5 s`；重捕需连续 3 帧（相邻帧间隔 ≤0.2 s）确认，成功后重置 KF 并 1 s 平滑接入，且不重置对准总预算。
6. **搜索捕获与重试**：SEARCH/SEARCH_CLIMB 需连续 `capture_confirm_frames=3` 帧（相邻帧间隔 ≤0.2 s）确认目标才转 TRACK，未确认期间搜索超时照常生效；SEARCH 超时 `search_timeout=5 s` 后升高 `retry_height=0.5 m` 进入 SEARCH_CLIMB，最多 `max_retries=3` 次；爬升等待超过 `search_climb_timeout=5 s` → 直接 LAND；到达重试高度后重新搜索 `research_timeout=1 s`，仍未捕获则继续升高重试，超过次数转 LAND。
7. **触地兜底**：正常落地靠 PX4 land detector + `COM_DISARM_LAND` 自动上锁；控制器的近距视觉兜底意图在 `land_close_sec_>0`、进入 LAND 超过 3.5 s、近距视觉超过 2 s、`alt <= touchdown_alt+0.25` 时请求 disarm，但当前 `send_arm(false)` 的 `param2=0`（非强制），PX4 仅在自身判定 landed/maybe_landed 时接受，故该兜底在 PX4 未判定落地时实际不生效。`tools/move_pad.py` 的 `stop_on_land` 默认关闭，需要时可显式开启。

> 注意：主动 disarm 兜底是为移动板接触导致 PX4 EKF/land detector 速度发散而加的**仿真安全补丁**；真机不能直接照搬，真机需重新确认上锁判据与 failsafe。

## 7. 仿真环境与运行方式

- 无人机：PX4 v1.14.4，自定义机型 `1014_gazebo-classic_iris_downcam`，Gazebo 模型 `iris_downcam`（`iris` + 下视 `down_cam`，IMU 噪声补丁）。
- 移动平台：官方 TurtleBot3 Waffle 模型副本 `turtlebot3_waffle_aruco`，顶部固定 ArUco 板。
- 启动（仅 headless，不启动 gzclient）：

```bash
cd ~/px4_ws
./stop_sim.sh
./assets/install_models.sh
./run_sim.sh --headless --car
# 另开 tmux/终端：
python3 ~/px4_ws/tools/move_pad.py
bash ~/px4_ws/tools/record.sh
DISPLAY= ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0
```

更完整的从零环境恢复见 `docs/quickstart.md`。

## 8. 实验与结果

### 8.1 基准 10 次重复实验（板姿态偏航版本）

配置覆盖 4 个初始相位、速度 0.10/0.15/0.20 m/s、半径 0.4/0.5 m：

- 10/10 成功落地并上锁；
- DESC：中位误差中位 4.26 cm（2.06–5.86），P95 中位 6.54 cm（4.01–9.74）；
- HOLD：中位 3.17 cm（0.81–6.19），P95 3.91 cm（1.27–6.49）；
- FINAL：中位 3.44 cm（1.11–6.92），P95 5.24 cm（1.73–9.95）；
- FINAL 偏航 `drone-cart` 中位约 -3.29°（-4.49° ~ -1.79°），`drone-cmd` 中位 -0.29°；
- 落点偏移中位约 5.65 cm（2.06–12.95）：v=0.10 约 2–7 cm，v=0.15 约 3–8 cm，v=0.20 约 12–13 cm；
- 5/10 在捕获后约 1 s 出现一次短时丢失并触发重捕 reset，随后均恢复成功。

速度越高落点偏移越大，主要因为转入 PX4 LAND 后无人机不再水平跟踪，而小车仍以该速度运动，触地下降期间产生滞后。

### 8.2 最新架构修正后的验证

`e7ce1c1` 后两次完整 headless 降落：

| bag | DESC med/P95 (cm) | HOLD med/P95 (cm) | FINAL med/P95 (cm) | 落地偏移 (cm) | 转 LAND 误差 (cm) |
|---|---:|---:|---:|---:|---:|
| `1225_1014` | 2.85 / 4.62 | 1.90 / 2.50 | 2.27 / 5.42 | 4.99 | 4.0 |
| `1225_1016` | 2.53 / 4.63 | 5.55 / 6.19 | 3.15 / 5.18 | 3.75 | 9.0 |

- 两次均完整落到移动板并主动上锁，`/rosout` 无 ERROR、无 TF 错误；
- offboard/setpoint 发布间隔中位约 0.1011–0.1013 s，最大 0.1116–0.1169 s，之前单拍 0.2047 s 的阻塞消失；
- 指标与改前 `1225_0006`（DESC 2.37/4.43、落地 4.19）相比在重复波动范围内，主要收益是实时性和确定性。

### 8.3 历史关键结论

- α-β-γ → 6 状态 CA-KF：位置估计基本持平，速度相位明显改善；加速度方向偏差主要来自滤波器时间滞后，平移对齐后 40–45° 降到约 11°。
- 加速度相位超前：径向偏外从约 5.5 cm 降到约 2.5 cm，但误差转移到切向；总误差基本持平。
- 仅提前位置（`predict_time=0.15`）失败：切向改善但径向恶化，已回退为 0。
- 偏航从速度方向改为板姿态：FINAL `drone-cart` 从约 -10° 降到约 -3°，启动不再左右摆。
- 启动抖动修复：1 s smoothstep、KF 初值方差降低、加速度限幅、偏航门控后，启动 0–1 s 加速度尖峰从 1.1 m/s² 降到约 0.02–0.09 m/s²。
- 移动板 LAND 延迟：物理上早已落在板上，但 PX4 odom/land detector 因接触扰动速度发散，历史上曾采用“停小车（可选）+ 近距视觉确认 3.5 s 主动 disarm 兜底”。现状：正常落地依赖 PX4 land detector + `COM_DISARM_LAND` 自动上锁；节点保留近距视觉 disarm 请求兜底意图，但 `send_arm(false)` 的 `param2=0` 非强制，PX4 未判定 landed/maybe_landed 时不生效（详见 architecture.md 第 10 节）。

## 9. 已知限制与真机迁移风险

1. 近距视觉 disarm 兜底意图是仿真补丁（当前 `param2=0` 非强制，PX4 未判定落地时不生效），真机需重新设计触地判据和 failsafe。
2. 移动平台在仿真中是差速小车；真实平台动力学、打滑、坡度和通信延迟不同。
3. 低空最后几厘米仍可能丢视觉，依赖短盲降和 PX4 LAND；真机需重新评估板尺寸、相机外参/标定、照明和运动模糊。
4. `align_timeout` 超时直接受控转 LAND 是策略选择，真机需确认落点安全和复飞策略。
5. 参数外置但结构常量 `VisionServo::kMaxStep` 仍编译期；`vision.*` 的 double 参数在 YAML 中要写小数点（如 `9.21`，不要写 `9`）。
6. 非 KF 回退路径仅用于对照实验，默认控制路径是 CA-KF + KF 位置。
7. 目前只验证了仿真；真机需要相机内参/外参标定、时间同步、振动/延迟辨识、PX4 参数与 failsafe 联调。

## 10. 如何学会做这个项目（教学路线）

建议按“先看懂数据流，再能改一处并验证”的顺序学，不要一上来抠公式。

1. **跑通与看日志**：按 `docs/quickstart.md` 启动一次 headless 降落，认识 `/aruco/pose`、`trajectory_setpoint`、`/rosout` 阶段日志。
2. **坐标与 TF**：手算一次 `camera_down_link → base_link → local_origin → NED` 的变换；回答“为什么不能用 world 当目标点”。
3. **看懂一个 bag**：用 `tools/analysis/analyze_yaw3.py` 读一次结果，分清 DESC/HOLD/FINAL/LAND 和“跟踪误差/落点偏移/偏航误差”。
4. **看懂 KF**：先用物理图像理解“位置测量 → 估计速度/加速度 → 外推到当前 tick”，再对应代码中的 F/Q/R/NIS/重初始化。
5. **做一次单变量实验**：只改 `servo_params.yaml` 一个键（例如 `vision.max_acc`），跑 2–3 次，记录阶段指标，学会不把单次波动当结论。
6. **状态机与安全**：沿着 `TRACK → DESCEND → HOLD → FINAL_DESCENT → LAND` 读状态转移，再看正交 Recovery 的 `HOLD_WAIT/CLIMBING/SAFE_SEARCH` 短丢/长丢/爬升/超时分支。
7. **自己改一处小功能**：例如改 `land_alt` 或 `hold_timeout`，先备份、编译、headless 验证、按统一指标对比。
8. **最后再碰感知**：多尺度板布局和联合 PnP 涉及几何与图像，放在坐标系、滤波、状态机都理解之后。

学习时始终记住三条底线：

- 控制器不碰仿真真值；
- 一次只改一个变量，固定条件重复验证；
- 先看数据分段和物理意义，再看总误差数字。
