# 参数、调参与历史实验结论

本文记录当前参数、每个参数的作用、推荐调参顺序，以及已经做过的单变量实验结论。以后想继续优化时，先看“不要重复踩的坑”。

## 1. 当前基准参数

### 1.1 视觉伺服 / KF（`vision_servo.hpp` 的 `VisionServoParams`）

视觉伺服参数通过 ROS 参数（`vision.*`）在启动时读取一次并设为只读，默认值在 `VisionServoParams` 中定义；默认 YAML 为 `src/px4_try/config/servo_params.yaml`。做单变量实验时复制该 YAML、修改后通过 launch 参数 `servo_params_file:=/path/to/xxx.yaml` 传入，不需要重新编译，也不会在飞行中动态改参。启动日志会打印 `VisionServo参数: ...`，bag 的 `/rosout` 可追溯。非法参数（如 `vision.kf_r_std<=0`、`vision.kf_recover<1`）会直接 `FATAL` 报错退出，不再静默回退默认值。

| ROS 参数 | 当前值 | 作用 |
|---|---:|---|
| `vision.use_kalman` | `true` | 使用 6 状态 CA-KF；`false` 时回退原始视觉位置（无速度/加速度前馈） |
| `vision.use_kf_position` | `true` | 位置目标使用 KF 滤波位置；`false` 回退原始视觉位置做 A/B |
| `vision.kf_q_jerk` | `0.01` | 连续白 jerk 过程噪声；越大越跟得快但噪声/抖动越大 |
| `vision.kf_r_std` | `0.02` | 位置测量噪声标准差（m），R = 0.02² |
| `vision.kf_gate` | `9.21` | 2 自由度卡方 99% 新息门限；越小越容易拒绝野值 |
| `vision.kf_recover` | `3` | 连续拒绝多少次后用当前测量重初始化 |
| `vision.kf_init_vel_p` | `0.02` | KF 冷启动速度方差 |
| `vision.kf_init_acc_p` | `0.0025` | KF 冷启动加速度方差 |
| `vision.acc_phase_lead` | `0.6` | 加速度相位超前时间（s）；0 关闭 |
| `vision.predict_time` | `0.0` | 位置预测时间（s）；已实验 0.15 效果变差并回退 |
| `vision.max_vel` | `0.5` | 输出速度硬限幅（m/s），不回写 KF |
| `vision.max_acc` | `0.30` | 输出加速度硬限幅（m/s²），防止启动/异常前馈尖峰 |
| `VisionServo::kMaxStep`（编译期常量） | `0.35` | 相对当前 odom 的最大位置目标步长（m），安全护栏不参数化 |

其余内部常数：

- KF 状态 `[px, py, vx, vy, ax, ay]`，NED/local_origin 水平系。
- F 为匀加速模型；Q 为连续白 jerk 离散化。
- 视觉回调只把 `/aruco/pose` 入队（过滤非有限/重复时间戳，队列上限 15），不查 TF、不更新 KF，避免阻塞单线程 executor。10Hz tick 内 `drain_pose_queue()` 非阻塞消费：`canTransform(..., 0)` 未就绪则留到下一拍，就绪后零超时 TF 转换，逐帧用图像时间戳更新 KF。
- KF 更新规则：`0.02 < dt < 0.5` 正常更新；`dt >= 0.5` 直接用当前测量重初始化，避免旧状态被连续 NIS 拒绝；`dt <= 0.02` 重复/异常时间戳跳过。tick 用最近一帧状态按 `age = now_sec - marker_stamp`（最近成功处理帧的图像时间戳）做匀加速外推，最多外推到 0.45s（小于 marker stale 0.5s）。
- 相位超前：`omega = min(acc/speed, 2.0)`，旋转角 `phi = copysign(omega*acc_phase_lead, cross)`，限幅 ±0.7 rad；条件 `speed>0.03 && acc>0.005 && |cross|>0.3*speed*acc`。
- 位置输出默认使用 KF 滤波位置 `fx_/fy_` + 速度外推 + `predict_time`；`vision.use_kf_position=false` 时回退原始 `wx_/wy_` 做 A/B。

### 1.2 任务与降落（`mission_controller.hpp` 的 `ControllerConfig`，launch 可覆盖）

| 参数 | 默认值 | 作用 / 备注 |
|---|---:|---|
| `takeoff_height` | 3.0（常用 4.0） | 起飞高度；半径 0.5 m 建议 4.0 m |
| `search_timeout` | 5.0 | 起飞后搜索超时（s） |
| `search_climb_timeout` | 5.0 | 搜索重试爬升到位等待超时（s），超时直接转 LAND |
| `retry_height` | 0.5 | 每次搜索重试升高高度（m） |
| `max_retries` | 3 | 搜索重试最大次数 |
| `research_timeout` | 1.0 | 到达重试高度后重新搜索超时（s） |
| `capture_confirm_frames` | 3 | 首次捕获需要连续确认的帧数（相邻帧间隔 ≤0.2 s，≤1 等价单帧即捕获） |
| `arrive_dist` | 0.1 | 对准完成阈值（m） |
| `align_hold_time` | 2.0 | 连续稳定对准多久后开始下降（s） |
| `align_timeout` | 20.0 | 进入 TRACK 后的对准总预算（s），不因短暂达标或恢复重入重置；超时仍未稳定则转 LAND 报错；`<=0` 关闭 |
| `descend_rate` | 0.3 | 下降段速度（m/s） |
| `land_alt` | 1.2 | 低空保持高度（m） |
| `descent_timeout` | 20.0 | 下降段超时（s） |
| `hold_duration` | 2.0 | 低空保持多久后末段下降（s）；0 表示一直保持 |
| `hold_timeout` | 20.0 | 低空保持超时（s），仅 `final_descent && hold_duration>0` 时生效 |
| `final_descent` | `true` | 是否执行末段下降 |
| `final_descend_rate` | 0.2 | 末段下降速度（m/s） |
| `touchdown_alt` | 0.20 | 转 PX4 LAND 的高度（m）；0.15 实验更差 |
| `final_lost_timeout` | 0.5 | 末段盲降容忍时间（s）；1.0 实验更差 |
| `final_descent_timeout` | 15.0 | 末段下降超时（s） |
| `lost_hold_time` | 0.5 | 短时丢帧冻结时间（s） |
| `lost_retry_timeout` | 3.0 | 丢失后进入爬升/安全兜底的等待（s）；也是 SAFE_SEARCH 超时 |
| `reacquire_total_timeout` | 15.0 | 重捕总超时（s），从进入 Recovery 起算 |
| `reacquire_climb_timeout` | 5.0 | 重捕爬升到安全高度的超时（s） |
| `close_land_dist` | 0.4 | 末段最后视觉距离小于此值才允许就近转 LAND（m） |
| `reacquire_confirm_frames` | 3 | 重捕连续确认帧数（相邻帧间隔 ≤0.2 s） |
| `retry_alt` | 2.0 | 重捕安全高度（m） |
| `marker_stale_timeout` | 0.5 | `/aruco/pose` 超时判定（s） |
| `odom_stale_timeout` | 0.5 | 里程计断流判定（s） |
| `odom_lost_land_timeout` | 3.0 | 里程计断流后强制降落时间（s） |

launch 参数透传见 `src/px4_try/launch/mini_circle.launch.py`，上表任务参数均已通过 launch 参数与节点 declare 暴露（默认值与 `ControllerConfig` 一致）；旧的 `lost_timeout` 属于遗留对照状态机，当前主控制器不使用。

### 1.3 控制器内部常数

| 位置 | 值 | 作用 |
|---|---:|---|
| `mission_controller.cpp` 偏航板姿态低通 | tau=0.12 s | `target_yaw_` 追踪 `board_yaw_ned_`，最大 1.0 rad/s |
| 偏航角速度低通 | tau=0.20 s | `target_yawspeed_` 追踪 `board_yaw_rate_` |
| 板角速度差分低通 | tau=0.25 s，限幅 ±1.5 rad/s | 由连续图像时间戳差分 |
| 板姿态可信门限 | normal z > 0.85 | 平面姿态歧义保护 |
| 启动/重捕平滑 | 1.0 s smoothstep | 位置/前馈/偏航门控 |
| 偏航/前馈启用延迟 | `servo_start` 后 `el_ramp > 1.0 s` | 等 KF 速度稳定 |
| LAND 主动上锁 | 3.5 s + 近距视觉记录 + 高度门控（`alt <= touchdown_alt + 0.25`） | 见 architecture.md 第 10 节 |
| `move_pad.py` | `speed=0.15, radius=0.50, omega=0.30` | 小车圆周运动 |

### 1.4 小车运动参数（`tools/move_pad.py`）

| 参数 | 默认 | 说明 |
|---|---:|---|
| `mode` | `cart` | `cart` 差速小车；`pad` 旧静态板瞬移 |
| `center_x` / `center_y` | 1.01 / 2.60 | 圆周中心 |
| `radius` | 0.50 | 圆周半径（m） |
| `speed` | 0.15 | 线速度（m/s） |
| `rate` | 20.0 | `/cmd_vel` 发布频率 |
| `cmd_topic` | `/cmd_vel` | 速度话题 |
| `stop_on_land` | `False` | 检测到 PX4 AUTO_LAND 时是否停车 |

> 改 `radius` 时必须同步改 `worlds/car_circle.world` 里小车初始 spawn 位置，否则起步会瞬移。默认半径 0.5 m 对应 spawn `(1.51, 2.60)`。

## 2. 调参顺序建议

不要同时改多个参数。推荐单变量、固定条件、重复 2–3 次：

1. **先保证视觉/检测稳定**：看 `/aruco/pose` 的间隔、丢失率、重投影误差；如果检测本身抖动，调控制参数没有意义。
2. **滤波器**：`vision.kf_q_jerk`、`vision.kf_r_std`、`vision.kf_gate`。用离线 bag 回放评估速度/加速度相位与噪声，再看实飞。
3. **前馈/限幅**：`vision.acc_phase_lead`、`vision.max_acc`、`vision.max_vel`。注意加速度方向滞后与径向/切向误差的权衡。
4. **任务时序**：`align_hold_time`、`land_alt`、`hold_duration`、`touchdown_alt`、`final_descend_rate`、`final_lost_timeout`。
5. **丢失策略**：`lost_hold_time`、`lost_retry_timeout`、`reacquire_confirm_frames`、`retry_alt`、`close_land_dist`。
6. **偏航**：板姿态已经足够准，优先调低通/门控而不是回到速度 atan2。
7. **启动过渡**：只在捕获/重捕瞬间出现尖峰时调 1 s smoothstep、KF 初值方差、偏航门控；稳态误差不要靠改启动参数解决。

每次实验至少记录：中位/P95/max 水平误差、径向/切向分量、偏航 `drone-cart`/`drone-cmd`、`/aruco/pose` 最大 gap、末段是否丢失、转 LAND 误差、落地后偏移、是否上锁。

## 3. 历史实验结论（不要重复踩坑）

### 3.1 α-β-γ → 6 状态 CA-KF

- 旧 α-β-γ：α=0.5、β=0.12、γ=0.008。
- 离线 4 个 bag 对比：KF 位置估计与 α-β-γ 基本持平（位置误差主要是原始视觉固定偏置，KF 消不掉）；速度估计明显更好，速度相位滞后降低约 1.6–3.1°。
- 加速度方向：α-β-γ 约 40°，KF 约 27°，实际 setpoint 约 45°；时间对齐后都降到约 11°，说明方向偏差主要来自滤波器相位滞后，不是坐标系错误。
- KF 门限坑：纯 NIS 门限在启动长间隔时曾连续拒绝并锁死；加入“连续拒绝 3 次重初始化”后恢复。
- KF 调参：q=0.009–0.010 时加速度 RMSE 最低；q 增大到 0.05 方向误差降到约 22°，但加速度 P95 从 0.082 恶化到 0.102，因此保留 q=0.01。

### 3.2 加速度相位超前

- 未加时：setpoint 加速度方向误差约 31°，延迟约 0.92 s；加 `vision.acc_phase_lead=0.6` 后方向误差约 13°，延迟约 0.42 s。
- 效果：径向偏外从约 3.7 cm 降到约 2.5 cm；但切向滞后从约 2.1 cm 增到约 3.4 cm，总误差基本持平（中位 4.53 → 4.65 cm）。
- 结论：相位超前修正径向偏外，但把误差转移到切向；不要只看总误差，要分径向/切向看。

### 3.3 位置预测 `vision.predict_time`

- 实验设为 0.15 s：切向滞后从 3.4 cm 降到 2.1 cm，但径向偏外从 2.3 cm 增到 4.4 cm，总误差中位 4.65 → 5.06 cm，P95 7.80 → 8.17 cm。
- 原因：只提前位置，不同时对齐速度/加速度前馈，等于改变了相对相位。
- 已回退为 0.0；如果未来再做，必须位置/速度/加速度统一预测或统一延迟补偿。

### 3.4 末段交接高度 `touchdown_alt`

- 0.35 m → 0.20 m：落地后偏移从约 9–10 cm 降到约 4–5 cm；转 LAND 后约 0.5 s 内触板。
- 0.20 m → 0.15 m：低空可见 marker 更少、PnP 误差变大，末段误差变大，落点偏移反而约 14 cm。
- 当前保留 0.20 m。

### 3.5 末段丢视觉容忍 `final_lost_timeout`

- 1.0 s：末段约 0.24 m 丢视觉后盲降约 1.3 s，转 LAND 误差约 11.5 cm，落地偏移约 17 cm。
- 0.5 s：末段丢视觉后更早转 LAND，配合主动上锁兜底，表现更稳。
- 当前默认 0.5 s。

### 3.6 偏航跟随：速度方向 → 板姿态

- 初版：`yaw_raw = atan2(t_vy_, t_vx_)`，一阶平滑 tau=0.3 s，无 yawspeed。实测总偏航滞后约 12–19°，启动时因 KF 速度噪声左右摆动。
- 加 yawspeed 前馈后：`drone-cmd` 误差从约 -5~-6° 降到约 ±1°，但 `drone-cart` 仍有约 7–9°（来自目标 yaw 平滑滞后）。
- 改用板姿态直接求 yaw + 板角速度差分：启动不再摆，FINAL 段 `drone-cart` 约 -2.8~-3.3°，`drone-cmd` 约 ±0.5°；三次不同相位验证成功，随后 10 次重复也稳定。
- 板姿态早期偶发平面姿态歧义（normal z 0.73/0.85 时 yaw 误差可达 ~9°），已用 normal z > 0.85 门控；板姿态不可信超过 0.5 s 才退回速度 atan2 兜底。

### 3.7 启动抖动修复

问题 bag `1224_1258`：捕获瞬间位置 setpoint 跳约 31 cm；KF 速度/加速度尖峰，加速度最大约 1.1 m/s²；偏航目标在 105°→131°→67° 摆动，yawspeed 尖峰 -0.69 rad/s。

修复：

1. 1 s smoothstep 位置过渡 + 前馈按 s 放开。
2. KF 冷启动速度/加速度方差从 1.0 降到 0.02/0.0025。
3. 加速度前馈硬限幅 ±0.30 m/s²。
4. 偏航/yawspeed 1 s 门控，首次目标从当前机头 yaw 初始化。

效果（bag `1224_1326`）：捕获后 0–1 s 速度 max 0.151 m/s、加速度 max 0.019 m/s²、偏航 89.8–101.1°、yawrate -0.04–0.00；稳态误差未变差。

### 3.8 丢失策略（方案 A）

- 中时丢帧（DESC 暂停 detector 1.5 s）：冻结下降、重捕确认 3 帧、`filter_reset`（节点清队列）、1 s 平滑接入，后续正常下降并上锁，落点误差 1.8 cm。
- 长时丢帧（HOLD 暂停 detector 4.5 s）：3 s 后触发 `Recovery::CLIMBING` 升到 2.0 m；恢复检测后连续 3 帧确认重捕，重置 KF 平滑接入，后续重新下降、末段、LAND 并上锁，落点误差 2.4 cm。
- 测试脚本 `tools/analysis/loss_driver.py` 通过 `/rosout` 匹配“到达可见高度”后 `pkill -STOP aruco_detector`，等待 `PAUSE` 秒后 `-CONT`。

### 3.9 小车/LAND 阶段

- 早期 `aruco_cart` 自制模型因世界 `<physics>` 求解器参数导致车轮严重打滑，后改用官方 TurtleBot3 模型 + 最小物理块。
- PX4 LAND 后移动板接触会使 PX4 odom/速度估计发散，`land_detected` 延迟很久甚至不触发；曾试过 LAND 时停小车，仍不能保证 PX4 自动上锁。
- 最终方案：`stop_on_land` 默认关闭（用户要求无人机降落后小车继续运动）；节点保留近距视觉确认 + 3.5 s 主动 disarm 兜底。实测转 LAND 后约 3.6 s 上锁。
- 10 次重复：速度 0.10 m/s 落点约 2–7 cm，0.15 m/s 约 3–8 cm，0.20 m/s 约 12–13 cm。速度越高，LAND 阶段小车继续运动造成的落点滞后越大。

## 4. 调参纪律

- 一次只改一个参数，固定半径/速度/初始相位。
- 先离线回放（同一 bag 可重复），再实飞；离线结论只是筛选，最终以实飞统计为准。
- 每个配置至少重复 2–3 次；比较中位数、P95，不只看最好一次。
- 修改默认值前先备份或提交 git；重要实验在 commit message / 文档里记录 bag 名和结论。
- 不要用 Gazebo 真值做控制输入；真值只用于离线评估。
- 不要为了消除启动抖动而牺牲稳态相位；启动过渡只影响前 1 s。
- 仿真只能无界面运行（`--headless`），不要启动 `gzclient`；用户自己可用 GUI。
