# 项目交接：状态、决策与后续路线

这份文档是给未来的自己/接手者的“上下文快照”。如果只读一份文档，先读 [README.md](../README.md)；要恢复环境读 [quickstart.md](quickstart.md)；要改代码读 [architecture.md](architecture.md) 和 [tuning.md](tuning.md)。

## 1. 项目现在做到了什么

当前仓库（`ZhangMoRen-Rot/px4_ws`，公开）实现了一个完整的仿真闭环：

1. 官方 TurtleBot3 Waffle 顶着 0.5×0.5 m 固定 ArUco 混合多尺度停机坪，按 `R=0.5 m, v=0.15 m/s, ω=0.30 rad/s` 绕圈。
2. 无人机（PX4 v1.14.4 SITL，Iris + 下视相机）从 4.0 m 起飞，用下视相机检测板，6 状态 CA-KF 估计目标运动，输出位置/速度/加速度前馈到 PX4 Offboard。
3. 任务状态机自动完成：搜索 → 对准 → 4.0 m 跟踪 → 下降到 1.2 m 保持 → 末段下降到 0.20 m → 转 PX4 LAND → 触地/上锁。
4. 偏航直接跟随板姿态（板 +x 轴），并前馈板角速度；启动和重捕有 1 s 平滑接入。
5. 视觉丢失按方案 A 分层处理：短时冻结、中长时重捕、超时爬升到 2.0 m、再失败安全降落；末段近距离丢视觉允许转 LAND，远距离则爬升重捕。
6. 10 次不同初始相位/速度/半径的 headless 重复实验：10/10 成功上锁，无任务失败/降落超时；DESC/HOLD/FINAL 水平误差中位约 4.26/3.17/3.44 cm；偏航 FINAL `drone-cart` 约 -3.3°；落点偏移中位约 5.65 cm（随速度 0.10→0.20 m/s 从约 2–7 cm 增到 12–13 cm）。

当前限制：只在仿真验证；稳定速度范围约 0.10–0.20 m/s；真机相机标定、时间同步、安全上锁策略还没做；launch 里 `rqt_console` 仍无条件启动（RViz 已支持 `rviz:=false` 关闭）。

## 2. 关键文件地图

```text
src/px4_try/
  include/px4_try/vision_servo.hpp      KF 参数、限幅、接口
  src/vision_servo.cpp                  CA-KF、相位超前、输出限幅
  include/px4_try/mission_controller.hpp  控制器配置/输入/输出、状态与恢复枚举
  src/mission_controller.cpp          主线状态机、正交 Recovery、偏航、高度积分、setpoint、LAND/DONE
  include/px4_try/safety_policy.hpp     断流守卫与 LAND 视觉兜底策略接口
  src/safety_policy.cpp                 无状态安全策略实现
  include/px4_try/mini_circle_node.hpp  节点成员（ROS 适配、pose 队列、TF）
  src/mini_circle_node.cpp              ROS 适配：订阅/发布、TF、参数映射、执行 ControllerOutput
  mission_state_machine.* / flight_state_machine.*  方案 2 重构前遗留对照代码，主节点未使用
  src/aruco_detector.cpp                标准 ArUco + aruco2 fractal 联合 PnP
  third_party/aruco2/                   vendored aruco2（Apache-2.0）
  launch/mini_circle.launch.py          launch 参数、TF、节点
assets/
  aruco_pad/                            混合多尺度板贴图、材质、布局 JSON
  turtlebot3_waffle_aruco/              官方 Waffle 副本 + 车顶固定板 visual/collision
  asphalt_plane/                        地面模型
  install_models.sh                     安装/校验 ~/.gazebo/models
worlds/
  car_circle.world                      动态小车世界（默认）
  landing.world                         旧静态板世界
tools/
  move_pad.py                           小车 /cmd_vel 圆周运动（默认 cart）
  record.sh                             录包
  replay_abg.py                         旧离线回放工具
  analysis/                             离线分析、重复实验、丢失测试脚本
reference/px4/                          自定义 PX4 机型/相机模型/iris 补丁副本
docs/                                   本套交接文档
```

## 3. 重要决策与原因

### 3.1 为什么用 CA-KF 而不是继续用 α-β-γ

- α-β-γ 是固定增益匀加速观测器，算力低、简单，但速度/加速度相位滞后大（加速度约 1.3 s / 40°），且没有不确定性和门限。
- 6 状态 CA-KF 用位置测量估计位置/速度/加速度，配合 NIS 门限和连续拒绝重初始化；离线对比速度相位明显改善，加速度方向误差从约 40° 降到约 27°。
- KF 并没有解决所有问题：位置精度受视觉固定偏置限制，加速度仍有约 0.78 s 滞后；后来用 `vision.acc_phase_lead=0.6` 做相位超前，但径向/切向存在权衡。

### 3.2 为什么改混合多尺度板（标准 ArUco + fractal）

- 单一大 ArUco 在低空/部分出画时容易丢；纯小 marker 在高空又太小。
- 当前布局：高空用 0.26 m ID0；中空有四角 ID4–7；低空/近距离用 `FRACTAL_4L_6` 面板，多个内外角点参与联合 PnP。
- 板前部放 fractal（+0.13 m）配合相机前向偏移 +0.108 m 和偏航跟随，使末段相机投影点附近始终有可检测结构。
- 试过全环 16 个小 marker，高空 ID0 变小后检测不稳，已回退。

### 3.3 为什么偏航改用板姿态

- 速度方向 `atan2(vy, vx)` 在启动时受 KF 噪声影响会大幅摆动；稳态也有平滑滞后。
- `/aruco/pose` 的板姿态在 DESC/HOLD/FINAL 段精度约 0.5–1°（std），远好于速度方向；直接取板 +x 轴作为目标 yaw，并用板姿态差分得到 yawspeed。
- 板姿态不可信（normal z ≤0.85）超过 0.5 s 才退回速度 atan2 兜底。

### 3.4 为什么保留 LAND 主动上锁兜底

- 仿真中移动板接触会使 PX4 EKF 速度估计发散，`vehicle_land_detected.landed` 延迟约 28 s 甚至不触发。
- 曾尝试 LAND 时停小车，仍不能保证 PX4 自动上锁；最终保留“近距视觉确认 + 3.5 s 主动 disarm”兜底，历史实测约 3.6 s 上锁。
- 现状说明：该兜底的 `send_arm(false)` 的 `param2` 始终为 0（非强制），PX4 仅在自身判定 landed/maybe_landed 时接受；历史上的约 3.6 s 上锁发生在 PX4 当时已接受非强制 disarm 的运行中，若 PX4 迟迟不认落地该请求会被拒，当前不保证兜底上锁（正常落地靠 PX4 land detector + `COM_DISARM_LAND`）。
- 这是仿真安全兜底，真机必须重新设计。

### 3.5 为什么小车从自制模型换成官方 TurtleBot3

- 自制 `aruco_cart` 因世界物理求解器参数导致车轮打滑，调试耗时且不真实；用户明确要求“用官方的”。
- 现在使用官方 `turtlebot3_waffle` 的副本（`turtlebot3_waffle_aruco`），保留完整传感器和 `libgazebo_ros_diff_drive.so`，只加车顶固定板 visual/collision；世界物理只保留最小块（`max_step_size=0.004, rtf=1, update_rate=250`）。
- 板不再是独立实体由脚本跟随，而是模型的一部分，避免跟随延迟/误差。

### 3.6 为什么启动平滑分成四块

早期启动抖动来源不止一个：位置目标阶跃、KF 初值协方差过大、加速度无硬限幅、偏航用噪声速度 atan2。四块分别对应：1 s smoothstep、冷启动方差改小、`vision.max_acc=0.30`、偏航 1 s 门控。单改一个不够。

## 4. 已知问题与风险

1. **只在仿真验证**：没有真实相机/真实飞控/真实移动平台实验；仿真相机无畸变、无运动模糊、无真实噪声。
2. **速度上限**：`v=0.20 m/s` 落点偏移已达 12–13 cm；`0.3 m/s` 以上需要改预测/延迟补偿/LAND 交接/丢失策略/限幅，不能只调参数。
3. **落点偏移来源**：转 LAND 后无人机不再水平跟踪，小车继续运动；当前 `stop_on_land=False`。若要减小高速落点偏移，可考虑：LAND 时让小车减速/停车（但用户希望继续运动）、更低交接高度（0.15 m 已验证更差）、在 LAND 前做速度预测补偿、或自定义末段下降代替 PX4 LAND。
4. **初始捕获偶发短丢**：10 次中 5 次在捕获后约 1 s 触发重捕 reset 后恢复；已增加 `capture_confirm_frames=3` 捕获连续确认（相邻帧间隔 ≤0.2 s，未确认期间搜索超时照常生效），待重复实验验证是否消除该现象。
5. **低空最终几厘米**：低于约 0.07–0.1 m 可能看不到任何完整 marker；依赖 PX4 LAND 和触地检测。
6. **主动上锁兜底面向仿真**：当前 `param2=0` 非强制，PX4 未判定落地时视觉兜底不生效（见 3.4 节）；真机不能仅凭“3.5 s + 近距视觉”上锁，需要高度、推力、`land_detected`、视觉置信度共同判断。
7. **参数硬编码**：板布局、相机内参、外参、圆心、半径等分散在 detector/launch/world/tools；改一处要同步多处。
8. **launch 的 `rqt_console` 无条件启动**：RViz 已支持 `rviz:=false` 关闭；无界面需 `DISPLAY=`（`rqt_console` 会启动失败退出，不影响主节点）。
9. **分析脚本部分早期版本在 `/tmp`**：`/tmp` 可能被清理；`tools/analysis/` 已保存当前主要脚本（cdr、analyze_yaw3、analyze_startup、yaw_pose_check、repeat_yawpose_runs、summarize_repeat、loss_driver、read_bag、check_bag_times）。早期 KF 调参/回放脚本（`kf_compare.py`、`kf_tune.py`、`time_align_check.py`）已不在 `/tmp`，方法记录在 analysis.md，需要时可重写。
10. **历史备份目录已清理**：早期未跟踪目录 `analysis/`、`backup_*`、`tools/practice/` 已不存在；`mini_circle.rviz` 已纳入版本管理并随仓库提交。

## 5. 如果继续做，建议的优先级

### P0：先保证“可复现、可回归”

- 每次改代码后跑一次无丢失回归 + 必要时 10 次重复；记录 bag/指标。
- 重要实验前 commit，保留回退点。
- 更新 README/docs 中的基准结果。

### P1：真机迁移准备（如果目标是真飞）

- 相机内参标定（棋盘格/ChArUco），替换 launch 中的 `fx/cx/cy`；评估实际畸变、滚动快门、曝光/运动模糊。
- 相机-机体外参标定，确认 `base_link → camera_down_link` 的平移/旋转。
- 时间同步：图像时间戳与 IMU/odom 的时间对齐，测量实际端到端延迟。
- 真机 PX4 参数、Offboard 安全、遥控器接管、低电量/失联 failsafe。
- 重新设计 LAND 触地检测与上锁条件，不能直接依赖仿真兜底。
- 真机移动平台/板尺寸、地面效应、下洗气流、板面反光/纹理等。

### P2：性能与鲁棒性

- 初始捕获连续确认（减少刚捕获 1 s 内重捕）。
- 高速目标：统一延迟补偿/预测（位置/速度/加速度一致），LAND 交接策略，丢失时外推或平台减速。
- 参数外置到 YAML/launch，减少硬编码。
- 给 launch 的 `rqt_console` 加启动开关（RViz 已有 `rviz:=false`）；减负可选裁剪小车未用传感器。
- 多尺度板进一步优化低空覆盖（但注意板面空间和检测复杂度）。
- 更丰富的可视化/日志（误差、阶段、KF 协方差、检测数量）。

## 6. 关键提交记录（按时间）

| commit | 内容 |
|---|---|
| `1ffefda` | 动态移动平台降落：KF、混合多尺度板、偏航跟随与末段降落 |
| `7fe1515` | 启动平滑修复（smoothstep、KF 初值方差、加速度限幅、偏航门控） |
| `158e284` | LAND 后停止小车 + 近距视觉确认后主动上锁兜底（后续 `stop_on_land` 默认改为 False） |
| `68e5b61` | 小车运动：默认 PX4 LAND 时不停止，保留 `stop_on_land` 参数可开启 |
| `702b83f` | 偏航跟随改用板姿态：直接从 ArUco 位姿提取目标偏航与角速度 |
| `bf1a059` | 添加项目 README |
| 本次文档提交 | 扩充 docs/、reference/px4/、tools/analysis/，补充交接资料 |

更早的提交可用 `git log --oneline` 查看。仓库 remote：`https://github.com/ZhangMoRen-Rot/px4_ws`（公开，默认分支 `main` 为最新版）。

## 7. 常用操作速查

```bash
# 编译
cd ~/px4_ws && source /opt/ros/foxy/setup.bash && colcon build --packages-select px4_try

# 安装模型
./assets/install_models.sh && ./assets/install_models.sh --check

# 启动无界面小车仿真
./run_sim.sh --headless --car

# tmux 里启动（等待 8s 后）
tmux send-keys -t sim:win1 'python3 ~/px4_ws/tools/move_pad.py' C-m
tmux send-keys -t sim:win2 'bash ~/px4_ws/tools/record.sh' C-m
tmux send-keys -t sim:win3 'DISPLAY= ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0' C-m

# 分析最新 bag
BAG=$(ls -dt ~/px4_ws/bags/* | head -1)
python3 tools/analysis/read_bag.py "$BAG"
python3 tools/analysis/analyze_yaw3.py "$BAG"
python3 tools/analysis/analyze_startup.py "$BAG"

# 停止
./stop_sim.sh
```

## 8. 工作约定（重要）

- **仿真验证只允许无界面**（`--headless`），禁止启动 `gzclient`；用户自己可以跑 GUI。
- 不要修改 `~/.memory`（DSH 的长期记忆，严禁污染/覆盖/删除）。
- 不要覆盖用户原有的未提交改动；改代码前先备份或提交。
- 用户学习优先，代码主要由用户自己写；解释要直观、分小步，先讲原理再改代码。
- 跟踪控制器不能使用 Gazebo 真值；真值只用于离线评估。
- 一次只改一个变量，固定条件，重复 2–3 次，分径向/切向/偏航看指标。
