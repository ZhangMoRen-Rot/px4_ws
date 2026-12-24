# 数据分析与重复实验

本文说明 bag 里有什么、指标怎么定义、脚本怎么用，以及当前基准版本的重复实验结果。分析脚本在 `tools/analysis/`，只读取 bag，不启动仿真。

## 1. 录包内容

`tools/record.sh` 录制：

- `/aruco/pose`：检测器输出的板中心位姿（`camera_down_link`）
- `/fmu/out/vehicle_odometry`、`/fmu/out/vehicle_status`、`/fmu/out/vehicle_land_detected`
- `/fmu/in/trajectory_setpoint`、`/fmu/in/offboard_control_mode`
- `/fmu/out/vehicle_attitude`、`/fmu/out/vehicle_local_position`（若存在）
- `/tf`、`/tf_static`
- `/rosout`
- `/clock`
- `/gazebo/model_states`：真值（`iris_downcam` 与 `turtlebot3_waffle`）

bag 默认保存在 `~/px4_ws/bags/MMDD_HHMM/`，`.gitignore` 排除了 `bags/`，不会上传 GitHub。需要长期保留的关键实验可以单独压缩保存。

## 2. 快速分析命令

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

BAG=$(ls -dt ~/px4_ws/bags/* | head -1)

# 1) 关键日志 + pose/model 数量
python3 tools/analysis/read_bag.py "$BAG"

# 2) 阶段时间、DESC/HOLD/FINAL/LAND 误差、偏航误差、pose 间隔
python3 tools/analysis/analyze_yaw3.py "$BAG"

# 3) 捕获后启动过渡（0-1/1-2/2-4/4-8s 的 setpoint 速度/加速度/偏航）
python3 tools/analysis/analyze_startup.py "$BAG"

# 4) 离线验证板姿态偏航精度（/aruco/pose vs Gazebo 小车真值）
python3 tools/analysis/yaw_pose_check.py "$BAG"

# 5) topic 时间范围/日志总览
python3 tools/analysis/check_bag_times.py "$BAG"
```

这些脚本用 SQLite immutable 打开 `.db3`，再用 `rclpy.serialization.deserialize_message` 反序列化；不需要启动节点或仿真。

## 3. 指标定义

### 3.1 水平跟踪误差（基于 Gazebo 真值）

- 从 `/gazebo/model_states` 取 `iris_downcam` 与 `turtlebot3_waffle` 的世界坐标。
- 水平误差：`hypot(drone.x - cart.x, drone.y - cart.y)`，单位 cm。
- 阶段划分来自 `/rosout` 日志时间戳：
  - `DESC`：`开始下降` → `到达可见高度`
  - `HOLD`：`到达可见高度` → `开始末段下降`
  - `FINAL`：`开始末段下降` → `转 PX4 LAND`
  - `LAND`：`转 PX4 LAND` → `已落地并上锁`
- 注意：`LAND` 段无人机已不再水平跟踪，落地后被移动板带着走，其水平差是“落点固定偏移”，不是控制跟踪误差。
- 旧脚本如果对整个 bag 统计会把起飞前/落地后算进去，得到虚高的中位误差；按阶段统计才准确。

### 3.2 径向/切向误差

以圆心 `(1.01, 2.60)` 为基准，把误差分解为：

- 径向：无人机半径 - 目标板半径；正值表示偏外。
- 切向：沿圆周切向的滞后/超前；负值通常表示滞后。
- 相位滞后：`atan2` 得到的角度差；或由时间对齐扫描得到。

这两个分量比总误差更有诊断价值：例如相位超前会降低径向偏外但增加切向滞后，总误差可能不变。

### 3.3 偏航误差

- `cmd`：`/fmu/in/trajectory_setpoint.yaw`（NED），分析时转成 ENU 可比形式 `90° - yaw_NED`。
- `cart`：Gazebo `turtlebot3_waffle` 的 yaw（ENU）。
- `drone`：Gazebo `iris_downcam` 的 yaw（ENU）。
- 统计 `cmd-cart`（目标指令误差）、`drone-cart`（机体相对目标总误差）、`drone-cmd`（偏航控制误差）。
- 角度先 unwrap 再插值，避免 ±180° 跳变。

### 3.4 启动平滑

`analyze_startup.py` 以 `捕获` 日志为 t=0，统计 setpoint：

- 窗口：pre（-1~0s）、0–1s、1–2s、2–4s、4–8s
- setpoint 速度模长、加速度模长、yaw 范围、yawspeed
- 重点看 0–1s 的速度/加速度最大值和偏航范围；早期版本这里曾有 1.1 m/s² 加速度尖峰和 60° 以上偏航摆动。

### 3.5 `/aruco/pose` 检测质量

- 数量、相邻时间戳间隔中位数、最大 gap、>0.5s 的 gap 列表。
- 区分 gap 发生在“起飞前搜索/落地后近距”还是“任务跟踪中”；前者不影响任务，后者才关键。
- 早期版本曾出现 NaN 野值（已修）；若再出现，先查检测器日志 `solvePnP` / 非有限点过滤。

### 3.6 落点偏移

- 落地后 `LAND` 段：`hypot(drone - cart)` 的中位/P95；以及 `dz = drone.z - cart.z` 应稳定在约 0.22 m（板顶相对车模型原点）。
- `dz` 稳定说明无人机确实压在板上并随车运动；如果 `dz` 不是约 0.22 m，可能没落上板。
- 节点日志的“落点校验: 转 PX4 LAND 时水平误差”是切换 LAND 那一刻的视觉目标误差，不是最终物理落点；两者都值得看。

### 3.7 偏航/水平时间对齐与离线回放

早期做过：

- 以 `model_states` 目标为真值，定义 `delay d > 0` 表示信号落后真值 d 秒，比较 `signal(t)` 与 `truth(t-d)`，在 -3~+3s 扫描使向量误差最小的 d。
- 结果：原始视觉位置约 -0.04s（基本无延迟）；α-β-γ 位置约 0，速度 +0.14s，加速度 +1.30s；KF 位置约 0，速度 +0.08s，加速度 +0.78s；setpoint 加速度相位超前前 +0.92~1.44s，加相位超前后约 +0.42s。
- 平移对齐后加速度方向误差从 40–45° 降到约 11°，证明方向误差主要是时间滞后而不是坐标错误。
- 这些分析脚本早期在 `/tmp/opencode`，部分未入库；方法已记录在这里，需要时可按此重写。

## 4. 重复实验脚本

`tools/analysis/repeat_yawpose_runs.py` 会自动跑 10 组不同初始相位/速度/半径的完整 headless 降落：

```bash
cd ~/px4_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash

# 跑第 0-4 组（每组约 80s）
python3 tools/analysis/repeat_yawpose_runs.py 0 5

# 跑第 5-9 组
python3 tools/analysis/repeat_yawpose_runs.py 5 10
```

脚本行为：

1. 备份 `worlds/car_circle.world`，按配置计算 spawn `(x, y, yaw)` 并替换 `turtlebot3_waffle` 的 pose。
2. `stop_sim.sh` → `run_sim.sh --headless --car` → 等 8s。
3. tmux `win1` 启动 `move_pad.py --ros-args -p speed:=... -p radius:=...`；`win2` 启动 `record.sh`；`win3` 启动 launch `takeoff_height:=4.0`。
4. 等 70s 后依次 Ctrl-C，`stop_sim.sh`；记录最新 bag 到 `$REPEAT_OUT/run_XX.json`。
5. `finally` 恢复 world 并停止仿真。

默认 `REPEAT_OUT=/tmp/opencode/repeat_yawpose`。运行前请确认没有其它仿真/tmux 会话，且当前分支代码已编译。脚本会真实启动 headless 仿真；**不允许启动 gzclient**。

分析 10 个结果：

```bash
mkdir -p $REPEAT_OUT/an
for i in $(seq -w 0 9); do
  BAG=$(python3 -c "import json;print(json.load(open('$REPEAT_OUT/run_$i.json'))['bag'])")
  python3 tools/analysis/analyze_yaw3.py "$BAG"   > "$REPEAT_OUT/an/yaw_$i.txt"
  python3 tools/analysis/analyze_startup.py "$BAG" > "$REPEAT_OUT/an/start_$i.txt"
done
python3 tools/analysis/summarize_repeat.py "$REPEAT_OUT"
```

## 5. 当前基准的 10 次重复结果

配置（phase / radius / speed）：

| run | phase | R (m) | v (m/s) | bag（本机） |
|---:|---:|---:|---:|---|
| 0 | 0° | 0.50 | 0.15 | 1224_1811 |
| 1 | 90° | 0.50 | 0.15 | 1224_1812 |
| 2 | 180° | 0.50 | 0.15 | 1224_1814 |
| 3 | 270° | 0.50 | 0.15 | 1224_1815 |
| 4 | 45° | 0.50 | 0.20 | 1224_1817 |
| 5 | 225° | 0.50 | 0.20 | 1224_1818 |
| 6 | 135° | 0.50 | 0.10 | 1224_1820 |
| 7 | 315° | 0.50 | 0.10 | 1224_1821 |
| 8 | 30° | 0.40 | 0.15 | 1224_1823 |
| 9 | 210° | 0.40 | 0.15 | 1224_1824 |

结果：

- **10/10 成功落地并上锁，无降落超时。**
- 水平误差（cm，中位 / P95）：

| 阶段 | 中位的中位（范围） | P95 的中位（范围） |
|---|---:|---:|
| DESC | 4.26 (2.06–5.86) | 6.54 (4.01–9.74) |
| HOLD | 3.17 (0.81–6.19) | 3.91 (1.27–6.49) |
| FINAL | 3.44 (1.11–6.92) | 5.24 (1.73–9.95) |

- 偏航（FINAL 段，中位范围）：
  - `drone - cart`：-3.29°（-4.49° ~ -1.79°）
  - `drone - cmd`：-0.29°（-0.64° ~ 0.09°）
- 落点偏移（LAND 段，相对移动板中心）：
  - 中位约 5.65 cm，范围 2.06–12.95 cm
  - v=0.10 m/s：约 2–7 cm
  - v=0.15 m/s：约 3–8 cm
  - v=0.20 m/s：约 12–13 cm
- 启动 0–1 s：
  - setpoint 速度最大值中位约 0.16 m/s（范围 0.07–0.26）
  - 加速度最大值中位约 0.04 m/s²（范围 0.02–0.10）
- 5/10 在捕获后约 1 s 出现一次短时丢失并触发重捕 reset，随后均恢复并完成降落。

结论：当前闭环在 `v=0.10–0.20 m/s`、`R=0.4–0.5 m` 范围内稳定。速度越高，落点偏移越大，主要因为转入 PX4 LAND 后无人机不再水平跟踪，而小车仍以该速度运动，下降触地期间产生滞后。

## 6. 分析时的常见误判

1. **把整个 bag 当跟踪段**：起飞前、落地后误差没有意义；必须按阶段日志切分。
2. **把节点“落点校验”当最终落点**：那是转 LAND 时刻的视觉误差；最终物理落点看 LAND 段 model_states 或 `dz` 是否稳定在 0.22 m。
3. **把 LAND 段偏移当跟踪变差**：LAND 段无人机已不跟踪移动板，偏移是正常的。
4. **把搜索/落地后 pose gap 当跟踪丢帧**：看 gap 时间是否在 DESC/HOLD/FINAL 内。
5. **只看总误差**：径向/切向可能互相抵消；至少看径向偏外、切向滞后和偏航误差。
6. **用仿真真值做控制输入**：控制器只用 `/aruco/pose` 和机载 odom；真值仅用于离线评估。
7. **离线回放和实飞混为一谈**：离线可重复但少了真实控制响应；实飞受小车速度、PX4 跟踪、接触等影响，最终以实飞统计为准。

## 7. 结果留存建议

- bag 不纳入 git；重要实验可以打包到仓库外或单独归档。
- 每次重要改动记录：commit hash、配置（R/v/相位）、bag 名、阶段指标、结论。
- 文档中的“已验证结果”只在代码与参数未变时有效；改参数后重新跑重复实验再更新。
