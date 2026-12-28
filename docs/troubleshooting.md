# 故障排查与踩坑记录

这里记录项目开发和调试中实际遇到过的问题。很多问题不是代码逻辑错，而是环境、tmux、Gazebo 模型路径或坐标系约定导致的。

## 1. 启动与模型

### 1.1 `run_sim.sh` 报会话已存在 / 残留进程

```text
会话 sim 已存在。先关掉再跑：
  ~/px4_ws/stop_sim.sh
```

`tmux kill-session` 不一定杀掉 `gzserver`/`px4`/`MicroXRCEAgent`，`run_sim.sh` 会清理残留，但最好先：

```bash
~/px4_ws/stop_sim.sh
tmux ls
pgrep -a -f 'gzserver|px4_sitl_default/bin/px4|MicroXRCEAgent'
```

### 1.2 Gazebo 找不到模型 / `No mesh specified` / `File or path does not exist`

原因通常是：

- 模型目录不在 `GAZEBO_MODEL_PATH`；
- tmux server 的 `GAZEBO_MODEL_PATH` 和当前 shell 不一致（tmux 会话继承的是 server 环境）；
- 模型 `model.sdf` 里 `model://xxx/meshes/...` 的 `xxx` 和模型目录/模型名不一致（重命名模型时最容易犯）。

当前 `run_sim.sh` 已在 tmux 命令行显式设置：

```bash
GAZEBO_MODEL_PATH=$HOME/.gazebo/models:/opt/ros/foxy/share/turtlebot3_gazebo/models:$GAZEBO_MODEL_PATH
```

检查：

```bash
ls ~/.gazebo/models
ls ~/.gazebo/models/turtlebot3_waffle_aruco
ls /opt/ros/foxy/share/turtlebot3_gazebo/models/turtlebot3_waffle
./assets/install_models.sh --check
```

如果改了 `assets/` 下的模型，重新执行 `./assets/install_models.sh`。注意 `install_models.sh` 只安装包含 `model.sdf` 的目录；`iris_downcam` 用 `iris_downcam.sdf`，需要手动复制到 `~/.gazebo/models`。

### 1.3 改模型后 `colcon` 报重复包

备份 `CMakeLists.txt` 时如果放在 `src/px4_try/` 下且文件名还是 `CMakeLists.txt`，colcon 会把备份目录当成另一个包。备份文件用 `.bak` 后缀，或放到 `src/` 外面（例如 `/tmp/opencode/backup/`）。

### 1.4 仿真偶尔卡死 / 很慢

已排查过的原因：

- 官方 TurtleBot3 自带 1920×1080@30Hz 的 `always_on` 相机，逐像素噪声 + `libgazebo_ros_camera.so` 很吃 CPU/核显；实验只用无人机下视相机，小车相机/雷达/IMU 实际没用。
- launch 里 `rqt_console` 仍无条件启动；RViz 节点已加 `condition=IfCondition(use_rviz)`，可用 `rviz:=false` 关闭。
- 同时开 `gzclient`（GUI）和 RViz/rqt 容易卡；无界面验证请用 `--headless` + `DISPLAY=`。
- 内存 15GB / swap 2GB，长时间多进程可能吃紧。

处理：

- 验证/重复实验用 `./run_sim.sh --headless --car`，launch 前加 `DISPLAY=`。
- 需要 GUI 时用户自己运行 `./run_sim.sh --car`，不要和大量后台任务同时跑。
- 如果确实需要减负，可以在 `assets/turtlebot3_waffle_aruco/model.sdf` 的副本里删掉未用的相机/雷达/IMU 传感器；但当前保留官方完整传感器也能跑，不是必须。

### 1.5 `DISPLAY=` 仍然出现 RViz/rqt 或报错

`DISPLAY=` 只是让没有 X 环境的 GUI 程序启动失败退出，不影响主节点。RViz 节点目前可由 `rviz:=false` 关闭；`rqt_console` 仍无条件启动，若想彻底不启动需给它加启动开关（当前未改）。

## 2. 小车模型与运动

### 2.1 自制小车打滑 / 原地转 / 不走圆

早期用 `aruco_cart` 自制模型时遇到过：

- 无 cmd 时缓慢漂移、俯仰：base 质心在轮轴正上方导致三点支撑不稳，把质心后移解决。
- 差速驱动直行/绕圆严重打滑：根因是 `worlds/car_circle.world` 继承了 `landing.world` 的自定义 `<physics>` 求解器参数；删掉自定义物理块、使用最小物理块后正常。
- 当前已按用户要求改成官方 TurtleBot3 Waffle 模型（复制到 `assets/turtlebot3_waffle_aruco` 加固定板），不再使用自制 `aruco_cart`。
- 半径 0.5 m 时小车绕圈半径约 0.53 m、ω≈0.28 rad/s，属正常跟踪误差；看起来像原地转是因为板 0.5 m 比圆直径 1 m 小不了太多。

### 2.2 小车一直跑，停不下来

Foxy 的 `libgazebo_ros_diff_drive.so` 没有 `cmd_vel_timeout`：发布者停止后插件保持最后一条 `/cmd_vel`。因此：

- `move_pad.py` 收到 Ctrl-C/SIGTERM 时会显式发零速度；
- 测试脚本停止发布前必须先发零速度，或直接 `./stop_sim.sh` 重启仿真；
- 用 `timeout` 杀进程时确认信号处理生效。

### 2.3 `stop_on_land` 行为

`move_pad.py` 默认 `stop_on_land=False`，PX4 进入 AUTO_LAND 后小车继续绕圈。需要小车停下时：

```bash
python3 ~/px4_ws/tools/move_pad.py --ros-args -p stop_on_land:=true
```

注意：停小车并不能保证 PX4 自动触发 `land_detected`；正常上锁靠 PX4 `COM_DISARM_LAND` 自动上锁。节点虽保留近距视觉请求 disarm 的兜底意图，但 `param2=0` 非强制，PX4 未判定 landed/maybe_landed 时不生效（详见 3.4 节与 architecture.md 第 10 节）。

### 2.4 改半径后小车瞬移/轨迹不对

`worlds/car_circle.world` 的 spawn 位置是按默认半径 0.5 m 写死的 `(1.51, 2.60, yaw=1.5708)`。改 `radius` 时必须同步改 spawn 的 x/y/yaw；`repeat_yawpose_runs.py` 会自动计算并恢复 world，手动跑时注意。

## 3. 飞行与状态机

### 3.1 起飞后一直搜索、不下降

检查：

- launch 日志是否有 `捕获标记`；
- `/aruco/pose` 是否有数据：`ros2 topic hz /aruco/pose`；
- 高度是否足够：半径 0.5 m 目标建议 `takeoff_height:=4.0`；3.5 m 时远端板可能被视场裁切，出现偶发丢帧/尾部误差变大；
- `~/.bashrc` 里 `px4_launch` 别名当前是 `takeoff_height:=4.0`，手动输入时确认没有被旧别名覆盖成 3.0/3.5；
- 圆心在 `(1.01, 2.60)`，无人机起飞点在 `(1.01, 0.98)`，水平差 1.62 m；低空（如 0.4 m）视场看不到板是正常的，低空测试必须把板/车放到起飞点附近。

### 3.2 刚捕获目标时抖动/跳变

历史根因：位置 setpoint 从起点跳到板（约 31 cm）、KF 冷启动速度/加速度方差过大、加速度无硬限幅、偏航用早期噪声速度 atan2。当前已通过 1 s smoothstep、KF 初值方差改小、`vision.max_acc=0.30`、偏航 1 s 门控解决。若又出现：

- 看 `analyze_startup.py` 的 0–1s 速度/加速度/偏航范围；
- 确认 `vision.kf_init_vel_p` / `vision.kf_init_acc_p` 没被改回大值；
- 确认重捕 `finish_recovery()` 置 `servo_started_=false` 且输出 `filter_reset=true`，下一拍重新走 1 s 平滑；
- 检查是否有连续 KF 拒绝/重初始化。

### 3.3 下降中/低空丢失目标

当前策略：

- 短时 ≤0.5 s：冻结水平目标、暂停下降，保持高度。
- 中长时 >0.5 s：进入正交子状态 `Recovery::HOLD_WAIT`，保持高度等待；3 s 仍无目标则转 `Recovery::CLIMBING` 爬升到 `retry_alt=2.0 m`，到位后 `Recovery::SAFE_SEARCH` 继续搜索；再超时转安全降落。
- 末段 `FINAL_DESCENT` 丢视觉：0.5 s 内冻结；超过 0.5 s，若已贴近板面高度或最后 3D 距离 < `close_land_dist=0.4 m` 允许就近转 LAND，否则进入 `Recovery::CLIMBING` 爬升重捕。
- 重捕需连续 3 帧确认（相邻帧间隔 ≤0.2 s），成功后重置 KF 并 1 s 平滑接入，且不重置 `align_timeout` 对准总预算。

如果测试时想复现丢失，可用 `tools/analysis/loss_driver.py PAUSE秒数`，它订阅 `/rosout`，看到“到达可见高度”后 `pkill -STOP aruco_detector`，等待后 `-CONT`。不要用 `tmux capture-pane` 匹配中文日志，容易匹配失败导致暂停发生在任务结束后（曾踩过）。

### 3.4 PX4 LAND 后很久不上锁

现象：物理真值已经稳稳在移动板上（dz≈0.22 m），但 `vehicle_odometry` 速度/位置发散，`land_detected` 迟迟不触发，LAND 持续 28 s 甚至录包结束都没上锁。

原因：移动板接触扰动使 PX4 EKF 估计异常，`land_detector` 的速度/静止条件不满足。曾尝试 LAND 时停小车，仍不能保证自动上锁。

当前解决：

- 正常依靠 PX4 land detector + `COM_DISARM_LAND` 自动上锁；`LAND` 等待 `!armed` 后转 `DONE`。
- 控制器保留近距视觉兜底意图（`SafetyPolicy::allow_land_close_fallback`）：任务阶段记录 `land_close_sec_`，进入 LAND 超过 3.5 s、近距视觉超过 2 s 且 `alt <= touchdown_alt+0.25` 时请求 disarm。
- 注意：当前 `send_arm(false)` 的 `param2=0`（非强制上锁），PX4 仅在自身判定 landed/maybe_landed 时接受该命令，因此该兜底在 PX4 未判定落地时实际不生效；正常落地靠 PX4 自动上锁。将来若改 `param2=21196` 强制上锁，必须先加 `odom_stale_sec==0` 门控并补单测。

若仍不上锁，优先检查 `/fmu/out/vehicle_land_detected`、PX4 EKF 速度/位置与 `COM_DISARM_LAND` 设置，不要依赖视觉兜底。真机上更不能照搬这套仿真补丁。

### 3.5 `report_landing_error` 显示 62.9 cm 之类的大误差

旧实现是在 DONE（上锁后）拿最终机体位置减最后视觉位置；此时无人机已经被移动小车带着走，误差没有意义。现在记录的是“转 PX4 LAND 那一刻”的水平误差。看最终落点请用 `analyze_yaw3.py` 的 LAND 段 model_states 统计和 `dz`。

### 3.6 里程计断流

`mini_circle_node` 有看门狗：

- `odom_stale_timeout=0.5 s`：冻结状态机、停止发 setpoint、但继续发 OffboardControlMode 心跳；
- 超过 `odom_lost_land_timeout=3 s`：强制降落；
- 恢复后 rebase 状态机计时，避免用旧时间积分高度。

如果日志出现断流告警，检查 DDS agent 是否还在、`/fmu/out/vehicle_odometry` 是否正常、仿真是否卡死。

## 4. 视觉与数据

### 4.1 `/aruco/pose` 出现 NaN 或统计全是 NaN

旧版检测器在 `solvePnP` 失败时可能发布非有限位姿，导致分析脚本 `med` 变 NaN。当前 `aruco_detector.cpp` 已加 `allFinite` 检查、初始位姿失败回退上一组/尝试其它 marker、最终非有限拒收。若再出现：

- 看检测器日志是否有 `solvePnP 初始位姿失败`、`非有限` 等 WARN；
- 确认 `min_marker_depth=0.05`、重投影门限 `max_reproj_err_` 是否合理；
- 分析时先过滤 `np.isfinite`。

### 4.2 低空检测不到 / 板部分出画

- 相机在 base_link 前方 `+0.108 m`；低空时相机投影点不在板中心，而在板面偏前位置。
- 当前混合板把 fractal 放在板前部 `(+0.13, 0)`，并让无人机偏航跟随板朝向，保证低空时 fractal 在视野中心附近；如果去掉偏航跟随，小车旋转到某些相位时末段可能丢视觉（曾出现约 0.24 m 丢视觉、盲降 1.3 s、落点偏约 17 cm）。
- 板 0.5×0.5 m，板面标准 ID0 0.26 m、四角 ID4–7 0.055 m、FRACTAL_4L_6 面板 0.23 m（外框约 0.20294 m）。改板布局必须同步 `aruco_detector.cpp` 的 `kBoardMarkers`/`kFractalCx/Cy`、`board_layout.json` 和贴图。
- 低于约 0.07–0.1 m 时视野极小，仍可能看不到任何完整 marker；最后几厘米依赖 PX4 LAND 和触地检测。

### 4.3 检测/分析时时间对不上

- bag 里的 `timestamp` 是录包时间（wall time），`/clock` 是仿真时间；两者不要混用。分析脚本大多用 `timestamp` 做阶段划分，和 `/rosout` 的 wall 时间一致。
- 早期分析曾用 `10010` 这类阈值去筛绝对时间 1798090000 附近的 bag，结果为空；先打印 topic 时间范围再用正确阈值。
- 重捕/重初始化可能在捕获后约 1 s 发生，属于正常恢复，不要误判为失败。

## 5. 分析脚本

### 5.1 `ModuleNotFoundError: cdr` / 路径硬编码

`tools/analysis/` 下的脚本已经改为从自身目录 `sys.path.insert` 导入 `cdr.py`，不再依赖 `/tmp/opencode`。如果复制单个脚本到别处，记得把 `cdr.py` 一起带上。

### 5.2 `rclpy.serialization` / `px4_msgs` 导入失败

先 source 环境：

```bash
source /opt/ros/foxy/setup.bash
source ~/px4_ws/install/setup.bash
```

`px4_msgs` 必须在工作区编译过（`colcon build --packages-select px4_msgs`）。

### 5.3 重复实验脚本跑完 world 没恢复

`repeat_yawpose_runs.py` 在 `finally` 中恢复 world 并 `stop_sim.sh`。如果被 `kill -9` 强杀可能来不及恢复；检查 `git diff worlds/car_circle.world`，需要时 `git checkout -- worlds/car_circle.world`（注意不要覆盖你有意未提交的修改）。

### 5.4 后台 shell 噪声 / `Shell.NotFoundError`

之前后台调试任务残留会在界面里产生 `Shell.NotFoundError` 噪声；现在分析/仿真尽量前台执行，或明确用 tmux 会话管理。`~/.memory` 严禁修改；调试产物放 `/tmp/opencode` 或仓库 `backup_*` 目录（不要提交）。

## 6. 常用清理命令

```bash
# 停止仿真
cd ~/px4_ws && ./stop_sim.sh

# 检查残留
tmux ls
pgrep -a -f 'gzserver|gzclient|px4_sitl_default/bin/px4|MicroXRCEAgent|aruco_detector|mini_circle'

# 校验模型
./assets/install_models.sh --check

# 看 PX4/Gazebo 日志
tail -n 100 /tmp/px4_sim.log
```
