# px4_onboard_test

PX4 机载最小验证包（面向 RDK X5 + MTF-01 光流/ToF 方案）：

- **仿真环境**：只有四旋翼 + 下视光流（px4flow）+ 下视测距（lidar），无 GPS、无相机、无目标板。
- **测试代码**：`offboard_flow` 节点 —— 等光流/测距融合出本地位置 → 切 OFFBOARD → 解锁 → 爬升 1.5 m → 悬停 5 s → 交给 PX4 LAND。
- 纯逻辑状态机 `OffboardLogic` 与 ROS 解耦，用 gtest 覆盖。

## 目录

```
config/airframe_1075_offboard_test   PX4 SITL 机型参数（EKF2 光流+测距、无 GPS）
worlds/optflow.world                 仿真世界（棋盘格地面 + 光，无目标板/相机）
models/iris_optflow/                 iris + px4flow + lidar 模型
models/lidar/                        下视测距模型（覆盖最小测距，便于贴地起飞）
models/flow_ground/                  棋盘格纹理地面（8m×8m，0.25m 灰阶大格 + 0.0625m 细格，给光流提供可用纹理且不刺眼）
scripts/run_sim.sh / stop_sim.sh     启动/关闭仿真（tmux 会话 optflow_sim）
launch/offboard_flow.launch.py       启动 offboard_flow 节点
src/offboard_logic.cpp               状态机实现
src/offboard_flow_node.cpp           ROS 2 节点（rclcpp + px4_msgs）
test/test_offboard_logic.cpp         gtest
```

## 源码阅读顺序（新手）

1. `include/px4_onboard_test/offboard_logic.hpp`：先看 `LogicState` 状态流转（WAIT→STREAM→OFFBOARD_REQ→ARM_REQ→TAKEOFF→HOVER→LAND→DONE）和 `LogicInput/LogicOutput`。
2. `src/offboard_logic.cpp`：看每个状态的安全判定（定位/遥测新鲜度、模式丢失、飞手接管、高度超限、LAND 重发）和成功/失败判据。
3. `src/offboard_flow_node.cpp`：看 ROS 2 节点如何把 `/fmu/out/*` 转成 `LogicInput`、把 `LogicOutput` 发成 `/fmu/in/*`（心跳/setpoint/命令）。
4. `test/test_offboard_logic.cpp`：看 20 个 gtest 用例，按正常流程、超时、定位失效、断流、飞手接管等分支理解保护行为。
5. `launch/offboard_flow.launch.py` 与 `scripts/run_sim.sh`：看参数入口和仿真启动流程。

## 真机前软件侧已验证

- 纯逻辑 gtest 20/20 通过（正常全流程、各超时、定位/遥测断流、OFFBOARD 丢失、飞手接管、空中提前上锁、超高度、LAND 重发、参数非法）。
- SITL 无头冒烟通过：完整状态序列到 `任务结束`，退出码 0，PX4 日志无 WARN/ERROR。
- 非法参数启动会被拒绝（退出码 1）。
- 真机仍需人工确认：光流方向 `SENS_FLOW_ROT`、`COM_DISARM_LAND` 自动上锁、failsafe 参数、遥控器接管；本包不依赖相机/GPS。

## 编译 / 测试

```bash
cd /home/zhang/px4_ws_mc
source /opt/ros/foxy/setup.bash
colcon build --packages-select px4_onboard_test --cmake-args -DCMAKE_BUILD_TYPE=Release
./build/px4_onboard_test/test_offboard_logic
```

## 启动仿真

```bash
src/px4_onboard_test/scripts/run_sim.sh --headless   # 或去掉 --headless 带 GUI
# 另一个终端（等 ~10s PX4 Ready for takeoff）
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch px4_onboard_test offboard_flow.launch.py takeoff_height:=1.5 hover_time:=5.0
# 结束后
src/px4_onboard_test/scripts/stop_sim.sh
```

注意：本项目仿真使用独立的 tmux 会话 `optflow_sim`，日志在 `/tmp/px4_optflow_sim.log`；与 `~/px4_ws_mc/run_sim.sh`（会话 `sim`）互斥，两者不要同时启动。

就绪判断：`grep -m1 'Ready for takeoff' /tmp/px4_optflow_sim.log`。

冒烟成功判据：节点日志依次出现 `==> STREAM / OFFBOARD_REQ / ARM_REQ / TAKEOFF / HOVER / LAND / DONE`，出现 `任务结束`，并且没有 `任务失败`、超时放弃等失败日志。

## 安全保护

节点面向真机做了以下最低保护（纯逻辑状态机 gtest 覆盖）：

- **定位/状态新鲜度**：节点记录 `/fmu/out/vehicle_local_position` 与 `/fmu/out/vehicle_status` 的接收时间；消息超过 `pos_stale_timeout`（默认 0.3 s）/ `status_stale_timeout`（默认 1.5 s，PX4 稳态 `vehicle_status` 为 2 Hz，阈值需大于 0.5 s）视为失效，避免串口/DDS 断流时沿用旧标志位。STREAM/OFFBOARD_REQ/ARM_REQ 阶段定位失效或状态断流超过 `position_loss_timeout` / `mode_loss_timeout`（默认 0.5 s）直接放弃任务；TAKEOFF/HOVER 阶段定位失效或状态断流转 LAND 并标记失败。
- **模式丢失/飞手接管**：TAKEOFF/HOVER 阶段 `OFFBOARD` 模式连续丢失超过 `mode_loss_timeout` 转 LAND；在 TAKEOFF/HOVER/LAND 阶段飞手切到 MANUAL/ALTCTL/POSCTL/STAB/ACRO（且非 PX4 failsafe 自动切换）视为外部接管，立即停止全部输出并失败退出，不再抢控制权；起飞前 STREAM/OFFBOARD_REQ/ARM_REQ 阶段 PX4 地面本就处于 POSCTL，不判定接管；空中提前上锁立即判定失败。PX4 failsafe 自动切到 POSCTL 时也会显示 `飞手接管` 并停止输出（安全方向正确）。
- **高度保护**：相对起飞点高度超过 `max_altitude`（默认 3.0 m）转 LAND 并标记失败。
- **LAND 重发与确认**：进入 LAND 后停止心跳/setpoint，在 PX4 确认进入 `AUTO_LAND`（或已上锁）前每 200 ms 重发一次 `NAV_LAND`；状态断流时也持续重发。PX4 v1.14.4 默认 uXRCE-DDS 未桥接 `vehicle_land_detected` / `vehicle_command_ack`，因此落地成功判据为「状态新鲜、已上锁且高度 ≤ `landed_max_alt`（默认 0.5 m）」，此时打印 `任务结束` 返回 0；高度高于阈值却上锁判 `空中异常上锁`，其余失败打印 `任务失败(原因), 请使用遥控器接管/确认飞机状态` 并返回非零（中途 Ctrl-C/异常也返回非零）。
- **参数校验**：启动时校验 `takeoff_height>0`、`max_altitude>takeoff_height` 及各项超时/新鲜度阈值 >0，不合法直接拒绝启动。
- **航向检查**：`heading_good_for_control` 仅作为状态信息，不作起飞硬门槛（PX4 地面常为 false，硬等会卡死）；真机首飞前仍需确认 EKF 航向已对准。
- **PX4 侧前提**：真机必须开启落地自动上锁（`COM_DISARM_LAND` 非 0，否则 LAND 成功判据不会触发），并配置 offboard/数据链 failsafe（如 `COM_OF_LOSS_T`、`COM_OBL_RC_ACT`、`NAV_DLL_ACT`）；首飞前确认遥控器可随时切出 OFFBOARD 接管。
- 失败后节点保持 DONE 约 `done_hold`（2 s）退出。

## 与真机的对应关系

| 仿真 | 真机 (MTF-01 + RDK X5) |
|---|---|
| px4flow 光流 | MTF-01 光流，通过串口接入 PX4；`mav_px4` 是 MTF-01 传感器侧的协议配置（不是 PX4 参数）；PX4 侧设 `MAV_1_CONFIG=TELEMn`、`MAV_1_MODE=Normal`、`SER_TELn_BAUD=115200` |
| lidar 下视测距 | MTF-01 内置 ToF 测距（同一路串口上报） |
| `EKF2_OF_CTRL=1`、`EKF2_RNG_CTRL=1`、`EKF2_HGT_REF=2` | 相同；真机 `SENS_FLOW_ROT` 按实际装机方向设置（传感器 X 轴朝机头为 0，仿真 px4flow 用 6） |
| MicroXRCEAgent udp :8888 | `MicroXRCEAgent serial -D /dev/ttyUSBx -b 921600`（`MAV_0_CONFIG=TELEM1`、`MAV_0_MODE=Onboard`、飞控端 `SER_TEL1_BAUD=921600`，与 MTF-01 占用的 TELEM 分开） |

节点本身不依赖仿真，真机上另起串口 `MicroXRCEAgent`（话题名与 QoS 不变），即可复用本节点。
