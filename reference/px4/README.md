# reference/px4：自定义 PX4 / Gazebo 文件副本

这些文件是从当前开发机复制出来的“环境补丁”，**不会自动安装**。它们不在 ROS 工作区里，换机器/重装系统时需要手动放回。

| 路径 | 应放到的位置 | 说明 |
|---|---|---|
| `airframes/1014_gazebo-classic_iris_downcam` | `~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/` | 自定义机型：Iris + 下视相机；含磁偏角与加速度计校准修正 |
| `models/iris_downcam/` | `~/.gazebo/models/iris_downcam/` | 组合 `model://iris` + `model://down_cam`，相机安装在 `(0.108, 0, -0.01)`，绕 Y 轴 +90° |
| `models/down_cam/` | `~/.gazebo/models/down_cam/` | 640×480、15 Hz、hfov 1.133437 rad 下视相机，frame `camera_down_link` |
| `iris_sdf_noise_zero.patch` | 对 `~/.gazebo/models/iris/iris.sdf` 应用 | 把 IMU 随机游走/上电偏置改为 0，减少 EKF 航向漂移 |

## 恢复命令

```bash
# 1. PX4 机型
cp airframes/1014_gazebo-classic_iris_downcam \
   ~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/
cd ~/PX4-Autopilot && make px4_sitl_default

# 2. Gazebo 模型
mkdir -p ~/.gazebo/models
cp -r models/iris_downcam ~/.gazebo/models/
cp -r models/down_cam    ~/.gazebo/models/

# iris 基础模型来自 PX4
if [ ! -d ~/.gazebo/models/iris ]; then
  cp -r ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris \
        ~/.gazebo/models/
fi

# 3. 应用 IMU 噪声补丁（已应用过会提示 Reversed，可忽略）
cd ~/.gazebo/models/iris
patch -p1 --dry-run < ~/px4_ws/reference/px4/iris_sdf_noise_zero.patch
patch -p1 < ~/px4_ws/reference/px4/iris_sdf_noise_zero.patch
```

## 为什么需要这些修改

- `1014_gazebo-classic_iris_downcam`：
  - `EKF2_DECL_TYPE=0` + `EKF2_MAG_DECL=2.5637`：让 PX4 使用的磁偏角与 Gazebo Classic 磁力计插件（WMM2018）一致；否则默认地理查表会有约 0.665° 航向偏差。
  - `CAL_ACC0_XOFF/YOFF/ZOFF=0`：清掉残留加速度计校准偏移，避免 EKF 误判倾斜。
- `iris.sdf` 补丁：仿真 IMU 去掉随机游走和上电偏置后，EKF 航向/姿态更干净，便于评估视觉控制本身。
- `down_cam`：下视相机内参直接写入 SDF（`CxPrime=320.5, Cx=320.5, Cy=240.5, focalLength=502.869`），与 `mini_circle.launch.py` 的 `aruco_detector` 参数对应。

更完整的环境恢复步骤见 `docs/quickstart.md`。
