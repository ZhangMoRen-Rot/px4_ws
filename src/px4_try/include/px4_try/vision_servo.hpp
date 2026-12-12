#pragma once

namespace px4_try {

// NED 下的位姿(伺服只用平面 + yaw)
struct Pose2D {
    double x, y, z, yaw;
};

// 机体系 FRD 下的水平偏移(仅用于「当前误差」显示与任务判定,不参与世界坐标重建)
struct Offset {
    double dx, dy;
};

// 标记的 NED 世界坐标。唯一的位置来源:由 TF 沿 world 系复合得到,
// 已包含机体完整姿态(roll/pitch/yaw),因此倾斜不会再污染水平位置。
struct Offset2D {
    double wx, wy;
};

// NED 目标点
struct Target {
    double tx, ty, tz, t_vx, t_vy;
};

// 视觉伺服:标记世界坐标 -> NED 目标点。
// 位置与速度必须来自同一个数据源(标记的世界坐标),否则两者坐标系/时间基准不一致,
// 前馈会与位置控制互相打架。
class VisionServo {
public:
    static constexpr double kMaxStep = 0.35;   // 每次领跑的最大距离(m)
    // 预测提前量(s)。它应该等于"从曝光到飞控响应"的整条链路延迟:
    //   相机 15Hz(66ms) + 检测(~15ms) + tick 周期(最多 100ms) + PX4 位置环(200~300ms)
    //   ≈ 0.38~0.48s,取 0.3 略保守。
    // 原来取 1.0s 是"静止目标"时代的假设,对绕圈运动的停机坪问题很大:
    // 停机坪 r=0.25m、v=0.15m/s、一圈 10.5s,1 秒就转过 34.4 度,
    // 线性外推点落在圆外,且切向前领 15.0cm、径向朝外 4.2cm,
    // 加起来目标点离停机坪 15.6cm,比 arrive_dist(10cm) 还大。
    // 实测(2026-12-10):tau 从 0 扫到 0.6s,设定点偏差只改善 0.3cm,
    // 说明当前链路延迟不是主要误差源,保持 0。
    static constexpr double kPredictTime = 0;

    // ---- 速度滤波器选择 ----
    // false: 一阶低通(旧实现),只有一个状态(速度),靠遗忘来平滑,必然带相位滞后。
    // true : α-β 滤波,两个状态(位置+速度),predict/update 两步,
    //        能区分"测量噪声"和"真实运动",同噪声下滞后更小。
    // 实测(1210_2136 离线,对 Gazebo 真速度):
    //   一阶低通 a=0.25 : 误差中位 0.051 m/s, 95% 0.148, cos 0.974
    //   α-β a=.5 b=.12  : 误差中位 0.041 m/s, 95% 0.115, cos 0.980  <- 全面更优
    static constexpr bool kUseAlphaBeta = true;
    static constexpr double kAlpha = 0.25;        // 一阶低通系数(仅 kUseAlphaBeta=false 时用)
    static constexpr double kAbAlpha = 0.5;       // α-β 的位置修正增益
    static constexpr double kAbBeta = 0.12;       // α-β 的速度修正增益

    // 速度估计的硬上限(m/s)。停机坪真实速度恒为 0.15 m/s,
    // 任何超过这个值的估计都必然是差分错误,不能传给飞控。
    static constexpr double kMaxVel = 0.5;
    // marker 参数仅保留给「当前误差」语义;世界坐标以 marker_world 为准。
    Target step(const Pose2D& odom, const Offset& marker, const Offset2D& marker_world,
                double marker_stamp, double now, bool new_sample, double ground_z, double alt);
private:
    bool has_prev_ = false;
    double wx_ = 0.0, wy_ = 0.0;            // 最新一次有效的标记世界位置(NED)
    double vx_f_ = 0.0, vy_f_ = 0.0;        // 滤波后的速度
    double fx_ = 0.0, fy_ = 0.0;            // α-β 滤波后的位置(仅 kUseAlphaBeta)
    double pret_mw_x_ = 0.0, pret_mw_y_ = 0.0;// 上一次差分用的世界位置
    double last_stamp_ = 0.0;               // 上一次标记时间戳
};

} // namespace px4_try
