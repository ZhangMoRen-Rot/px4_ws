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
    double tx, ty, tz, t_vx, t_vy, t_ax, t_ay;
};

// 视觉伺服:标记世界坐标 -> NED 目标点。
// 位置与速度必须来自同一个数据源(标记的世界坐标),否则两者坐标系/时间基准不一致,
// 前馈会与位置控制互相打架。
class VisionServo {
public:
    static constexpr double kMaxStep = 0.35;   // 每次领跑的最大距离(m)
    // 预测提前量(s)。位置目标按 KF 速度沿切线向前领一点，补偿"采样+tick+PX4 响应"
    // 造成的切向滞后；速度/加速度前馈不在这里改。
    // 当前圆周 r=0.25m、v=0.15m/s：tau=0.15s 时切向提前约 2.25cm（约 5.1°）。
    // 单变量仿真 1223_1439 结果：切向滞后从 3.44cm 降到 2.06cm，但径向偏外从
    // 2.27cm 恶化到 4.36cm，总误差中位 4.65cm -> 5.06cm，故暂时关闭预测(0.0)。
    static constexpr double kPredictTime = 0.0;

    // ---- 滤波器选择 ----
    // true: 6 状态匀加速卡尔曼(KF)，状态 [px,py,vx,vy,ax,ay]。
    //       离线 4 组 bag 扫描：q_jerk≈0.01 处加速度向量 RMSE 最低，
    //       q 再大方向滞后略小但加速度噪声 P95 明显增大。
    static constexpr bool kUseKalman = true;
    // 位置目标是否使用 KF 滤波后的位置 fx_/fy_。
    // true: 位置/速度/加速度统一来自 KF，NIS 拒绝的野值不会进入位置目标；
    // false: 回退到原始视觉位置 wx_/wy_（仅作 A/B 对照/回退用）。
    static constexpr bool kUseKfPosition = true;
    // false 时回退到旧实现：α-β-γ 或一阶低通（仅作对照/回退用）。
    static constexpr bool kUseAlphaBeta = true;
    static constexpr double kAlpha = 0.25;        // 一阶低通系数(仅 kUseAlphaBeta=false 时用)
    static constexpr double kAbAlpha = 0.5;       // α-β 的位置修正增益
    static constexpr double kAbBeta = 0.12;       // α-β 的速度修正增益
    // α-β-γ 的加速度修正增益。约定 acc += kAbGamma * r / (dt*dt)（不是 2γ/dt²）。
    // 离线回放(1212_1156, 实测 dt≈67.6ms): γ=0 相位滞后 9.76°；
    // γ=0.008 滞后 1.79°、速度误差中位 0.0298→0.0263 m/s，代价是速度幅值过冲 ~12%。
    static constexpr double kAbGamma = 0.008;

    // ---- 6 状态 CA-KF 参数（离线数学/数据扫描结果）----
    // 模型：匀加速 F；Q 为连续白 jerk 离散化；位置测量 R=σ²I。
    // 原始视觉位置噪声 σ≈1.7cm，取 2cm；q_jerk=0.01 为加速度向量 RMSE 最低点附近；
    // gate=9.21 为 2 自由度卡方 99%；连续拒绝 3 次用当前测量重初始化，避免门限锁死。
    static constexpr double kKfQJerk = 0.01;      // 连续白 jerk 谱密度
    static constexpr double kKfRStd = 0.02;       // 位置测量噪声标准差(m)
    static constexpr double kKfGate = 9.21;       // 新息 NIS 门限
    static constexpr int kKfRecover = 3;          // 连续拒绝达到此次数后重初始化
    static constexpr double kKfInitVelP = 0.02;   // 初始速度方差 (std≈0.14 m/s)
    static constexpr double kKfInitAccP = 0.0025; // 初始加速度方差 (std≈0.05 m/s^2)

    // 前馈加速度相位超前时间(s)。KF 的加速度估计仍落后真实向心加速度约 0.7s；
    // 对圆周/转向运动，用 |a|/|v| 估计转向角速度，并按 cross(v,a) 的符号把加速度向量
    // 向前旋转 omega*tau。它不改变加速度幅值，只在速度/加速度都明显且近似垂直时启用，
    // 目标是减小前馈方向滞后，而不是替代 KF。设为 0 可关闭做 A/B 对照。
    // 离线三组 bag 扫描：tau=0.5~0.7 时加速度方向误差约 24°->13~15°、向量 RMSE 降约 20~25%，
    // P95 在 0.5~0.6 最小，取 0.6s。
    static constexpr double kAccPhaseLead = 0.6;

    // 速度估计的硬上限(m/s)。停机坪真实速度恒为 0.15 m/s,
    // 任何超过这个值的估计都必然是差分错误,不能传给飞控。
    static constexpr double kMaxVel = 0.5;
    static constexpr double kMaxAcc = 0.30;   // 启动/异常加速度前馈硬限幅 m/s^2

    // 每收到一帧新的视觉测量就调用(在图像回调里,约15Hz),用图像时间戳更新 KF。
    // 不依赖 10Hz tick,因此不会因为 tick 只取最新一帧而丢弃中间帧。
    void update_measurement(const Offset2D& marker_world, double marker_stamp);

    // 每个 10Hz tick 调用:把最近一次滤波状态按 age(距该帧的秒数)外推到当前时刻,
    // 再做相位超前/限幅/领跑限制并返回目标。age<=0 表示不做外推。
    Target predict(const Pose2D& odom, double age, double ground_z, double alt);

    // 丢失重捕后调用: 下次样本重新初始化 KF,避免用旧状态外推
    void reset() { has_prev_ = false; kf_initialized_ = false; kf_reject_streak_ = 0;
                   vx_f_ = 0.0; vy_f_ = 0.0; ax_f_ = 0.0; ay_f_ = 0.0; }
private:
    void kf_init(double zx, double zy);
    void kf_update(double zx, double zy, double dt);

    bool has_prev_ = false;
    double wx_ = 0.0, wy_ = 0.0;            // 最新一次有效的标记世界位置(NED)
    double vx_f_ = 0.0, vy_f_ = 0.0;        // 滤波后的速度
    double fx_ = 0.0, fy_ = 0.0;            // 滤波后的位置(ABG 或 KF)
    double ax_f_ = 0.0, ay_f_ = 0.0;        // 滤波后的加速度(ABG 或 KF)
    double pret_mw_x_ = 0.0, pret_mw_y_ = 0.0;// 上一次差分用的世界位置
    double last_stamp_ = 0.0;               // 上一次标记时间戳

    // 6 状态 CA-KF: [px, py, vx, vy, ax, ay] (NED)
    bool kf_initialized_ = false;
    double kf_x_[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double kf_P_[6][6] = {};
    int kf_reject_streak_ = 0;
};

} // namespace px4_try
