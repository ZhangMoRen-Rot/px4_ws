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

// 视觉伺服可调参数。默认值严格等于此前写入代码中的实验标定值，
// 可通过 ROS 参数/YAML 在启动时覆盖，改参不需要重新编译。
struct VisionServoParams {
    // 位置额外预测提前量(s)。位置目标按 KF 速度沿切线向前领一点，补偿
    // "采样+tick+PX4 响应"造成的切向滞后；速度/加速度前馈不在这里改。
    // 1223_1439 单变量实验：切向滞后 3.44->2.06cm，但径向偏外 2.27->4.36cm，
    // 总误差中位 4.65->5.06cm，故默认关闭(0.0)。
    double predict_time = 0.0;

    // ---- 滤波器选择 ----
    // true: 6 状态匀加速卡尔曼(KF)，状态 [px,py,vx,vy,ax,ay]。
    bool use_kalman = true;
    // 位置目标是否使用 KF 滤波后的位置 fx_/fy_。
    // false: 回退到原始视觉位置 wx_/wy_（仅作 A/B 对照/回退用）。
    bool use_kf_position = true;
    // KF 关闭时的回退：true=α-β-γ，false=一阶低通。
    bool use_alpha_beta = true;
    double alpha = 0.25;       // 一阶低通系数(仅 use_alpha_beta=false 时用)
    double ab_alpha = 0.5;     // α-β 的位置修正增益
    double ab_beta = 0.12;     // α-β 的速度修正增益
    // α-β-γ 加速度修正增益。约定 acc += ab_gamma * r / (dt*dt)（不是 2γ/dt²）。
    // 离线回放(1212_1156, dt≈67.6ms): γ=0 相位滞后 9.76°；γ=0.008 滞后 1.79°。
    double ab_gamma = 0.008;

    // ---- 6 状态 CA-KF 参数（离线数学/数据扫描结果）----
    // 模型：匀加速 F；Q 为连续白 jerk 离散化；位置测量 R=σ²I。
    // 原始视觉位置噪声 σ≈1.7cm，取 2cm；q_jerk≈0.01 处加速度向量 RMSE 最低；
    // gate=9.21 为 2 自由度卡方 99%；连续拒绝达到 recover 次后重初始化。
    double kf_q_jerk = 0.01;       // 连续白 jerk 谱密度
    double kf_r_std = 0.02;        // 位置测量噪声标准差(m)
    double kf_gate = 9.21;         // 新息 NIS 门限
    int kf_recover = 3;            // 连续拒绝达到此次数后重初始化
    double kf_init_vel_p = 0.02;   // 初始速度方差 (std≈0.14 m/s)
    double kf_init_acc_p = 0.0025; // 初始加速度方差 (std≈0.05 m/s^2)

    // 前馈加速度相位超前时间(s)。对圆周/转向运动，用 |a|/|v| 估计转向角速度，
    // 按 cross(v,a) 的符号把加速度向量向前旋转 omega*tau，保持幅值。
    // 离线三组 bag 扫描：tau=0.5~0.7 时方向误差约 24°->13~15°，取 0.6s。
    double acc_phase_lead = 0.6;

    // 速度/加速度输出硬限幅。停机坪真实速度约 0.15m/s，超过上限的估计不能传给飞控。
    double max_vel = 0.5;   // m/s
    double max_acc = 0.30;  // m/s^2，启动/异常加速度前馈硬限幅
};

// 视觉伺服:标记世界坐标 -> NED 目标点。
// 位置与速度必须来自同一个数据源(标记的世界坐标),否则两者坐标系/时间基准不一致,
// 前馈会与位置控制互相打架。
class VisionServo {
public:
    // 安全领跑上限：防目标阶跃的护栏，保持编译期常量，不作为日常扫参项。
    static constexpr double kMaxStep = 0.35;   // 每次领跑的最大距离(m)

    explicit VisionServo(const VisionServoParams& params = VisionServoParams())
    : p_(params) {}
    void set_params(const VisionServoParams& params) { p_ = params; }
    const VisionServoParams& params() const { return p_; }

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

    VisionServoParams p_;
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
