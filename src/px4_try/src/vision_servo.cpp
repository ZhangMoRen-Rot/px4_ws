#include "px4_try/vision_servo.hpp"

#include <algorithm>
#include <cmath>

namespace px4_try {

namespace {

constexpr int kN = 6;

void mat6_mul(const double A[kN][kN], const double B[kN][kN], double C[kN][kN])
{
    for(int i = 0; i < kN; ++i)
        for(int j = 0; j < kN; ++j)
        {
            double s = 0.0;
            for(int k = 0; k < kN; ++k) s += A[i][k] * B[k][j];
            C[i][j] = s;
        }
}

} // namespace

void VisionServo::kf_init(double zx, double zy)
{
    kf_x_[0] = zx;
    kf_x_[1] = zy;
    for(int i = 2; i < kN; ++i) kf_x_[i] = 0.0;

    for(int i = 0; i < kN; ++i)
        for(int j = 0; j < kN; ++j) kf_P_[i][j] = 0.0;

    const double r2 = kKfRStd * kKfRStd;
    kf_P_[0][0] = r2;
    kf_P_[1][1] = r2;
    kf_P_[2][2] = kKfInitVelP;  kf_P_[3][3] = kKfInitVelP;
    kf_P_[4][4] = kKfInitAccP;  kf_P_[5][5] = kKfInitAccP;

    kf_reject_streak_ = 0;
    kf_initialized_ = true;
}

void VisionServo::kf_update(double zx, double zy, double dt)
{
    if(!kf_initialized_)
    {
        kf_init(zx, zy);
        return;
    }

    // ---- 预测：匀加速模型 F，过程噪声 Q（连续白 jerk 的离散化）----
    double F[kN][kN] = {};
    for(int i = 0; i < kN; ++i) F[i][i] = 1.0;
    const double half_dt2 = 0.5 * dt * dt;
    F[0][2] = dt;       F[0][4] = half_dt2;
    F[1][3] = dt;       F[1][5] = half_dt2;
    F[2][4] = dt;
    F[3][5] = dt;

    const double q = kKfQJerk;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;
    const double dt5 = dt4 * dt;
    const double q_pp = q * dt5 / 20.0;
    const double q_pv = q * dt4 / 8.0;
    const double q_pa = q * dt3 / 6.0;
    const double q_vv = q * dt3 / 3.0;
    const double q_va = q * dt2 / 2.0;
    const double q_aa = q * dt;

    double Q[kN][kN] = {};
    for(int axis = 0; axis < 2; ++axis)
    {
        const int ip = axis;
        const int iv = axis + 2;
        const int ia = axis + 4;
        Q[ip][ip] = q_pp;
        Q[ip][iv] = Q[iv][ip] = q_pv;
        Q[ip][ia] = Q[ia][ip] = q_pa;
        Q[iv][iv] = q_vv;
        Q[iv][ia] = Q[ia][iv] = q_va;
        Q[ia][ia] = q_aa;
    }

    double xp[kN] = {};
    for(int i = 0; i < kN; ++i)
        for(int j = 0; j < kN; ++j) xp[i] += F[i][j] * kf_x_[j];

    double FP[kN][kN] = {};
    double Pn[kN][kN] = {};
    mat6_mul(F, kf_P_, FP);
    for(int i = 0; i < kN; ++i)
        for(int j = 0; j < kN; ++j)
        {
            double s = 0.0;
            for(int k = 0; k < kN; ++k) s += FP[i][k] * F[j][k];
            Pn[i][j] = s + Q[i][j];
        }
    for(int i = 0; i < kN; ++i)
    {
        kf_x_[i] = xp[i];
        for(int j = 0; j < kN; ++j) kf_P_[i][j] = Pn[i][j];
    }

    // ---- 更新：位置测量，2x2 新息协方差 + NIS 门限 ----
    const double r2 = kKfRStd * kKfRStd;
    const double y0 = zx - kf_x_[0];
    const double y1 = zy - kf_x_[1];
    const double s00 = kf_P_[0][0] + r2;
    const double s01 = kf_P_[0][1];
    const double s11 = kf_P_[1][1] + r2;
    const double det = s00 * s11 - s01 * s01;
    if(!(det > 1e-18))
    {
        kf_init(zx, zy);
        return;
    }

    const double i00 = s11 / det;
    const double i01 = -s01 / det;
    const double i11 = s00 / det;
    const double nis = y0 * (i00 * y0 + i01 * y1) + y1 * (i01 * y0 + i11 * y1);

    if(nis <= kKfGate)
    {
        double K[kN][2] = {};
        for(int i = 0; i < kN; ++i)
        {
            K[i][0] = kf_P_[i][0] * i00 + kf_P_[i][1] * i01;
            K[i][1] = kf_P_[i][0] * i01 + kf_P_[i][1] * i11;
        }
        for(int i = 0; i < kN; ++i)
            kf_x_[i] += K[i][0] * y0 + K[i][1] * y1;

        // P = (I - K H) P
        double Pnew[kN][kN] = {};
        for(int i = 0; i < kN; ++i)
            for(int j = 0; j < kN; ++j)
                Pnew[i][j] = kf_P_[i][j] - K[i][0] * kf_P_[0][j] - K[i][1] * kf_P_[1][j];
        // 数值对称化，避免长时间运行后 P 失去对称性
        for(int i = 0; i < kN; ++i)
            for(int j = 0; j < kN; ++j)
                kf_P_[i][j] = 0.5 * (Pnew[i][j] + Pnew[j][i]);

        kf_reject_streak_ = 0;
    }
    else
    {
        // 野值/长间隔后先放大协方差；连续拒绝到恢复次数时用当前测量重初始化，
        // 防止初版那种"门限连续拒绝 -> 协方差锁死"的发散。
        ++kf_reject_streak_;
        for(int i = 0; i < kN; ++i)
            for(int j = 0; j < kN; ++j) kf_P_[i][j] *= 1.5;
        if(kf_reject_streak_ >= kKfRecover) kf_init(zx, zy);
    }
}

Target VisionServo::step(const Pose2D& odom, const Offset& marker, const Offset2D& marker_world,
                         double marker_stamp, double now, bool new_sample, double ground_z, double alt)
{
    (void)marker;   // 机体系偏移只用于节点侧的「当前误差」显示,不参与世界坐标重建
    (void)now;

    if(new_sample && marker_stamp != last_stamp_)        // 有新样本才更新世界位置与速度
    {
        wx_ = marker_world.wx;
        wy_ = marker_world.wy;

        if(has_prev_)
        {
            const double dt = marker_stamp - last_stamp_;
            if(dt > 0.02 && dt < 0.5)
            {
                if(kUseKalman)
                {
                    kf_update(wx_, wy_, dt);
                }
                else if(kUseAlphaBeta)
                {
                    // ---- α-β-γ 滤波(旧实现，保留作回退对照) ----
                    const double jump = std::hypot(wx_ - pret_mw_x_, wy_ - pret_mw_y_);
                    const double jump_limit = 0.45 * dt + 0.03;
                    const double ppx = fx_ + vx_f_ * dt + 0.5 * ax_f_ * dt * dt;   // predict
                    const double ppy = fy_ + vy_f_ * dt + 0.5 * ay_f_ * dt * dt;
                    const double vpx = vx_f_ + ax_f_ * dt;
                    const double vpy = vy_f_ + ay_f_ * dt;

                    if(jump < jump_limit)
                    {
                        const double rx = wx_ - ppx;        // 残差
                        const double ry = wy_ - ppy;
                        fx_ = ppx + kAbAlpha * rx;          // update
                        fy_ = ppy + kAbAlpha * ry;
                        vx_f_ = vpx + kAbBeta * rx / dt;
                        vy_f_ = vpy + kAbBeta * ry / dt;
                        ax_f_ += kAbGamma * rx / (dt * dt);
                        ay_f_ += kAbGamma * ry / (dt * dt);
                    }
                    else
                    {
                        fx_ = wx_;
                        fy_ = wy_;
                        ax_f_ = 0.0;
                        ay_f_ = 0.0;
                    }
                }
                else
                {
                    // ---- 一阶低通(旧实现) ----
                    const double jump = std::hypot(wx_ - pret_mw_x_, wy_ - pret_mw_y_);
                    const double jump_limit = 0.45 * dt + 0.03;
                    if(jump < jump_limit)
                    {
                        const double raw_vx = (wx_ - pret_mw_x_) / dt;
                        const double raw_vy = (wy_ - pret_mw_y_) / dt;
                        vx_f_ = kAlpha * raw_vx + (1.0 - kAlpha) * vx_f_;
                        vy_f_ = kAlpha * raw_vy + (1.0 - kAlpha) * vy_f_;
                    }
                }
            }
        }
        else if(kUseKalman)
        {
            // 第一帧：位置初始化，速度/加速度置 0，协方差用初始不确定度
            kf_init(wx_, wy_);
            fx_ = wx_;
            fy_ = wy_;
            vx_f_ = vy_f_ = ax_f_ = ay_f_ = 0.0;
        }
        else if(kUseAlphaBeta)
        {
            // 第一帧:用测量值初始化 α-β 的位置状态
            fx_ = wx_;
            fy_ = wy_;
        }
        pret_mw_x_ = wx_;
        pret_mw_y_ = wy_;
        has_prev_ = true;
        last_stamp_ = marker_stamp;

        if(kUseKalman && kf_initialized_)
        {
            fx_ = kf_x_[0];
            fy_ = kf_x_[1];
            vx_f_ = kf_x_[2];
            vy_f_ = kf_x_[3];
            ax_f_ = kf_x_[4];
            ay_f_ = kf_x_[5];

            // 前馈加速度相位超前：只旋转方向、保持幅值。
            // 用 KF 的速度/加速度估计目标转向角速度；低速或近似直线加速时不旋转。
            const double speed = std::hypot(kf_x_[2], kf_x_[3]);
            const double acc = std::hypot(kf_x_[4], kf_x_[5]);
            const double cross = kf_x_[2] * kf_x_[5] - kf_x_[3] * kf_x_[4];
            if(kAccPhaseLead > 0.0 && speed > 0.03 && acc > 0.005 &&
               std::fabs(cross) > 0.3 * speed * acc)
            {
                const double omega = std::min(acc / speed, 2.0);
                double phi = std::copysign(omega * kAccPhaseLead, cross);
                phi = std::min(std::max(phi, -0.7), 0.7);
                const double c = std::cos(phi);
                const double s = std::sin(phi);
                ax_f_ = kf_x_[4] * c - kf_x_[5] * s;
                ay_f_ = kf_x_[4] * s + kf_x_[5] * c;
            }
        }

        // 硬限幅放在滤波之后:即使前面闸门漏掉异常,也不会把危险值传出去。
        // 注意这里只限幅输出，不把限幅值写回 KF 状态；KF 内部预测仍用原始状态。
        // 加速度硬限幅: 启动瞬间 KF 初值方差大,加速度可能冲到 1 m/s^2;
        // 真实圆周向心仅约 0.05~0.1 m/s^2,限幅后仍足够跟踪,但能防止前馈尖峰.
        ax_f_ = std::min(std::max(ax_f_, -kMaxAcc), kMaxAcc);
        ay_f_ = std::min(std::max(ay_f_, -kMaxAcc), kMaxAcc);
        vx_f_ = std::min(std::max(vx_f_, -kMaxVel), kMaxVel);
        vy_f_ = std::min(std::max(vy_f_, -kMaxVel), kMaxVel);
    }

    // 预测点:目标世界位置 + 速度 × 提前量
    const double px = wx_ + vx_f_ * kPredictTime;
    const double py = wy_ + vy_f_ * kPredictTime;

    // 领跑:目标点相对机体最多领先 kMaxStep,避免一次性跳变让 PX4 全力加速再急刹
    const double ex = px - odom.x, ey = py - odom.y;
    const double d = std::hypot(ex, ey);
    const double k = (d > kMaxStep) ? (kMaxStep / d) : 1.0;

    return { odom.x + ex * k, odom.y + ey * k, ground_z - alt, vx_f_, vy_f_, ax_f_, ay_f_ };
}

} // namespace px4_try
