#include "px4_try/vision_servo.hpp"

#include <algorithm>
#include <cmath>

namespace px4_try {

// 数据源约定(重要):
//   marker_world 是标记在 NED 世界系下的坐标,由 TF 沿
//       world -> local_origin -> base_link -> camera_down_link
//   整条链复合得到,已经吃进了机体的完整姿态(roll/pitch/yaw)。
//   因此这里不再用 odom.yaw 自己旋转 marker.dx/dy 重建位置——
//   那样做等于假设机体永远水平,机体倾斜时会产生 h*tan(theta) 的水平偏差;
//   更糟的是位置走一条路径、速度走另一条路径,两者不自洽。
//   现在位置与速度都只依赖 marker_world 这一个来源。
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
            // dt 下限 20ms:1ms 的间隔会把微小位置噪声放大成巨大速度
            // (1mm 抖动 / 1ms = 1 m/s)。实测出现过 ±4 m/s 的错误速度。
            if(dt > 0.02 && dt < 0.5)
            {
                const double raw_vx = (wx_ - pret_mw_x_) / dt;
                const double raw_vy = (wy_ - pret_mw_y_) / dt;

                // 跳变闸门:两样本间位移超过「合理速度 × dt」太多,说明丢帧或世界坐标跳变,
                // 这一拍不做差分。停机坪最快 0.15 m/s,留 3 倍余量,再叠加 3cm 绝对容差吸收噪声。
                const double jump = std::hypot(wx_ - pret_mw_x_, wy_ - pret_mw_y_);
                const double jump_limit = 0.45 * dt + 0.03;

                if(jump < jump_limit)
                {
                    vx_f_ = kAlpha * raw_vx + (1.0 - kAlpha) * vx_f_;
                    vy_f_ = kAlpha * raw_vy + (1.0 - kAlpha) * vy_f_;
                }
            }
        }
        pret_mw_x_ = wx_;
        pret_mw_y_ = wy_;
        has_prev_ = true;
        last_stamp_ = marker_stamp;

        // 硬限幅放在滤波之后:即使前面闸门漏掉异常,也不会把危险值传出去。
        // C++14 没有 std::clamp。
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

    return { odom.x + ex * k, odom.y + ey * k, ground_z - alt, vx_f_, vy_f_ };
}

} // namespace px4_try
