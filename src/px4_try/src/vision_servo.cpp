#include "px4_try/vision_servo.hpp"

#include <algorithm>
#include <cmath>

namespace px4_try {

// 数据源约定(重要):
//   marker_world 是标记在 NED 世界系下的坐标,由 TF 沿
//       world -> local_origin -> base_link -> camera_down_link
//   整条链复合得到,已经吃进了机体的完整姿态(roll/pitch/yaw)。
//   因此这里不再用 odom.yaw 自己旋转 marker.dx/dy 重建位置。
//
//   为什么必须走完整姿态:相机测到的是三维向量(水平偏移 + 约 -3.4m 的深度),
//   不是二维平面点。旧做法只取 x/y 做二维 yaw 旋转,把深度分量丢掉了;
//   而深度在机体倾斜时会投影到水平面(z*sin(theta)),产生厘米级误差。
//   实测(2026-12-10,对 Gazebo 真值):完整姿态 + 把 z 置 0 的结果,
//   与旧算法完全相同(抖动 6.2/6.4cm);保留 z 才降到 3.1/2.6cm。
//   也就是说 roll/pitch 作用在"水平向量"上是二阶小量,真正的关键是深度。
//
//   另一个动机:旧代码位置走 odom+yaw、速度走 TF 差分,两条路径的坐标系与
//   时间基准不一致,前馈会与位置控制互相打架。现在两者都只依赖 marker_world。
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
                // 这一拍不做差分,沿用上一拍的速度。
                //
                // 注意它限制的是**位移**而不是速度。dt 变大时阈值同步放宽
                // (dt=200ms 时阈值 12cm),所以「长 dt + 大位移」这种情况它拦不住。
                // 实测(1210_1858):放行 96.7%、拦截 3.3%;而原始差分里有 22% 的帧
                // 速度超过 0.45m/s。也就是说它主要防的是单帧野值,不是速度异常,
                // 真正的速度兜底靠下面的 kMaxVel 限幅。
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
