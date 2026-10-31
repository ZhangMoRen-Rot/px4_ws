#include "px4_try/vision_servo.hpp"

#include <cmath>

namespace px4_try {

Target VisionServo::step(const Pose2D& odom, const Offset& marker, double ground_z, double alt) const
{
    const double d = std::hypot(marker.dx, marker.dy);
    const double k = (d > kMaxStep) ? (kMaxStep / d) : 1.0;   // 限幅系数
    const double mx = marker.dx * k;
    const double my = marker.dy * k;
    return {
        odom.x + std::cos(odom.yaw) * mx - std::sin(odom.yaw) * my,
        odom.y + std::sin(odom.yaw) * mx + std::cos(odom.yaw) * my,
        ground_z - alt
    };
}

} // namespace px4_try
