#pragma once

namespace px4_try {

// NED 下的位姿(伺服只用平面 + yaw)
struct Pose2D {
    double x, y, z, yaw;
};

// 机体系 FRD 下的水平偏移
struct Offset {
    double dx, dy;
};

// NED 目标点
struct Target {
    double tx, ty, tz;
};

// 视觉伺服:机身系偏移 -> NED 目标点。
// 每次最多领跑 kMaxStep 米:距离远时目标只领先 0.25m,速度自然被压住;
// 越靠近步子越小,平滑收敛。一次性跳到标记位置会让 PX4 全力加速再全力刹车,
// 倾斜 20 度,标记被甩出 23.4 度的垂直半视场。
class VisionServo {
public:
    static constexpr double kMaxStep = 0.25;   // 每次领跑的最大距离(m)

    Target step(const Pose2D& odom, const Offset& marker, double ground_z, double alt) const;
};

} // namespace px4_try
