#include "guidance.hpp"
#include <cmath>
#include <algorithm>

Target vision_target(const VisionFrame& f, double now, double speed) {
    Target t;
    const double age = now - f.captured_s;
    if (!f.valid || !std::isfinite(age) || age < 0 || age > 0.20 ||
        !std::isfinite(speed) || !std::isfinite(f.curvature)) return t;
    t.speed = speed;
    t.yaw_rate = clamp_value(speed * f.curvature, -2.0, 2.0);
    t.valid = true;
    return t;
}
Target point_target(const Pose& p, double x, double y, double cruise, bool& reached) {
    const double dx = x - p.x, dy = y - p.y;
    const double distance = std::hypot(dx, dy);
    reached = distance < 0.025;
    Target t;
    if (reached) return t;
    const double error = wrap_angle(std::atan2(dy, dx) - p.yaw);
    t.speed = std::abs(error) > 0.50 ? 0 : std::min(cruise, distance * 1.8);
    t.yaw_rate = clamp_value(3.0 * error, -1.8, 1.8);
    t.valid = true;
    return t;
}
