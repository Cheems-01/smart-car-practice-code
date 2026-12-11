#include "control.hpp"
#include <algorithm>
#include <cmath>

double clamp_value(double x, double low, double high) {
    return std::max(low, std::min(high, x));
}
double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
bool valid_sample(const Sample& s, double dt) {
    return std::isfinite(s.gyro_z) && std::isfinite(s.left_mps) &&
           std::isfinite(s.right_mps) && dt > 0 && dt <= 0.1;
}
bool GyroCalibration::push(const Sample& s) {
    if (!valid_sample(s, 0.01) || std::abs(s.left_mps) > 0.015 ||
        std::abs(s.right_mps) > 0.015 || std::abs(s.gyro_z) > 0.15) {
        *this = GyroCalibration();
        return false;
    }
    // Welford 更新均值和方差，不保存全部样本。
    double delta = s.gyro_z - mean;
    mean += delta / ++count;
    m2 += delta * (s.gyro_z - mean);
    if (count < 100) return false;
    if (m2 / (count - 1) <= 0.015 * 0.015) return true;
    *this = GyroCalibration();
    return false;
}
bool Navigation::update(const Sample& s, double dt) {
    if (!valid_sample(s, dt)) return false;
    const double dyaw = (s.gyro_z - bias) * dt;
    const double distance = (s.left_mps + s.right_mps) * 0.5 * dt;
    const double middle = pose.yaw + 0.5 * dyaw;
    pose.x += distance * std::cos(middle);
    pose.y += distance * std::sin(middle);
    pose.yaw = wrap_angle(pose.yaw + dyaw);
    return true;
}
void Controller::reset() { *this = Controller(); }
Drive Controller::step(const Sample& s, const Target& ref, double bias, const Gains& g, double dt) {
    Drive out;
    if (!ref.valid || !valid_sample(s, dt) || !std::isfinite(ref.speed) ||
        !std::isfinite(ref.yaw_rate) || !std::isfinite(bias)) {
        reset();
        return out;
    }
    const double rate_error = ref.yaw_rate - (s.gyro_z - bias);
    // 一阶低通衰减微分噪声；首次采样避免微分冲击。
    const double d = first ? 0.0 : (rate_error - last_rate_error) / dt;
    filtered_d += dt / (0.030 + dt) * (d - filtered_d);
    last_rate_error = rate_error;
    first = false;
    const double turn = clamp_value(g.rate_p * rate_error + g.rate_d * filtered_d,
                                    -g.pwm_cap, g.pwm_cap);
    // 给转向留 PWM 余量。速度积分仅在未饱和或有助退出饱和时更新。
    const double room = g.pwm_cap - std::abs(turn);
    const double e = ref.speed - 0.5 * (s.left_mps + s.right_mps);
    const double trial = clamp_value(integral + g.speed_i * e * dt, -g.pwm_cap, g.pwm_cap);
    const double raw = g.speed_p * e + trial;
    if (std::abs(raw) <= room || (raw > room && e < 0) || (raw < -room && e > 0))
        integral = trial;
    const double base = clamp_value(g.speed_p * e + integral, -room, room);
    out.left = base - turn;
    out.right = base + turn;
    return out;
}
