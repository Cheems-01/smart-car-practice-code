#include "inertial.hpp"
#include <cmath>

bool Inertial2D::update(double ax,double ay,double gyro,double dt,bool still) {
    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(gyro) ||
        !std::isfinite(gyro_bias) || !(dt>0 && dt<=0.1)) return false;
    // 只有外部确认车体静止时才允许清零；匀速前进时加速度也可能为零。
    if (still) { vx=0; vy=0; return true; }
    const double dyaw=(gyro-gyro_bias)*dt;
    const double mid=pose.yaw+dyaw*0.5;
    const double gx=ax*std::cos(mid)-ay*std::sin(mid);
    const double gy=ax*std::sin(mid)+ay*std::cos(mid);
    pose.x+=vx*dt+0.5*gx*dt*dt;
    pose.y+=vy*dt+0.5*gy*dt*dt;
    vx+=gx*dt; vy+=gy*dt;
    pose.yaw=wrap_angle(pose.yaw+dyaw);
    return true;
}
