#include "car.hpp"
#include <cmath>

void Car::stop() {
    mode=Mode::Stopped;
    controller.reset();
}
void Car::go_to(double x,double y) {
    stop();
    reached=false;
    if (!calibrated || !std::isfinite(x) || !std::isfinite(y)) return;
    goal_x=x; goal_y=y; mode=Mode::Waypoint;
}
void Car::follow_vision() {
    stop();
    if (calibrated) mode=Mode::Vision;
}
Drive Car::tick(const Sample& s,double now,double dt,const Gains& g) {
    if (!valid_sample(s,dt) || !std::isfinite(now)) {
        stop();
        if (!calibrated) calibration=GyroCalibration();
        return Drive();
    }
    if (!calibrated) {
        calibrated=calibration.push(s);
        if (calibrated) nav.bias=calibration.mean;
        return Drive();
    }
    nav.update(s,dt); // 即使停车也记录余速和实际位移
    Target ref;
    switch (mode) {
    case Mode::Waypoint:
        ref=point_target(nav.pose,goal_x,goal_y,g.cruise,reached);
        if (reached) stop();
        break;
    case Mode::Vision:
        ref=vision_target(vision,now,g.cruise);
        if (!ref.valid) stop(); // 丢帧超过时限须重新启动
        break;
    case Mode::Stopped: break;
    }
    return controller.step(s,ref,nav.bias,g,dt);
}
