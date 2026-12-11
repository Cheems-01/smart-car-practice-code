#pragma once
#include "control.hpp"
#include "guidance.hpp"

enum class Mode { Stopped, Waypoint, Vision };
struct Car {
    GyroCalibration calibration;
    Navigation nav;
    Controller controller;
    Mode mode = Mode::Stopped;
    bool calibrated = false, reached = false;
    double goal_x = 0, goal_y = 0;
    VisionFrame vision;
    void stop();
    void go_to(double x, double y);
    void follow_vision();
    Drive tick(const Sample& s, double now, double dt, const Gains& gains);
};
