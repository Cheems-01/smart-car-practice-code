#pragma once
#include "control.hpp"

// 纯 IMU 平面推算，可与编码器辅助的 Navigation 并排比较。
// ax/ay 必须是车体坐标的水平线加速度(m/s²)，已消除静止零偏和重力投影。
// 车辆会倾斜时，驱动层需先用姿态将比力变换到水平坐标，再提供相应的水平分量。
struct Inertial2D {
    Pose pose;
    double vx=0, vy=0; // 地图坐标系速度，不是轮速
    double gyro_bias=0;
    bool update(double ax,double ay,double gyro,double dt,bool confirmed_still);
};
