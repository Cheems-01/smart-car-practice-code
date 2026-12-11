#pragma once
#include "control.hpp"

// TODO(图像队友)：将同一帧的曲率、有效标志、采集时刻一起交给控制线程。
// 曲率为 1/m，左转为正；像素误差到曲率的比例应在相机标定后再设。
// captured_s 与 now_s 必须来自同一单调时钟。并发发布时用互斥锁复制整帧。
struct VisionFrame {
    bool valid = false;
    double curvature = 0, captured_s = 0;
};
Target vision_target(const VisionFrame& frame, double now_s, double speed);

// 用里程推算依次抵达调用者给出的局部目标点；允许停车原地对正。
// 这是点到点动作，比赛的避障、信标选择和目标点序列由规划层给出。
Target point_target(const Pose& pose, double x, double y, double cruise, bool& reached);
