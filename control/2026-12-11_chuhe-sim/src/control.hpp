#pragma once

// 单位约定：长度 m，时间 s，角度 rad；车头为 +x，左侧为 +y，逆时针为正。
// 轮速向前为正。PWM 用 [-1, 1] 的带符号占空比表达，驱动层再换算量程。
struct Sample {
    double gyro_z;          // rad/s；原始读数换算、轴向变换在硬件层完成
    double left_mps, right_mps;
};
struct Pose {
    double x = 0, y = 0, yaw = 0;
};
struct Drive {
    double left = 0, right = 0;
};
struct Target {
    double speed = 0, yaw_rate = 0;
    bool valid = false;
};
struct Gains {
    double speed_p = 0.8, speed_i = 1.5;
    double rate_p = 0.18, rate_d = 0.002;
    double pwm_cap = 0.65, cruise = 0.28;
};
bool valid_sample(const Sample& s, double dt);
double clamp_value(double x, double low, double high);
double wrap_angle(double angle);

// 静止标定：连续采样 100 次，用均值求陀螺零偏；若运动或波动过大则重新采样。
struct GyroCalibration {
    int count = 0;
    double mean = 0, m2 = 0;
    bool push(const Sample& s);
};

// 平面组合导航：陀螺仪积分得到航向，用编码器平均速度积分位移。
// 初始位姿由调用方按发车位置给出；无绝对观测时坐标会随时间漂移。
struct Navigation {
    Pose pose;
    double bias = 0;
    bool update(const Sample& s, double dt);
};

// 速度 PI 和偏航角速度 PD 并联，在 PWM 层合成左右输出。
struct Controller {
    double integral = 0, last_rate_error = 0, filtered_d = 0;
    bool first = true;
    void reset();
    Drive step(const Sample& s, const Target& ref, double bias, const Gains& g, double dt);
};
