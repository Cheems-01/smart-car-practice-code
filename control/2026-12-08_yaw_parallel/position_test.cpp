#include <cmath>
#include <cstdio>
// ===== 1. 编码器与里程 =====
//编码器单位换算函数，读到的原始数据转换为实际的轮子转动距离(m)
double wheel_distance_m(int delta_counts,
                        int counts_per_wheel_rev,
                        double circumference_m)
{
    double turns = static_cast<double>(delta_counts) / counts_per_wheel_rev;
    return turns * circumference_m;
}
//车体中心前进距离计算函数，读到的左轮和右轮的转动距离，计算车体中心前进距离(m)
//时间为1拍
double chassis_distance_m(int left_delta, int right_delta,
                         int counts_per_wheel_rev, double circumference_m)
{
    const double left_m =
        wheel_distance_m(left_delta, counts_per_wheel_rev, circumference_m);
    const double right_m =
        wheel_distance_m(right_delta, counts_per_wheel_rev, circumference_m);

    return (left_m + right_m) / 2.0;
}
//由航向角和前近距离计算x、y坐标
/******************************************
int main()
{
    double x_m = 0.0;
    double y_m = 0.0;
    const double yaw_rad = 3.141592653589793 / 4.0;  // 45°
   //  假设左轮和右轮的编码器读数分别为 200 和 300，编码器每转一圈有 1000 个计数，轮子周长为 0.20 米
    const double left_m  = wheel_distance_m(200, 1000, 0.20);
    const double right_m = wheel_distance_m(300, 1000, 0.20);
    const double distance_m = (left_m + right_m) / 2.0;

    x_m += distance_m * std::cos(yaw_rad);
    y_m += distance_m * std::sin(yaw_rad);
    std::printf("distance = %.3f m\n", distance_m);
    std::printf("x = %.3f m, y = %.3f m\n", x_m, y_m);
    return 0;
}
    **********************************************************************/
//结构体语法
//c++结构体在内部初始化
struct Pose
{
    double x_m = 0.0;//位置x坐标
    double y_m = 0.0;//位置y坐标
    double yaw_rad = 0.0;//航向角
};
//参数里的Pose& pose是一个引用类型，传入的是名为pose的结构体
void update_pose(Pose& pose, double distance_m,
                 double gyro_z_rad_s, double dt_s)
{
    const double delta_yaw = gyro_z_rad_s * dt_s;//计算航向角的变化量
    const double middle_yaw = pose.yaw_rad + delta_yaw / 2.0;//计算航向角的中间值

    pose.x_m += distance_m * std::cos(middle_yaw);
    pose.y_m += distance_m * std::sin(middle_yaw);
    pose.yaw_rad += delta_yaw;
}
//c++结构体说明，通过struct定义结构体，在主函数里声明一个结构体名称，之后作为函数参数传入
/******************************************************************** *
int main()
{
    Pose pose;  // 整段运动只创建一次，从 (0, 0) 朝 X 正方向出发

    for (int i = 0; i < 100; ++i)
    {
        update_pose(pose, 0.002, 0.0, 0.01);
    }

    std::printf("x = %.3f m, y = %.3f m, yaw = %.3f rad\n",
                pose.x_m, pose.y_m, pose.yaw_rad);
    return 0;
}
**********************************************************************/
// ===== 2. 速度环 =====
//速度环P控制函数
double speed_p(double target_mps, double measured_mps, double kp)
{
    const double error_mps = target_mps - measured_mps;
    return kp * error_mps;
}
//速度环PI控制函数
/*********************** 
double speed_pi(double target_mps, double measured_mps,
                double kp, double ki, double dt_s,
                double& error_integral)
{
    const double error_mps = target_mps - measured_mps;
    error_integral += error_mps * dt_s;

    const double p = speed_p(target_mps, measured_mps, kp);
    const double i = ki * error_integral;
    return p + i;
}
    ***********************************************************************/
   //速度环PI控制函数，增加积分限幅
   double speed_pi(double target_mps, double measured_mps,
                double kp, double ki, double dt_s,
                double& error_integral,double pwm_limit)
{
   // const double pwm_limit = 0.60;  // 练习值，允许的输出为 -0.60 到 +0.60
    const double error = target_mps - measured_mps;
    const double p = speed_p(target_mps, measured_mps, kp);

    // 先试算，不急着写回 main() 中的累加变量
    const double next_integral = error_integral + error * dt_s;
    const double next_pwm = p + ki * next_integral;

    const bool pushing_too_high = next_pwm > pwm_limit && error > 0.0;
    const bool pushing_too_low  = next_pwm < -pwm_limit && error < 0.0;

    if (!pushing_too_high && !pushing_too_low)
    {
        error_integral = next_integral;
    }

    const double pwm = p + ki * error_integral;
    if (pwm > pwm_limit)  return pwm_limit;
    if (pwm < -pwm_limit) return -pwm_limit;
    return pwm;
}
// ===== 3. 转向与 PWM 分配 =====
//角速度环P控制函数
double yaw_rate_p(double target_rad_s, double measured_rad_s, double kp)
{
    const double error_rad_s = target_rad_s - measured_rad_s;
    return kp * error_rad_s;
}
//得到左右轮PWM的函数
struct WheelPwm
{
    double left;
    double right;
};

WheelPwm mix_pwm(double base_pwm, double turn_pwm)
{
    return WheelPwm{base_pwm - turn_pwm, base_pwm + turn_pwm};
}
//同时调度左右轮PWM的函数，包含角速度环和速度环的控制
double limit_pwm(double pwm, double limit)
{
    if (pwm > limit)  return limit;
    if (pwm < -limit) return -limit;
    return pwm;
}

WheelPwm control_step(double target_speed, double measured_speed,
                      double target_yaw_rate, double measured_yaw_rate,
                      double dt_s, double& speed_integral)
{
    const double wheel_limit = 0.60;

    const double raw_turn = yaw_rate_p(target_yaw_rate, measured_yaw_rate, 0.2);
    const double turn_pwm = limit_pwm(raw_turn, wheel_limit);

    const double base_limit = wheel_limit - std::abs(turn_pwm);
    const double base_pwm = speed_pi(target_speed, measured_speed,
                                     0.8, 1.5, dt_s,
                                     speed_integral, base_limit);

    return mix_pwm(base_pwm, turn_pwm);
}
// ===== 4. 独立测试的角速度 PD =====
//角速度环PD控制函数
struct YawPdState
{
    double previous_error = 0.0;
    bool has_previous = false;
};

double yaw_rate_pd(double target_rad_s, double measured_rad_s,
                   double kp, double kd, double dt_s,
                   YawPdState& state)
{
    const double error = target_rad_s - measured_rad_s;
    const double p = kp * error;
    double d = 0.0;

    if (state.has_previous)
    {
        const double error_change_rate = (error - state.previous_error) / dt_s;
        d = kd * error_change_rate;
    }

    state.previous_error = error;
    state.has_previous = true;
    return p + d;
}

// ===== 5. 测试入口 =====
int main()
{
    //计算左右轮PWM,test中参数给定值
    double integral = 0.0;
    const WheelPwm wheels = control_step(1.0, 0.20, 1.0, 0.40, 0.01, integral);
    std::printf("left = %.3f, right = %.3f\n", wheels.left, wheels.right);
    //计算角速度环PD控制量,test中参数给定值
    YawPdState yaw_state;
    const double first = yaw_rate_pd(1.0, 0.4, 0.2, 0.002, 0.01, yaw_state);
    const double second = yaw_rate_pd(1.0, 0.5, 0.2, 0.002, 0.01, yaw_state);
    std::printf("first = %+.3f, second = %+.3f\n", first, second);

    // 历史练习：编码器测速、PI、PWM 分配和正方形轨迹。
    //   Pose pose;  // 整段运动只创建一次，从 (0, 0) 朝 X 正方向出发
    //   double dt_s = 0.01;  // 时间间隔为 0.01 秒
    //   double turn_rad_s= 3.141592653589793 / 2.0;  // 转弯角速度为 90°/s
    //   const double step_distance_m = chassis_distance_m(8, 12, 1000, 0.20);
    //   //实测车速
    //   const double measured_speed_mps = step_distance_m / dt_s;
    //   const double target_speed_mps = 1.00;
    //   //计算PWM修正量,test中参数给定值
    //   //const double pwm_correction = speed_p(target_speed_mps, measured_speed_mps, 0.8);
    //   //std::printf("PWM correction = %+.3f\n", pwm_correction);
    //   //计算PWM修正量,test中参数给定值
    //   double error_integral = 0.0;  // 放在循环外，下一拍才能接着累加
    // /******************************* *
    // for (int tick = 1; tick <= 3; ++tick)
    // {
    //     const double pwm = speed_pi(1.00, measured_speed_mps,
    //                                 0.8, 1.5, dt_s, error_integral);
    // 
    //     std::printf("tick %d: integral = %.3f, PWM = %+.4f\n",
    //                tick, error_integral, pwm);
    // }
    // *******************************/
    // /************************************ *
    // //计算转弯PWM修正量,test中参数给定值
    // const double turn_pwm = yaw_rate_p(1.0, 1.4, 0.2);
    // std::printf("turn PWM = %+.3f\n", turn_pwm);
    // //计算左右轮PWM,test中参数给定值
    // const WheelPwm wheels = mix_pwm(0.30, 0.12);
    // std::printf("left = %.3f, right = %.3f\n", wheels.left, wheels.right);
    // ***********************************************/
    // //加上PWM限幅，计算左右轮PWM,test中参数给定值
    // /***************************** 
    // const double wheel_limit = 0.60;//可动参数
    // const double turn_pwm = yaw_rate_p(1.0, 0.4, 0.2);  // 这组数据算出 +0.12
    // const double base_limit = wheel_limit - std::abs(turn_pwm);//速度环限幅
    // 
    // double integral = 0.0;
    // const double base_pwm = speed_pi(1.0, 0.20, 0.8, 1.5,
    //                                  0.01, integral, base_limit);
    // const WheelPwm wheels = mix_pwm(base_pwm, turn_pwm);
    // 
    // std::printf("base = %.3f, left = %.3f, right = %.3f\n",
    //             base_pwm, wheels.left, wheels.right);
    // ********************************************/
    //   for(int side=0; side<4;side++)
    //   {
    //     //直行
    //     for(int i=0;i<100;i++)
    //     {
    //       const double distance_m = chassis_distance_m(8, 12, 1000, 0.20);
    //       update_pose(pose, distance_m, 0.0, dt_s);
    //     //  std::printf("第%d条边,x = %.3f m, y = %.3f m, yaw = %.3f rad\n",
    //               //    side + 1, pose.x_m, pose.y_m, pose.yaw_rad);
    //     //  std::printf("measured speed = %.3f m/s\n", measured_speed_mps);
    //     }
    //     //转弯
    //     for(int i=0;i<100;i++)
    //     {
    //       const double distance_m = chassis_distance_m(-6, 6, 1000, 0.20);
    // update_pose(pose, distance_m, turn_rad_s, dt_s);
    //       
    //      
    //     }
    //   }
}
//**************************///
