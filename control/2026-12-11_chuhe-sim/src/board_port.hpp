#pragma once
#include "car.hpp"
#include "menu.hpp"

// 龙芯适配契约。实际板卡型号已知，但底板引脚、电机驱动、IMU/屏幕型号待确定。
// E2_encoder: 两轮有符号计数增量 / 每轮一圈计数 * 轮周长 / 实测dt。
// E4_imu: 按器件量程换算 rad/s，检查从上往下看逆时针旋转时 gyro_z>0。
// E3_motor: 正/反转引脚 + 绝对值占空比；start 成功前保持两轮输出为零。
// 面板输入：按键消抖后仅上报一次；四位拨码 0..15，无拨码返回 -1。
// 接线完成后在板端实现这些接口，主循环与算法可以原样复用。
struct Panel {
    bool has_key=false, start=false, stop=false;
    Key key=Key::Ok;
    int gear=-1;
    // start 事件携带本次动作。规划层在需要执行下一个点时再发一个 start。
    Mode requested=Mode::Vision;
    double goal_x=0, goal_y=0;
};
class BoardPort {
public:
    virtual ~BoardPort() {}
    virtual bool init()=0;
    virtual bool sensors(Sample& s,double dt)=0;
    virtual bool motors(Drive pwm)=0;
    virtual Panel poll_panel()=0;
    virtual void draw(const std::string& text)=0;
    virtual VisionFrame latest_vision()=0; // TODO(图像)：返回最近帧；未收到则 valid=false
};
int run_board(BoardPort& board);
