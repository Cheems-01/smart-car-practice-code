#pragma once
#include "control.hpp"
#include <array>
#include <string>

// ADS 菜单移植：输入事件、屏幕文字、配置保存分开；串口/键盘和实体五向键共用状态机。
enum class Key { Up, Down, Left, Right, Ok };
class Menu {
public:
    explicit Menu(std::string file);
    void key(Key k);
    void select_gear(int index); // 板上可将消抖后的四位拨码值交给这里
    std::string screen() const;  // 各行可直接交给 OLED/LCD 文本绘制接口
    Gains gains() const;
private:
    using Values = std::array<int, 6>; // 每个数存为千倍定点整数，方便逐位编辑
    std::array<Values, 16> banks;
    std::string path, status;
    int gear = 0, row = 0, digit = 0, draft = 0;
    bool editing = false;
    bool save() const;
};
