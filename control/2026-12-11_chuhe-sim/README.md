# ChuheControl（仿真骨架，GPT 生成）

> ⚠️ **来源说明**：这份代码**不是我写的**，是 2026-12-11 用 GPT 生成的一份最小差速控制仿真程序。
> 放在这里只作学习与对照用，**不作为参赛代码**。

## 它做了什么

一辆二轮差速小车在一张 0.5 m × 0.5 m 的方形场地上，依次走到四个目标点：

```
(0,0) → (0.5,0) → (0.5,0.5) → (0,0.5)
```

每拍 `dt = 0.05 s`：

1. `guidance.cpp` —— 根据当前位姿和目标点，算出「还差多少米、该朝哪个方向」
2. `control.cpp` —— 航向 PD + 速度 PI，输出左右轮 PWM
3. `car.cpp` —— 把 PWM 换算成轮速，再由左右轮速差积分出位姿
4. `board_loop.cpp` —— 主循环，把每一拍写进 `trace.csv`

一共 258 拍、12.85 秒，`Reached 4/4 at 12.87 s`。

## 怎么跑

```bash
# 本机（x86）
make
./chuhe --sim            # 生成 trace.csv

# 交叉编译到龙芯板
make chuhe_loongarch
scp chuhe_loongarch root@<板子IP>:/root/
ssh root@<板子IP> './chuhe_loongarch --sim'

# 部署脚本（编译 → scp → 运行）
sh deploy.sh --sim
```

## 已知局限

- **没有传感器**：位置靠理想积分，没有 IMU、没有编码器、没有噪声。真车上这些噪声是主要矛盾。
- **到点停车原地转**：先走直线到目标点，刹停，原地转 90°，再走。稳，但慢（平均 0.15 m/s）。
- **不含视觉/信标识别**：比赛里的光电信标、数码管编号、状态机，这里一个都没有。
- **不是参赛代码**：只是理解「差速车怎么算位置、怎么转向」的骨架。

## 目录

```
src/
  board_loop.cpp/hpp   主循环 + 仿真输出
  car.cpp/hpp          车体运动学（PWM → 轮速 → 位姿）
  control.cpp/hpp      航向 PD + 速度 PI
  guidance.cpp/hpp     目标点导航
  inertial.cpp/hpp     航向积分
  menu.cpp/hpp         菜单/参数
  ls2k0300_pins.hpp    引脚定义（真车用）
trace.csv              一次完整仿真输出，可直接用 tools/sim_view.py 看
```