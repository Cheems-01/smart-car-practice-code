# 仿真查看器 sim_view.py

读取 `ChuheControl` 的 `trace.csv`（由 `./chuhe --sim` 生成），把一次运行重放成「俯视轨迹 + 三张曲线」。

## 用法

```bash
python3 sim_view.py trace.csv                 # 窗口里动画回放
python3 sim_view.py trace.csv --save out.png  # 只出汇总图（无窗口，可跑在服务器上）
python3 sim_view.py trace.csv --anim out.gif  # 导出 GIF 动画
```

快捷键：**空格** 暂停/继续，**←/→** 单帧步进，**R** 重播。

## 依赖

```bash
pip3 install --user matplotlib numpy
```

## 数据格式（trace.csv）

表头必须完全一致（逗号分隔，无空格）：

```
t,goal,x_m,y_m,yaw_rad,gyro_rad_s,left_mps,right_mps,pwm_l,pwm_r
```

| 列 | 含义 |
|---|---|
| `t` | 时间 (s) |
| `goal` | 当前目标点编号，变化即代表「到达上一个目标」 |
| `x_m`,`y_m` | 车体中心位置 (m) |
| `yaw_rad` | 航向角 (rad) |
| `gyro_rad_s` | 陀螺仪角速度 (rad/s) |
| `left_mps`,`right_mps` | 左右轮线速度 (m/s) |
| `pwm_l`,`pwm_r` | 归一化 PWM（-1 ~ 1） |

## 它不做什么

**只重放，不含任何控制律。** 想改控制算法，改的是 `ChuheControl/code/*.cpp`，重新 `--sim` 生成新的 trace，再拿这里看结果。