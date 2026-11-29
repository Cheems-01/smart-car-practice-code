# 2026-11-29 · TIM2 定时器中断（1 ms）

第一个定时器中断。串口每秒打印一次 `tick`，用"增量"验证中断周期。

## 现象（实测）

串口输出：

```
57071
58463
59855
61247
```

差值恒定 `1392`，说明主循环一轮 1.392 s，期间涨了 1392 次 → **中断周期 1 ms**。

> 主循环不是 1 s 而是 1.392 s，是因为 `delay_loop` 里的 `volatile` 强制每圈重读内存，优化不掉。

## 配置

| 项 | 值 | 说明 |
|---|---|---|
| `TIM_Prescaler` | `71` | 72 MHz ÷ (71+1) = 1 MHz |
| `TIM_Period` | `999` | 数 1000 次 = 1 ms |
| `TIM_CounterMode` | `TIM_CounterMode_Up` | 向上计数 |
| `TIM_ClockDivision` | `TIM_CKD_DIV1` | 与定时无关，是输入捕获滤波 |
| `NVIC_IRQChannel` | `TIM2_IRQn` | 不是 `TIM2_BASE`（那是外设基地址） |
| `NVIC_PriorityGroupConfig` | `NVIC_PriorityGroup_4` | 4 位全给抢占，0–15 合法 |

TIM2 挂在 APB1（36 MHz），但 APB1 分频 ≠ 1 时定时器时钟 ×2 → 实际 72 MHz。

中断服务函数 `TIM2_IRQHandler` 里只做三件事：判断标志 → `tick++` → 清标志。

## 踩过的坑

1. **`Ctrl+F7` 只编译不链接**，再按 `F8` 烧的是旧固件。必须 `F7`，看到 `Program Size` 才算过。
2. **`NVIC_PriorityGroup_2` + 优先级 5**：Group_2 只有 0–3，5 会被静默截断。改用 Group_4 或把优先级降到 0–3。
3. **`uint16_t` 溢出**：`tick` 累计到 65535 会回绕到 0（无符号整型是良定义的模运算）。看到数字突然变小不是 bug。
4. Keil 里 `TIM2_IRQHandler` 下面的红色波浪线是"缺原型声明"，不是编译错误，可用前置声明消除。

## 下一步

环形缓冲 + 串口中断收数据，把"输入"这条线接上。
