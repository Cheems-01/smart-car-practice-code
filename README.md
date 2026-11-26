# smart-car-practice-code

个人嵌入式练习代码仓库。原来只放智能车，现在按平台分成两块。

## 目录结构

```
code/                     TC264 智能车控制代码（AURIX Studio，TC264 双核）
  control.c               循迹 + 双轮速度闭环 + 停车策略（2026-11-18 版，注释完整）
  menu.c / menu.h         按键菜单、参数表、档位表
  image.c / image.h       摄像头图像处理，输出赛道中线
  wifi.c / wifi.h         WiFi 串口（上位机波形、无线采图）

stm32/                    STM32F103C8T6 练习代码（Keil MDK + AC6，按日期分目录）
  2026-11-26_blink/       PC13 点灯，标准外设库
```

## 两块代码的区别

| | 智能车（`code/`） | STM32 练习（`stm32/`） |
|---|---|---|
| 芯片 | Infineon TC264（TriCore，双核） | STM32F103C8T6（Cortex-M3，单核） |
| IDE | AURIX Development Studio（Eclipse） | Keil MDK 5.39 |
| 编译器 | Tasking C/C++ | Arm Compiler 6.21 |
| 库 | iLLD + 逐飞 zf_driver | ST 标准外设库（SPL） |
| 中断写法 | `IFX_INTERRUPT(...)` 宏 + 手动开嵌套 | 固定向量名 `void USART1_IRQHandler(void)` + NVIC |
| 源文件编码 | **GBK**（ADS 默认） | UTF-8 |

⚠ 注意：`code/` 里的文件是 UTF-8 存的（方便在 GitHub 上看中文注释）。
直接拖回 ADS 会乱码，需要先转成 GBK：

```powershell
$c = Get-Content -Raw -Encoding UTF8 .\code\control.c
[IO.File]::WriteAllText('.\code\control.c.gbk', $c, [Text.Encoding]::GetEncoding('GB2312'))
```

## 智能车代码里在做什么

- **循迹**：摄像头取多行赛道中线求平均误差，PD 算舵机转角，限幅到机械行程 ±72 duty
- **速度闭环**：5 ms 定时中断里读编码器计数，增量式 PI 输出电机占空比
- **差速**：用舵机输出当转向程度，内外轮目标速度不同，避免推头
- **策略**：入弯两级减速、目标速度斜坡、斑马线里程停车、丢线保护、三段制动

细节都写在 `code/control.c` 的文件头和函数注释里。

## 更新记录

- 2026-11-26 智能车控制代码更新到 11-18 版（速度闭环 + 策略），注释补全；新增 `stm32/` 练习目录
- 2026-10-17 开环版本（已归档为 `code/control_openloop_20261017.c`）
