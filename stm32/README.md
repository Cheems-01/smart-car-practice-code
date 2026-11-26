# STM32 练习代码

这里放我照着《STM32 入门教程》自己写的练习代码，按日期分文件夹。
和 `code/` 里的智能车代码分开，两个平台、两套工具链，不混在一起。

## 目录

| 文件夹 | 日期 | 内容 |
|---|---|---|
| `2026-11-26_blink/` | 2026-11-26 | PC13 点灯（标准外设库，AC6 编译） |

## 环境

- 芯片：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）
- IDE：Keil MDK 5.39（Community 许可）
- 编译器：Arm Compiler for Embedded 6.21（AC6）
- 器件包：Keil.STM32F1xx_DFP 2.4.1
- 库：ST 标准外设库（SPL），不是 HAL，也不是 LL

## 编译方式

每个文件夹里的 `main.c` 可以直接放进空白工程（`10-spl-template` 那种）编译。
需要的宏：`USE_STDPERIPH_DRIVER`、`STM32F10X_MD`。

## 为什么单独开一个目录

智能车代码是 TC264 + AURIX Studio（Tasking 编译器、iLLD 库、双核），
STM32 是 Cortex-M3 + Keil（AC6、SPL、单核）。
两者的中断写法、引脚配置、库层次都不一样，混在一个目录里会更乱。
