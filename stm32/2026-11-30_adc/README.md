# 2026-11-30 ADC：先验内部基准，再读光敏

主控：STM32F103C8T6（Blue Pill）  
库：标准外设库（SPL）  
工程：`D:\聊天\stm32\10-spl-template\spl.uvprojx`

## 今天做了什么

1. 配好 ADC1，用**内部基准 Vrefint（通道 17）验算**，确认 ADC 链路完全正确
2. 换到**通道 0（PA0）**读光敏模块 AO，测出暗/亮两端的实际范围

## 接线

| 模块 | 板子 |
|---|---|
| VCC | 3.3V |
| GND | GND |
| AO  | PA0（ADC1_IN0） |
| DO  | 不接 |

## 关键代码点

```c
/* ① 时钟：GPIOA + ADC1，ADCCLK 必须分频（72/6 = 12MHz，不能超 14MHz） */
RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
RCC_ADCCLKConfig(RCC_PCLK2_Div6);

/* ② PA0 模拟输入 */
g.GPIO_Pin = GPIO_Pin_0;  g.GPIO_Mode = GPIO_Mode_AIN;
GPIO_Init(GPIOA, &g);

/* ③ ADC 本体 */
a.ADC_Mode = ADC_Mode_Independent;
a.ADC_ScanConvMode = DISABLE;
a.ADC_ContinuousConvMode = DISABLE;
a.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
a.ADC_DataAlign = ADC_DataAlign_Right;
a.ADC_NbrOfChannel = 1;
ADC_Init(ADC1, &a);

/* ④ 使能 + 开内部通道 + 校准 */
ADC_Cmd(ADC1, ENABLE);
ADC_TempSensorVrefintCmd(ENABLE);      /* Vrefint / 温度传感器共用的使能位 */
ADC_ResetCalibration(ADC1);
while (ADC_GetResetCalibrationStatus(ADC1));
ADC_StartCalibration(ADC1);
while (ADC_GetCalibrationStatus(ADC1));
```

读一次（通道号必须用形参，不能写死）：

```c
uint16_t adc_read(uint8_t ch)
{
    ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}
```

## 实测数据

| 状态 | 原始值 | 电压 |
|---|---|---|
| 强光直射 | ~209–289 | 0.17–0.23 V |
| 桌面常态 | ~1000–1300 | 0.8–1.05 V |
| 完全遮光 | ~2476–2595 | 1.98–2.09 V |
| 内部基准 Vrefint | 1488–1490 | — |

**方向：光越强，读数越小。**

原因：RPR220 内部是光电晶体管，光照越强导通越深，集电极电压越低。

内部基准反推供电电压：

```
VDDA = 1.20 × 4096 / 1489 ≈ 3.3009 V
```

## 四个坑

1. **Vrefint 必须先 `ADC_TempSensorVrefintCmd(ENABLE)`**  
   F1 的基准电压与温度传感器共用一个使能位（TSVREFE），不开就是读 0。

2. **`ADC_RegularChannelConfig` 的通道号要用形参**  
   函数写死 `ADC_Channel_0` 时，传 `ADC_Channel_17` 也会去读通道 0，且不报错。

3. **通道 17 的采样时间要拉长**  
   Vrefint 阻抗高，官方建议 ≥17.1 µs；12MHz 下用 239.5 周期（20 µs），55.5 周期偏短。

4. **上电头几帧不可信**  
   第一次转换会出现 1676 / 1508 这类异常值，开机先空读 3 次丢掉。

## 阈值判断要加迟滞

单个阈值在噪声里会来回抖。用两个阈值做死区：

```c
#define TH_LIGHT  400      /* 低于此值 = 照到强光 */
#define TH_DARK   700      /* 高于此值 = 变暗 */
```

环境光会漂，比赛时应当**上电自校准**（采样 50 次求基线，再按 ±20% 设阈值），不要写死数字。

## 下一步

把输入和输出接起来：手挡一下 → PC13 亮；手拿开 → 灭。  
这是第一个完整的「传感器 → 逻辑 → 执行器」闭环。
