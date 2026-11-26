/**
 *****************************************************************************************
 * @file    control.c
 * @brief   TC264 智能车循迹 + 速度闭环控制（2026-11-18 版本）
 *
 * 一、这个文件在整个工程里的位置
 * ---------------------------------------------------------------------------------------
 *   user\cpu0_main.c      主循环：初始化、菜单、采图调度、起停
 *   user\isr.c            PIT 5 ms 中断 -> CtrlMain()；DMA 帧中断 -> ImageMain()
 *   code\image.c          摄像头图像处理，输出每行赛道中线 mid_line[]
 *   code\control.c        【本文件】循迹决策 + 双轮速度闭环 + 停车/制动策略
 *
 * 二、运行架构（三条线）
 * ---------------------------------------------------------------------------------------
 *   ① 图像线（事件驱动，不固定周期）
 *        DMA 采完一帧 -> 帧中断 -> ImageMain()
 *        内容：对 mid_line[] 求多行平均误差 -> PD 算舵机输出 -> 立刻改舵机 PWM
 *        注意：本函数跑在图像帧中断里，帧率随光照/曝光变化，不是固定 5 ms
 *
 *   ② 控制线（固定 5 ms，200 Hz）
 *        CCU60_CH0 PIT -> CtrlMain()
 *        内容：差速分配 -> 弯道减速 -> 目标斜坡 -> 读编码器 -> 增量式 PI -> 输出占空比
 *
 *   ③ 停车线（也在 5 ms 里）
 *        斑马线 / 丢线 -> 立即停 -> 短路制动 -> 反向制动 -> 转滑行
 *
 * 三、控制链路（一眼看懂数据怎么流）
 * ---------------------------------------------------------------------------------------
 *   mid_line[] --ImageMain--> err --PD--> dj_out --限幅--> 舵机 PWM
 *                                    |
 *                                    +--> out（全局，供 CtrlMain 做差速）
 *
 *   out --差速--> want_l / want_r --弯道减速--> --斜坡(TARGET_SLEW)--> Target
 *   Target - Current(编码器) --> 增量式 PI --> Out --> 限幅 --> 占空比 --> 电机
 *
 * 四、速度闭环是怎么闭环的（重点）
 * ---------------------------------------------------------------------------------------
 *   被控量：每个 5 ms 周期内编码器数到的脉冲数（不是 m/s，是"计数/5ms"）
 *   单位换算：1 计数 = 8.04e-5 m，1 计数/5ms = 0.01608 m/s（约 1.6 cm/s）
 *             所以 143 计数/5ms ≈ 2.30 m/s；1 cm ≈ 124 计数
 *
 *   为什么用增量式 PI 不用位置式：
 *       增量式算的是 ΔOut，天然带积分作用但不需要单独维护积分项，
 *       停车清零简单，抗积分饱和也好处理（限幅时只丢增量）。
 *
 *   为什么没有 D：
 *       速度环的被控对象（电机 + 车轮）惯性大，微分对编码器噪声极敏感；
 *       本工程 5 ms 采一次计数，量化噪声本身就有一两个脉冲，加 D 会抖。
 *
 *   为什么要目标斜坡 TARGET_SLEW：
 *       目标速度从 0 直接跳到设定值，PI 会瞬间输出满占空比，车轮打滑、车头猛窜；
 *       每拍最多变 1.5 个计数（约 4.8 m/s²），相当于给加速度设了上限。
 *
 *   为什么要差速：
 *       过弯时内外轮路径长度不同，如果两轮同速，内轮会拖、外轮会推，车会"推头"。
 *       用舵机输出 out 当转向程度的度量，左轮乘 (1+x)、右轮乘 (1-x)。
 *
 * 五、策略清单（本版本实现的）
 * ---------------------------------------------------------------------------------------
 *   1. 多行平均误差     ImageMain 中取 LF~LN 行，只用有效行（!=MISS），抗单行噪声
 *   2. PD 循迹          舵机 = DJ_P * err + DJ_D * Δerr（D 项抑制过冲）
 *   3. 舵机限幅         ±UP_LIMIT（机械限位约 ±13.5°，对应 duty ±72，别再放大）
 *   4. 入弯减速两级     |out| > CURVE_OUT_1 乘 C1；> CURVE_OUT_2 再乘 C2
 *   5. 起步保护         上电前 1000 拍（5 s）忽略丢线与斑马线，避免刚上电就锁死
 *   6. 斑马线里程停车   识别到斑马线后按编码器累计里程再走 ZEBRA_EXTRA_CM 厘米才刹
 *   7. 丢线保护         一旦判定丢线，g_lost 置位并保持（安全优先，不再自动恢复）
 *   8. 三段制动         短路制动 -> 反向通电 -> 滑行（先刹住再防过热）
 *   9. 停车清零         停车后 PID 状态清零，避免下次起步带旧积分
 *  10. 波形输出         wave[4] 走 WiFi 串口给上位机（采图时让路）
 *
 * 六、菜单参数索引（重要：menu_get_param 的形参和数组下标不是一一对应）
 * ---------------------------------------------------------------------------------------
 *   menu_get_param(0) -> DJ_P    舵机 P（除以 100 使用）
 *   menu_get_param(1) -> EN_I    速度环 I（除以 1000 使用）
 *   menu_get_param(2) -> DJ_D    舵机 D（除以 100 使用）
 *   menu_get_param(3) -> V       基础速度（除以 SPEED_SCALE=16 使用）
 *   menu_get_param(4) -> EN_P    速度环 P（除以 100 使用）
 *   menu_get_param(5) -> K       差速系数（除以 1000 使用）
 *   menu_get_param(6) -> C1      一级弯道减速系数（除以 1000）
 *   menu_get_param(7) -> C2      二级弯道减速系数（除以 1000）
 *   menu_get_param(8) -> LF      前瞻窗口远界行号（小 = 看得远）
 *   menu_get_param(9) -> LN      前瞻窗口近界行号（大 = 看得近）
 *   ⚠ 这个重排来自 menu.c 里的 switch，改菜单数组顺序时必须同步改，否则参数全错位。
 *****************************************************************************************
 */

#include "control.h"
#include "menu.h"
#include "image.h"
#include "wifi.h"
#include "zf_driver_pwm.h"

/* ======================= 一、硬件引脚与常量 ======================= */

// 电机：C/B 一组，A/D 一组（两路 H 桥，各驱动一侧电机）
#define MIT_A (ATOM1_CH1_P33_9)
#define MIT_B (ATOM1_CH2_P33_11)
#define MIT_C (ATOM1_CH5_P32_4)
#define MIT_D (ATOM2_CH4_P33_12)
#define DUOJI (ATOM3_CH1_P33_5)

// 舵机限幅：机械极限约 ±13.5°（注释「75 打满了差不多」）
// duty 单位 1/10000、50 Hz 下 1 duty = 2 µs，72 对应约 144 µs 的脉宽偏移
#define UP_LIMIT (72) // 75 打满了差不多
#define DOWN_LIMIT (-72)
#define DUOJI_MID (800) // 舵机中位对应的 duty（1.5 ms）

// 左右编码器：A 相接脉冲计数，B 相（DIR）判方向
#define ENC_L_TIM (TIM2_ENCODER) // left 左轮
#define ENC_L_A_PIN (TIM2_ENCODER_CH1_P33_7)
#define ENC_L_DIR_PIN (TIM2_ENCODER_CH2_P33_6)
#define ENC_R_TIM (TIM6_ENCODER) // right 右轮
#define ENC_R_A_PIN (TIM6_ENCODER_CH1_P20_3)
#define ENC_R_DIR_PIN (TIM6_ENCODER_CH2_P20_0)

// 速度换算：脉冲 -> 实际速度（菜单里的 V 是"虚的"，除以它才有物理意义）
#define SPEED_SCALE (16.0f)

// 占空比限幅：上限防疯转，下限防"给了但电机不动"（死区）
#define DUTY_MAX_RUN (3000) // 30%（PWM 满量程 10000）
#define DUTY_MIN_RUN (100)  // 1%

// 斑马线：认出后还要再跑多少厘米才刹（补偿摄像头前瞻）
// 1 cm ≈ 124 计数（由 1 计数 = 8.04e-5 m 反推）
#define ZEBRA_EXTRA_CM (55)

// 弯道判定阈值：看舵机输出 out 的绝对值（out 满量程就是 UP_LIMIT）
#define CURVE_OUT_1 (10) // 超过这个值算"在弯里"
#define CURVE_OUT_2 (55) // 更急的弯
// 两级减速系数已改由菜单 C1/C2 传入，见 CtrlMain 里的 slow_1 / slow_2

// 停车制动三段：先短路，再反向，最后滑行
#define STOP_BRAKE_TICKS (500)     // 制动总拍数（500*5ms = 2.5 s）
#define BRAKE_REVERSE_EN (1)       // 1 = 启用反向制动
#define BRAKE_SETTLE_TICKS (10)    // 先短路 10 拍（50 ms）让电流缓一下
#define BRAKE_REVERSE_TICKS (60)   // 反向通电 60 拍（300 ms）
#define BRAKE_REVERSE_DUTY (2500)  // 反向占空比 25%（先小后大，避免电流冲击）

// 目标速度斜坡：每拍最多变化多少计数（1.5 计数/5ms ≈ 4.8 m/s²）
#define TARGET_SLEW (1.5f)

/* ======================= 二、全局状态 ======================= */

volatile uint8 g_lost = 1;      // 丢线标志：上电默认"丢线"，安全起步
volatile uint8 g_frame_new = 0; // 有新的一帧开始处理
volatile uint8 g_image_ready = 0; // 一帧图像处理完成
volatile int16 out;             // 舵机输出（跨中断共享，ImageMain 写、CtrlMain 读）
extern uint8_t mid_line[CAMERA_H]; // 赛道中线数组（image.c 里定义，image.h 没声明）
extern volatile uint8 g_img_mode;  // 1 = 正在采图，别抢串口

/* ======================= 三、PID 结构体 ======================= */

// 增量式 PID：只需要保存最近三次偏差和当前输出
typedef struct
{
    float Target;  // 目标值
    float Current; // 当前值
    float Out;     // 输出（累加量）
    float Bias_0;  // 本次偏差
    float Bias_1;  // 上次偏差
    float Bias_2;  // 上上次偏差
    float KP;
    float KI;
    float KD;
} pid_parameter;

pid_parameter bh_pid_left = {0};  // 左轮
pid_parameter bh_pid_right = {0}; // 右轮

/* ======================= 四、初始化 ======================= */

// 注意：这里只配硬件，不产生动作。真正的启动由 menu_run_flag 控制。
void control_init(void)
{
    // 电机 PWM：20 kHz（避开人耳、电流纹波小），初始占空比 0
    pwm_init(MIT_A, 20000, 0);
    pwm_init(MIT_B, 20000, 0);
    pwm_init(MIT_C, 20000, 0);
    pwm_init(MIT_D, 20000, 0);

    // 舵机：50 Hz（周期 20 ms），初始给中位
    pwm_init(DUOJI, 50, DUOJI_MID);

    // 编码器：A 相计数 + B 相判向
    encoder_dir_init(ENC_L_TIM, ENC_L_A_PIN, ENC_L_DIR_PIN);
    encoder_dir_init(ENC_R_TIM, ENC_R_A_PIN, ENC_R_DIR_PIN);
    encoder_clear_count(ENC_L_TIM);
    encoder_clear_count(ENC_R_TIM);

    // 5 ms 控制周期（注意：pit_init 的时间单位是微秒，5000 us = 5 ms）
    pit_init(CCU60_CH0, 5000);
}

/* ======================= 五、视觉循迹（图像帧中断里跑） ======================= */

/**
 * @brief  对摄像头输出的中线数组做"多行平均 + PD"，直接写舵机
 *
 * 设计要点：
 *   1. 用一整个窗口（LF~LN）的平均误差，而不是只看一行 —— 抗噪、抗断线
 *   2. PD 而不是 PID：舵机是位置型执行器，积分项会积累过冲，这里不用
 *   3. 一旦本帧没有任何有效行，直接置 g_lost 并返回 —— 由 CtrlMain 负责停车
 *
 * @note   本函数跑在图像帧中断里，帧周期不等于 5 ms（随曝光变化），
 *         所以内部的 last_err 是"上一帧"，不是"上一拍"。
 */
void ImageMain(void)
{
    static int last_err = 0;   // 上一帧的误差（用于 D 项）
    static uint8 ever_found = 0; // 是否曾经成功找到过线

    g_frame_new = 1;
    g_image_ready = 1;

    int err;
    int err_sum = 0;
    int err_each;
    int cha;      // 误差变化量（PD 的 D 成分）
    int n = 0;    // 有效行计数
    int r;
    int lk_f, lk_n; // 前瞻窗口的上下界（行号）

    // ---- 从菜单读前瞻窗口（可现场调，改参数不用重烧固件）----
    lk_f = (int)menu_get_param(8); // LF：远界，小 = 看得远
    lk_n = (int)menu_get_param(9); // LN：近界，大 = 看得近
    if (lk_f < 1) lk_f = 1;
    if (lk_n > 84) lk_n = 84;
    if (lk_f >= lk_n - 4) // 窗口太窄或写反了，退回默认 30~65
    {
        lk_f = 30;
        lk_n = 65;
    }

    // ---- 多行累加：只用有效行，MISS 行直接跳过 ----
    for (r = lk_f; r <= lk_n; r++)
    {
        if (mid_line[r] != MISS)
        {
            n++;
            err_each = (int)mid_line[r] - 94; // 94 是图像中线（160 宽的一半，略偏）
            err_sum = err_sum + err_each;
        }
    }

    // ---- 一帧里一个有效点都没有：判定丢线，立刻返回 ----
    if (n < 1)
    {
        g_lost = 1;
        return; // 中断结束，其余工作交给 CtrlMain（它会刹车）
    }

    // ---- 第一次成功找到线：解锁 ----
    if (ever_found == 0)
    {
        ever_found = 1;
        g_lost = 0; // 先让车跑起来；之后一旦丢线，g_lost 就不会再回 0
    }

    // ---- PD 计算 ----
    err = err_sum / n;       // 平均误差：>0 说明线在右侧
    cha = err - last_err;    // 误差变化（D 项）
    last_err = err;

    // 舵机输出 = P*误差 + D*误差变化（系数来自菜单，/100 是菜单精度）
    int dj_out = (menu_get_param(0) * err + menu_get_param(2) * cha) / 100;

    // ---- 限幅：不得超过机械行程 ----
    if (dj_out >= UP_LIMIT)
    {
        dj_out = UP_LIMIT;
    }
    if (dj_out < DOWN_LIMIT)
    {
        dj_out = DOWN_LIMIT;
    }

    // 中位 ± 偏移：out > 0 舵机往右偏，out < 0 往左偏
    pwm_set_duty(DUOJI, DUOJI_MID - dj_out);

    out = (int16)dj_out; // 交给 CtrlMain 做差速
}

/* ======================= 六、PID 计算与输出限幅 ======================= */

/**
 * @brief  增量式 PID：只算"这次该加多少"，累加到 Out 上
 *
 * ΔOut = KP*(e0-e1) + KI*e0 + KD*(e0-2*e1+e2)
 *   KP 项：抑制"误差变化"
 *   KI 项：消除稳态误差（每个周期都往上顶一点）
 *   KD 项：抑制"误差加速度"（本工程速度环不用，KD=0）
 *
 * @note   本函数不做限幅！限幅在 transout 里做，避免污染积分状态。
 */
void getvalue(pid_parameter *pid)
{
    pid->Bias_2 = pid->Bias_1;
    pid->Bias_1 = pid->Bias_0;
    pid->Bias_0 = pid->Target - pid->Current;
    pid->Out += pid->KP * (pid->Bias_0 - pid->Bias_1) + pid->KI * (pid->Bias_0) +
                pid->KD * (pid->Bias_0 - 2.0f * pid->Bias_1 + pid->Bias_2);
}

/**
 * @brief  停车时清空 PID 状态（偏差历史 + 输出积分）
 *
 * 为什么必须清：
 *   如果不清，下次起步时 Out 还留着上次的积分量，会一上来就满占空比猛窜。
 */
static void deletevalue(pid_parameter *pid)
{
    pid->Bias_0 = 0;
    pid->Bias_1 = 0;
    pid->Bias_2 = 0;
    pid->Out = 0;
}

/**
 * @brief  把浮点输出转成占空比（uint32），同时做上下限保护
 *
 * 三段处理：
 *   Out > 3000  -> 顶到上限（防疯转）
 *   Out < 0     -> 输出 0（不允许反转，本车单极性驱动）
 *   0 < Out < 100 -> 抬到 100（跨过电机死区，否则"给了信号但轮子不转"）
 *
 * ⚠ 已知问题（记录在案，暂未改）：
 *   这里会把 DUTY_MIN_RUN 写回 pid->Out（地板值污染积分器），
 *   低速时会出现 0 ↔ 100 的来回跳。正确做法是只影响返回值。
 */
static uint32 transout(pid_parameter *pid)
{
    if (pid->Out > (float)DUTY_MAX_RUN)
    {
        pid->Out = (float)DUTY_MAX_RUN;
    }
    else if (pid->Out < 0.0f)
    {
        pid->Out = 0.0f;
        return 0;
    }
    else if (pid->Out < (float)DUTY_MIN_RUN)
    {
        pid->Out = DUTY_MIN_RUN;
        return DUTY_MIN_RUN;
    }

    return (uint32)pid->Out;
}

/* ======================= 七、控制主函数（5 ms 中断） ======================= */

/**
 * @brief  5 ms 周期控制：差速 + 弯道减速 + 目标斜坡 + 双轮速度环 + 停车策略
 *
 * 执行顺序（顺序本身有意义，不要随便调换）：
 *   1. 算差速 -> 2. 弯道减速 -> 3. 目标斜坡 -> 4. 读编码器 --> 5. PI --> 6. 输出
 *   7. 斑马线状态机 / 丢线判定（决定这一拍到底跑不跑）
 *   8. 停车制动状态机
 *   9. 波形输出
 */
void CtrlMain(void)
{
    /* ---------- 1. 差速：用舵机输出 out 当"转向程度" ---------- */
    float diff_k = menu_get_param(5) / 1000.0f; // 菜单 K，比如 200 -> 0.2
    float x = diff_k * out / 100.0f;            // 速度差最多 1.5 倍（out 满量程时）
    // 说明：out 已限幅在 ±72，diff_k=0.2 时 x 最大约 ±0.144，即内外轮差 14% 左右

    /* ---------- 2. 基础速度与弯道减速 ---------- */
    float base_speed = (float)menu_get_param(3) / SPEED_SCALE; // V/16 -> 计数/5ms
    float slow_1 = (float)menu_get_param(6) / 1000.0f;         // C1，一级减速
    float slow_2 = (float)menu_get_param(7) / 1000.0f;         // C2，二级减速

    if (out > CURVE_OUT_1 || out < -CURVE_OUT_1)
    {
        base_speed = base_speed * slow_1; // 入弯减速（一级）
    }
    if (out > CURVE_OUT_2 || out < -CURVE_OUT_2)
    {
        base_speed = base_speed * slow_2; // 急弯再减速（二级，在上一级基础上乘）
    }
    // 注：两级是"连乘"关系，C1=0.85、C2=0.85 时急弯总系数约 0.72

    /* ---------- 3. 读编码器：这一拍的"实际速度" ---------- */
    int16 bh_speed_left = encoder_get_count(ENC_L_TIM);
    int16 bh_speed_right = encoder_get_count(ENC_R_TIM);
    encoder_clear_count(ENC_L_TIM); // 读完立刻清零，5 ms 一次
    encoder_clear_count(ENC_R_TIM);

    // 左轮取负：左编码器计数方向与前进方向相反（接线决定），右轮不用
    // ⚠ 换电机 / 重新插线缆后必须复核这一行，否则速度环变正反馈
    bh_pid_left.Current = -(float)bh_speed_left;
    bh_pid_right.Current = (float)bh_speed_right;

    /* ---------- 4. 目标值：差速 + 斜坡限幅 ---------- */
    static float target_l = 0.0f; // 左轮目标（带斜坡）
    static float target_r = 0.0f; // 右轮目标（带斜坡）
    float want_l = (1.0f + x) * base_speed;
    float want_r = (1.0f - x) * base_speed;

    // 每拍最多变化 TARGET_SLEW，避免"目标阶跃 -> 输出打满 -> 车轮打滑"
    if (want_l > target_l + TARGET_SLEW) { target_l = target_l + TARGET_SLEW; }
    else if (want_l < target_l - TARGET_SLEW) { target_l = target_l - TARGET_SLEW; }
    else { target_l = want_l; }

    if (want_r > target_r + TARGET_SLEW) { target_r = target_r + TARGET_SLEW; }
    else if (want_r < target_r - TARGET_SLEW) { target_r = target_r - TARGET_SLEW; }
    else { target_r = want_r; }

    /* ---------- 5. 速度环参数（从菜单取，现场可调） ---------- */
    bh_pid_left.Target = target_l;
    bh_pid_left.KP = (float)menu_get_param(4) / 100.0f; // EN_P /100
    bh_pid_left.KI = (float)menu_get_param(1) / 1000.0f; // EN_I /1000
    bh_pid_left.KD = 0.0f;                               // 增量式 PI，不用 D

    bh_pid_right.Target = target_r;
    bh_pid_right.KP = bh_pid_left.KP; // 两轮共用同一组参数
    bh_pid_right.KI = bh_pid_left.KI;
    bh_pid_right.KD = 0.0f;

    /* ---------- 6. 起跑后的"保护期"（前 5 秒不算丢线/斑马线） ---------- */
    static uint32 diuxian_dushu = 0;   // 起跑计数（拍）
    static uint8 zebra_stop = 0;       // 斑马线锁车标志
    static uint8 zebra_prev = STATE_NORMAL; // 上一拍的斑马线状态
    static uint8 zebra_seen = 0;       // 看到斑马线的次数
    static uint8 zebra_armed = 0;      // 是否已解锁（先看到正常赛道才算数）
    static uint16_t zebra_wait = 0;    // 是否在"里程等待"阶段
    static uint32 zebra_dist = 0;      // 认出斑马线后累计的里程（计数）

    uint8 ignore_guard;

    if (menu_run_flag == 1) // 运行开关打开，开始计时
    {
        diuxian_dushu = diuxian_dushu + 1;
    }
    else // 停着：计数清零、目标斜坡归零
    {
        diuxian_dushu = 0;
        target_l = 0.0f;
        target_r = 0.0f;
    }

    ignore_guard = (diuxian_dushu < 1000) ? 1 : 0; // 1000 拍 = 5 s
    if (ignore_guard == 1) // 前 5 秒：把丢线/斑马线状态全部清掉，假装一切正常
    {
        g_lost = 0;
        zebra_seen = 0;
        zebra_armed = 0;
        zebra_wait = 0;
        zebra_dist = 0;
        zebra_prev = zebra_state;
    }
    else
    {
        // 先看到过正常赛道，才允许"进入斑马线"被计数（防止一上电就停在斑马线上）
        if (zebra_state == STATE_NORMAL)
        {
            zebra_armed = 1;
        }

        // 只在"正常 -> 进入斑马线"这个跳变沿计数一次
        if (zebra_armed == 1 && zebra_prev == STATE_NORMAL && zebra_state == STATE_ZEBRA_IN)
        {
            zebra_seen = zebra_seen + 1;
            if (zebra_seen >= 1 && zebra_wait == 0)
            {
                zebra_wait = 1; // 开始按里程等待
            }
        }

        // 里程等待：按编码器累计"走过多少"，而不是"过了多少毫秒"
        if (zebra_wait > 0)
        {
            float spd_l = (bh_pid_left.Current < 0) ? -bh_pid_left.Current : bh_pid_left.Current;
            float spd_r = (bh_pid_right.Current < 0) ? -bh_pid_right.Current : bh_pid_right.Current;
            zebra_dist = zebra_dist + (uint32)((spd_l + spd_r) * 0.5f); // 两轮平均 = 车心速度

            if (zebra_dist >= (uint32)(ZEBRA_EXTRA_CM * 124U)) // 1 cm ≈ 124 计数
            {
                zebra_stop = 1; // 走到位置：锁车，下一拍进入制动
                zebra_wait = 0;
                zebra_dist = 0;
            }
        }

        zebra_prev = zebra_state;

        if (zebra_state == STATE_ZEBRA_IN)
        {
            g_lost = 0; // 斑马线上不判丢线（那几行本来就识别不到线）
        }
    }

    // 停车时把斑马线状态机全部复位
    if (menu_run_flag == 0)
    {
        zebra_stop = 0;
        zebra_seen = 0;
        zebra_armed = 0;
        zebra_wait = 0;
        zebra_dist = 0;
    }

    /* ---------- 7. 跑 or 停：三个条件同时满足才输出 ---------- */
    // 条件：运行开关开 + 已过 200 拍(1s) + 不丢线 + 没到斑马线停车点
    if (menu_run_flag == 1 && diuxian_dushu >= 200 && (ignore_guard == 1 || g_lost == 0) &&
        (ignore_guard == 1 || zebra_stop == 0))
    {
        getvalue(&bh_pid_left);
        getvalue(&bh_pid_right);
        dianjizhuandong(transout(&bh_pid_left), transout(&bh_pid_right));
    }
    else
    {
        /* ---------- 8. 停车策略：三段制动 ---------- */
        static uint16 stop_brake_cnt = 0; // 制动计时（拍）

        if (menu_run_flag == 1 && (zebra_stop == 1 || g_lost == 1))
        {
            if (stop_brake_cnt < 60000) stop_brake_cnt++; // 防溢出

            if (stop_brake_cnt <= STOP_BRAKE_TICKS)
            {
                if (BRAKE_REVERSE_EN && stop_brake_cnt > BRAKE_SETTLE_TICKS &&
                    stop_brake_cnt <= (BRAKE_SETTLE_TICKS + BRAKE_REVERSE_TICKS))
                {
                    // 第二段：反向通电（电流反向灌入，减速力矩最大）
                    pwm_set_duty(MIT_C, 0);
                    pwm_set_duty(MIT_B, BRAKE_REVERSE_DUTY);
                    pwm_set_duty(MIT_A, 0);
                    pwm_set_duty(MIT_D, BRAKE_REVERSE_DUTY);
                }
                else
                {
                    // 第一段：短路制动（电机两端短接，反电动势消耗动能）
                    pwm_set_duty(MIT_C, PWM_DUTY_MAX);
                    pwm_set_duty(MIT_B, PWM_DUTY_MAX);
                    pwm_set_duty(MIT_A, PWM_DUTY_MAX);
                    pwm_set_duty(MIT_D, PWM_DUTY_MAX);
                }
            }
            else
            {
                dianjizhuandong(0, 0); // 第三段：滑行，避免电机长时间堵转发热
            }
        }
        else
        {
            stop_brake_cnt = 0;
            dianjizhuandong(0, 0);
        }

        // 只要不在跑，就必须清 PID，否则下次起步带着旧积分
        deletevalue(&bh_pid_left);
        deletevalue(&bh_pid_right);
    }

    /* ---------- 9. 波形输出（给上位机看） ---------- */
    {
        float wave[4];
        wave[0] = bh_pid_left.Target;    // 目标速度
        wave[1] = bh_pid_left.Current;   // 实际速度（外轮）
        wave[2] = bh_pid_left.Out;       // PI 输出
        wave[3] = (float)out;            // 舵机输出（转向程度）

        if (g_img_mode == 0) // 采图时不发，避免抢串口带宽
        {
            SendDataToScope(WIFI_UART, wave, 4);
        }
    }
}

/* ======================= 八、电机输出 ======================= */

/**
 * @brief  单极性驱动：给占空比就正转，另一端给 0
 *
 * C/B 驱动一侧轮，A/D 驱动另一侧；本工程不要求倒车，所以没有负向输出。
 * 若将来需要倒车，必须改成双极性（两路 PWM 反向）。
 */
void dianjizhuandong(uint32 left, uint32 right)
{
    pwm_set_duty(MIT_C, left);
    pwm_set_duty(MIT_B, 0);
    pwm_set_duty(MIT_A, right);
    pwm_set_duty(MIT_D, 0);
}
