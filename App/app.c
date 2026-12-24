/*
 * 车体控制流程（现在只有轮，没有雷达，按键也不分长短）：
 *   上电 → IMU 置零一次（yaw 原点，pose 清零；之后不再重置）→ 等启动键 → route_run(路线表)
 *   → 回等待按键再跑（位姿连续累积，相对开机原点）；待机 LED 闪灯周期 = 上一圈结果。
 * 路线表按 RouteStep 给（直行/侧移/斜走/弧线/原地转，可逐段给 rpm/ramp_ms）。
 * 机械臂 / 云台 / 视觉 / 雷达 / Pi 握手 / 规划接口 都还没进来，等后面重构。
 */
#include "LED.h"
#include "Serial.h"
#include "app_irq.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "imu.h"
#include "motion.h"
#include "odom.h"
#include "route.h"
#include "switch_io.h"
#include "wit_c_sdk.h"

/* 等启动键按下（PC9：1 = 松开，0 = 按下）。按下即走，不分长短按。
 * blink_ms = 待机闪灯周期：50ms 上一圈成功，100ms 有一步报错（一眼分得清）；20ms 消抖。 */
static void wait_start_press(uint16_t blink_ms) {
    for (;;) {
        while (switch_pressed() == 1) {
            LED_Toggle2();
            delay_ms1(blink_ms);
        }
        delay_ms1(20); // 消抖
        if (switch_pressed() == 0) {
            return;
        }
    }
}

/* 等两帧新数据（100Hz 约 20ms），超时 300ms 兜底；然后把 motion 位姿清零，
 * yaw 从置零后的下一帧重新起算。 */
static void imu_wait_zeroed(void) {
    const uint32_t t0 = HAL_GetTick();
    for (int n = 0; n < 2; ++n) {
        const uint32_t c = imu_angle_count;
        while (imu_angle_count == c && HAL_GetTick() - t0 < 300u) {
            delay_ms1(1);
        }
    }
    delay_ms1(20); // 置零那一瞬间可能还有一帧旧数据在路上
    motion_reset_pose();
}

void app_run(void) {
    /*
            中断归属（app_irq.c）：
                    1.TIM4 50ms → motion_tick，航向闭环常驻
                    2.USART2 RX → 逐字节喂 WIT SDK（IMU）
                    3.USART1 RX → 逐字节喂 Serial 帧状态机（树莓派）
                    4.EXTI0(PA0) → 向树莓派发 0x72
    */
    delay_init(168);
    can_bus_init();      // CAN1：过滤器 + 启动 + RX0 中断（时钟/速率由 CubeMX 配）
    odom_init();         // 四轮编码器里程计（S_CPOS 回帧在 CAN RX 中断里分派）
    LED_Init();          // LED 指示灯
    Serial_Init();       // USART1 115200：树莓派链路
    Switch_Init();       // 启动键 PC9
    imu_init();          // USART2：WIT 探测/解锁/100Hz
    {
        MotionCfg mcfg = MOTION_DEFAULT_CFG;
        motion_init(&mcfg);
    }
    app_irq_init();      // TIM4 50ms 常驻中断（motion_tick）

    WHT101_ANGLEZCali(); // 101 z 轴置零
    imu_wait_zeroed();   // 等新帧后 motion_reset_pose()：pose 以这里为 (0,0,0)，之后连续累加

    /* 跑完回等待按键：每圈重新执行路线，位姿不清零（一直相对开机原点）。
     * 待机闪灯 = 上一圈结果：50ms（快）= 成功，100ms（慢）= 有一步报错 */
    uint16_t blink_ms = 50;
    for (;;) {
        /* 按一下启动键就走 */
        wait_start_press(blink_ms);

        static const RouteStep demo[] = {
            {0.0f,  500.0f, 0.0f, 0.0f, 0.0f, 0, 0, "前进300"},
            {0.0f, -500.0f, 0.0f, 0.0f, 0.0f, 0, 0, "后退300"},
        };
        static const RouteSegment demo_seg = {demo, (int)(sizeof(demo) / sizeof(demo[0]))};
        const RouteResult rr               = route_run(&demo_seg);

        blink_ms =
            (rr.status != MOTION_OK) ? 100 : 50; // 失败待机 100ms 翻转(慢闪)，成功 50ms 翻转(快闪)
    }
}
