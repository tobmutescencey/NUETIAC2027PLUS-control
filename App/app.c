#include "LED.h"
#include "Serial.h"
#include "app_irq.h"
#include "board.h"
#include "board_hal.h"
#include "can_zdt.h"
#include "delay.h"
#include "imu.h"
#include "motion.h"
#include "odom.h"
#include "route.h"
#include "switch_io.h"
#include "wit_c_sdk.h"

/* 用调试器查看这些状态，避免在中断中发送串口数据。 */
typedef enum { BOOT_OK, BOOT_CAN, BOOT_IMU, BOOT_ZERO, BOOT_TIMER } BootFault;
volatile BootFault boot_fault;
volatile RouteResult last_route;
volatile MoveResult last_move;

static void startup_failed(BootFault reason) {
    boot_fault = reason;
    for (;;) {
        LED_Toggle0();
        HAL_Delay(200);
    }
}

/* 按下和松开都要稳定 20 ms。每次运行后必须先松开按键才能再次启动，
 * 启动失败或上电时按键已按下也一样。 */
static uint8_t start_event(uint32_t now) {
    static uint8_t raw, armed;
    static uint32_t changed;
    const uint8_t released = switch_pressed();
    if (raw != released) {
        raw     = released;
        changed = now;
    }
    if (now - changed < 20U)
        return 0;
    if (released)
        armed = 1;
    else if (armed) {
        armed = 0;
        return 1;
    }
    return 0;
}

static uint8_t imu_wait_zeroed(void) {
    const uint32_t start  = HAL_GetTick();
    const uint32_t before = imu_angle_count;
    while (imu_angle_count - before < 2U) {
        if (HAL_GetTick() - start >= 300U)
            return 0;
        HAL_Delay(1);
    }
    HAL_Delay(20);
    motion_reset_pose();
    return 1;
}

/* LED3 每组短闪次数等于 MotionStatus。长间隔分组，按键仍逐轮询采样。 */
static void route_led(uint32_t now, MotionStatus status) {
    static MotionStatus previous;
    static uint32_t changed;
    static unsigned edges;
    if (status != previous) {
        if (previous == MOTION_ERR_POSITION && (edges & 1U))
            LED_Toggle0();
        previous = status;
        edges    = 0;
        changed  = now;
    }
    if (status == MOTION_RUNNING)
        return;
    const uint32_t interval = status == MOTION_OK ? 50U : (edges ? 180U : 1400U);
    if (now - changed < interval)
        return;
    /* LED3 闪 8 次时，LED1 同步闪 1 次表示已补偿，2 次表示未补偿。 */
    if (status == MOTION_ERR_POSITION && edges < (last_move.correction_mm > 0 ? 2U : 4U))
        LED_Toggle0();
    LED_Toggle2();
    changed = now;
    if (status != MOTION_OK && ++edges == 2U * (unsigned)status)
        edges = 0;
}

void app_run(void) {
    delay_init(168);
    LED_Init();
    Serial_Init();
    odom_init();
    if (!can_bus_init())
        startup_failed(BOOT_CAN);
    if (!imu_init())
        startup_failed(BOOT_IMU);
    MotionCfg cfg         = MOTION_DEFAULT_CFG;
    cfg.position_retry_mm = 15;
    motion_init(&cfg);
    if (WHT101_ANGLEZCali() != WIT_HAL_OK || !imu_wait_zeroed())
        startup_failed(BOOT_ZERO);
    if (!app_irq_init())
        startup_failed(BOOT_TIMER);

    static const RouteStep demo[] = {
        ROUTE_GOTO(0, 500),       // 到达 (0, 1000)
        ROUTE_FACE(90),           // 原地左转至 90°
        ROUTE_GOTO(300, 500),     // 到达 (500, 1000)
        ROUTE_GOTO_POSE(0, 0, 0), // 返回原点并恢复初始朝向
    };
    static const RouteSegment seg = ROUTE_SEGMENT(demo);
    RouteRunner route             = {0};
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if (route.result.status == MOTION_RUNNING) {
            if (route_poll(&route) != MOTION_RUNNING) {
                last_route = route.result;
                last_move  = route.last_move;
            }
        } else {
            route_led(now, can_fault() ? MOTION_ERR_CAN : last_route.status);
            if (start_event(now)) {
                const MotionStatus st = route_start(&route, &seg);
                route_led(now, st);
                if (st != MOTION_RUNNING) {
                    last_route = (RouteResult){.status = st};
                    last_move  = (MoveResult){.status = st};
                }
            }
        }
        HAL_Delay(1);
    }
}
