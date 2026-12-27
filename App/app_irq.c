/* Cube 侧 stm32f4xx_it.c 只负责清标志 → HAL 回调，业务在这里。
 * 中断归属：
 *   TIM4 20ms  → odom_tick() 轮询编码器 → motion_tick() 控制节拍（app_irq_init 启动）
 *   EXTI0 PA0  → 按键，向树莓派发 0x72 让它重启视觉（旧 exti.c 的行为）
 */
#include "app_irq.h"
#include "control_config.h"
#include "tim.h"
#include "motion.h"
#include "can_zdt.h"
#include "odom.h"
#include "Serial.h"

#if ENABLE_TELEOP
#include "nailong_move.h"
#include <math.h>

// SWD 单字写入。bit31 定距标志，30:28 心跳，27:24 保留，23:12 角度(0.1°)，11:0 距离(mm)。
// 手动模式：低 10 位 X、随后 10 位 Y、再 8 位转向，均为有符号 RPM。
volatile uint32_t teleop_command;
// 一次 SWD 连读状态、样本总数和最近 8 拍，覆盖网页两次轮询之间的控制周期。
volatile struct {
    uint32_t status, count, samples[8];
} teleop_trace;

#define TELEOP_IDLE 15U
static volatile uint32_t distance_request;
static volatile unsigned distance_state = TELEOP_IDLE;

// 规划在主循环执行。中断只在请求仍有效时才运行该段控制。
void teleop_poll(void) {
    const uint32_t request = distance_request;
    if (!request)
        return;
    const unsigned mm = request & 0xfff;
    const unsigned angle = (request >> 12) & 0xfff;
    const float rad = angle * (3.14159265f / 1800.0f);
    // 车头为 0°，顺时针为正。正交方向保留精确零分量。

    MoveCmd move = {
        .dx_mm = angle % 1800 == 0 ? 0 : mm * sinf(rad),
        .dy_mm = angle % 1800 == 900 ? 0 : mm * cosf(rad),
        .profile = PROFILE_AUTO,
    };
    // 三角分解的浮点尾差可能使恰好 150 mm 的位移越过精密档阈值。
    if (hypotf(move.dx_mm, move.dy_mm) > mm) {
        move.dx_mm = nextafterf(move.dx_mm, 0);
        move.dy_mm = nextafterf(move.dy_mm, 0);
    }
    motion_reset_pose();
    const MotionStatus result = motion_exec(&move);
    __disable_irq();
    if (distance_request == request) {
        distance_request = 0;
        if (result != MOTION_OK)
            distance_state = result;
    } else {
        motion_abort();
    }
    __enable_irq();
}

static int decode_axis(uint32_t word) {
    const int value = word & 0x3ff;
    return value >= 512 ? value - 1024 : value;
}

static void teleop_tick(void) {
    static uint32_t previous;
    static unsigned remaining;
    static uint8_t heartbeat, armed;
    static MotionProfile profile;
    const uint32_t cmd = teleop_command;
    const uint32_t payload = cmd & 0x0fffffff;
    const int x = decode_axis(payload);
    const int y = decode_axis(payload >> 10);
    const int w = (int8_t)(payload >> 20);
    const unsigned mm = payload & 0xfff;
    const unsigned angle = (payload >> 12) & 0xfff;
    const int distance = (cmd >> 31) && !(payload >> 24) && angle < 3600
                         && mm >= 10 && mm <= 3000;
    float wheels[4];
    const int ready = !can_fault() && odom_wheel_rpm(wheels);
    if (cmd != previous) {
        previous = cmd;
        remaining = 200U / TICK_MS;
    }
    if (!ready)
        remaining = 0;
    if (remaining && distance && (armed || distance_state != TELEOP_IDLE)) {
        if (armed) {
            armed = 0;
            teleop_trace.count = 0;
            profile = PROFILE_DEFAULT;
            distance_state = MOTION_RUNNING;
            distance_request = payload;
        }
        motion_tick();
        if (!distance_request && distance_state == MOTION_RUNNING) {
            const MoveResult result = motion_result();
            profile = result.profile;
            const uint32_t index = teleop_trace.count;
            teleop_trace.samples[index % 8] = motion_speed_sample();
            teleop_trace.count = index + 1;
            if (!motion_is_busy())
                distance_state = result.status;
        }
    } else {
        distance_request = 0;
        distance_state = TELEOP_IDLE;
        armed = remaining && !payload && !motion_recovering();
        if (motion_is_busy()) {
            motion_abort();
        } else if (motion_recovering()) {
            motion_tick();
        } else {
            motion_tick();
            const int limit = DEFAULT_WHEEL_RPM_LIMIT;
            if (remaining && !(cmd >> 31) && x >= -limit && x <= limit && y >= -limit
                && y <= limit && w >= -60 && w <= 60)
                car_move(x, y, w);
            else
                car_move(0, 0, 0);
        }
    }
    if (remaining)
        --remaining;
    teleop_trace.status = 0x4e500000U | ((uint32_t)profile << 13) | (distance_state << 9)
                          | (ready << 8) | ++heartbeat;
}
#endif

volatile uint32_t control_max_cycles, control_overruns;

uint8_t app_irq_init(void) {
    /* TIM4 位于 APB1，当前分频为 4，定时器时钟为 PCLK1 的两倍。 */
    const uint32_t hz    = 2U * HAL_RCC_GetPCLK1Freq() / (htim4.Init.Prescaler + 1U);
    const uint32_t ticks = hz / 1000U * TICK_MS;
    if (hz % 1000U || !ticks || ticks > 65536U)
        return 0;
    __HAL_TIM_SET_AUTORELOAD(&htim4, ticks - 1U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM4_IRQn);
    return HAL_TIM_Base_Start_IT(&htim4) == HAL_OK;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM4) {
        const uint32_t start = DWT->CYCCNT;
        can_control_tick();
        odom_tick();
#if ENABLE_TELEOP
        teleop_tick();
#else
        motion_tick();
#endif
        const uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > control_max_cycles)
            control_max_cycles = elapsed;
        if (elapsed >= (SystemCoreClock / 1000U) * TICK_MS)
            ++control_overruns;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0 && Serial_Ready()) {
        Serial_SendByte(0x72);
    }
}
