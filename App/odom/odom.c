#include "odom.h"
#include "Emm_V5.h"
#include "stm32f4xx_hal.h"

const uint8_t WHEEL_ADDR[4] = {2, 1, 3, 4};
const int8_t WHEEL_SIGN[4]  = {1, -1, 1, -1};

/* Emm 固件实时位置单位：65536 = 1 圈（带符号，多圈累计）。
 * 轮速为 1 rpm 时线速度为 5.08 mm/s，每转一圈行驶 5.08 × 60 = 304.8 mm。 */
#define MM_PER_CPOS_RAW (304.8f / 65536.0f) /* 计数→mm，未含标定增益 */

static int32_t pos[4];                      /* 最新读到的 CPOS */
static int32_t snap[4];                     /* 上次结算时的 CPOS */
static uint32_t rx_ms[4], snap_ms[4];
static uint16_t rpm_limit = 300;
void odom_set_limit(uint16_t rpm) { rpm_limit = rpm; }
static uint8_t fresh[4];                    /* 自上次结算有新帧 */
static uint8_t have_base;                   /* 四轮基线已建立 */
static uint8_t have_pend;                   /* 有一份没被取走的增量 */
static OdomDelta pend;
static uint32_t last_good_ms;               /* 上次成功结算时的 HAL 时钟计数（ms） */
static uint8_t ever_good;
static float wheel_rpm[4];                  /* 每轮实测转速 rpm（前进为正），每次结算刷新 */
static uint8_t wheel_rpm_ok;                /* 本拍有有效轮速 */

static int addr_to_idx(uint8_t addr) {
    for (int i = 0; i < 4; ++i) {
        if (WHEEL_ADDR[i] == addr)
            return i;
    }
    return -1;
}

/* 由 CAN 接收中断调用（can.c 的回调函数），仅处理 0x36 回帧。
 * EXT ID = (addr << 8) | 包序号(0)；data = [0x36][符号 00/01][4 字节大端][0x6B] */
void can_OnRxFrame(uint32_t ext_id, const volatile uint8_t* data, uint8_t dlc) {
    if ((ext_id & 0xFFFF00FFu) != 0u || dlc != 7u || data[1] > 1u)
        return;
    if (data[0] != 0x36u || data[dlc - 1u] != 0x6Bu)
        return;
    const int idx = addr_to_idx((uint8_t)(ext_id >> 8));
    if (idx < 0)
        return;

    const uint32_t mag = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16)
                       | ((uint32_t)data[4] << 8) | (uint32_t)data[5];
    /* 使用无符号模运算，也能处理跨越有符号数边界时的计数回绕。 */
    pos[idx] = (int32_t)(((data[1] != 0) ^ (WHEEL_SIGN[idx] < 0)) ? 0u - mag : mag);
    rx_ms[idx] = HAL_GetTick();
    fresh[idx] = 1;
}

void odom_init(void) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < 4; ++i)
        fresh[i] = 0;
    have_base = have_pend = ever_good = wheel_rpm_ok = 0;
    pend = (OdomDelta){0};
    __set_PRIMASK(pm);
}

/* 四次查询间隔均为 1 ms。丢弃数据不全的采样窗口，保留上次完整采样作为基准，
 * 使下次计算的位置增量覆盖漏采期间的位移。 */
void odom_tick(void) {
    int32_t sample[4];
    uint32_t stamp[4], oldest = 0, newest = UINT32_MAX;
    uint8_t complete = 1;
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    for (int i = 0; i < 4; ++i) {
        sample[i] = pos[i];
        stamp[i] = rx_ms[i];
        complete &= fresh[i];
        fresh[i] = 0;
    }
    __set_PRIMASK(pm);
    wheel_rpm_ok = 0;
    for (int i = 0; i < 4; ++i) {
        const uint32_t age = now - stamp[i];
        if (age > oldest) oldest = age;
        if (age < newest) newest = age;
    }
    if (complete && oldest <= 22U && oldest - newest <= 6U) {
        float d[4];
        uint8_t plausible = 1, single_tick = have_base;
        if (have_base) {
            for (int i = 0; i < 4; ++i) {
                const uint32_t dt = stamp[i] - snap_ms[i];
                d[i] = (float)(int32_t)((uint32_t)sample[i] - (uint32_t)snap[i]);
                if (dt < 18U || dt > 22U)
                    single_tick = 0;
                /* 允许的速度上限为配置值的两倍，另留出编码器量化误差的余量。 */
                const float bound = 2.0f * rpm_limit * dt * (65536.0f / 60000.0f) + 4.0f;
                if (!dt || d[i] > bound || d[i] < -bound)
                    plausible = 0;
                else
                    wheel_rpm[i] = d[i] * (60000.0f / (65536.0f * dt));
            }
            if (plausible) {
                pend.dx_mm += (d[0]-d[1]-d[2]+d[3]) * 0.25f * MM_PER_CPOS_RAW * ODOM_GAIN_X;
                pend.dy_mm += (d[0]+d[1]+d[2]+d[3]) * 0.25f * MM_PER_CPOS_RAW * ODOM_GAIN_Y;
                have_pend = 1;
                wheel_rpm_ok = single_tick;
            }
        }
        if (plausible) {
            for (int i = 0; i < 4; ++i) {
                snap[i] = sample[i];
                snap_ms[i] = stamp[i];
            }
            have_base = ever_good = 1;
            last_good_ms = now;
        }
    }
    for (int i = 0; i < 4; ++i)
        Emm_V5_Read_Sys_Params(WHEEL_ADDR[i], S_CPOS);
}

uint8_t odom_take_delta(OdomDelta* out) {
    if (!have_pend)
        return 0;
    if (out) {
        out->dx_mm = pend.dx_mm;
        out->dy_mm = pend.dy_mm;
    }
    pend.dx_mm = 0.0f;
    pend.dy_mm = 0.0f;
    have_pend  = 0;
    return 1;
}

/* 每轮实测轮速（rpm，前进为正）。1 = out 有效；0 = 本拍无有效轮速。
 * 读它的 car_move 在 TIM4 中断里，和写的 odom_tick 同一上下文；
 * 但 motion_abort 会在主循环里调 car_move，所以这里关一下中断防读撕裂。 */
uint8_t odom_wheel_rpm(float out[4]) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint8_t ok = wheel_rpm_ok;
    for (int i = 0; i < 4; ++i)
        out[i] = wheel_rpm[i];
    __set_PRIMASK(pm);
    return ok;
}

uint8_t odom_ready(void) { return have_base; }

uint32_t odom_age_ms(void) {
    if (!ever_good)
        return 0xFFFFFFFFu;
    return (uint32_t)(HAL_GetTick() - last_good_ms);
}
