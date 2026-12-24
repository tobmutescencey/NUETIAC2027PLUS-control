#include "odom.h"
#include "Emm_V5.h"
#include "stm32f4xx_hal.h"

static const uint8_t WHEEL_ADDR[4] = {2, 1, 3, 4};
static const int8_t WHEEL_SIGN[4]  = {1, -1, 1, -1};

/* Emm 固件实时位置单位：65536 = 1 圈（带符号，多圈累计）。
 * 轮子每转 1 圈走 5.08mm/s per rpm × 60 = 304.8mm。 */
#define MM_PER_CPOS_RAW (304.8f / 65536.0f) /* 计数→mm，未含标定增益 */

#define ODOM_GAIN_Y 1.070f
#define ODOM_GAIN_X (ODOM_GAIN_Y * 1.072f)

static int32_t pos[4];                      /* 最新读到的 CPOS */
static int32_t snap[4];                     /* 上次结算时的 CPOS */
static uint8_t seen[4];                     /* 读到过 */
static uint8_t fresh[4];                    /* 自上次结算有新帧 */
static uint8_t have_base;                   /* 四轮基线已建立 */
static uint8_t have_pend;                   /* 有一份没被取走的增量 */
static OdomDelta pend;
static uint32_t last_good_ms;               /* 上次成功结算的 HAL tick */
static uint8_t ever_good;

static int addr_to_idx(uint8_t addr) {
    for (int i = 0; i < 4; ++i) {
        if (WHEEL_ADDR[i] == addr)
            return i;
    }
    return -1;
}

/* CAN RX 中断里调（can.c 的钩子）。只认 0x36 回帧：
 * EXT ID = (addr << 8) | 包序号(0)；data = [0x36][符号 00/01][4 字节大端][0x6B] */
void can_OnRxFrame(uint32_t ext_id, const volatile uint8_t* data, uint8_t dlc) {
    if ((ext_id & 0xFFu) != 0u || dlc < 7u)
        return;
    if (data[0] != 0x36u || data[dlc - 1u] != 0x6Bu)
        return;
    const int idx = addr_to_idx((uint8_t)(ext_id >> 8));
    if (idx < 0)
        return;

    const uint32_t mag = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16)
                       | ((uint32_t)data[4] << 8) | (uint32_t)data[5];
    int32_t v = (data[1] == 0x01u) ? -(int32_t)mag : (int32_t)mag;
    if (WHEEL_SIGN[idx] < 0)
        v = -v;

    pos[idx]   = v;
    seen[idx]  = 1;
    fresh[idx] = 1;
}

static void odom_reset(void);

void odom_init(void) { odom_reset(); }

static void odom_reset(void) {
    for (int i = 0; i < 4; ++i) {
        pos[i]   = 0;
        snap[i]  = 0;
        seen[i]  = 0;
        fresh[i] = 0;
    }
    have_base    = 0;
    have_pend    = 0;
    pend.dx_mm   = 0.0f;
    pend.dy_mm   = 0.0f;
    ever_good    = 0;
    last_good_ms = 0;
}

void odom_tick(void) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (!have_base) {
        uint8_t all = 1;
        for (int i = 0; i < 4; ++i)
            all &= seen[i];
        if (all) {
            for (int i = 0; i < 4; ++i) {
                snap[i]  = pos[i];
                fresh[i] = 0;
            }
            have_base    = 1;
            ever_good    = 1;
            last_good_ms = HAL_GetTick();
        }
    } else {
        uint8_t all = 1;
        for (int i = 0; i < 4; ++i)
            all &= fresh[i];
        if (all) {
            int32_t d[4];
            for (int i = 0; i < 4; ++i) {
                d[i]     = (int32_t)((uint32_t)pos[i] - (uint32_t)snap[i]);
                snap[i]  = pos[i];
                fresh[i] = 0;
            }
            const float dx =
                (float)(d[0] - d[1] - d[2] + d[3]) * 0.25f * MM_PER_CPOS_RAW * ODOM_GAIN_X;
            const float dy =
                (float)(d[0] + d[1] + d[2] + d[3]) * 0.25f * MM_PER_CPOS_RAW * ODOM_GAIN_Y;
            pend.dx_mm += dx;
            pend.dy_mm += dy;
            have_pend    = 1;
            ever_good    = 1;
            last_good_ms = HAL_GetTick();
        }
    }
    __set_PRIMASK(pm);

    for (int i = 0; i < 4; ++i) {
        Emm_V5_Read_Sys_Params(WHEEL_ADDR[i], S_CPOS);
    }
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

uint8_t odom_ready(void) { return have_base; }

uint32_t odom_age_ms(void) {
    if (!ever_good)
        return 0xFFFFFFFFu;
    return (uint32_t)(HAL_GetTick() - last_good_ms);
}
