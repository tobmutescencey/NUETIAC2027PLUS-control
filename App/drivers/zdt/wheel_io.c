#include "wheel_io.h"
#include "Emm_V5.h"
#include "chassis_config.h"

/* 查询与下发使用相同的轮序，统一换算为前进方向为正。 */
const uint8_t WHEEL_ADDR[4] = WHEEL_ADDR_LIST;
static const int8_t WHEEL_SIGN[4]  = WHEEL_SIGN_LIST;

static int32_t pos[4];
static uint32_t rx_ms[4];
static uint8_t fresh[4];

void wheel_set_rpm(unsigned index, int rpm, uint8_t acceleration) {
    const int signed_rpm = rpm * WHEEL_SIGN[index];
    const uint16_t magnitude = (uint16_t)(signed_rpm < 0 ? -signed_rpm : signed_rpm);
    Emm_V5_Vel_Control(WHEEL_ADDR[index], signed_rpm < 0, magnitude, acceleration, false);
}

void wheel_request_positions(void) {
    for (int i = 0; i < 4; ++i)
        Emm_V5_Read_Sys_Params(WHEEL_ADDR[i], S_CPOS);
}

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

/* odom_init 在关中断期间清空接收标记。 */
void wheel_clear_samples(void) {
    for (int i = 0; i < 4; ++i)
        fresh[i] = 0;
}

uint8_t wheel_take_samples(int32_t sample[4], uint32_t stamp[4], uint32_t* now) {
    uint8_t complete = 1;
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    *now = HAL_GetTick();
    for (int i = 0; i < 4; ++i) {
        sample[i] = pos[i];
        stamp[i] = rx_ms[i];
        complete &= fresh[i];
        fresh[i] = 0;
    }
    __set_PRIMASK(pm);
    return complete;
}
