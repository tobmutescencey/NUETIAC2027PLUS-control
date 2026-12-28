#include "app_irq.h"
#include "stm32f4xx_hal.h"
#include "can_zdt.h"
#include "imu.h"
#include "motion.h"
#include "odom.h"
#if ENABLE_TELEOP
#include "nailong_move.h"
#include <math.h>

// SWD 单字写入。bit31 自动运动，30:28 心跳，27:26 类型，坐标/距离单位 mm。
// 00 定距：23:12 方向(0.1°)，11:0 距离。01 圆弧：24:12 有符号扫角(0.1°)，11:0 半径。
// 10 航点：25:13 世界 X，12:0 世界 Y，均为有符号整数。
// 11 原地转向：12:0 有符号相对角度(0.1°)，正左负右，25:13 保留为零。
// 手动模式：低 10 位 X、随后 10 位 Y、再 8 位转向，均为有符号 RPM。
volatile uint32_t teleop_command;
// 一次 SWD 连读状态、样本总数和最近 8 拍，覆盖网页两次轮询之间的控制周期。
volatile struct {
    uint32_t status, count, samples[8];
    Pose pose;
} teleop_trace;

#define TELEOP_IDLE 15U
static volatile uint32_t move_request;
static volatile unsigned move_state = TELEOP_IDLE;

static int signed13(uint32_t value) {
    return (int)(value & 0xfff) - (int)(value & 0x1000);
}

static MotionStatus start_move(uint32_t request) {
    const unsigned mm = request & 0xfff;
    MoveCmd move = {.profile = PROFILE_AUTO};
    switch (request >> 26) {
    case 0: {
        const unsigned angle = request >> 12;
        if (angle >= 3600 || mm < 10 || mm > 3000)
            return MOTION_ERR_RANGE;
        const float rad = angle * (3.14159265f / 1800.0f);
        // 车头为 0°，顺时针为正。正交方向保留精确零分量。
        move.dx_mm = angle % 1800 == 0 ? 0 : mm * sinf(rad);
        move.dy_mm = angle % 1800 == 900 ? 0 : mm * cosf(rad);
        // 避免浮点尾差使恰好 150 mm 的位移越过精密档阈值。
        if (hypotf(move.dx_mm, move.dy_mm) > mm) {
            move.dx_mm = nextafterf(move.dx_mm, 0);
            move.dy_mm = nextafterf(move.dy_mm, 0);
        }
        break;
    }
    case 1: {
        const int sweep = signed13(request >> 12);
        if ((request & (1U << 25)) || mm < 50 || mm > 1000 || sweep < -3600 || sweep > 3600
            || (sweep > -10 && sweep < 10))
            return MOTION_ERR_RANGE;
        move.arc_r_mm = mm;
        move.arc_deg = sweep / 10.0f;
        break;
    }
    case 2: {
        const int x = signed13(request >> 13), y = signed13(request);
        const Pose pose = motion_pose();
        if (x < -4000 || x > 4000 || y < -4000 || y > 4000
            || hypotf(x - pose.x_mm, y - pose.y_mm) > 3000)
            return MOTION_ERR_RANGE;
        move.mode = MOVE_TO_XY;
        move.target = (Pose){.x_mm = x, .y_mm = y};
        break;
    }
    case 3: {
        const int angle = signed13(request);
        if ((request & 0x03ffe000U) || angle < -3600 || angle > 3600
            || (angle > -10 && angle < 10))
            return MOTION_ERR_RANGE;
        move.dyaw_deg = angle / 10.0f;
        break;
    }
    default: return MOTION_ERR_RANGE;
    }
    motion_lock_current_yaw();
    return motion_exec(&move);
}

// 规划在主循环执行。中断只在请求仍有效时才运行该段控制。
void teleop_poll(void) {
    const uint32_t request = move_request;
    if (!request)
        return;
    const MotionStatus result = start_move(request);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (move_request == request) {
        move_request = 0;
        if (result != MOTION_OK)
            move_state = result;
    } else {
        motion_abort();
    }
    __set_PRIMASK(mask);
}

static int decode_axis(uint32_t word) {
    const int value = word & 0x3ff;
    return value >= 512 ? value - 1024 : value;
}

void teleop_tick(void) {
    static uint32_t previous;
    static unsigned remaining;
    static uint8_t heartbeat, armed;
    static MotionProfile profile;
    const uint32_t cmd = teleop_command;
    const uint32_t payload = cmd & 0x0fffffff;
    const int x = decode_axis(payload);
    const int y = decode_axis(payload >> 10);
    const int w = (int8_t)(payload >> 20);
    static uint32_t active;
    float wheels[4], yaw;
    const int ready = !can_fault() && odom_wheel_rpm(wheels) && imu_read_yaw(&yaw, IMU_MAX_AGE_MS);
    if (cmd != previous) {
        previous = cmd;
        remaining = 200U / TICK_MS;
    }
    if (!ready)
        remaining = 0;
    if (remaining && (cmd >> 31) && payload
        && (armed || (move_state != TELEOP_IDLE && active == payload))) {
        if (armed) {
            armed = 0;
            teleop_trace.count = 0;
            profile = PROFILE_DEFAULT;
            move_state = MOTION_RUNNING;
            active = payload;
            move_request = payload;
        }
        motion_tick();
        if (!move_request && move_state == MOTION_RUNNING) {
            const MoveResult result = motion_result();
            profile = result.profile;
            const uint32_t index = teleop_trace.count;
            teleop_trace.samples[index % 8] = motion_speed_sample();
            teleop_trace.count = index + 1;
            if (!motion_is_busy())
                move_state = result.status;
        }
    } else {
        move_request = 0;
        move_state = TELEOP_IDLE;
        armed = remaining && !(cmd >> 31) && !payload && !motion_recovering();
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
    teleop_trace.pose = motion_pose();
    teleop_trace.status = 0x4e520000U | ((uint32_t)profile << 13) | (move_state << 9)
                          | (ready << 8) | ++heartbeat;
}
#endif
