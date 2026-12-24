#include "Emm_V5.h"
#include "delay.h"

/* 四轮底盘的驱动层（升降/平推两轴先拿掉，等机械臂重构时再写） */
int a = 230;

void car_move(int v_x, int v_y, int w) {
    int speed[5];
    int dt = 1;

    speed[1] = +v_x + v_y - w;
    speed[2] = -v_x + v_y + w;
    speed[3] = -v_x + v_y - w;
    speed[4] = +v_x + v_y + w;
    if (speed[1] >= 0) {
        Emm_V5_Vel_Control(2, 0, speed[1], a, false); // 正向
    } else {
        Emm_V5_Vel_Control(2, 1, -speed[1], a, false);
    }
    delay_ms(dt);
    if (speed[2] >= 0) {
        Emm_V5_Vel_Control(1, 1, speed[2], a, false); // 正向
    } else {
        Emm_V5_Vel_Control(1, 0, -speed[2], a, false);
    }
    delay_ms(dt);
    if (speed[3] >= 0) {
        Emm_V5_Vel_Control(3, 0, speed[3], a, false); // 正向
    } else {
        Emm_V5_Vel_Control(3, 1, -speed[3], a, false);
    }
    delay_ms(dt);
    if (speed[4] >= 0) {
        Emm_V5_Vel_Control(4, 1, speed[4], a, false); // 正向
    } else {
        Emm_V5_Vel_Control(4, 0, -speed[4], a, false);
    }
    delay_ms(dt);
}

/* 改变PID_move的速度大小，输入为加速度的大小 */
void set_accel(int a_in) { a = a_in; }
