# nailong_control

仓库：https://github.com/tobmutescencey/NUETIAC2027PLUS-control
截至2026.12.24 \
当前只有车体运动（直行 / 侧移 / 斜走 / 弧线 / 原地转）
## 构建

```bash
cmake --preset Debug
cmake --build build/Debug
```
工具链 `cmake/gcc-arm-none-eabi.cmake`

## 目录

```
App/
  app.c            流程：上电 → IMU 置零一次 → 等按键 → route_run → 回等待
  app_irq.c        中断归属：TIM4 20ms → odom_tick + motion_tick；EXTI0 → 给 Pi 发 0x72
  motion/          运动层：速度规划、航向 PID、平移/弧线/转向状态机
  route/           路线表
  odom/            四轮编码器里程计（CAN S_CPOS 回帧，vx/vy 增量）
  imu/             WIT SDK + yaw 读取/新鲜度
  can_ZDT/         Emm_V5 驱动、CAN 收发、car_move 四轮混控
  Hardware/        LED、按键
  delay/
  uart_hal.c
  Serial.c
Core/              CubeMX 生成
Drivers/           CubeMX 生成
```

链路：CAN1 500k（4 轮 Emm_V5）；USART2 115200（IMU，100Hz 输出）；USART1 115200（树莓派）；启动键 PC9；LED2 指示。

## 坐标系与符号

- 车体系：`dy` = 前进轴（car_move 的 vy），`dx` = 横移轴（vx）。
- 航向 `yaw_deg` 连续累加、不折回 ±180；`+yaw` = 逆时针（左转），开机第一次置零处为 0。
- 弧线：起点切线沿车头 +y；`arc_deg > 0` 左弯，`< 0` 右弯；车头全程保持本段起始朝向（全向平移画弧）。
- 世界坐标 = 开机原点，跨段连续累计（不再每圈清零）。

## 运动层（App/motion）

TIM4 20ms 一拍（`TICK_MS`），按当前阶段算出四轮速度 `car_move(vx, vy, w)` 并处理收尾/重试/超时。所有轨迹：车体系给位移/角度 → 里程计+IMU 闭环；内部状态全部放在 `motion.c` 的结构体 `m`

### 常量（motion.c 顶部）

| 宏 | 值 | 含义 |
|---|---|---|
| `TICK_MS` | 20U | 控制拍 = TIM4 中断周期，所有速度斜率、计时、超时都按它推 |
| `TURN_MIN_RPM` | 1.0f | 原地转向没到容差时的最小轮速 |
| `IMU_MAX_AGE_MS` | 250U | yaw 帧超过这么久没更新 报 `MOTION_ERR_IMU` |
| `ODOM_STALE_MS` | 300U | 里程计超过这么久没结算 报 `MOTION_ERR_ODOM` |
| `MM_S_PER_RPM` | 5.08f | 1rpm 的轮缘线速 mm/s（轮径约 97mm：π·97/60） |
| `YAW_I_MAX` | 20.0f | 航向 I 项输出限幅 rpm（防 windup） |
| `ODOM_LAG_TICKS` | 1.0f | odom 增量滞后拍数（结算的是上一拍请求的回复），算 `lead_mm` 前推用 |
| `BRAKE_DECEL_MM_S2` | 1250.0f | 刹车最大减速度 mm/s²（≈0.13g，不打滑上限内） |
| `MIN_MOVE_MS` | 100U | 平移段名义时长下限 ms |
| `MIN_TURN_TIMEOUT` | 3000U | 转向段超时基数 ms |
| `TURN_TIMEOUT_PER_DEG` | 40U | 转向每度追加超时 ms（超时 = 3000 + abs(dyaw)×40） |
| `RETRY_MARGIN_MS` | 3000U | 平移段超时预留的重试余量 ms |
| `D2R` | 0.0174532925f | 度to弧度 |

### 公共类型（motion.h）

**`MotionStatus`**（`motion_exec` / `motion_wait` 返回）

| 枚举 | 含义 |
|---|---|
| `MOTION_OK` | 成功到点 |
| `MOTION_ERR_RANGE` | 参数非法：弧线混了 dx/dy/dyaw 或半径≤0；平移+转向混用；rpm=0 或 >wheel_max_rpm |
| `MOTION_ERR_BUSY` | 上一段还没结束就 `motion_exec` |
| `MOTION_ERR_IMU` | IMU yaw 帧超过 `IMU_MAX_AGE_MS` 没更新 |
| `MOTION_ERR_ODOM` | 里程计没基线/过期（>300ms） |
| `MOTION_ERR_TIMEOUT` | 超时 abort，或重试耗尽后航向仍超差 |
| `MOTION_ERR_NOT_INIT` | `motion_init` 没成功（参数不过关） |

**`Pose`**：`x_mm, y_mm`（世界系，开机原点）、`yaw_deg`（连续累加的航向，开机方向 0）。

**`MotionCfg`**（默认值 `MOTION_DEFAULT_CFG`，`motion_init` 拷一份进 `m.cfg`，运行中不改）

| 字段 | 当前默认 | 含义 |
|---|---|---|
| `acc` | 244 | Emm_V5 驱动内部加速度档 1..255（`set_accel` 写驱动） |
| `wheel_max_rpm` | 300 | 轮速/修正量上限；`motion_exec` 校验 rpm 不超过它 |
| `default_rpm` | 300 | `MoveCmd.rpm == 0` 时的平移/弧线巡航轮速 |
| `ramp_ms` | 500 | 加速斜率：`dv = v_cmd×TICK_MS/ramp_ms`，即 0→巡航速度的期望用时；0=不限 |
| `yaw_kp` | 3.3 | 航向 P（rpm/deg） |
| `yaw_ki` | 2.0 | 航向 I（rpm/(deg·s)）；只在 `wrap=1`（平移/settle）积，限幅 `YAW_I_MAX` |
| `yaw_kd` | 4.5 | 航向 D（rpm/(deg/拍)，每拍误差差 × kd） |
| `yaw_max_rpm` | 70 | 平移/settle 阶段航向修正限幅（平移时的 w 上限） |
| `turn_max_rpm` | 60 | 纯转向的默认最大轮速（`MoveCmd.rpm==0` 时） |
| `yaw_tol_deg` | 0.2 | 航向到位容差：转向停轮条件、段尾是否算超差 |
| `dist_tol_mm` | 3.0 | 平移/弧线距离到位容差（提前这么多停），同时从刹车曲线里扣掉 |
| `lat_kp` | 2.0 | 横向修正增益（rpm/mm）：`v_lat = -lat_kp·lat_mm`；0=不纠 |
| `lat_max_rpm` | 60 | 横向修正限幅 |
| `yaw_sign` | +1 | `+w` 让 IMU yaw 增大填 +1，相反填 -1（校验只允许 ±1） |
| `retry_max` | 2 | 段尾航向超差时原地转纠正的重试次数（应≤3） |
| `settle_ms` | 150 | 平移/弧线到点后原地稳头时长 |

**`MoveCmd`**（`motion_exec` 的入参，一次提交一段）

| 字段 | 含义 |
|---|---|
| `dx_mm, dy_mm` | 车体系位移（dy 前进轴、dx 横移轴）；平移/斜走用 |
| `dyaw_deg` | 相对提交时航向的角度；平移/弧线段必须 0；纯原地转向用；纯转向支持任意角度，方向按符号走（+ 左转） |
| `rpm` | 轮速：平移/弧线 = 巡航 rpm（0=`cfg.default_rpm`）；纯转向 = 最大转向 rpm（0=`cfg.turn_max_rpm`） |
| `timeout_ms` | 整段超时上限；0 = 自动估（平移：名义时长+settle+3000+2000；转向：3000+abs(dyaw)×40） |
| `arc_r_mm` | 弧线半径（>0），`arc_deg != 0` 时生效；此时 dx/dy/dyaw 必须 0 |
| `arc_deg` | 弧线扫过角（+ 左弯，− 右弯）；起始切线沿车头，车头不转；弧长 = r·abs(arc_deg)(rad) |
| `ramp_ms` | 本段加速斜坡 ms（平移/弧线）；0 = 用 `cfg.ramp_ms` |

**`MoveResult`**（`motion_wait`/`motion_result` 返回，每段结束写一次）

| 字段 | 含义 |
|---|---|
| `status` | 最终状态码 |
| `dx_err_mm, dy_err_mm` | 段尾残差 = `tgt_x/y − pose.x/y`（世界系，里程计口径） |
| `dyaw_err_deg` | 段尾航向残差 `wrap180(tgt_yaw − pose.yaw_deg)` |

**对外函数**

| 函数 | 作用 |
|---|---|
| `void motion_init(const MotionCfg* cfg)` | 校验并拷贝配置、`set_accel`、清空位姿/状态、置 `inited=1`；参数不合法（如 default_rpm=0 或 > wheel_max_rpm、yaw_kp≤0、yaw_tol≤0、retry_max>3）直接返回不 init |
| `MotionStatus motion_exec(const MoveCmd* cmd)` | 非阻塞提交一段。做参数校验、算目标 yaw/目标点（弧线算终点）、定超时、`pid_reset`、`s_busy=1`。返回 OK 表示已开始；用 `motion_wait`/`motion_result` 取结果 |
| `MoveResult motion_wait(uint32_t timeout_ms)` | 阻塞等 `s_busy` 清零；非 0 超时则 `motion_abort()` 报 TIMEOUT；返回 `motion_result()` |
| `void motion_abort(void)` | 立即 `car_move(0,0,0)` 并 `finish_abort(MOTION_ERR_TIMEOUT)` |
| `void motion_reset_pose(void)` | 位姿清零 + `raw_valid=0`（下一帧 IMU 当基准）；运动中调用直接忽略（`s_busy` 保护） |
| `void motion_tick(void)` | **只从 TIM4 中断调**。每拍：IMU 采样 → 吃 odom 增量 → switch(phase) → 超时检查 |
| `Pose motion_pose(void)` | 当前位姿（临界区拷贝） |
| `MoveResult motion_result(void)` | 最近一段结果（临界区拷贝） |

### 内部状态 `static struct { ... } m`（motion.c）

| 字段 | 含义 |
|---|---|
| `cfg` | init 时拷入的配置 |
| `inited` | 初始化成功标志（tick/exec 检查） |
| `raw_valid`, `raw_last` | IMU raw yaw 上一帧值 |
| `pose` | 世界系位姿，跨段连续积分 |
| `phase` | `PH_IDLE / PH_MOVE / PH_TURN / PH_SETTLE` |
| `tgt_x, tgt_y, tgt_yaw` | 本段终点/目标航向（世界系；弧线终点用曲率积分算） |
| `ux_b, uy_b` | 目标方向单位向量（车体系）；直线恒定，弧线每拍按 `prog` 转（`(−sinψ, cosψ)`，ψ=κ·prog） |
| `ux_w, uy_w` | 同一方向转世界系（用锁定 `tgt_yaw`），里程计投影/进度累计用 |
| `arc_k` | 弧线曲率 κ = 扫角/弧长（有符号 1/mm），0 = 直线 |
| `tgt_dist_mm` | 本段总长（直线 = abs(dx,dy)，弧线 = 弧长） |
| `prog_mm` | 沿目标方向已走（里程计实测，`consume_odom` 累加） |
| `lat_mm` | 垂直目标方向累计偏移（弧线=垂直切线的径向），`lat_cmd` 反馈用 |
| `v_cmd_rpm` | 本段巡航速度上限 |
| `v_now_rpm` | 当前指令速度（每拍被 dv 限幅后） |
| `move_ms` | 本段已跑 ms（起步慢走段计时） |
| `total_ms` | 整段（含 settle/重试）已跑 ms，用于超时 |
| `settle_left` | PH_SETTLE 剩余 ms |
| `timeout_ms` | 本段超时上限 ms |
| `pid_err / pid_last / pid_out / pid_i` | 航向 PID 状态：本拍误差 / 上拍误差（D 用）/ 本拍输出 rpm / I 累加量 |
| `ramp_ms` | 本段生效的加速斜坡 ms（`MoveCmd.ramp_ms` 优先） |
| `turn_lim` | 本段生效的转向限幅 rpm（`MoveCmd.rpm` 优先） |
| `launch_ms`, `launch_rpm` | 本段起步慢走段时长 / 上限 rpm（提交时按段长和巡航自动算） |
| `retries` | 已重试次数 |
| `res` | 最近结果（`MoveResult`） |

### 内部函数（motion.c）

| 函数 | 作用 |
|---|---|
| `wrap180(a)` | 折到 `[-180,180)`（`while` 减/加 360） |
| `imu_sample()` | 检查 yaw 新鲜度 → `imu_scan` 取 `ang[2]` → 与 `raw_last` 差做 unwrap 累进 `pose.yaw_deg`。返回 0 = 帧超时 |
| `consume_odom()` | 取 `odom_take_delta` 增量，按当前 yaw 转世界系积分进 `pose.x/y`；在 PH_MOVE/PH_SETTLE 时累计 `prog_mm` 和 `lat_mm` |
| `pid_reset(wrap)` | 每段开头重置 PID：`pid_err=初始误差`（wrap 决定折不折）、`pid_last=pid_err`（首拍 D=0）、`pid_out=0`、`pid_i=0` |
| `pid_step(out_limit, wrap)` | 算一拍 PID：`err=tgt_yaw−pose.yaw_deg`（wrap=1 折 ±180，wrap=0 连续误差）→ `de=err−pid_last` → `out=kp·err+kd·de(+pid_i，仅 wrap=1)` → 限幅 `±out_limit` 存 `pid_out` |
| `lat_cmd()` | `v_lat = −lat_kp·lat_mm`，限幅 `±lat_max_rpm` |
| `finish_residual()` | 把 `tgt−pose` 写进 `res.dx_err_mm/dy_err_mm/dyaw_err_deg` |
| `finish_segment()` | 段尾：算残差；`abs(dyaw_err)>yaw_tol` 且 `retries<retry_max` → `retries++`、`pid_reset(0)`、切 PH_TURN 原地转回去重试；否则写 `status`（超差 → TIMEOUT）并 `phase=IDLE, s_busy=0` |
| `finish_abort(st)` | 异常结束：算残差、写 `st`、回 IDLE/`s_busy=0` |

### `motion_tick()` 各阶段

**公共开头**：`!inited` 直接返回；`imu_sample()` 失败且 `s_busy` → 报 `MOTION_ERR_IMU`；`consume_odom()`；`!s_busy` 返回。

**PH_MOVE**（直行/侧移/斜走/弧线）
1. `odom_age_ms() > 300ms` → 停轮 abort `MOTION_ERR_ODOM`。
2. 弧线：`ψ = arc_k·prog`，`ux_b=−sinψ, uy_b=cosψ`，再按 `tgt_yaw` 转世界系。
3. `lead_mm = v_now_rpm·mm_tick·ODOM_LAG_TICKS`（`mm_tick = MM_S_PER_RPM·TICK_MS/1000` = 1rpm 每拍 mm）；`remaining = tgt_dist_mm − prog_mm − lead_mm`。
4. 加速斜率 `dv = v_cmd·TICK_MS/ramp_ms`；减速斜率 `dv_dec = BRAKE_DECEL_MM_S2/MM_S_PER_RPM·TICK_MS/1000`（固定加速度）。
5. 刹车曲线：`v_des = sqrt(2·dv_dec·(remaining−dist_tol)/mm_tick)`，上限 `v_cmd`。
6. 起步慢走：`move_ms < launch_ms` 时用 smoothstep 封顶到 `launch_rpm·u²(3−2u)`；过了就放开给 dv 提到巡航速度。
7. 速度限幅：`step = clamp(v_des − v_now_rpm, −dv_dec, +dv)`，`v_now_rpm += step`，下限 0。
8. `v_lat = lat_cmd()`；`pid_step(yaw_max_rpm, 1)`；
   `car_move((int)(ux_b·v − uy_b·v_lat), (int)(uy_b·v + ux_b·v_lat), (int)(pid_out·yaw_sign))`。
9. `move_ms += TICK_MS`；`remaining <= dist_tol_mm` → 停轮，`settle_ms>0` 进 PH_SETTLE（`pid_reset(1)`），否则 `finish_segment()`。

**PH_TURN**（原地转 / 重试）
- `pid_step(turn_lim, 0)`（连续误差，方向由命令符号定）；
- `w = (int)(pid_out·yaw_sign)`；`abs(pid_err) > yaw_tol` 且 `abs(w) < TURN_MIN_RPM` 则 按误差符号取 `±TURN_MIN_RPM`；
- `car_move(0,0,w)`；`abs(tgt_yaw − pose.yaw_deg) <= yaw_tol` → 停轮 `finish_segment()`。

**PH_SETTLE**（到点稳头，150ms）
- 仍然 `pid_step(yaw_max_rpm, 1)` + `lat_cmd()`，`car_move` 只给横向修正和旋转修正（纵向不再给速度）；
- `settle_left <= TICK_MS` → 停轮 `finish_segment()`，否则 `settle_left -= TICK_MS`。

**收尾**：`s_busy` 还亮着就 `total_ms += TICK_MS`，`total_ms > timeout_ms` → 停轮 `finish_abort(MOTION_ERR_TIMEOUT)`。

### 提交时（`motion_exec`）的行为

1. `inited`/`cmd` 检查；`s_busy` 检查（BUSY）；`imu_sample()` 检查（IMU）。
2. 算 `dist=abs(dx,dy)`、`adyaw=|dyaw|`、`is_arc=arc_deg!=0`、`transl=dist>=0.5 || is_arc`。
3. 合法性：弧线不能混 dx/dy/dyaw 且 `arc_r_mm>0`；`transl && adyaw>0.01` 拒（不支持平移+转向）；空动作（`!transl && adyaw<yaw_tol`）不碰电机直接回报 OK 零残差。
4. `tgt_yaw = pose.yaw + dyaw`；`c,s = cos/sin(pose.yaw)`；平移 `tgt_x/y = pose + R(yaw)·(dx,dy)`；弧线 `tgt = pose + R(yaw)·((cos sweep−1)/κ, sin sweep/κ)`（κ=扫角/弧长）。
5. 平移/弧线分支：rpm 校验（0 或 >wheel_max → RANGE）、odom 就绪检查；初始化 `ux_b/uy_b/ux_w/uy_w`（弧线起步 (0,1)）、`arc_k`、`tgt_dist_mm`（弧长）、`prog/lat/v_now=0`、`v_cmd_rpm`、`ramp_ms`（MoveCmd 覆盖）、自动起步段（慢走距离=10% 段长封顶 50mm，慢走速度=12% 巡航且≥1rpm，`launch_ms=慢走距离/慢走线速`）、名义时长/超时。
6. 转向分支：rpm 校验、`turn_lim`、`timeout = 3000 + adyaw×40`。
7. `pid_reset(transl ? 1 : 0)`；`s_busy=1`。

## 路线表

```c
/* 字段顺序：dx_mm, dy_mm, turn_deg, arc_r_mm, arc_deg, rpm, ramp_ms, note（缺省用 0） */
static const RouteStep demo[] = {
    //  dx_mm     dy_mm  turn_deg   arc_r  arc_deg  rpm  ramp  note
    {   0.0f,   300.0f,   0.0f,   0.0f,    0.0f,     0,    0,  "前进300" },       // dy 前进(+)/后退(-)
    { -500.0f,    0.0f,   0.0f,   0.0f,    0.0f,     0,    0,  "侧移500" },       // dx 横移
    {   0.0f,     0.0f,  90.0f,   0.0f,    0.0f,     0,    0,  "原地左转90" },    // 纯转向
    {   0.0f,     0.0f,   0.0f, 300.0f,  -45.0f,     0,    0,  "右弧R300扫45" },  // 弧线：dx/dy/dyaw 必须 0
    {   0.0f,  1000.0f,   0.0f,   0.0f,    0.0f,   200,  600,  "快走1m" },        // 本段 rpm/ramp 覆盖默认
};
static const RouteSegment seg = { demo, (int)(sizeof(demo)/sizeof(demo[0])) };
route_run(&seg);
```

`RouteStep` 字段：`dx_mm, dy_mm, turn_deg, arc_r_mm, arc_deg, rpm, ramp_ms, note`；不用的项写 0（`note` 写 `""`）。
`rpm`：平移/弧线 = 巡航轮速（0 用 `cfg.default_rpm`），纯转向 = 最大转向轮速（0 用 `cfg.turn_max_rpm`）；`ramp_ms` 本段加速斜坡（0 用 cfg）。同一步里平移段先走后接 `turn_deg`。

## 状态与灯

`MotionStatus`：`MOTION_OK / MOTION_ERR_RANGE / MOTION_ERR_BUSY / MOTION_ERR_IMU / MOTION_ERR_ODOM / MOTION_ERR_TIMEOUT / MOTION_ERR_NOT_INIT`。
待机 LED 闪灯周期 = 上一圈结果：**50ms 翻转 = 成功，100ms 翻转 = 有一步报错**。

## 标定

- 里程计：`App/odom/odom.c` 的 `ODOM_GAIN_Y`（前进 1.070）、`ODOM_GAIN_X`（横移 1.147）；新值 = 当前值 × 实测 mm / 指令 mm。
- 航向环：`yaw_kp/kd/ki` 在 `MOTION_DEFAULT_CFG`。
- 调速度：`default_rpm`（受 `wheel_max_rpm` 上限校验）；加速手感：`ramp_ms`；刹车：`BRAKE_DECEL_MM_S2`。

## 已知限制

- 里程计看不到整车横滑/打滑，横向修正只对轮子真滚出的偏移有效。
- 当前不支持“平移+转向”同时（车身旋转的弧线）；弧线是车头不转的全向画弧。
- 只有 IMU 绝对航向，长期运行有 6 轴融合 yaw 漂移。
- 段尾位置残差（dist_tol=3mm）只记录不纠偏。

## 作者

- GitHub：[tobmutescencey 李朋举](https://github.com/tobmutescencey)
- 仓库：[tobmutescencey/NUETIAC2027PLUS-control](https://github.com/tobmutescencey/NUETIAC2027PLUS-control)
- 项目：NUETIAC2027PLUS / nailong_control（电控）
