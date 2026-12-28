# nailong_control

本项目是 [NUETIAC2027PLUS](https://github.com/tobmutescencey/NUETIAC2027PLUS-control) 的 STM32F407 电控固件。主循环按路线表依次执行动作，底盘支持全局坐标航点、绝对航向，以及相对前后移动、横移、斜移、保持车头朝向画弧和原地转向。

**编辑 `demo` 数组即可修改路线。** 按下 PC9 启动键后，走当前默认路线。执行结束后，松开按键再按下重新启动。[路线入口](App/route/default_route.c)

[1. 项目结构](#1-项目结构) · [2. 编写路线](#2-编写路线) · [3. 自动选速](#3-自动选速) · [4. 构建](#4-构建) · [5. 运动控制](#5-运动控制) · [6. 调参与标定](#6-调参与标定) · [7. 运动接口](#7-运动接口) · [8. 故障排查](#8-故障排查) · [9. 作者与仓库](#9-作者与仓库)

## 1. 项目结构

固件从 [Core/Src/main.c](Core/Src/main.c) 启动。CubeMX 生成的初始化代码配置好外设后，调用 [App/app.c](App/app.c) 中的 `app_run()` 进入应用主循环。

```text
nailong_control/
├── App/                     # 应用代码
│   ├── app.c                # 启动自检、按键处理、路线执行与状态灯
│   ├── teleop.c             # 网页遥控指令解码、心跳保护和位姿回传
│   ├── app_irq.c            # TIM4 每 20 ms 调度里程计和运动控制，处理外部中断
│   ├── config/              # 控制周期、公共限制、轮周长、标定与电机地址
│   ├── route/               # 默认路线、整表预检、组合动作拆分与调度
│   ├── motion/
│   │   ├── motion.c         # 运动状态机、停稳验收、重试与中止
│   │   ├── planner.c        # 参数校验、路径几何、自动选速与时间预算
│   │   ├── controller.c     # 航向控制、路径跟踪与制动修正
│   │   └── scurve.c         # 七段 S 曲线规划与采样
│   ├── chassis/             # 四轮混控、轮速 PI、制动限速与车轮读写接口
│   ├── odom/                # 编码器结算、轮速、航向展开与世界坐标位姿
│   ├── bsp/                 # 按键、LED、串口、DWT 计时
│   └── drivers/
│       ├── zdt/             # CAN、Emm V5 协议与车轮读写实现
│       └── wit/             # IMU 初始化、航向采集与维特 SDK
├── Core/                    # 芯片启动后的外设初始化与中断入口
├── Drivers/                 # CMSIS 和 STM32 HAL 驱动
├── cmake/                   # 交叉编译工具链与 CubeMX 构建配置
├── CMakeLists.txt           # 应用源文件、头文件路径与烧录目标
├── CMakePresets.json        # Debug 和 Release 构建预设
└── nailong_control.ioc      # STM32CubeMX 工程配置
```

| 常见修改 | 文件与位置 |
|---|---|
| 修改默认路线 | [default_route.c](App/route/default_route.c) 中的 `demo` 数组 |
| 调整运动参数 | [motion.h](App/motion/motion.h) 中的 `MOTION_DEFAULT_CFG` 和 [planner.c](App/motion/planner.c) 中的 `path_limits()` |
| 调整控制周期 | [control_config.h](App/config/control_config.h) 中的 `TICK_MS` |
| 标定里程计 | [chassis_config.h](App/config/chassis_config.h) 中的 `ODOM_GAIN_X` 和 `ODOM_GAIN_Y` |
| 调整轮速 PI | [nailong_move.c](App/chassis/nailong_move.c) 中的 `WHEEL_SYNC_KP` 和 `WHEEL_SYNC_KI` |


### 预留硬件(截至2026.12.26)

沿用旧版接线。[CubeMX 配置](nailong_control.ioc) 和 [定时器初始化](Core/Src/tim.c) 已配置以下 PWM 通道。上电时比较值为 0，程序不启动 TIM2、TIM3 的计数器、PWM 输出或中断。

| 用途 | 资源 | 频率 |
|---|---|---|
| 夹爪舵机 | PA1 / TIM2_CH2 | 50 Hz |
| 物块平台舵机 | PA2 / TIM2_CH3 | 50 Hz |
| 云台舵机 | PA3 / TIM2_CH4 | 50 Hz |
| 视觉补光灯 | PA6 / TIM3_CH1 | 500 Hz |

CAN1 地址 5 预留给升降轴，地址 6 预留给平推轴，见 [chassis_config.h](App/config/chassis_config.h)。若轮地址与预留地址冲突，启动自检返回 `BOOT_CAN`。底盘查询、速度控制和故障停车只覆盖四个车轮。机械臂控制和停车逻辑尚未接入。

TIM4 继续以 20 ms 为默认控制周期。TIM5、TIM6 保持未配置。

## 2. 编写路线

### 1.1 相对动作

距离单位为毫米，角度单位为度。**相对动作以锁定航向为方向基准**，右为 +X，前为 +Y，左转为正角度。例如，先执行 `ROUTE_TURN(90)` 再执行 `ROUTE_FORWARD(500)`，底盘就会沿原来的左方行驶 500 mm。

| [路线简写](App/route/route.h) | 动作 | 默认选速 |
|---|---|---|
| `ROUTE_FORWARD(500)` | 前进 500 mm | 普通 |
| `ROUTE_FORWARD(1800)` | 前进 1800 mm | 提速 |
| `ROUTE_BACK(2000)` | 后退 2000 mm | 快速 |
| `ROUTE_LEFT(120)` | 左移 120 mm | 精确 |
| `ROUTE_RIGHT(300)` | 右移 300 mm | 普通 |
| `ROUTE_MOVE(300, 400)` | 同时向右 300 mm、向前 400 mm，斜线长 500 mm | 普通 |
| `ROUTE_TURN(-90)` | 原地右转 90° | 转向 PD |
| `ROUTE_ARC(500, 90)` | 沿半径 500 mm 的左弧平移 90°，车头方向不变 | 快速弧线 |
| `ROUTE_ARC(250, -90)` | 沿半径 250 mm 的左弧平移 -90°，车头方向不变 | 精确 |

四个方向简写填正距离。`ROUTE_MOVE(x, y)` 的两个分量可以带符号。弧线从锁定航向的前方出发，`ROUTE_ARC(500, 90)` 结束时停在起点左侧 500 mm、前方 500 mm。每段都要停稳并通过验收，路线才会继续。

### 1.2 全局坐标导航

上电置零时的车体中心是原点，初始右方为 +X，初始前方为 +Y，逆时针为正。坐标单位为 mm，航向单位为度。转动车头或再次按启动键时继续沿用这套坐标系。`ROUTE_SEGMENT` 根据数组长度计算步数。以下是当前固件的默认路线。

```c
static const RouteStep demo[] = {
    ROUTE_GOTO(0, 800),       // 直线到 (0, 800)，保持锁定航向
    ROUTE_FACE(90),           // 原地朝向初始左方
    ROUTE_GOTO(500, 200),     // 沿世界 +X、−Y 斜移，车头仍朝 90°
    ROUTE_GOTO_POSE(0, 0, 0), // 回到原点，停稳后转回初始朝向
};
const RouteSegment default_route = ROUTE_SEGMENT(demo);
```

每个目标在执行时根据最新里程计位姿重新计算。已在位置容差内（默认 3 mm）时跳过平移。绝对转向走最短角，指定多圈转动请用相对指令 `ROUTE_TURN`。组合动作转向后再次检查位置，超差返回 `MOTION_ERR_POSITION` 并停止路线。

绝对点可与相对动作分步混用。导航依靠轮编码器和 IMU 推算位置，打滑会积累误差。
### 1.3 混用自动选速与手动参数

同一个数组可以混用简写和指定字段的写法。

```c
static const RouteStep example[] = {
    ROUTE_FORWARD(500),
    {.dy_mm = 2100, .profile = PROFILE_PRECISION},       // 长距离也用精确模式
    {.dy_mm = 500, .profile = PROFILE_AUTO, .rpm = 120}, // 自动选曲线，指定巡航转速
    {.dx_mm = 300, .turn_deg = 90, .turn_rpm = 40},     // 先右移，再原地左转
    ROUTE_ARC(300, -45),
};
```

- `RouteStep` 中的 `turn_deg` 在平移或弧线结束后执行。组合动作的 `rpm` 控制平移，`turn_rpm` 控制后续转向。单独转向时使用 `rpm`。
- 弧线必须提供正半径和非零扫角，不能同时填写非零的 `dx_mm`、`dy_mm`。
- `ROUTE_SEGMENT` 的参数应为实际数组。异步执行期间，路线、步骤数组和 `RouteRunner` 都要保持有效。

## 3. 自动选速

方向、斜移、弧线和绝对航点的简写会设置 `PROFILE_AUTO`。直接填写 `RouteStep` 或 `MoveCmd` 时，**省略 `profile` 会使用 `PROFILE_DEFAULT`，沿用当前 `MotionCfg`**。

[选速函数](App/motion/planner.c) 在提交动作时按下表顺序选择一次，制动过程中不会切换模式。直线按位移向量的长度判断，弧线按弧长判断。

| 优先级 | 默认条件 | 选用模式 | 可调阈值 |
|---|---|---|---|
| 1 | 路径长度 ≤ 150 mm，或弧线半径 ≤ 250 mm | 精确 | `auto_precision_mm`、`auto_radius_mm` |
| 2 | 纯前进或后退，且距离 ≥ 1900 mm | 快速 | `auto_fast_mm` |
| 3 | 纯前进或后退，且距离 ≥ 800 mm | 提速 | `auto_sprint_mm` |
| 4 | 弧长 > 150 mm 且半径 > 250 mm 的圆弧 | 快速弧线 | `auto_precision_mm`、`auto_radius_mm` |
| 5 | 其余平移，包括长横移和长斜移 | 普通 | — |

| 预设 | 巡航目标（RPM） | 加速 / 制动（mm/s²） | 加速 / 制动加加速度（mm/s³） | 最短停稳等待（ms） |
|---|---:|---:|---:|---:|
| 精确 `PROFILE_PRECISION` | 100 | 600 / 500 | 2500 / 2000 | 200 |
| 普通 `PROFILE_NORMAL` | 180 | 1000 / 540 | 5000 / 1600 | 150 |
| 提速 `PROFILE_SPRINT` | 250 | 2100 / 815 | 12000 / 2300 | 150 |
| 快速弧线 `PROFILE_ARC_FAST` | 200 | 2000 / 1000 | 10000 / 4000 | 100 |
| 快速 `PROFILE_FAST` | 300 | 2100 / 880 | 12000 / 2500 | 150 |

**巡航目标不等于实车峰值。** 规划器还会考虑制动距离、各轮转速上限和弧线半径。原地转向单独使用航向 PD，默认上限为 60 RPM。

### 2.1 关于修改选速行为

| 需求 | 修改位置 |
|---|---|
| 首次试车时关闭自动快速模式 | 在 [motion.h](App/motion/motion.h) 的 `MOTION_DEFAULT_CFG` 中把 `auto_fast_mm` 设为 0。此时长直线仍可选提速档。若也要禁用自动提速，将 `auto_sprint_mm` 设为 0。手动指定的档位仍然有效 |
| 只调整某一步 | 在该步填写 `profile`、`rpm` 或 `ramp_ms`。非零 `rpm` 覆盖所选模式的巡航目标 |
| 调整自动选中的各档模式 | 修改 [planner.c](App/motion/planner.c) 中 `path_limits()` 对应的预设 |
| 使用自定义加速度、制动和停稳参数 | 配置 `MotionCfg`，在该步省略 `profile` 或显式指定 `PROFILE_DEFAULT` |

- 作者提示：自动选速只依据路线几何信息，无法感知载荷、地面附着力或障碍物。

## 4. 构建

固件构建需要 CMake 3.22 或更高版本、Ninja 和 Arm GNU 工具链（`arm-none-eabi-gcc`）。在仓库根目录执行以下命令。

```sh
cmake --preset Debug
cmake --build --preset Debug

cmake --preset Release
cmake --build --preset Release
```

[构建预设](CMakePresets.json) 使用 [交叉编译工具链配置](cmake/gcc-arm-none-eabi.cmake)。输出分别位于 `build/Debug/` 和 `build/Release/`，包括 `nailong_control.elf`、`.hex` 和 `.bin`。构建命令不会自动烧录。

### 烧录

Windows（PowerShell）和 Linux 使用相同的命令。将 CMake、Ninja、Arm GNU 工具链和 OpenOCD 的可执行文件目录加入 `PATH`，然后重新打开终端。接上 CMSIS-DAP / DAPLink 调试器和目标板，在仓库根目录执行：

```sh
cmake --preset Debug
cmake --build --preset Flash-Debug
```

烧录预设会先构建所选固件，再通过 OpenOCD 写入、校验并复位 STM32F407。烧录 Release 时，分别使用 `Release` 和 `Flash-Release`。

如果 OpenOCD 没加到 `PATH`，或者提示找不到配置脚本，可以在配置时指定本机路径。下面是 Windows 示例，路径按实际安装位置填写：

```powershell
cmake --preset Debug "-DOPENOCD_EXE=C:/Tools/OpenOCD/bin/openocd.exe" "-DOPENOCD_SCRIPTS=C:/Tools/OpenOCD/share/openocd/scripts"
cmake --build --preset Flash-Debug
```

如果构建工具提示找不到 `flash` 目标，先检查配置输出是否显示 `OpenOCD not found`，修正路径后重新执行配置。如果 OpenOCD 已启动但无法打开调试器，请确认调试器型号为 CMSIS-DAP / DAPLink、USB 已识别，并检查目标板供电及 SWD 接线。

### 网页遥控（独立固件）

直接打开 [遥控页面](teleop/index.html) 可离线预览。实车使用 DAP-Link 的 SWD 接线，要求 OpenOCD 0.12、Python 3.9+ 和前述构建工具。先退出占用探针的调试会话，架空车轮。在项目根目录执行以下命令，第三行会覆盖当前固件。

```sh
cmake --preset Teleop
cmake --build --preset Teleop
cmake --build --preset Flash-Teleop
python3 teleop/server.py
```

Linux 可用 `python3`，Windows 可用 `py -3`。等待板子完成初始化后启动服务，用单个浏览器标签页打开 http://127.0.0.1:8765 。点击「连接车辆」启动 OpenOCD，确认心跳、IMU 和轮速反馈后即可操作。点击「断开连接」会请求停车并释放探针，网页服务可继续运行。服务根据本次编译的 ELF 定位 RAM 变量，修改或重新编译固件后应配套重新烧录。若链路异常，检查 CAN、四轮编码器和 SWD，恢复后重启服务。

定距移动时，先让车停稳，输入 10–3000 mm 的整数距离，拖动方向盘或输入角度（精度 0.1°），核对目标 X/Y 后点击「执行定距移动」。0° 朝前，90° 向右，180° 向后，270° 向左。绿线表示方向，数值表示实际目标位移。车辆以当前车头为基准，使用编码器和 IMU 闭环执行一次相对位移。页面显示执行结果。中途可按停止按钮或空格中止。使用新版网页时需配套烧录新版 Teleop 固件。

**圆弧路线**　选择左弧或右弧，输入半径（50–1000 mm）和扫角（1–360°，步进 0.1°）。白点为起点，初始切线沿车头向前，车头朝向保持不变。核对弧长、相对终点和整段路线后点击「执行圆弧路线」。例如左弧半径 300 mm、扫角 90° 时，终点在起点左侧 300 mm、前方 300 mm。360° 将绕一圈返回起点。

**原地转向**　停稳后选择左转或右转，输入 1–360° 的相对转角（步进 0.1°），或点选 45°、90°、180°、360°。绿色指针显示当前车头，橙色弧线预览转动方向和角度。点击「执行原地转向」后，底盘以当前实测航向为起点，使用 IMU 闭环转向，轮速上限为 60 RPM。左转为正，右转为负，360° 会按所选方向完整转一圈。转向不重置坐标，可用停止按钮或空格中止。

**世界地图**　所有控制模式下，地图都会实时更新位置、航向和行驶轨迹。桌面布局中地图固定在左侧，手机竖屏时地图吸附在顶部。切换模式保留轨迹和缩放级别，车辆接近图边时自动扩大显示范围。

上电置零时的车体中心为原点，初始右方为 +X、前方为 +Y，逆时针航向为正。页面显示编码器与 IMU 估计的世界坐标和航向。手动、定距和圆弧共用这套坐标，断开网页再连接也不会清零。轨迹仅保留本次连接最近的 1200 个采样点，「清轨迹」仅清除画线。

切换到「航点导航」后在地图上点选目标，也可输入整数 X、Y（每轴 ±4000 mm）或点击「选取原点」。橙色虚线表示从当前位置到目标的直线路径，单段最长 3000 mm。确认停稳并检查路径后点击「导航至目标」，车辆保持当前车头朝向前往该点。地图不检测障碍物，轮胎打滑和 IMU 漂移会造成累计误差。离线预览以原点和 0° 航向示意。

**返回原点**　各模式顶部显示距原点的直线距离。确认车辆停稳、直线路径畅通后，点击「返回原点」会立即切换到「航点导航」并发起导航。车辆保持当前航向直线返回上电原点，不会沿历史轨迹倒走或清零坐标。距原点 3 mm 内无需移动，超过 3000 mm 时需先选择较近的航点。仅想预览时使用地图中的「选取原点」。

定距、圆弧和航点均使用 `PROFILE_AUTO` 和默认运动配置，巡航转速和加速时间由规划器决定，轮速上限为 300 RPM。短距离、斜移和正前后移动的选档见上方选速表。实车执行时，网页每 20 ms 一个采样点绘制车端 S 曲线规划速度与沿路径反馈修正后的速度（mm/s），曲线保留到下次执行。两条曲线均为控制器内部值，编码器实测轮速另见轮速追踪。

按住或拖动摇杆平移，按住左右转按钮原地旋转。松手、窗口失焦或按空格请求停车。手动摇杆平移上限可调至快速档的 300 RPM（默认 20 RPM），原地转向上限为 60 RPM。斜移时底盘按比例限制各轮转速，单轮最高 300 RPM。遥控期间，连续 200 ms 未收到新指令时下发零速。该超时依赖 MCU 运行，运动中避免暂停调试或打断点。遥控模式禁用按键路线。退出时松手确认停稳，再按 Ctrl+C 关闭服务。恢复路线需重新烧录 Debug 或 Release。

| CMake 选项 | 默认行为 | 可选值 |
|---|---|---|
| `ENABLE_WHEEL_TRACE` | `AUTO` 仅在 Debug 保留 256 条轮速记录，缓冲区占 15 KiB | `AUTO`、`ON`、`OFF` |
| `ENABLE_VISION_PACKETS` | `OFF` 关闭 USART1 数据包收发和接收 FIFO。PA0 触发的单字节 `0x72` 发送始终保留 | `ON`、`OFF` |

需要在 Release 记录轮速并启用视觉数据包时，执行以下命令。CMake 会缓存选项，恢复默认值时显式传入 `AUTO` 和 `OFF`。

```sh
cmake --preset Release -DENABLE_WHEEL_TRACE=ON -DENABLE_VISION_PACKETS=ON
cmake --build --preset Release
```

启用视觉数据包后，应用须轮询 `Serial_GetRxFlag()` 取出数据。当前默认路线不消费这些数据。USART2 的 IMU 接收独立运行。

## 5. 运动控制

### 4.1 从路线到四轮指令

```mermaid
flowchart TD
    A["主循环 · route_start / route_poll"] --> B["motion_exec · 选择模式并规划轨迹"]
    B --> C["TIM4 · 每 20 ms 执行 motion_tick"]
    D["IMU 航向"] --> C
    E["编码器位置"] --> F["odom_tick · 位移与轮速"]
    F --> C
    C --> G["路径速度、横向 P、航向 PID / PD"]
    G --> H["car_move · 四轮混控与限速"]
    H --> I["逐轮 PI 与最终限速"]
    F --> I
    I --> J["SysTick · 每毫秒最多提交一帧"]
    J --> K["CAN1 · 电机驱动器"]
    K --> E
```

[路线层](App/route/route.c) 在启动前逐步拆分动作，用 `motion_validate()` 检查静态参数。任一步超出轮速上限时，整条路线拒绝启动，`last_route.step` 记录从 0 开始的失败步序号。依赖当前位姿的规划、传感器时效和总线状态在提交时检查。

[主循环](App/app.c) 调用 `route_start(&route, &default_route)` 启动默认路线。返回 `MOTION_RUNNING` 后，反复调用 `route_poll(&route)` 直至成功或失败。阻塞接口 `route_step()` 和 `route_run()` 可用于单步调试。

[底盘控制](App/chassis/nailong_move.c) 负责四轮混控、轮速 PI 和制动限速。[电机接口](App/drivers/zdt/wheel_io.c) 负责轮号与电机地址映射、安装方向换算和 Emm V5 位置回帧解析。[里程计](App/odom/odom.c) 根据四轮位置和接收时间戳计算位移与轮速。

[位姿估计](App/odom/pose.c) 展开连续航向并将车体位移转换到世界坐标。[控制器](App/motion/controller.c) 用同一份位移计算路径进度和横向误差。

[运动状态机](App/motion/motion.c) 在四个阶段之间切换。

| 阶段 | 控制行为 | 退出条件 |
|---|---|---|
| `PH_IDLE` 待机 | 更新位姿，等待动作提交 | 接受平移、弧线或转向指令 |
| `PH_MOVE` 平移 | 跟踪 S 曲线，用里程计修正进度和横向偏差，用 IMU 保持航向 | 规划时间结束，提交零速并进入停稳阶段 |
| `PH_TURN` 转向 | 使用连续航向误差做 PD，容差外最小指令为 1 RPM | 进入角度容差或单次纠偏达到 1200 ms，转入停稳阶段 |
| `PH_SETTLE` 停稳 | 保持零速，跳过首拍旧反馈，检查四轮速度 | 等满配置时间且连续两拍各轮绝对转速 ≤ 2 RPM，执行段尾验收 |

停稳后若航向误差超过 0.2°，默认最多原地纠偏两次。世界坐标系下的二维位置残差 `hypot(dx_err_mm, dy_err_mm)` 默认要求不超过 3 mm。仅快速弧线档放宽至 8 mm，设置 `arc_fast_tol_mm = 0` 可恢复通用容差。需要原有弧线速度时可显式指定 `PROFILE_NORMAL`。

当前 `app.c` 将 `cfg.position_retry_mm` 设为 15。直线段停稳且航向合格后，若位置误差大于 3 mm 且不超过 15 mm，底盘会沿误差方向低速补走一次，可能前进、后退或横移。补偿曲线峰值在 FAST 档不超过 30 mm/s，其他档不超过 40 mm/s，沿用原终点和整段超时限制。再次停稳后仍须通过验收。初次误差超过 15 mm、补偿后仍超差或弧线位置超差时，路线停止，LED3 每组闪 8 次。`last_move.correction_mm` 记录该动作开始补偿时的误差长度，0 表示没有补偿。

### 4.2 七段 S 曲线与位置反馈

[scurve.c](App/motion/scurve.c) 在动作提交时规划加速、巡航和制动。加速与制动各有三个阶段，依次改变加速度、保持加速度、将加速度平滑收回到零。

对速度变化量为 `v` 的单侧过程，给定加速度上限 `A` 和加加速度上限 `J`，峰值加速度为 `a = min(A, √(vJ))`，持续时间为 `T = a/J + v/a`，所需距离为 `vT/2`。规划器分别计算加速距离和制动距离。行程不足时，用二分法降低峰值速度，短行程可能没有匀速段或恒加速度段。

每个控制周期取中点参考速度。沿路径的反馈增益为 7 s⁻¹（FAST 前后直行主段为 6 s⁻¹），修正幅度限制在参考速度的 ±8%，前后直行时提速档为 ±16%、快速档为 ±22%，快速弧线也为 ±22%，停车后的位置补偿仍为 ±8%。比较位置时考虑 24 ms 标称采样延迟和 0–80 ms 的电机响应延迟估计。弧线按绕圆心的实测转角累计进度，用半径误差做横向反馈。曲线约束作用于路径参考值，混控、整数取整和驱动器响应仍会改变单轮的实际速度。

### 4.3 控制环与时序

TIM4 启动前按 `TICK_MS` 设置周期，默认 20 ms。轮速 PI、采样窗口、里程计超时、控制心跳和中断超时统计共用此值。调整周期后需复核 CAN 发送预算和按拍标定的增益。毫秒延时使用 `HAL_Delay`，DWT 统计控制中断耗时。

- **航向与横移**　平移时航向 PID 使用折算到 `[-180°, 180°)` 的误差，微分项按每周期误差变化计算并低通滤波。积分贡献限制在 ±20 RPM，输出饱和时抑制同向积分。横向 P 使用 `-lat_kp × lat_mm`。制动期间，两项各自的修正上限从当前速度的 25% 平滑降至 15%。提速和快速模式前后直行时，整个制动段都会平滑横移和转向修正。每拍应用当前指令与上拍滤波值之差的 25%，滤波值与当前指令的偏差最多为 1.5 RPM，换向时先清零旧值。取整前，横移修正向零收缩 0.75 RPM（快速档 0.85 RPM），转向修正向零收缩 0.30 RPM。速度从 75 降至 40 RPM 时，提速档横移收缩量平滑增至 0.85 RPM，两档转向收缩量均增至 0.90 RPM，减少左右交替纠偏。停稳后的补偿和原地转向不受影响。
- **四轮速度**　混控后先按比例限速。各轮 PI 独立工作，Kp 为 0.20，Ki 为 1.00，误差滤波时间常数为 40 ms。有效同向反馈在加减速时也参与修正。绝对误差小于 25 RPM 才允许积分，变速时降低积分权重。修正量上限取 30 RPM 和参考转速绝对值 15% 中的较小者。通常每周期修正变化不超过 1 RPM，停车、换向和限幅收紧时可更快回落。输出前再次限速。
- **快速档峰值跟踪**　快速档前后直行或快速弧线达到规划峰值且里程计反馈有效时，若进度落后量折算为峰值速度下的时间超过 10 ms，每拍最多将曲线推进量减少 10 ms。控制周期和整段超时不变。
- **纯横移制动**　车体 X 轴按原曲线减速，Y 轴前后纠偏按每拍 30% 滤波，滤波状态每拍最多变化 1 RPM。偏差换向时恢复 0.8 RPM 死区，持续同向时逐拍减小死区。航向修正也经过滤波，停稳后的补偿与原地转向保持原逻辑。
- **斜行制动**　对垂直于行进方向的纠偏分量使用同样的滤波和死区，再将速度分解到车体 X、Y 轴。航向修正同步滤波，持续同向的偏差仍能逐步纠正。
- **前后直线制动**　当四轮同向且均有非零指令时，在轮速 PI 和取整后对四轮施加相同的转速偏移，抑制平均纵向指令回升和骤降，同时保留航向与横移差速。每 20 ms 的平均降速目标上限在普通模式为 3 RPM，在提速和快速模式为 5 RPM。两个档位的恒减速段分别按约 3 和 3.2 RPM/拍规划。控制器根据前两拍实际下发的四轮指令，把相邻两拍平均降速量的变化限制在 1 RPM 以内。进入制动时上一拍的加速量按零处理，单轮速度和方向限制优先，单轮仍可因纠偏而提速。停车、换向、位置补偿和弧线不走这项限制。
- **编码器同步**　TIM4 先执行 `odom_tick()`。四轮回帧不完整、最旧样本超过 22 ms、时间差超过 6 ms 或位置突跳时跳过本次结算。下一组有效差分仍覆盖漏帧期间的位移。轮速反馈要求四轮各自采样间隔都在 18–22 ms 内。
- **CAN 调度**　每周期先排队查询四轮位置，再按运动状态决定速度输出。[SysTick](Core/Src/stm32f4xx_it.c) 等待上一邮箱发送成功后才提交下一帧。同轮查询与指令标称相隔 4 ms，因此第 k 拍的轮速差分按第 k−3 拍目标的 20% 和第 k−2 拍目标的 80% 对齐。


## 6. 调参与标定

[运动配置](App/motion/motion.h) 的默认值由 `MOTION_DEFAULT_CFG` 给出。初始化时 `motion_init()` 会复制配置。下面的路径参数适用于 `PROFILE_DEFAULT`，其余五种预设的路径参数见[自动选速](#3-自动选速)。

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `default_rpm` | 180 RPM | 默认巡航目标 |
| `accel_mm_s2` / `decel_mm_s2` | 1000 / 850 | 路径加速与制动强度，单位 mm/s² |
| `accel_jerk_mm_s3` / `decel_jerk_mm_s3` | 5000 / 4000 | 加速度变化快慢，单位 mm/s³ |
| `settle_ms` | 150 ms | 停轮后最短等待时间，按 20 ms 周期检查，通常需 8 拍 |

以下设置对各模式共用。

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `wheel_max_rpm` | 300 RPM | 四轮最终指令的绝对值上限 |
| `acc` | 244 | Emm_V5 驱动器内部加速度档位，范围 1–255，与路径加速度单位不同 |
| `ramp_ms` | 0 | 非零时以巡航速度除以该时间得到额外加速度上限，取两种上限中的较小值 |
| `yaw_kp` / `yaw_ki` / `yaw_kd` | 3.3 / 2.0 / 4.5 | 航向比例、积分、微分增益。原地转向不使用积分 |
| `yaw_d_filter_ms` | 40 ms | 航向微分项的一阶低通时间常数，设为 0 关闭滤波 |
| `yaw_max_rpm` / `turn_max_rpm` | 70 / 60 RPM | 平移时的航向修正上限 / 原地转向默认上限 |
| `yaw_sign` | +1 | 正旋转指令使 IMU 航向增大时取 +1，反之取 −1 |
| `lat_kp` / `lat_max_rpm` | 2.0 RPM/mm / 60 RPM | 横向偏差增益与修正上限 |
| `yaw_tol_deg` / `dist_tol_mm` | 0.2° / 3 mm | 停稳后的航向和平面位置容差 |
| `position_retry_mm` | 配置默认 0，当前应用 15 | 直线位置补偿的误差上限，单位 mm，0 禁用 |
| `retry_max` | 2 | 段尾航向纠偏次数上限，允许 0–3 次 |


### 5.1 里程计标定与回原点验证

| 标定指令 | 标定前地面实测 | 当前增益 |
|---|---:|---:|
| `ROUTE_FORWARD(1500)` | 1450 mm | `ODOM_GAIN_Y = 1.034333` |
| `ROUTE_LEFT(1500)` | 1315 mm | `ODOM_GAIN_X = 1.005572` |

本次用目标距离近似里程计距离，分别计算两轴增益。斜行倍率 `ODOM_DIAGONAL_X_SCALE` 为 `1.0`，斜行沿用两轴标定。旋转实测准确，继续使用原航向参数。[当前标定参数](App/config/chassis_config.h)


## 7. 运动接口

`MoveCmd` 每次只提交一个动作。默认的 `MOVE_RELATIVE` 模式使用 `dx_mm`、`dy_mm` 表示直线位移，使用 `arc_r_mm`、`arc_deg` 表示弧线，或用 `dyaw_deg` 表示相对锁定航向的转角。绝对模式 `MOVE_TO_XY` 读取 `target.x_mm` 和 `target.y_mm`，`MOVE_TO_YAW` 读取 `target.yaw_deg`。先平移再转向可用路线层的 `ROUTE_GOTO_POSE`。超时字段 `timeout_ms` 为 0 时，固件根据曲线时长或转角、停稳时间及重试预算自动估算。非零值覆盖整段预算。[运动层接口](App/motion/motion.h)

| 接口 | 使用说明 |
|---|---|
| `motion_init(&cfg)` | 初始化控制器、轮速上限和位姿。配置无效时后续提交返回 `MOTION_ERR_NOT_INIT` |
| `motion_validate(&cmd)` | 检查单段静态参数，不启动电机 |
| `motion_exec(&cmd)` | 非阻塞提交。先检查返回值，`MOTION_OK` 表示已接受指令，最终结果另行读取 |
| `motion_is_busy()` / `motion_result()` | 查询执行状态和最近一次动作结果。动作进行时结果为 `MOTION_RUNNING` |
| `motion_wait(timeout_ms)` | 阻塞并返回 `MoveResult`。传 0 表示不另外设置等待超时，动作自身仍有超时限制 |
| `motion_abort()` | 清除待发指令并请求零速，绕过正常制动曲线。恢复期间拒绝新动作 |
| `motion_pose()` / `motion_reset_pose()` | 读取世界坐标位姿，或在空闲时清零并以下一帧航向为基准 |
| `motion_tick()` | 只由 TIM4 控制中断调用 |

上电置零时全局目标航向为 0°。相对平移和弧线以每段起点及锁定航向为基准。绝对航点以世界坐标为目标，平移过程中同样保持锁定航向。例如，前进结束实测为 0.15°，后退仍以 0° 为目标。若后退停稳时读数为 0.30°，会触发航向纠偏。编码器里程误差和 IMU 漂移会影响世界坐标估计。

相对转向按指令角度累加，支持跨越 ±180° 和多圈转动。绝对转向按当前航向计算最短角度。主动转向通过航向验收后会更新全局目标，超时、中止和自动纠偏都保留原目标。重新按键运行路线也会沿用该目标。需要重新定义零度时，在空闲状态调用 `motion_reset_pose()`，该操作同时清零位置。调试器中可对照 `m.locked_yaw`、`m.tgt_yaw` 和 `m.pose.yaw_deg` 查看已锁定目标、本段目标与实测航向。

## 8. 故障排查


| 现象 | 调试器中查看 |
|---|---|
| LED1 每 200 ms 翻转 | `boot_fault` 指示启动失败环节，分别为 CAN 初始化、IMU 探测与配置、置零等待或 TIM4 启动 |
| 待机时 LED3 每 50 ms 翻转 | 初始待机或上一条路线成功 |
| 待机时 LED3 分组短闪 | 每 180 ms 翻转一次，组间停 1.4 秒。数两次长停顿之间的完整闪烁次数，当前 CAN 故障优先显示 |
| 控制周期疑似超期 | 查看 `control_max_cycles` 与 `control_overruns`。168 MHz 下 20 ms 对应 3,360,000 个周期 |

LED3 每组闪 8 次时，同时看 LED1。每组闪 1 次表示已补走但仍超差，闪 2 次表示未补走。若失败动作是平移，先检查初次误差是否超过 15 mm。若失败发生在 `ROUTE_GOTO_POSE` 的转向后，检查原地转向是否引入了位置偏差。

LED3 每组闪烁次数对应 `MotionStatus` 数值。1 次参数非法，2 次运动忙，3 次 IMU 超时，4 次里程计异常，5 次运动超时或航向纠偏失败，6 次未初始化，7 次 CAN 故障，8 次位置超差，9 次未确认停稳。

`last_route.step` 从 0 开始，失败时指向出错步骤，成功时等于总步数。`last_move` 保存路线结束时最近的动作结果。组合动作最后一次结果通常对应转向。运行中用 `motion_result()` 查看当前动作的 `profile`，结束后查看 `end_phase`、`retries`、`odom_age_ms` 和 `stop_confirmed`。位置残差 `dx_err_mm`、`dy_err_mm` 为世界系目标减实测，`dyaw_err_deg` 折算至 `[-180°, 180°)`。

| 状态码 | 排查方向 |
|---|---|
| `MOTION_ERR_RANGE` | 检查弧线半径、互斥字段、速度上限和模式编号 |
| `MOTION_ERR_BUSY` | 上一个动作仍在执行，检查是否重复提交 |
| `MOTION_ERR_NOT_INIT` | 检查 `motion_init()` 的配置值及初始化顺序 |
| `MOTION_ERR_IMU` | 未收到有效航向，或超过 250 ms 未更新。检查 USART2 和 IMU 输出 |
| `MOTION_ERR_ODOM` | 四轮基线未建立或连续 60 ms 未有效结算。检查各轮地址、回帧时间差和位置跳变 |
| `MOTION_ERR_POSITION` | 平面残差超过容差。核对标定、打滑及制动过程 |
| `MOTION_ERR_STOP` | 停稳等待后额外 600 ms 仍未确认停轮，或上次异常停车仍在恢复 |
| `MOTION_ERR_TIMEOUT` | 整段超时、纠偏次数耗尽，或主动调用了 `motion_abort()` |
| `MOTION_ERR_CAN` | 查看 [CAN 故障枚举](App/drivers/zdt/can_zdt.h)，检查发送队列、邮箱、提交结果、发送时限与控制心跳 |

**CAN 故障会锁定到复位。** 固件丢弃常规指令，按 `WHEEL_ADDR_LIST` 轮流尝试向四个电机发送零速。若总线断开或处理器停止运行，软件无法保证实车停车。先确认车辆已停稳并排除故障，再复位。编码器只能反映轮子转动，不能单独确认车身是否滑移，也不能保证地面定位精度达到 3 mm。

## 9. 作者与仓库

- 作者 [李朋举（tobmutescencey）](https://github.com/tobmutescencey)
- 仓库 [NUETIAC2027PLUS-control](https://github.com/tobmutescencey/NUETIAC2027PLUS-control)
