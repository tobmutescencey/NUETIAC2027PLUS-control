cmake_minimum_required(VERSION 3.22)

# 配置编译器
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# 设置构建类型
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# 设置项目名称
set(CMAKE_PROJECT_NAME nailong_control)

# 导出编译命令，便于 clangd 等工具建立索引
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# 项目基本设置
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# 启用汇编和 C 语言支持
enable_language(C ASM)

# 创建可执行目标
add_executable(${CMAKE_PROJECT_NAME})

# 引入 STM32CubeMX 生成的源文件
add_subdirectory(cmake/stm32cubemx)

# 设置链接器的库搜索目录
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # 在此添加自定义库搜索路径
)

# 为可执行目标添加源文件
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/app.c
    App/bsp/Serial.c
    App/bsp/LED.c
    App/bsp/uart_hal.c
    App/bsp/delay.c
    App/bsp/switch_io.c
    App/drivers/zdt/board.c
    App/drivers/zdt/can.c
    App/drivers/zdt/Emm_V5.c
    App/drivers/zdt/wheel_io.c
    App/chassis/nailong_move.c
    App/drivers/wit/imu.c
    App/drivers/wit/wit_c_sdk.c
    App/motion/planner.c
    App/motion/controller.c
    App/odom/pose.c
    App/motion/motion.c
    App/motion/scurve.c
    App/odom/odom.c
    App/route/route.c
    App/route/default_route.c
    App/app_irq.c
    App/teleop.c
)

# 添加头文件搜索路径
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
    App/bsp
    App/config
    App/drivers/zdt
    App/chassis
    App/drivers/wit
    App/motion
    App/odom
    App/route
)

# 调试追踪默认仅在 Debug 构建开启，视觉数据包可独立启用。
option(ENABLE_TELEOP "Use SWD manual control instead of routes" OFF)
option(ENABLE_VISION_PACKETS "Enable USART1 vision packets" OFF)
set(ENABLE_WHEEL_TRACE "AUTO" CACHE STRING "Wheel trace: AUTO, ON or OFF")
set_property(CACHE ENABLE_WHEEL_TRACE PROPERTY STRINGS AUTO ON OFF)
if(ENABLE_WHEEL_TRACE STREQUAL "AUTO")
    set(ENABLE_WHEEL_TRACE "$<CONFIG:Debug>")
endif()

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ENABLE_TELEOP=$<BOOL:${ENABLE_TELEOP}>
    ENABLE_WHEEL_TRACE=$<BOOL:${ENABLE_WHEEL_TRACE}>
    ENABLE_VISION_PACKETS=$<BOOL:${ENABLE_VISION_PACKETS}>
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 指定链接库
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # 在此添加自定义库
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "objcopy -> .hex/.bin"
    VERBATIM
)

find_program(OPENOCD_EXE NAMES openocd NO_CMAKE_FIND_ROOT_PATH)
if(OPENOCD_EXE)
    set(OPENOCD_INTERFACE "interface/cmsis-dap.cfg" CACHE STRING "OpenOCD probe interface")
    get_filename_component(OPENOCD_BIN_DIR "${OPENOCD_EXE}" DIRECTORY)
    find_path(OPENOCD_SCRIPTS interface/cmsis-dap.cfg
        HINTS "${OPENOCD_BIN_DIR}/../scripts"
              "${OPENOCD_BIN_DIR}/../share/openocd/scripts"
              ENV OPENOCD_SCRIPTS
        NO_CMAKE_FIND_ROOT_PATH)
    set(OPENOCD_SCRIPT_ARGS)
    if(OPENOCD_SCRIPTS)
        list(APPEND OPENOCD_SCRIPT_ARGS -s "${OPENOCD_SCRIPTS}")
    endif()
    add_custom_target(flash
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}>} verify reset exit"
        DEPENDS ${CMAKE_PROJECT_NAME}
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
else()
    message(STATUS "OpenOCD not found. Install it or set OPENOCD_EXE, then reconfigure to enable the flash target.")
endif()
