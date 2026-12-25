cmake_minimum_required(VERSION 3.22)

#
# 此文件仅在首次运行转换工具时生成，
# 后续再次运行不会覆盖已有文件。
#
# 可按项目需要自行修改。
#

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
    App/Serial.c
    App/LED.c
    App/uart_hal.c
    App/delay/delay.c
    App/Hardware/switch_io.c
    App/can_ZDT/board.c
    App/can_ZDT/can.c
    App/can_ZDT/Emm_V5.c
    App/can_ZDT/nailong_move.c
    App/imu/imu.c
    App/imu/wit_c_sdk.c
    App/motion/motion.c
    App/motion/scurve.c
    App/odom/odom.c
    App/route/route.c
    App/app_irq.c
)

# 添加头文件搜索路径
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
    App/Hardware
    App/delay
    App/can_ZDT
    App/imu
    App/motion
    App/odom
    App/route
)

# 添加项目宏定义
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # 在此添加自定义宏
)

# 使用 C++ 源文件时，移除错误引入的 libob.a 依赖
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 指定链接库
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # 在此添加自定义库
)

# ---------------------------------------------------------------------------
# 用户追加：CubeMX 默认只出 .elf，这里补 .hex/.bin 和烧录目标。
# 这个文件 CubeMX 只生成一次，之后不覆盖，可以放心改。
# ---------------------------------------------------------------------------
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "objcopy -> .hex/.bin"
)

find_program(OPENOCD_EXE openocd)
if(OPENOCD_EXE)
    set(OPENOCD_INTERFACE "interface/cmsis-dap.cfg" CACHE STRING "OpenOCD probe interface")
    get_filename_component(OPENOCD_BIN_DIR "${OPENOCD_EXE}" DIRECTORY)
    find_path(OPENOCD_SCRIPTS interface/cmsis-dap.cfg
        HINTS "${OPENOCD_BIN_DIR}/../scripts"
              "${OPENOCD_BIN_DIR}/../share/openocd/scripts"
              ENV OPENOCD_SCRIPTS)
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
endif()
