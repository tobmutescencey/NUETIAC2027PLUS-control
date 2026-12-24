cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME nailong_control)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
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
    App/odom/odom.c
    App/route/route.c
    App/app_irq.c
)

# Add include paths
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

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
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
