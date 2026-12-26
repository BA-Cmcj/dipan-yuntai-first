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
set(CMAKE_PROJECT_NAME YAYA-duolun2)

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
    # --- 陀螺仪（User/yuntai/tuoluoyi）---
    User/yuntai/tuoluoyi/hipnuc/hipnuc_data.c       # HiPNUC 官方 SDK：数据结构/合并
    User/yuntai/tuoluoyi/hipnuc/hipnuc_decoder.c    # HiPNUC 官方 SDK：0x5A A5 帧解码（0x91/0x81/0x83）
    User/yuntai/tuoluoyi/imu/imu_uart.c             # 两路串口（USART2/UART8）DMA 循环接收
    User/yuntai/tuoluoyi/imu/imu_hi226_legacy.c     # HI226 出厂默认旧格式 0xB0 角速度 / 0xD0 欧拉角兜底解析
    User/yuntai/tuoluoyi/imu/imu.c                  # 陀螺仪层：解码 + yaw/角速度/姿态监视变量
    # --- 云台执行层（User/yuntai/motor）---
    User/yuntai/motor/dm4310.c             # 大 yaw 达妙 DM4310：MIT 速度帧（v_des + kd）+ 反馈解析
    # --- 云台控制层（User/yuntai/control）---
    User/yuntai/control/gimbal.c           # 虚拟目标积分 + 陀螺仪速度闭环 -> 4310 速度指令
    # --- 底盘基线（User/dipan：已恢复、参与编译；当前不启用，main 不调用、FDCAN1 不启动）---
    User/PID/pid.c                         # 通用 PID（底盘 6020/3508 用）
    User/dipan/motor/m3508.c               # 驱动 M3508 速度环
    User/dipan/motor/gm6020.c              # 转向 GM6020 角度环 + 速度环 + 前馈
    User/dipan/motor/motor_can.c           # 8 颗电机 + FDCAN1 收发/1ms 调度
    User/dipan/vehicle/vehicle.c           # 遥控 -> x/y/w -> 逆解 -> 电机目标
    User/dipan/vehicle/vehicle_math.c      # 四轮逆解/等比例限幅/最短路径/斜坡
    # --- 遥控 ---
    User/remote_control/remote_control.c   # g_rc 数据源（rc-tune 模拟遥控 / 以后的 DR16）
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User/yuntai/tuoluoyi/hipnuc
    User/yuntai/tuoluoyi/imu
    User/yuntai/motor
    User/yuntai/control
    User/PID
    User/dipan/motor
    User/dipan/vehicle
    User/remote_control
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 用户代码额外打开 -Wextra / -Wshadow（当前是干净的）
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wextra -Wshadow)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
