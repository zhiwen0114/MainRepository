cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# 说明：
# 这个 CMakeLists.txt 负责把 CubeMX 生成的工程和我们自己新增的业务模块拼起来。
# 其中 `bsp_lsm6dso.c` 是传感器底层驱动适配层，
# `imu_service.c` 负责把原始 IMU 数据转换成“可被业务理解的姿态量”，
# `helmet_app.c` 则是头盔主业务状态机。
#
# 注意：
#   CubeMX 会维护 cmake/stm32cubemx/CMakeLists.txt。
#   当前这个根目录 CMakeLists.txt 通常只生成一次，后续可以手动维护。
#   因此自定义源码要加在这里，而不要去改 CubeMX 子目录里的文件。

# Setup compiler settings
# 设置 C 语言标准。
# 当前工程使用 C11，可以满足 STM32 HAL 和当前自写模块需求。
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
# 如果用户没有指定 Debug/Release，默认使用 Debug。
# Debug 方便单步调试、观察变量和串口验证。
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
# 工程目标名。最终会生成 SmartHelmet_F4.elf 等文件。
set(CMAKE_PROJECT_NAME SmartHelmet_F4)

# Enable compile command to ease indexing with e.g. clangd
# 导出 compile_commands.json，方便 CLion、VS Code clangd 等工具做代码索引。
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
# project() 会正式创建 CMake 工程。
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
# STM32 启动文件是 .s 汇编文件，所以这里必须启用 ASM。
enable_language(C ASM)

# Create an executable object type
# 创建最终固件目标。后续源文件、头文件路径、库都会挂到这个目标上。
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
# 引入 CubeMX 自动生成的源文件、HAL 驱动、启动文件和链接脚本配置。
# 不建议手动修改该子目录中的 CMakeLists，避免以后重新生成时冲突。
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
# 这里手动补进我们自己的源码，否则 CubeMX 不会自动知道这些新文件。
# 如果以后新增 radar_service.c、ble_service.c、voice_service.c 等自定义模块，
# 也应该继续添加到这个 target_sources() 列表里。
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/bsp_lsm6dso.c
    Core/Src/imu_service.c
    Core/Src/helmet_app.c
)

# Add include paths
# 目前自定义头文件都放在 Core/Inc，而 CubeMX 子工程已经包含该路径。
# 如果以后新增 Middlewares/User/Inc 之类的新目录，需要在这里添加。
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
# 自定义全局宏可以放这里，例如调试开关：
#   USE_DEBUG_UART
#   ENABLE_BLE_SERVICE
# 目前没有额外全局宏。
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
# 某些工具链环境可能会错误带入 ob 库，这里移除它，避免链接阶段找不到 libob.a。
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
# 链接 CubeMX 子工程目标。stm32cubemx 内部包含 HAL、CMSIS、启动文件等。
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 打开 printf 浮点格式化支持。
#
# 背景：
#   newlib-nano 默认可能不支持 printf("%.2f") 这种浮点输出。
#   串口调试姿态角、加速度、角速度时需要打印 float，
#   因此需要同时添加编译选项和链接选项。
#
# 当前用途：
#   helmet_app.c 中 UartPrintf() 会打印 acc(g)、gyro(dps)、pitch、roll、yaw_rate。
target_compile_options(${PROJECT_NAME} PRIVATE -D_printf_float)
target_link_options(${PROJECT_NAME} PRIVATE -Wl,-u,_printf_float)
