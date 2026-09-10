cmake_minimum_required(VERSION 3.24)

project(MSPM0G3507_Firmware
        VERSION 1.0.0
        LANGUAGES C CXX ASM
)

# =============================================================================
# 基本配置
# =============================================================================

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

set(FIRMWARE_TARGET mspm0g3507_firmware)

set(LINKER_SCRIPT
        "${CMAKE_CURRENT_SOURCE_DIR}/Device/mspm0g3507.ld"
)

set(ZF_DEVICE_CONFIG_LIB
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/SeekFree/zf_device/zf_device_config.lib"
)

# =============================================================================
# 自动递归收集指定目录中的源码
#
# 用途：
# application、module、bsp 中新增源码后，无需手动修改 CMakeLists.txt。
# =============================================================================

function(collect_sources output_variable)
    set(collected_sources)

    foreach(source_root IN LISTS ARGN)
        if(EXISTS "${source_root}")
            file(GLOB_RECURSE current_sources
                    CONFIGURE_DEPENDS
                    "${source_root}/*.c"
                    "${source_root}/*.cpp"
                    "${source_root}/*.cc"
                    "${source_root}/*.cxx"
                    "${source_root}/*.S"
                    "${source_root}/*.s"
            )

            list(APPEND collected_sources ${current_sources})
        endif()
    endforeach()

    list(REMOVE_DUPLICATES collected_sources)

    set(${output_variable}
            ${collected_sources}
            PARENT_SCOPE
    )
endfunction()

# =============================================================================
# 自动递归收集头文件目录
#
# application/module/bsp 下所有子目录都会自动加入 include 搜索路径。
# =============================================================================

function(collect_include_directories output_variable)
    set(collected_directories)

    foreach(include_root IN LISTS ARGN)
        if(EXISTS "${include_root}")
            list(APPEND collected_directories "${include_root}")

            file(GLOB_RECURSE tree_entries
                    LIST_DIRECTORIES true
                    CONFIGURE_DEPENDS
                    "${include_root}/*"
            )

            foreach(entry IN LISTS tree_entries)
                if(IS_DIRECTORY "${entry}")
                    list(APPEND collected_directories "${entry}")
                endif()
            endforeach()
        endif()
    endforeach()

    list(REMOVE_DUPLICATES collected_directories)

    set(${output_variable}
            ${collected_directories}
            PARENT_SCOPE
    )
endfunction()

# =============================================================================
# 用户代码
# =============================================================================

set(USER_CODE_ROOTS
        "${CMAKE_CURRENT_SOURCE_DIR}/application"
        "${CMAKE_CURRENT_SOURCE_DIR}/module"
        "${CMAKE_CURRENT_SOURCE_DIR}/bsp"
)

collect_sources(
        USER_SOURCES
        ${USER_CODE_ROOTS}
)

# 不纳入编译范围
#list(FILTER USER_SOURCES EXCLUDE REGEX ".*/module/algorithm/pid/.*\\.(c|cpp|cc|cxx)$")

collect_include_directories(
        USER_INCLUDE_DIRECTORIES
        ${USER_CODE_ROOTS}
)

# =============================================================================
# Core
#
# Core 只收集当前 src 目录，不递归。
# =============================================================================

file(GLOB CORE_SOURCES
        CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/Core/src/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Core/src/*.cpp"
)

# =============================================================================
# Device
# =============================================================================

set(DEVICE_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/Device/ti_msp_dl_config.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Device/startup_mspm0g3507_gcc.S"
)

# =============================================================================
# SeekFree 逐飞库
# =============================================================================

set(SEEKFREE_ROOT
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/SeekFree"
)

file(GLOB_RECURSE SEEKFREE_SOURCES
        CONFIGURE_DEPENDS
        "${SEEKFREE_ROOT}/zf_common/*.c"
        "${SEEKFREE_ROOT}/zf_components/*.c"
        "${SEEKFREE_ROOT}/zf_device/*.c"
        "${SEEKFREE_ROOT}/zf_driver/*.c"
)

# =============================================================================
# TI DriverLib
#
# 这里只递归到明确层级。
# 不可直接递归收集整个 Drivers/ti，否则会将其他芯片型号的
# dl_sysctl_*.c 一起加入，导致符号冲突或使用错误实现。
# =============================================================================

set(TI_ROOT
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/ti"
)

file(GLOB TI_DRIVERLIB_COMMON_SOURCES
        CONFIGURE_DEPENDS
        "${TI_ROOT}/driverlib/*.c"
)

file(GLOB TI_DRIVERLIB_M0P_SOURCES
        CONFIGURE_DEPENDS
        "${TI_ROOT}/driverlib/m0p/*.c"
)

# MSPM0G3507 属于 MSPM0G1X0X_G3X0X 系列，只加入这个实现。
set(TI_DRIVERLIB_DEVICE_SOURCES
        "${TI_ROOT}/driverlib/m0p/sysctl/dl_sysctl_mspm0g1x0x_g3x0x.c"
)

set(TI_DRIVERLIB_SOURCES
        ${TI_DRIVERLIB_COMMON_SOURCES}
        ${TI_DRIVERLIB_M0P_SOURCES}
        ${TI_DRIVERLIB_DEVICE_SOURCES}
)

# =============================================================================
# FreeRTOS Kernel
# =============================================================================

set(FREERTOS_ROOT
        "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS"
)

set(FREERTOS_SOURCE_ROOT
        "${FREERTOS_ROOT}/Source"
)

set(FREERTOS_SOURCES
        "${FREERTOS_SOURCE_ROOT}/list.c"
        "${FREERTOS_SOURCE_ROOT}/queue.c"
        "${FREERTOS_SOURCE_ROOT}/tasks.c"
        "${FREERTOS_SOURCE_ROOT}/timers.c"
        "${FREERTOS_SOURCE_ROOT}/event_groups.c"
        "${FREERTOS_SOURCE_ROOT}/stream_buffer.c"
        "${FREERTOS_SOURCE_ROOT}/portable/GCC/ARM_CM0/port.c"
        "${FREERTOS_SOURCE_ROOT}/portable/GCC/ARM_CM0/portasm.c"
        "${FREERTOS_SOURCE_ROOT}/portable/MemMang/heap_4.c"
)

# =============================================================================
# 固件目标
# =============================================================================

add_executable(${FIRMWARE_TARGET}
        ${CORE_SOURCES}
        ${USER_SOURCES}
        ${DEVICE_SOURCES}
        ${SEEKFREE_SOURCES}
        ${TI_DRIVERLIB_SOURCES}
        ${FREERTOS_SOURCES}
)

set_target_properties(${FIRMWARE_TARGET} PROPERTIES
        OUTPUT_NAME "mspm0g3507_firmware"
        SUFFIX ".elf"

        # 修改链接脚本后触发重新链接。
        LINK_DEPENDS "${LINKER_SCRIPT}"
)

# =============================================================================
# 头文件路径
# =============================================================================

target_include_directories(${FIRMWARE_TARGET} PRIVATE
        # 用户代码
        ${USER_INCLUDE_DIRECTORIES}

        # Core 和芯片配置
        "${CMAKE_CURRENT_SOURCE_DIR}/Core/inc"
        "${CMAKE_CURRENT_SOURCE_DIR}/Device"

        # FreeRTOS Kernel
        "${FREERTOS_SOURCE_ROOT}/include"
        "${FREERTOS_SOURCE_ROOT}/portable/GCC/ARM_CM0"

        # CMSIS
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Core/Include"

        # TI SDK
        # ti_msp_dl_config.h 使用 <ti/...>，所以加入 Drivers。
        "${CMAKE_CURRENT_SOURCE_DIR}/Drivers"

        # 逐飞库
        "${SEEKFREE_ROOT}/zf_common"
        "${SEEKFREE_ROOT}/zf_components"
        "${SEEKFREE_ROOT}/zf_device"
        "${SEEKFREE_ROOT}/zf_driver"
)

# =============================================================================
# 宏定义
# =============================================================================

target_compile_definitions(${FIRMWARE_TARGET} PRIVATE
        __MSPM0G3507__
)

# =============================================================================
# CPU 和 ABI 编译参数
# =============================================================================

target_compile_options(${FIRMWARE_TARGET} PRIVATE
        # C、C++、汇编共同使用
        -mcpu=cortex-m0plus
        -mthumb

        # 只用于 C/C++
        $<$<COMPILE_LANGUAGE:C,CXX>:
        -fshort-enums
        -ffunction-sections
        -fdata-sections
        -fno-common
        -Wall
        -Wextra
        -Wno-unused-parameter
        >

        # Debug
        $<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:C,CXX>>:
        -Og
        -g3
        >

        # Release
        $<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:C,CXX>>:
        -Os
        >
)

# =============================================================================
# 链接参数
# =============================================================================

target_link_options(${FIRMWARE_TARGET} PRIVATE
        -mcpu=cortex-m0plus
        -mthumb

        # 不使用 GNU 默认启动文件，使用自己的 Reset_Handler。
        -nostartfiles

        "-T${LINKER_SCRIPT}"

        -Wl,--gc-sections
        -Wl,--print-memory-usage
        -Wl,--cref

        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/mspm0g3507_firmware.map"

        --specs=nano.specs
        --specs=nosys.specs
)

# =============================================================================
# 链接库
#
# zf_device_config.lib 是 Arm Compiler 6 生成的 ELF ARM 静态库。
# -fshort-enums 用于匹配原工程的枚举 ABI。
# zf_device_config.lib 只导出 unsigned char 常量数组，不跨边界使用
# wchar_t，因此保持 GNU/Newlib 默认的 4 字节 wchar_t。
# =============================================================================

target_link_libraries(${FIRMWARE_TARGET} PRIVATE
        "${ZF_DEVICE_CONFIG_LIB}"
        m
        c
        gcc
)

# =============================================================================
# CLion 中按目录展示源码
# =============================================================================

source_group(
        TREE "${CMAKE_CURRENT_SOURCE_DIR}"
        FILES
        ${CORE_SOURCES}
        ${USER_SOURCES}
        ${DEVICE_SOURCES}
        ${SEEKFREE_SOURCES}
        ${TI_DRIVERLIB_SOURCES}
        ${FREERTOS_SOURCES}
)

# =============================================================================
# 构建完成后生成 HEX、BIN，并显示固件大小
# =============================================================================

add_custom_command(
        TARGET ${FIRMWARE_TARGET}
        POST_BUILD

        COMMAND "${ARM_OBJCOPY}"
        -O ihex
        "$<TARGET_FILE:${FIRMWARE_TARGET}>"
        "${CMAKE_CURRENT_BINARY_DIR}/mspm0g3507_firmware.hex"

        COMMAND "${ARM_OBJCOPY}"
        -O binary
        "$<TARGET_FILE:${FIRMWARE_TARGET}>"
        "${CMAKE_CURRENT_BINARY_DIR}/mspm0g3507_firmware.bin"

        COMMAND "${ARM_SIZE}"
        "$<TARGET_FILE:${FIRMWARE_TARGET}>"

        COMMENT "Generating MSPM0G3507 HEX and BIN files"
        VERBATIM
)

# =============================================================================
# 配置阶段输出
# =============================================================================

list(LENGTH CORE_SOURCES CORE_SOURCE_COUNT)
list(LENGTH USER_SOURCES USER_SOURCE_COUNT)
list(LENGTH SEEKFREE_SOURCES SEEKFREE_SOURCE_COUNT)
list(LENGTH TI_DRIVERLIB_SOURCES TI_SOURCE_COUNT)
list(LENGTH FREERTOS_SOURCES FREERTOS_SOURCE_COUNT)

message(STATUS "----------------------------------------")
message(STATUS "Target       : MSPM0G3507")
message(STATUS "Firmware     : ${FIRMWARE_TARGET}")
message(STATUS "Linker script: ${LINKER_SCRIPT}")
message(STATUS "Core sources : ${CORE_SOURCE_COUNT}")
message(STATUS "User sources : ${USER_SOURCE_COUNT}")
message(STATUS "SeekFree     : ${SEEKFREE_SOURCE_COUNT}")
message(STATUS "TI DriverLib : ${TI_SOURCE_COUNT}")
message(STATUS "FreeRTOS     : ${FREERTOS_SOURCE_COUNT}")
message(STATUS "Build type   : ${CMAKE_BUILD_TYPE}")
message(STATUS "----------------------------------------")
