cmake_minimum_required(VERSION 3.24)

# MSPM0是无操作系统裸机目标，CMake试编译阶段只生成静态库，避免交叉
# 编译器被误判为Windows编译器并自动链接kernel32等主机库。
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

project(car_shujunjie LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(MSPM0_SUPPORT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mspm0-support" CACHE PATH
    "Path to a project containing Drivers/ and MSPM0G3507 GCC device files")
set(OPENOCD_EXECUTABLE "" CACHE FILEPATH "Path to openocd.exe")
set(OPENOCD_CONFIG "" CACHE FILEPATH "Path to the MSPM0G3507 OpenOCD configuration")

cmake_path(ABSOLUTE_PATH MSPM0_SUPPORT_ROOT NORMALIZE)

set(DRIVERS_ROOT "${MSPM0_SUPPORT_ROOT}/Drivers")
set(TI_ROOT "${DRIVERS_ROOT}/ti")
set(DEVICE_ROOT "${MSPM0_SUPPORT_ROOT}/Device")
set(GENERATED_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/Debug")
set(LINKER_SCRIPT "${DEVICE_ROOT}/mspm0g3507.ld")

foreach(required_path
        "${TI_ROOT}/driverlib"
        "${DRIVERS_ROOT}/CMSIS/Core/Include"
        "${DEVICE_ROOT}/startup_mspm0g3507_gcc.S"
        "${LINKER_SCRIPT}"
        "${GENERATED_ROOT}/ti_msp_dl_config.c"
        "${GENERATED_ROOT}/ti_msp_dl_config.h")
    if(NOT EXISTS "${required_path}")
        message(FATAL_ERROR "Required MSPM0 support file is missing: ${required_path}")
    endif()
endforeach()

file(GLOB USER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/User/*.c"
)

file(GLOB TI_DRIVERLIB_COMMON_SOURCES CONFIGURE_DEPENDS
    "${TI_ROOT}/driverlib/*.c"
)

file(GLOB TI_DRIVERLIB_M0P_SOURCES CONFIGURE_DEPENDS
    "${TI_ROOT}/driverlib/m0p/*.c"
)

set(TI_DRIVERLIB_DEVICE_SOURCE
    "${TI_ROOT}/driverlib/m0p/sysctl/dl_sysctl_mspm0g1x0x_g3x0x.c"
)

add_executable(car
    "${CMAKE_CURRENT_SOURCE_DIR}/main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/line_follow/line_follow_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/line_follow/line_follow_profiles.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program0_stepper/program0_stepper_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program3_balance/program3_balance_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program3_balance/program3_balance_pid.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program45_balance/program45_balance_pid.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program4_chassis/program4_chassis_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/emm_stepper/bsp_emm_stepper.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/encoder/bsp_encoder.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/k230_vision/bsp_k230_vision.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/emm_stepper/emm_stepper_protocol.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/control/line_follow_controller/line_follow_controller.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/control/ball_balance_controller/ball_balance_controller.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/encoder/quadrature_encoder.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/line_follow_course/line_follow_course.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/k230_vision/k230_vision_protocol.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/line_tracker/digital_line_tracker.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/motor_calibration/motor_calibration.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/program_selector/program_selector.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/water_pipe_axis/water_pipe_axis.c"
    "${GENERATED_ROOT}/ti_msp_dl_config.c"
    "${DEVICE_ROOT}/startup_mspm0g3507_gcc.S"
    ${USER_SOURCES}
    ${TI_DRIVERLIB_COMMON_SOURCES}
    ${TI_DRIVERLIB_M0P_SOURCES}
    "${TI_DRIVERLIB_DEVICE_SOURCE}"
)

set_target_properties(car PROPERTIES
    OUTPUT_NAME "car"
    SUFFIX ".elf"
    LINK_DEPENDS "${LINKER_SCRIPT}"
)

target_include_directories(car PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/line_follow"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program0_stepper"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program3_balance"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program45_balance"
    "${CMAKE_CURRENT_SOURCE_DIR}/application/program4_chassis"
    "${CMAKE_CURRENT_SOURCE_DIR}/User"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/emm_stepper"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/encoder"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/k230_vision"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/control/line_follow_controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/control/ball_balance_controller"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/encoder"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/emm_stepper"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/line_follow_course"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/k230_vision"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/line_tracker"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/motor_calibration"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/program_selector"
    "${CMAKE_CURRENT_SOURCE_DIR}/module/water_pipe_axis"
    "${GENERATED_ROOT}"
    "${DRIVERS_ROOT}"
    "${DRIVERS_ROOT}/CMSIS/Core/Include"
)

target_compile_definitions(car PRIVATE __MSPM0G3507__)

target_compile_options(car PRIVATE
    -mcpu=cortex-m0plus
    -mthumb
    $<$<COMPILE_LANGUAGE:C,CXX>:
        -fshort-enums
        -ffunction-sections
        -fdata-sections
        -fno-common
        -Wall
        -Wextra
        -Wno-missing-braces
        -Wno-unused-parameter
    >
    $<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:C,CXX>>:-Og;-g3>
    $<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:C,CXX>>:-O2>
)

target_link_options(car PRIVATE
    -mcpu=cortex-m0plus
    -mthumb
    -nostartfiles
    "-T${LINKER_SCRIPT}"
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/car.map"
    -Wl,-u,_printf_float
    --specs=nano.specs
    --specs=nosys.specs
)

target_link_libraries(car PRIVATE m c gcc)

add_custom_command(TARGET car POST_BUILD
    COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE_NAME:car>" "car.hex"
    COMMAND "${ARM_OBJCOPY}" -O binary "$<TARGET_FILE_NAME:car>" "car.bin"
    COMMAND "${ARM_SIZE}" "$<TARGET_FILE_NAME:car>"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    COMMENT "Generating car.hex and car.bin"
    VERBATIM
)

if(OPENOCD_EXECUTABLE AND OPENOCD_CONFIG)
    add_custom_target(flash
        COMMAND "${OPENOCD_EXECUTABLE}"
                -f "${OPENOCD_CONFIG}"
                -c "program $<TARGET_FILE:car> verify reset exit"
        DEPENDS car
        USES_TERMINAL
        COMMENT "Flashing car.elf with OpenOCD"
        VERBATIM
    )
endif()

message(STATUS "MSPM0 support root: ${MSPM0_SUPPORT_ROOT}")
message(STATUS "Generated config  : ${GENERATED_ROOT}")
message(STATUS "Linker script     : ${LINKER_SCRIPT}")
