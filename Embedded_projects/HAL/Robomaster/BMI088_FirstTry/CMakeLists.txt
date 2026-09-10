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

# The student BMI088 library uses std::span, which requires C++20.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME BMI088_FirstTry)

# 本机下载的完整 CMSIS-DSP 源码目录。
set(CMSIS_DSP_DIR
        "D:/Mycodes/Embedded_projects/study_resource/CMSIS-DSP-1.17.1"
)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C and C++ languages
enable_language(C CXX ASM)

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
        BMI088/imu_app.cpp
        BMI088/lpf2.c
        BMI088/VOFA_JustFloat.c

        # Quaternion EKF 实际使用的 CMSIS-DSP 单精度矩阵函数。
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_init_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_add_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_sub_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_mult_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_trans_f32.c
        ${CMSIS_DSP_DIR}/Source/MatrixFunctions/arm_mat_inverse_f32.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        ${CMAKE_CURRENT_SOURCE_DIR}/BMI088

        # arm_math.h、dsp/matrix_functions.h 等公开头文件。
        ${CMSIS_DSP_DIR}/Include

        # arm_compiler_specific.h 等 DSP 源文件内部头文件。
        ${CMSIS_DSP_DIR}/PrivateInclude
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
