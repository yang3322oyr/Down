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
set(CMAKE_PROJECT_NAME Kawashiro_MC02)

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


# Match the application files and CMSIS-DSP source pack in the Keil project.
set(CMSIS_DSP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP")
target_include_directories(stm32cubemx INTERFACE
    User/Algorithm User/BSP User/Commnuicate User/Hardware User/Task User/UI User/WheelLeg
    ${CMSIS_DSP_ROOT}/Include
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${CMSIS_DSP_ROOT}/PrivateInclude")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/Task/Aim.c
    User/Task/Chassis.c
    User/Task/Communicate.c
    User/Task/ErrorHandle.c
    User/Task/INS.c
    User/Task/INS_Chassis_Data.c
    User/Task/Key_LED.c
    User/Task/RoboControl.c
    User/Task/Shoot.c
    User/WheelLeg/WheelLeg_Chassis.c
    User/WheelLeg/WheelLeg_Kinematics.c
    User/WheelLeg/WheelLeg_LQR.c
    User/WheelLeg/WheelLeg_Output.c
    User/WheelLeg/WheelLeg_SpringComp.c
    User/Commnuicate/CAN_Driver.c
    User/Commnuicate/USART_Driver.c
    User/Commnuicate/USB_Driver.c
    User/Hardware/Motor_DAMIAO_Driver.c
    User/Hardware/Motor_DJI_Driver.c
    User/Hardware/Motor_Driver.c
    User/Hardware/Referee_Unpack.c
    User/Hardware/Remote_Control.c
    User/Hardware/SuperCap_Driver.c
    User/Hardware/Tof_Driver.c
    User/Algorithm/controller.c
    User/Algorithm/CRC8_CRC16.c
    User/Algorithm/Function.c
    User/Algorithm/IMU_Cal.c
    User/Algorithm/kalman_filter.c
    User/Algorithm/PID.c
    User/Algorithm/Power_Limit.c
    User/Algorithm/QuaternionEKF.c
    User/Algorithm/user_lib.c
    User/Algorithm/Vofa.c
    User/BSP/BMI088driver.c
    User/BSP/BMI088Middleware.c
    User/BSP/Buzzer.c
    User/BSP/DWT.c
    User/BSP/Flash.c
    User/BSP/Key.c
    User/BSP/LED.c
    User/BSP/PWM.c
    User/BSP/w25q64.c
    User/UI/ui_g.c
    User/UI/ui_interface.c
    User/UI/UI_Task.c
    ${CMSIS_DSP_ROOT}/Source/CommonTables/arm_common_tables.c
    ${CMSIS_DSP_ROOT}/Source/FastMathFunctions/arm_cos_f32.c
    ${CMSIS_DSP_ROOT}/Source/FastMathFunctions/arm_sin_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_add_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_init_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_inverse_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_mult_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_sub_f32.c
    ${CMSIS_DSP_ROOT}/Source/MatrixFunctions/arm_mat_trans_f32.c
)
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
