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
set(CMAKE_PROJECT_NAME DM)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR ARM)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

set(MCU_FLAGS
        -mcpu=cortex-m7
        -mthumb
        -mfpu=fpv5-d16
        -mfloat-abi=hard
)

add_compile_options(${MCU_FLAGS})
add_link_options(${MCU_FLAGS})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        bsp/LED/LED.c
        bsp/LED/LED.h
        task/test_task/test_task.c
        task/test_task/test_task.h
        task/all_task.h
        bsp/uart/uart.c
        bsp/uart/uart.h
        bsp/can/can.c
        bsp/can/can.h
        device/motor/motor.c
        device/motor/motor.h
        dsp/pid/pid.c
        dsp/pid/pid.h
        dsp/MahonyAHRS/MahonyAHRS.c
        device/BMI088/BMI088driver.c
        device/BMI088/BMI088Middleware.c
        task/sensor_task/sensor_task.c
        task/sensor_task/sensor_task.h
        application/global_data.c
        application/global_data.h
        dsp/math.h
        bsp/pwm/pwm.c
        bsp/pwm/pwm.h
        task/usb_task/usb_task.c
        task/usb_task/usb_task.h
        bsp/usb/usb.c
        bsp/usb/usb.h
        protocol/protocol.c
        protocol/protocol.h
        task/motor_task/motor_task.c
        task/motor_task/motor_task.h
        task/uart_task/uart_task.c
        task/uart_task/uart_task.h
        device/motor/motor_instance.c
        device/motor/motor_instance.h
        device/motor/motor_internal.h
        bus/can/can_receive.c
        bus/can/can_receive.h
        bus/can/can_send.c
        bus/can/can_send.h
        bus/uart/uart_receive.c
        bus/uart/uart_receive.h
        bus/uart/uart_send.c
        bus/uart/uart_send.h
        bus/uart/uart_all.h
        bus/can/can_all.h
        protocol/remote.c
        protocol/remote.h
        dsp/LinkageSolution/linkage_solution.c
        dsp/LinkageSolution/linkage_solution.h
        dsp/LegLength/leg_length.c
        dsp/LegLength/leg_length.h
        dsp/State/state.c
        dsp/State/state.h
        dsp/LQR/lqr.c
        dsp/LQR/lqr.h
        application/mode/mode_control.c
        application/mode/mode_control.h
        dsp/ComprensiveControl/comprensive_control.c
        dsp/ComprensiveControl/comprensive_control.h
        debug_test/uart_printf/uart_printf.c
        debug_test/uart_printf/uart_printf.h
        dsp/TraceTracking/trace_tracking.c
        dsp/TraceTracking/trace_tracking.h
        dsp/big_jump/big_jump.c
        dsp/big_jump/big_jump.h
        dsp/FnSolve/fn_solve.c
        dsp/FnSolve/fn_solve.h
        dsp/climb/climb.c
        dsp/climb/climb.h
        dsp/self_save/self_save.c
        dsp/self_save/self_save.h
        dsp/Gimbal/gimbal.c
        dsp/Gimbal/gimbal.h
        dsp/ContrarySolve/contrary_solve.c
        dsp/ContrarySolve/contrary_solve.h
        dsp/CRClimb/CR_climb.c
        dsp/CRClimb/CR_climb.h
        dsp/fire/fire.c
        dsp/fire/fire.h
        protocol/i6x.c
        protocol/i6x.c
        protocol/i6x.h
        remote/i6xControl.c
        remote/i6xControl.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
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
    m
    # Add user defined libraries
)


# STM32H723 linker script
set(LINKER_SCRIPT
        ${CMAKE_SOURCE_DIR}/STM32H723xG_flash.ld
)

if(NOT EXISTS "${LINKER_SCRIPT}")
    message(FATAL_ERROR
            "Linker script not found: ${LINKER_SCRIPT}"
    )
endif()

# Link options
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        "-T${LINKER_SCRIPT}"

        -Wl,--gc-sections

        "-Wl,-Map=${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.map"

        -Wl,--print-memory-usage

        -Wl,-u,_printf_float
)
