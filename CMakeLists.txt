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
set(CMAKE_PROJECT_NAME 27gongxun)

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
    01_APP/app_main.c
    01_APP/chassis_host.c
    01_APP/m8010_diag.c
    02_Service/chassis/chassis_service.c
    02_Service/arm/aux_motor_service.c
    02_Service/arm/arm_service.c
    02_Service/chassis/mecanum.c
    02_Service/navigation/field_map.c
    02_Service/navigation/planner.c
    02_Service/navigation/navigation_service.c
    03_BSP/bsp_zdt/src/zdt_cmd.c
    03_BSP/bsp_zdt/src/zdt_can.c
    03_BSP/bsp_zdt/src/zdt_motor.c
    03_BSP/bsp_zdt/src/zdt_motor_adaption.c
    03_BSP/bsp_imu/src/wt_imu.c
    03_BSP/bsp_imu/src/wt_imu_adaption.c
    03_BSP/bsp_m8010/src/bsp_m8010.c
    03_BSP/bsp_qr/src/bsp_qr.c
    03_BSP/bsp_tjc/src/bsp_tjc.c
    03_BSP/bsp_sts3032/src/bsp_sts3032.c
    03_BSP/bsp_sts3032/src/sts3032_protocol.c
    04_Platform/can/src/can_port.c
    04_Platform/usart/src/imu_uart_port.c
    04_Platform/usart/src/host_uart_port.c
    04_Platform/usart/src/sts3032_uart_port.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    01_APP
    02_Service/chassis
    02_Service/arm
    02_Service/navigation
    03_BSP/bsp_zdt/inc
    03_BSP/bsp_imu/inc
    03_BSP/bsp_m8010/inc
    03_BSP/bsp_qr/inc
    03_BSP/bsp_tjc/inc
    03_BSP/bsp_sts3032/inc
    04_Platform/can/inc
    04_Platform/usart/inc
    04_Platform/common
    05_Config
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
