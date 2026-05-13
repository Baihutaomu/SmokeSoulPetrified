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
set(CMAKE_PROJECT_NAME SmokeSoulPetrified)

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
    # Add user sources here
    BSP/Src/bsp_encoder.c
    BSP/Src/bsp_key.c
    BSP/Src/bsp_key_port.c
    BSP/Src/bsp_oled.c
    BSP/Src/bsp_oled_port.c
    BSP/Src/bsp_oled_font.c
    BSP/Src/bsp_pwm.c
    BSP/Src/bsp_hwt101.c
    BSP/Src/bsp_hwt101_port.c
    BSP/Src/bsp_console.c
    BSP/Src/bsp_console_port.c
    BSP/Src/bsp_nchd12.c
    BSP/Src/bsp_nchd12_port.c
    BSP/Src/bsp_can.c
    Algo/Src/algo_filter.c
    Algo/Src/algo_pid.c
    App/Src/app.c
    App/Src/app_callback.c
    App/Src/app_motor.c
    App/Src/app_tracking.c
    App/Src/app_coordinate.c
    App/Src/app_navigation.c
    App/Src/app_pilot.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    BSP/Inc
    Algo/Inc
    App/Inc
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

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u_printf_float)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u_scanf_float)
