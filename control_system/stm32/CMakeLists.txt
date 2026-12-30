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
set(CMAKE_PROJECT_NAME spi)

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

include(../modules/modules.cmake)

set(IMU_BUS "I2C" CACHE STRING "IMU bus: SPI or I2C")
set_property(CACHE IMU_BUS PROPERTY STRINGS SPI I2C)
string(TOLOWER "${IMU_BUS}" IMU_BUS_LOWER)
message(STATUS "IMU bus: ${IMU_BUS}")

# SPI1 is not in spi.ioc, so CubeMX leaves the HAL SPI driver out of its build and hal_conf
if(IMU_BUS STREQUAL "SPI")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
        Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE HAL_SPI_MODULE_ENABLED)
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/icm42670p.c
    Core/Src/icm42670p_${IMU_BUS_LOWER}.c
    Core/Src/sensors_icm.c       # sensors.h implementation: real IMU + baro + GPS
    Core/Src/i2c_bus.c
    Core/Src/dps310.c
    Core/Src/gps.c
    Core/Src/serial.c
    Core/Src/state_log.c
    ${MODULES_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${MODULES_INCLUDE_DIR}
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
