# Host (PC) build: sim_interface DLL for the Python simulator + unit tests of modules/.
# No ARM toolchain file, so CMake uses the PC compiler (gcc from MSYS2 UCRT64).
#
# From this folder: cmake --workflow --preset host

cmake_minimum_required(VERSION 3.22)
project(sim_interface C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# modules is a static library linked into a shared one
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(CTest)
add_subdirectory(../modules modules)

add_library(sim_interface SHARED
    sensors_sim.c
    sim_interface.c
)
target_include_directories(sim_interface PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(sim_interface PRIVATE SIM_INTERFACE_BUILD)
target_compile_options(sim_interface PRIVATE -Wall -Wextra)
target_link_libraries(sim_interface PRIVATE modules)
# sim_interface.dll, not libsim_interface.dll
set_target_properties(sim_interface PROPERTIES PREFIX "")
if(MINGW)
    # Python loads the DLL without MSYS2 on PATH, so no dependency on libgcc_s / libwinpthread
    target_link_options(sim_interface PRIVATE -static)
endif()
