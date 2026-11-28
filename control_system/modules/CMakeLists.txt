# Host build of modules/, added by sim_interface/CMakeLists.txt. The firmware does not use
# this file: it compiles MODULES_SOURCES directly.

include(${CMAKE_CURRENT_LIST_DIR}/modules.cmake)

# Only modules/Inc is on the include path: a module that includes a hardware
# header (main.h, stm32*.h, ...) fails to compile here. That is the boundary check.
add_library(modules STATIC ${MODULES_SOURCES})
target_include_directories(modules PUBLIC ${MODULES_INCLUDE_DIR})
target_compile_options(modules PRIVATE -Wall -Wextra)
target_link_libraries(modules PUBLIC m)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()
