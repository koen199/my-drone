# Single source list for modules/, included by stm32/ (firmware) and the host builds,
# so every build compiles the same files.

set(MODULES_DIR ${CMAKE_CURRENT_LIST_DIR})

set(MODULES_INCLUDE_DIR ${MODULES_DIR}/Inc)

set(MODULES_SOURCES
    ${MODULES_DIR}/Src/vec3.c
    ${MODULES_DIR}/Src/quat.c
    ${MODULES_DIR}/Src/mat.c
    ${MODULES_DIR}/Src/eskf.c
    ${MODULES_DIR}/Src/estimator_task.c   # needs one sensors.h implementation at link time
    ${MODULES_DIR}/Src/baro.c
    ${MODULES_DIR}/Src/pid.c
    ${MODULES_DIR}/Src/mixer.c
    ${MODULES_DIR}/Src/control.c
    ${MODULES_DIR}/Src/control_task.c
    ${MODULES_DIR}/Src/packet.c
    ${MODULES_INCLUDE_DIR}/params.h       # generated from params.toml, see below
)

# Inc/params.h is generated from the repo's params.toml, and committed so a build without
# Python still works. When Python >= 3.11 is found, a build regenerates it whenever
# params.toml changes. The project's .venv is tried first: the Windows Store python stub
# would otherwise be found.
set(PARAMS_TOML ${MODULES_DIR}/../../params.toml)
set(PARAMS_GENERATOR ${MODULES_DIR}/../../simulator/params.py)
if(NOT Python3_EXECUTABLE)
    foreach(candidate .venv/Scripts/python.exe .venv/bin/python)
        if(EXISTS ${MODULES_DIR}/../../${candidate})
            set(Python3_EXECUTABLE ${MODULES_DIR}/../../${candidate})
            break()
        endif()
    endforeach()
endif()
find_package(Python3 3.11 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_custom_command(
        OUTPUT ${MODULES_INCLUDE_DIR}/params.h
        COMMAND ${Python3_EXECUTABLE} ${PARAMS_GENERATOR}
                --params ${PARAMS_TOML} --header ${MODULES_INCLUDE_DIR}/params.h
        DEPENDS ${PARAMS_TOML} ${PARAMS_GENERATOR}
        COMMENT "Generating params.h from params.toml"
        VERBATIM
    )
else()
    message(WARNING "Python >= 3.11 not found: params.h is NOT regenerated from params.toml. "
                    "Run 'uv run python simulator/params.py' after editing params.toml.")
endif()
