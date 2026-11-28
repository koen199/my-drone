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
    ${MODULES_DIR}/Src/pid.c
    ${MODULES_DIR}/Src/mixer.c
    ${MODULES_DIR}/Src/control.c
    ${MODULES_DIR}/Src/control_task.c
)
