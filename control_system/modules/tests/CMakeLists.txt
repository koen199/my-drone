# Unity test framework (https://github.com/ThrowTheSwitch/Unity, v2.6.1)
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC unity)
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_FLOAT)

# test_<module>.c tests modules/Src/<module>.c
foreach(module vec3 quat mat eskf estimator_task baro pid mixer control control_task packet)
    add_executable(test_${module} test_${module}.c)
    target_compile_options(test_${module} PRIVATE -Wall -Wextra)
    target_link_libraries(test_${module} PRIVATE modules unity)
    add_test(NAME ${module} COMMAND test_${module})
endforeach()
