cmake_minimum_required(VERSION 3.16)
project(lander CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
if(MSVC)
    add_compile_options(/W4 $<$<BOOL:${WARNINGS_AS_ERRORS}>:/WX>)
else()
    add_compile_options(-Wall $<$<BOOL:${WARNINGS_AS_ERRORS}>:-Werror>)
    add_compile_options($<$<CONFIG:Release>:-O2>)
endif()

add_library(core STATIC
    src/math/vec3.cpp
    src/truth/descent.cpp
    src/truth/terrain.cpp
    src/truth/vehicle.cpp
    src/truth/contact.cpp
    src/sensors/noise.cpp
    src/sensors/imu.cpp
    src/sensors/imu3.cpp
    src/sensors/range.cpp
    src/sensors/slantrange.cpp
    src/sensors/terrainmap.cpp
    src/experiments/sim.cpp
    src/experiments/scenarios.cpp
)

# everything the lander runs, plus the scorer and runner
add_library(onboard STATIC
    src/estimator/kalman.cpp
    src/diagnosis/discriminator.cpp
    src/decision/decision.cpp
    src/experiments/onboard.cpp
    src/experiments/scorer.cpp
    src/experiments/runner.cpp
)
target_link_libraries(onboard PUBLIC core)

# descent control, guidance, attitude control and the closed loops (1-D and 6-DOF)
add_library(closed STATIC
    src/control/descent_control.cpp
    src/control/attitude_control.cpp
    src/control/guidance.cpp
    src/experiments/landing.cpp
    src/experiments/flight.cpp
)
target_link_libraries(closed PUBLIC onboard)

add_executable(lander src/experiments/main.cpp)
target_link_libraries(lander PRIVATE core)

add_executable(study src/experiments/study.cpp)
target_link_libraries(study PRIVATE closed)

enable_testing()

function(lander_test name library)
    add_executable(test_${name} tests/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE ${library})
    add_test(NAME ${name} COMMAND test_${name})
endfunction()

lander_test(identical core)
lander_test(filter onboard)
lander_test(decision onboard)
lander_test(discriminator onboard)
lander_test(onboard onboard)
lander_test(control closed)
lander_test(6dof closed)
lander_test(atlas closed)
lander_test(contact core)
set_tests_properties(atlas PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
