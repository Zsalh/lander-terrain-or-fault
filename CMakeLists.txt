# CMakeLists.txt
# same programs and tests as build.ps1, for CI and for building outside Windows. From the repository root:
#   cmake -S . -B build/cmake
#   cmake --build build/cmake
#   ctest --test-dir build/cmake --output-on-failure

cmake_minimum_required(VERSION 3.16)
project(lander CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# same optimization as build.ps1 so the numbers match
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

add_compile_options(-Wall)
option(WARNINGS_AS_ERRORS "fail the build on any warning (CI turns this on)" OFF)
if(WARNINGS_AS_ERRORS)
    add_compile_options(-Werror)
endif()

# truth, sensors and the open-loop sim
add_library(core STATIC
    src/math/vec3.cpp
    src/truth/descent.cpp
    src/truth/terrain.cpp
    src/truth/vehicle.cpp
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

add_executable(test_identical tests/test_identical.cpp)
target_link_libraries(test_identical PRIVATE core)

add_executable(test_filter tests/test_filter.cpp)
target_link_libraries(test_filter PRIVATE onboard)

add_executable(test_decision tests/test_decision.cpp)
target_link_libraries(test_decision PRIVATE onboard)

add_executable(test_discriminator tests/test_discriminator.cpp)
target_link_libraries(test_discriminator PRIVATE onboard)

add_executable(test_onboard tests/test_onboard.cpp)
target_link_libraries(test_onboard PRIVATE onboard)

add_executable(test_control tests/test_control.cpp)
target_link_libraries(test_control PRIVATE closed)

add_executable(test_6dof tests/test_6dof.cpp)
target_link_libraries(test_6dof PRIVATE closed)

add_test(NAME identical COMMAND test_identical)
add_test(NAME filter COMMAND test_filter)
add_test(NAME decision COMMAND test_decision)
add_test(NAME discriminator COMMAND test_discriminator)
add_test(NAME onboard COMMAND test_onboard)
add_test(NAME control COMMAND test_control)
add_test(NAME 6dof COMMAND test_6dof)
