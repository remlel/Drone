cmake_minimum_required(VERSION 3.16)
project(DroneCore LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Core flight library: estimators, controllers, mixer + common types (embeddable code)
add_library(drone_core STATIC
    # Estimators
    Core/estimator/attitude/comp_filter_attitude.cpp
    Core/estimator/altitude/comp_filter_altitude.cpp
    # Control
    Core/control/attitude/attitude_controller.cpp
    Core/control/altitude/altitude_controller.cpp
    Core/control/altitude/altitude_ramp.cpp
    Core/control/mixer/mixer.cpp
)

target_include_directories(drone_core PUBLIC Core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(drone_core PRIVATE
        -Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion
    )
elseif(MSVC)
    target_compile_options(drone_core PRIVATE /W4)
endif()

# Replay bench (PC only): runs the estimators of drone_core on the CSV exported by simu.py
add_executable(replay bench/replay_main.cpp)
target_link_libraries(replay PRIVATE drone_core)
